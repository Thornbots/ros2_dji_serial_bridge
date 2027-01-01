// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

//! Rosbag2 bags stored as MCAP.

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::{BufWriter, Read};
use std::path::{Path, PathBuf};

use mcap::records::{MessageHeader, Metadata, Record};
use mcap::sans_io::linear_reader::{LinearReadEvent, LinearReader};
use mcap::McapError;
use rosidl_runtime_rs::{Message, RmwMessage};
use yaml_rust2::{Yaml, YamlLoader};

use crate::{ament, cdr, Result};

const METADATA_RECORD: &str = "rosbag2";
const METADATA_KEY: &str = "serialized_metadata";

pub struct RawMessage {
    pub topic: String,
    /// ns
    pub received: i64,
    pub data: Vec<u8>,
}

#[derive(Default)]
pub struct Bag {
    /// By receive time within each file.
    pub messages: Vec<RawMessage>,
    pub custom_data: BTreeMap<String, String>,
}

/// Reads the given topics from a bag directory or one `.mcap` file.
pub fn read(path: &str, topics: &[&str]) -> Result<Bag> {
    let mut bag = Bag::default();
    let directory = Path::new(path);
    let Ok(text) = fs::read_to_string(directory.join("metadata.yaml")) else {
        if !directory.is_file() {
            return Err(
                format!("No storage could be initialized for the input URI: {path}").into(),
            );
        }
        if let Some(text) = read_file(directory, topics, &mut bag.messages)? {
            bag.custom_data = custom_data(&parse(&text)?);
        }
        return Ok(bag);
    };
    let document = parse(&text)?;
    let information = &document["rosbag2_bagfile_information"];
    let storage = information["storage_identifier"].as_str().unwrap_or("mcap");
    if storage != "mcap" {
        return Err(not_mcap(path, storage));
    }
    if let Some(mode) = information["compression_mode"]
        .as_str()
        .filter(|mode| !mode.is_empty())
    {
        return Err(
            format!("{path} uses rosbag2 {mode} compression; only MCAP's own works").into(),
        );
    }
    bag.custom_data = custom_data(information);
    let files = information["relative_file_paths"].as_vec();
    for file in files.into_iter().flatten().filter_map(Yaml::as_str) {
        read_file(&directory.join(file), topics, &mut bag.messages)?;
    }
    Ok(bag)
}

fn not_mcap(path: &str, storage: &str) -> Box<dyn std::error::Error> {
    format!("{path} is a {storage} bag; convert it to mcap with ros2 bag convert").into()
}

fn parse(text: &str) -> Result<Yaml> {
    let mut documents = YamlLoader::load_from_str(text)?;
    if documents.is_empty() {
        return Err("the bag's metadata is empty".into());
    }
    Ok(documents.swap_remove(0))
}

fn custom_data(information: &Yaml) -> BTreeMap<String, String> {
    let entries = information["custom_data"].as_hash();
    entries
        .into_iter()
        .flatten()
        .filter_map(|(key, value)| Some((key.as_str()?.into(), value.as_str()?.into())))
        .collect()
}

/// Returns the rosbag2 metadata the file itself carries.
fn read_file(
    path: &Path,
    topics: &[&str],
    messages: &mut Vec<RawMessage>,
) -> Result<Option<String>> {
    let name = path.display().to_string();
    let mut file = File::open(path).map_err(|e| format!("{name}: {e}"))?;
    let first = messages.len();
    let mut metadata = None;
    let mut wanted: HashMap<u16, String> = HashMap::new();
    let mut reader = LinearReader::new();
    while let Some(event) = reader.next_event() {
        let (opcode, data) = match event {
            Ok(LinearReadEvent::ReadRequest(size)) => {
                let count = file.read(reader.insert(size))?;
                reader.notify_read(count);
                continue;
            }
            Ok(LinearReadEvent::Record { data, opcode }) => (opcode, data),
            // A recorder that lost power leaves a partial last chunk.
            Err(McapError::UnexpectedEof) if first < messages.len() || !wanted.is_empty() => {
                eprintln!("{name} is cut short; using what comes before");
                break;
            }
            Err(McapError::BadMagic) => {
                let mut start = [0; 6];
                File::open(path)?.read_exact(&mut start).ok();
                return Err(if &start == b"SQLite" {
                    not_mcap(&name, "sqlite3")
                } else {
                    format!("No storage could be initialized for the input URI: {name}").into()
                });
            }
            Err(error) => return Err(format!("{name}: {error}").into()),
        };
        match mcap::parse_record(opcode, data)? {
            Record::Channel(channel) if topics.contains(&channel.topic.as_str()) => {
                wanted.insert(channel.id, channel.topic);
            }
            Record::Message { header, data } => {
                if let Some(topic) = wanted.get(&header.channel_id) {
                    messages.push(RawMessage {
                        topic: topic.clone(),
                        received: header.log_time as i64,
                        data: data.into_owned(),
                    });
                }
            }
            Record::Metadata(mut record) if record.name == METADATA_RECORD => {
                metadata = record.metadata.remove(METADATA_KEY);
            }
            _ => {}
        }
    }
    messages[first..].sort_by_key(|message| message.received);
    Ok(metadata)
}

struct Topic {
    channel: u16,
    type_name: &'static str,
    count: u64,
}

/// Writes a bag directory; finished when dropped.
pub struct Writer {
    directory: PathBuf,
    file_name: String,
    mcap: mcap::Writer<BufWriter<File>>,
    topics: BTreeMap<String, Topic>,
    custom_data: BTreeMap<String, String>,
    span: Option<(i64, i64)>,
    finished: bool,
}

impl Writer {
    pub fn create(path: &str, custom_data: BTreeMap<String, String>) -> Result<Self> {
        let directory = PathBuf::from(path);
        if directory.exists() {
            return Err(format!(
                "Bag directory already exists ({path}), can't overwrite existing bag"
            )
            .into());
        }
        fs::create_dir_all(&directory)?;
        let stem = directory
            .file_name()
            .map_or("bag".into(), |name| name.to_string_lossy());
        let file_name = format!("{stem}_0.mcap");
        let file = BufWriter::new(File::create(directory.join(&file_name))?);
        let mcap = mcap::WriteOptions::new()
            .profile("ros2")
            .compression(None)
            .create(file)?;
        Ok(Self {
            directory,
            file_name,
            mcap,
            topics: BTreeMap::new(),
            custom_data,
            span: None,
            finished: false,
        })
    }

    pub fn write<T: Message>(&mut self, topic: &str, message: &T, received: i64) -> Result {
        self.write_raw::<T>(topic, &cdr::serialize(message)?, received)
    }

    /// `data` is a serialized `T`.
    pub fn write_raw<T: Message>(&mut self, topic: &str, data: &[u8], received: i64) -> Result {
        if !self.topics.contains_key(topic) {
            let type_name = T::RmwMsg::TYPE_NAME;
            let definition = definition(type_name).unwrap_or_default();
            let schema = self
                .mcap
                .add_schema(type_name, "ros2msg", definition.as_bytes())?;
            let metadata = [("offered_qos_profiles", "[]"), ("topic_type_hash", "")]
                .map(|(key, value)| (key.into(), value.into()));
            let channel = self
                .mcap
                .add_channel(schema, topic, "cdr", &metadata.into())?;
            self.topics.insert(
                topic.into(),
                Topic {
                    channel,
                    type_name,
                    count: 0,
                },
            );
        }
        let Some(entry) = self.topics.get_mut(topic) else {
            return Ok(());
        };
        let header = MessageHeader {
            channel_id: entry.channel,
            sequence: 0,
            log_time: received as u64,
            publish_time: received as u64,
        };
        self.mcap.write_to_known_channel(&header, data)?;
        entry.count += 1;
        let (from, to) = self.span.unwrap_or((received, received));
        self.span = Some((from.min(received), to.max(received)));
        Ok(())
    }

    pub fn finish(&mut self) -> Result {
        if std::mem::replace(&mut self.finished, true) {
            return Ok(());
        }
        let text = self.metadata();
        self.mcap.write_metadata(&Metadata {
            name: METADATA_RECORD.into(),
            metadata: [(METADATA_KEY.into(), text.clone())].into(),
        })?;
        self.mcap.finish()?;
        let mut out = String::from("rosbag2_bagfile_information:\n");
        for line in text.lines() {
            writeln!(out, "  {line}")?;
        }
        fs::write(self.directory.join("metadata.yaml"), out)?;
        Ok(())
    }

    fn metadata(&self) -> String {
        let (from, to) = self.span.unwrap_or((i64::MAX, i64::MAX));
        let duration = to - from;
        let count: u64 = self.topics.values().map(|topic| topic.count).sum();
        let file = scalar(&self.file_name);
        let mut topics = String::new();
        for (name, topic) in &self.topics {
            topics += &format!(
                "
  - topic_metadata:
      name: {name}
      type: {}
      serialization_format: cdr
      offered_qos_profiles:
        []
      type_description_hash: \"\"
    message_count: {}",
                topic.type_name, topic.count
            );
        }
        if topics.is_empty() {
            topics = "\n  []".into();
        }
        let mut custom = String::new();
        for (key, value) in &self.custom_data {
            custom += &format!("\n  {}: {}", scalar(key), scalar(value));
        }
        if custom.is_empty() {
            custom = " ~".into();
        }
        let distro = std::env::var("ROS_DISTRO").unwrap_or_else(|_| "jazzy".into());
        format!(
            "version: 9
storage_identifier: mcap
duration:
  nanoseconds: {duration}
starting_time:
  nanoseconds_since_epoch: {from}
message_count: {count}
topics_with_message_count:{topics}
compression_format: \"\"
compression_mode: \"\"
relative_file_paths:
  - {file}
files:
  - path: {file}
    starting_time:
      nanoseconds_since_epoch: {from}
    duration:
      nanoseconds: {duration}
    message_count: {count}
custom_data:{custom}
ros_distro: {distro}
"
        )
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        if let Err(error) = self.finish() {
            eprintln!("cannot finish {}: {error}", self.directory.display());
        }
    }
}

fn scalar(text: &str) -> String {
    let plain = text.starts_with(|c: char| c.is_ascii_alphabetic())
        && text
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || "_-./".contains(c));
    if plain {
        text.into()
    } else {
        format!("\"{}\"", text.replace('\\', "\\\\").replace('"', "\\\""))
    }
}

/// The `.msg` text with every message it uses appended, as Foxglove needs it.
fn definition(type_name: &str) -> Option<String> {
    let (package, name) = type_name.split_once("/msg/")?;
    let root = (package.to_owned(), name.to_owned());
    let mut out = message_text(&root)?;
    let mut seen = vec![root.clone()];
    let mut pending = fields(&root.0, &out);
    while let Some(next) = pending.pop() {
        if seen.contains(&next) {
            continue;
        }
        let text = message_text(&next)?;
        let (package, name) = &next;
        write!(out, "\n{}\nMSG: {package}/{name}\n{text}", "=".repeat(80)).ok()?;
        pending.extend(fields(package, &text));
        seen.push(next);
    }
    Some(out)
}

fn message_text((package, name): &(String, String)) -> Option<String> {
    let share = ament::share(package).ok()?;
    fs::read_to_string(share.join("msg").join(format!("{name}.msg"))).ok()
}

fn fields(package: &str, text: &str) -> Vec<(String, String)> {
    text.lines()
        .filter_map(|line| {
            let field = line.split('#').next()?.split_whitespace().next()?;
            let field = field.split(['[', '<']).next()?;
            match field.split_once('/') {
                Some((package, name)) => {
                    Some((package.into(), name.trim_start_matches("msg/").into()))
                }
                None if field.starts_with(|c: char| c.is_ascii_uppercase()) => {
                    Some((package.into(), field.into()))
                }
                None => None,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn metadata_scalars_survive_yaml() {
        for text in ["now", "bag_0.mcap", "a: b #c", "1", "q\"\\", "- x", "~", ""] {
            let yaml = parse(&format!("custom_data:\n  key: {}\n", scalar(text))).unwrap();
            assert_eq!(custom_data(&yaml)["key"], text);
        }
        assert!(custom_data(&parse("custom_data: ~\n").unwrap()).is_empty());
    }

    #[test]
    fn nested_types_are_found_in_message_text() {
        let text = "# Comment/Here\nstd_msgs/Header header  # x\nPoint32[4] corners\nfloat64 x 0\n\
                    string<=5 s\nuint8 OK=0\npkg/Thing[<=3] things\n";
        let expected = [("std_msgs", "Header"), ("geo", "Point32"), ("pkg", "Thing")]
            .map(|(package, name)| (package.to_owned(), name.to_owned()));
        assert_eq!(fields("geo", text), expected);
    }
}
