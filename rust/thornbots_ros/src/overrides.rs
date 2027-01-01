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

//! Parameter overrides in rclcpp's order.
//!
//! rclcpp applies sections in the order their names first appear on the command line. rclrs lets
//! a YAML section naming the node beat `/**`, which is what `-p` and launch's dictionaries write.

use std::path::{Path, PathBuf};

use yaml_rust2::yaml::Hash;
use yaml_rust2::{Yaml, YamlEmitter, YamlLoader};

const EVERY_NODE: &str = "/**";

/// The `/**` overrides that should beat the sections naming `node`. Give them to the node as its
/// own arguments, which rclrs applies last.
pub fn winning(args: &[String], node: &str) -> Winning {
    let winning = winning_with(args, node, |file| {
        std::fs::read_to_string(file).map_or(Vec::new(), |text| sections(&text))
    });
    let mut extracted = Vec::new();
    let arguments = winning.into_iter().enumerate().map(|(i, argument)| {
        let Argument::WildcardsOf(file) = argument else {
            return argument.text();
        };
        let name = format!("thornbots-params-{}-{i}.yaml", std::process::id());
        let path = std::env::temp_dir().join(name);
        match extract_wildcards(Path::new(&file), &path) {
            Ok(()) => {
                extracted.push(path.clone());
                path.to_string_lossy().into_owned()
            }
            Err(_) => file,
        }
    });
    let arguments = arguments.collect();
    Winning {
        arguments,
        extracted,
    }
}

pub struct Winning {
    pub arguments: Vec<String>,
    extracted: Vec<PathBuf>,
}

/// rcl reads the files while it creates the node, so keep this until then.
impl Drop for Winning {
    fn drop(&mut self) {
        for file in &self.extracted {
            let _ = std::fs::remove_file(file);
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Argument {
    Text(String),
    /// A file that also names the node, so only its `/**` section may be given.
    WildcardsOf(String),
}

impl Argument {
    fn text(self) -> String {
        match self {
            Self::Text(text) | Self::WildcardsOf(text) => text,
        }
    }
}

fn extract_wildcards(file: &Path, to: &Path) -> std::io::Result<()> {
    std::fs::write(to, wildcards(&std::fs::read_to_string(file)?))
}

fn wildcards(text: &str) -> String {
    let key = Yaml::String(EVERY_NODE.into());
    let mut only = Hash::new();
    for document in YamlLoader::load_from_str(text).unwrap_or_default() {
        if let Some(section) = document.as_hash().and_then(|hash| hash.get(&key)) {
            only.insert(key.clone(), section.clone());
        }
    }
    let mut out = String::new();
    // Writing to a String cannot fail.
    let _ = YamlEmitter::new(&mut out).dump(&Yaml::Hash(only));
    out
}

fn winning_with(args: &[String], node: &str, read: impl Fn(&str) -> Vec<String>) -> Vec<Argument> {
    let node = renamed(args).unwrap_or(node);
    let mut sources = Vec::new();
    let mut ros = false;
    let mut args = args.iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--ros-args" => ros = true,
            "--" => ros = false,
            "-p" | "--param" if ros => {
                let Some(value) = args.next() else { break };
                let name = value.split(":=").next().unwrap_or_default();
                let section = name.split_once(':').map_or(EVERY_NODE, |(node, _)| node);
                sources.push((arg, value, vec![section.to_string()]));
            }
            "--params-file" if ros => {
                let Some(file) = args.next() else { break };
                sources.push((arg, file, read(file)));
            }
            _ => {}
        }
    }
    let names_node = |section: &String| section.rsplit('/').next() == Some(node);
    let first = sources
        .iter()
        .flat_map(|(_, _, sections)| sections)
        .find(|section| *section == EVERY_NODE || names_node(section));
    if !first.is_some_and(names_node) {
        return Vec::new();
    }
    let text = |text: &str| Argument::Text(text.to_string());
    let wildcards = sources
        .iter()
        .filter(|(_, _, sections)| sections.iter().any(|section| section == EVERY_NODE))
        .flat_map(|(flag, value, sections)| {
            let value = if sections.iter().any(names_node) {
                Argument::WildcardsOf(value.to_string())
            } else {
                text(value)
            };
            [text(flag), value]
        });
    std::iter::once(text("--ros-args"))
        .chain(wildcards)
        .collect()
}

/// The name from `-r __node:=name`, which launch writes. rcl uses the first.
fn renamed(args: &[String]) -> Option<&str> {
    args.windows(2)
        .filter(|pair| matches!(pair[0].as_str(), "-r" | "--remap"))
        .find_map(|pair| {
            pair[1]
                .strip_prefix("__node:=")
                .or_else(|| pair[1].strip_prefix("__name:="))
        })
}

fn sections(text: &str) -> Vec<String> {
    let documents = YamlLoader::load_from_str(text).unwrap_or_default();
    let keys = documents.iter().filter_map(|document| document.as_hash());
    keys.flat_map(|hash| hash.keys())
        .filter_map(|key| key.as_str().map(String::from))
        .collect()
}

#[cfg(test)]
mod tests;
