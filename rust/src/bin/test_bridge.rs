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
use std::error::Error;
use std::fs;
use std::os::unix::fs::{FileTypeExt, MetadataExt};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use dji_serial_bridge_nodes::diagnostic_frames::hex;
use dji_serial_bridge_nodes::protocol::FRAME_HEAD;
use dji_serial_bridge_nodes::serial::{describe, FlushArg, SerialPort};
use nix::unistd::{access, AccessFlags};
use rclrs::*;
use ros_env::dji_serial_bridge::msg::{RefSysStatus, RobotPose};
use signal_hook::consts::{SIGINT, SIGTERM};
use yaml_rust2::{Yaml, YamlLoader};

type Result<T = ()> = std::result::Result<T, Box<dyn Error>>;

const GREEN: &str = "\x1b[32m";
const YELLOW: &str = "\x1b[33m";
const RED: &str = "\x1b[31m";
const CYAN: &str = "\x1b[36m";
const BOLD: &str = "\x1b[1m";
const RESET: &str = "\x1b[0m";

const USAGE: &str = "DJI Serial Bridge config + live-traffic smoke test
Usage: test_bridge [--device /dev/ttyTHS1] [--baudrate 115200] [--params-file YAML]
                   [--node-ns /dji_serial_bridge] [--timeout 10] [--config-only]";

fn ok(text: &str) {
    println!("  {GREEN}✓  {RESET}{text}");
}

fn warn(text: &str) {
    println!("  {YELLOW}⚠  {RESET}{text}");
}

fn fail(text: &str) {
    println!("  {RED}✗  {RESET}{text}");
}

fn info(text: &str) {
    println!("     {text}");
}

fn heading(text: &str) {
    println!("\n{BOLD}{CYAN}{text}{RESET}");
}

fn boolean(value: bool) -> &'static str {
    if value {
        "True"
    } else {
        "False"
    }
}

#[derive(Default)]
struct Results(Vec<(bool, String)>);

impl Results {
    fn pass(&mut self, text: impl Into<String>) {
        self.0.push((true, text.into()));
    }

    fn fail(&mut self, text: impl Into<String>) {
        self.0.push((false, text.into()));
    }
}

struct Options {
    device: String,
    baud: i32,
    params: Option<PathBuf>,
    namespace: String,
    /// s
    timeout: f64,
    config_only: bool,
}

/// None for --help.
fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Options>> {
    let mut options = Options {
        device: "/dev/ttyTHS1".into(),
        baud: 115_200,
        params: None,
        namespace: "/dji_serial_bridge".into(),
        timeout: 10.0,
        config_only: false,
    };
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--help" | "-h" => return Ok(None),
            "--config-only" => {
                options.config_only = true;
                continue;
            }
            _ => {}
        }
        let value = args
            .next()
            .ok_or_else(|| format!("incomplete argument {arg}"))?;
        match arg.as_str() {
            "--device" => options.device = value,
            "--baudrate" => options.baud = value.parse().map_err(|e| format!("{arg}: {e}"))?,
            "--params-file" => options.params = Some(value.into()),
            "--node-ns" => options.namespace = value,
            "--timeout" => options.timeout = value.parse().map_err(|e| format!("{arg}: {e}"))?,
            _ => return Err(format!("unknown argument {arg}").into()),
        }
    }
    Ok(Some(options))
}

fn default_params() -> Option<PathBuf> {
    let installed = fs::canonicalize("/proc/self/exe").ok().and_then(|exe| {
        let prefix = exe.ancestors().nth(3)?;
        Some(prefix.join("share/dji_serial_bridge/config/dji_bridge_params.yaml"))
    });
    installed
        .into_iter()
        .chain(["config/dji_bridge_params.yaml".into()])
        .find(|path| path.is_file())
        .and_then(|path| fs::canonicalize(path).ok())
}

fn scalar(value: &Yaml) -> Option<String> {
    Some(match value {
        Yaml::Real(text) | Yaml::String(text) => text.clone(),
        Yaml::Integer(number) => number.to_string(),
        Yaml::Boolean(value) => boolean(*value).into(),
        _ => return None,
    })
}

/// The last value of `key` in any node's section, or at the top level of a plain file.
fn parameter(document: &Yaml, key: &str) -> String {
    let mut found = None;
    for section in document.as_hash().into_iter().flat_map(|h| h.values()) {
        if section.as_hash().is_none() {
            found = scalar(&document[key]);
            break;
        }
        let nested = &section["ros__parameters"];
        let values = if nested.is_badvalue() {
            section
        } else {
            nested
        };
        if !values[key].is_badvalue() {
            found = scalar(&values[key]);
        }
    }
    found.unwrap_or_else(|| "(not set)".into())
}

fn check_params(path: &Path, device: &str, baud: i32, results: &mut Results) {
    let shown = path.display();
    if !path.is_file() {
        warn(&format!("Params file not found: {shown}"));
        results.fail("params file missing");
        return;
    }
    ok(&format!("Params file found: {shown}"));
    results.pass("params file exists");
    let loaded = fs::read_to_string(path)
        .map_err(|e| e.to_string())
        .and_then(|text| YamlLoader::load_from_str(&text).map_err(|e| e.to_string()));
    let document = match loaded {
        Ok(documents) => documents.into_iter().next().unwrap_or(Yaml::BadValue),
        Err(error) => return warn(&format!("Could not parse YAML: {error}")),
    };
    let get = |key| parameter(&document, key);
    let (yaml_device, yaml_baud) = (get("device"), get("baudrate"));
    info(&format!("  device       = {yaml_device}"));
    info(&format!("  baudrate     = {yaml_baud}"));
    info(&format!("  read_poll_ms = {}", get("read_poll_ms")));
    info(&format!("  enforce_crc  = {}", get("enforce_crc")));
    if yaml_device != device {
        warn(&format!(
            "CLI --device ({device}) differs from YAML ({yaml_device})"
        ));
    }
    if yaml_baud != baud.to_string() {
        warn(&format!(
            "CLI --baudrate ({baud}) differs from YAML ({yaml_baud})"
        ));
    }
}

fn check_port(device: &str, baud: i32, results: &mut Results) -> std::result::Result<(), String> {
    let port = SerialPort::open_configured(device, baud)?;
    ok(&format!("Opened {device} @ {baud} baud with POSIX termios"));
    results.pass(format!("opened @ {baud}"));
    // Only stale bytes are at stake.
    let _ = port.flush(FlushArg::TCIFLUSH);
    thread::sleep(Duration::from_millis(200));
    let waiting = port.waiting().unwrap_or(0);
    if waiting <= 0 {
        warn(
            "  No bytes waiting in RX buffer immediately after open  (MCB might not be sending yet, \
             or wrong baud rate)",
        );
        results.fail("no bytes in RX buffer");
        return Ok(());
    }
    let mut sample = [0; 64];
    let count = port
        .read(&mut sample[..waiting.min(64) as usize])
        .map_err(describe)?;
    let sample = &sample[..count];
    ok(&format!(
        "  Bytes already in RX buffer: {waiting} (first {count} B = {})",
        hex(sample, "")
    ));
    results.pass("bytes in RX buffer");
    if sample.contains(&FRAME_HEAD) {
        ok("  0xA5 (DJI frame head) found in sample — MCB is probably transmitting!");
        results.pass("0xA5 seen");
    } else {
        warn(&format!(
            "  0xA5 NOT seen in {count}-byte sample — might be noise, wrong baud, or MCB not \
             sending yet"
        ));
    }
    Ok(())
}

fn check_config(options: &Options, results: &mut Results) {
    let (device, baud) = (options.device.as_str(), options.baud);
    heading("═══  CONFIG CHECK  ═══════════════════════════════════════");
    match &options.params {
        Some(path) => check_params(path, device, baud, results),
        None => info("No --params-file given; skipping YAML check"),
    }
    let Ok(metadata) = fs::metadata(device) else {
        fail(&format!("Device NOT found: {device}"));
        results.fail(format!("device {device} missing"));
        println!(
            "\n  Possible fixes:\n    • Check USB/UART cable is connected\n    \
             • List available serial ports:\n        \
             ls /dev/ttyTHS* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null\n    \
             • If using USB adapter: lsusb | grep -i cp210 (or ch340, ftdi)"
        );
        return;
    };
    ok(&format!("Device path exists: {device}"));
    results.pass("device exists");
    let mode = metadata.mode();
    if metadata.file_type().is_char_device() {
        ok(&format!("Is a character device (mode 0o{mode:o})"));
        results.pass("is char device");
    } else {
        fail(&format!(
            "Path exists but is NOT a character device (mode 0o{mode:o})"
        ));
        results.fail("not a char device");
    }
    for (flag, title, name, passed, fix) in [
        (AccessFlags::R_OK, "Read", "read", "readable", 'r'),
        (AccessFlags::W_OK, "Write", "write", "writable", 'w'),
    ] {
        if access(device, flag).is_ok() {
            ok(&format!("{title} permission OK"));
            results.pass(passed);
        } else {
            fail(&format!("No {name} permission on {device}"));
            results.fail(format!("no {name} permission"));
            info(&format!("Fix:  sudo chmod a+{fix} {device}"));
            info("  OR: sudo usermod -aG dialout $USER  (then log out/in)");
        }
    }
    if let Err(error) = check_port(device, baud, results) {
        fail(&format!("POSIX termios could not open {device}: {error}"));
        results.fail(format!("open failed: {error}"));
    }
}

fn first<T: Send + 'static>(slot: &Arc<Mutex<Option<T>>>) -> impl Fn(T) + Send + Sync + 'static {
    let slot = Arc::clone(slot);
    move |message| {
        if let Ok(mut slot) = slot.lock() {
            slot.get_or_insert(message);
        }
    }
}

fn check_ros_topics(namespace: &str, timeout: f64, results: &mut Results) -> Result {
    heading("═══  LIVE TOPIC CHECK  ═══════════════════════════════════");
    let namespace = namespace.trim_end_matches('/');
    let (pose_topic, ref_topic) = (format!("{namespace}/pose"), format!("{namespace}/ref_sys"));
    info(&format!("Subscribing to:  {pose_topic}"));
    info(&format!("                 {ref_topic}"));
    info(&format!("Waiting up to {timeout:.0} s for messages...\n"));
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("dji_bridge_test_listener")?;
    let (pose, referee) = (Arc::default(), Arc::default());
    let _pose = node.create_subscription::<RobotPose, _>(
        pose_topic.sensor_data_qos().keep_last(1),
        first(&pose),
    )?;
    let _referee = node.create_subscription::<RefSysStatus, _>(
        ref_topic.sensor_data_qos().keep_last(1),
        first(&referee),
    )?;
    let take = |done: bool| -> (Option<RobotPose>, Option<RefSysStatus>) {
        let (Ok(mut pose), Ok(mut referee)) = (pose.lock(), referee.lock()) else {
            return (None, None);
        };
        if done || (pose.is_some() && referee.is_some()) {
            (pose.take(), referee.take())
        } else {
            (None, None)
        }
    };
    let start = Instant::now();
    let (pose, referee) = loop {
        // Its only error is that the 100 ms passed.
        executor.spin(SpinOptions::spin_once().timeout(Duration::from_millis(100)));
        let done = stopped.load(Relaxed) || start.elapsed().as_secs_f64() >= timeout;
        let received = take(done);
        if done || received.0.is_some() {
            break received;
        }
    };
    if let Some(pose) = pose {
        ok("Received ~/pose");
        info(&format!(
            "  x={:.3}  y={:.3}  vel_x={:.3}  vel_y={:.3}  pitch={:.3}  yaw={:.3}",
            pose.x, pose.y, pose.vel_x, pose.vel_y, pose.head_pitch, pose.head_yaw
        ));
        results.pass("~/pose received");
    } else {
        fail(&format!(
            "~/pose — NO message received within {timeout:.0} s"
        ));
        results.fail("~/pose timeout");
        info("Possible causes:");
        info("  • MCB not powered / not connected");
        info("  • Wrong baud rate (check dji_bridge_params.yaml vs MCB firmware)");
        info(
            "  • CRC mismatches causing all frames to be dropped  (try enforce_crc: false \
             temporarily)",
        );
        info("  • Bridge node not running  (ros2 node list | grep dji)");
    }
    if let Some(referee) = referee {
        ok("Received ~/ref_sys");
        info(&format!(
            "  stage={}  hp={}  robot_id={}  blue={}  chassis_power={}  gimbal_power={}",
            referee.game_stage,
            referee.robot_hp,
            referee.robot_id,
            boolean(referee.is_on_blue_team),
            boolean(referee.chassis_has_power),
            boolean(referee.gimbal_has_power)
        ));
        results.pass("~/ref_sys received");
    } else {
        fail(&format!(
            "~/ref_sys — NO message received within {timeout:.0} s"
        ));
        results.fail("~/ref_sys timeout");
    }
    Ok(())
}

/// True if every check passed.
fn run() -> Result<bool> {
    let Some(mut options) = parse(std::env::args().skip(1))? else {
        println!("{USAGE}");
        return Ok(true);
    };
    options.params = options
        .params
        .filter(|path| !path.as_os_str().is_empty())
        .or_else(default_params);
    println!(
        "\n{BOLD}DJI Serial Bridge — Diagnostic Test{RESET}\n  device={}  baudrate={}  \
         timeout={}s  config_only={}\n",
        options.device,
        options.baud,
        options.timeout,
        boolean(options.config_only)
    );
    let mut results = Results::default();
    check_config(&options, &mut results);
    if options.config_only {
        info("(skipping live topic check — --config-only)");
    } else {
        check_ros_topics(&options.namespace, options.timeout, &mut results)?;
    }
    heading("═══  SUMMARY  ════════════════════════════════════════════");
    for (passed, text) in &results.0 {
        if *passed {
            ok(text);
        } else {
            fail(text);
        }
    }
    let total = results.0.len();
    let passed = results.0.iter().filter(|(passed, _)| *passed).count();
    if passed == total {
        println!("\n  {GREEN}{BOLD}ALL {passed} checks PASSED ✓{RESET}\n");
    } else {
        let failed = total - passed;
        println!("\n  {RED}{BOLD}{failed}/{total} checks FAILED{RESET}\n");
    }
    Ok(passed == total)
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}
