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
use std::fs::File;
use std::io::{self, Write};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::Arc;
use std::time::Instant;

use dji_serial_bridge_nodes::diagnostic_frames::{hex, test_frame, FrameParser};
use dji_serial_bridge_nodes::serial::{describe, wait, SerialPort};
use dji_serial_bridge_nodes::transmit::Wire;
use nix::errno::Errno;
use nix::poll::PollFlags;
use signal_hook::consts::{SIGINT, SIGTERM};

type Result<T = ()> = std::result::Result<T, Box<dyn Error>>;

const USAGE: &str = "Usage: serial_debug PORT [--baud 921600] [--log FILE] [--tx] [--tx-rate 1.0]";

struct Options {
    device: String,
    baud: i32,
    log: Option<String>,
    tx: bool,
    /// Hz
    rate: f64,
}

/// None for --help.
fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Options>> {
    let mut options = Options {
        device: String::new(),
        baud: 921_600,
        log: None,
        tx: false,
        rate: 1.0,
    };
    while let Some(arg) = args.next() {
        let mut value = || {
            args.next()
                .ok_or_else(|| format!("unknown or incomplete argument {arg}"))
        };
        match arg.as_str() {
            "--help" | "-h" => return Ok(None),
            "--tx" => options.tx = true,
            "--baud" => options.baud = value()?.parse().map_err(|e| format!("{arg}: {e}"))?,
            "--log" => options.log = Some(value()?),
            "--tx-rate" => options.rate = value()?.parse().map_err(|e| format!("{arg}: {e}"))?,
            _ if options.device.is_empty() && !arg.is_empty() && !arg.starts_with('-') => {
                options.device = arg;
            }
            _ => return Err(format!("unknown or incomplete argument {arg}").into()),
        }
    }
    if options.device.is_empty() {
        return Err("serial port is required".into());
    }
    Ok(Some(options))
}

fn send_all(port: &SerialPort, mut bytes: &[u8]) -> Result {
    while !bytes.is_empty() {
        match port.write(bytes) {
            Ok(sent) if sent > 0 => bytes = &bytes[sent..],
            Ok(_) | Err(Errno::EAGAIN | Errno::EINTR) => {
                // An interrupted wait only retries the write sooner.
                let _ = wait(Some(port), PollFlags::POLLOUT, 50);
            }
            Err(errno) => return Err(describe(errno).into()),
        }
    }
    Ok(())
}

fn run() -> Result {
    let Some(options) = parse(std::env::args().skip(1))? else {
        println!("{USAGE}");
        return Ok(());
    };
    let port = SerialPort::open_configured(&options.device, options.baud)?;
    let mut log = match &options.log {
        Some(path) => Some(File::create(path).map_err(|_| format!("cannot open {path}"))?),
        None => None,
    };
    let mut out = io::BufWriter::new(io::stdout().lock());
    writeln!(out, "Opened {} @ {}", options.device, options.baud)?;
    let stopped = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register(signal, Arc::clone(&stopped))?;
    }
    let mut parser = FrameParser::default();
    let mut sequence = 0u8;
    let start = Instant::now();
    // s after start
    let mut next_tx = 0.0;
    let mut buffer = [0; 4096];
    while !stopped.load(Relaxed) {
        // Whatever this reports, the read below finds out.
        let _ = wait(Some(&port), PollFlags::POLLIN, 50);
        if let Ok(count @ 1..) = port.read(&mut buffer) {
            let bytes = &buffer[..count];
            if let Some(log) = &mut log {
                log.write_all(bytes)?;
            }
            writeln!(out, "[RX {count:4}] {}", hex(bytes, " "))?;
            parser.append(bytes, &mut out)?;
        }
        if options.tx && start.elapsed().as_secs_f64() >= next_tx {
            let frame = test_frame(sequence);
            sequence = sequence.wrapping_add(1);
            send_all(&port, &frame)?;
            writeln!(out, "[TX] {}", hex(&frame, " "))?;
            if options.rate == 0.0 {
                return Err("division by zero in --tx-rate".into());
            }
            next_tx = start.elapsed().as_secs_f64() + 1.0 / options.rate;
        }
        out.flush()?;
    }
    writeln!(
        out,
        "\nStopping...\n\n===== Statistics =====\nValid frames : {}\nBad CRC8     : {}\nBad \
         CRC16    : {}\nDesyncs      : {}",
        parser.frames, parser.bad_crc8, parser.bad_crc16, parser.desyncs
    )?;
    out.flush()?;
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}
