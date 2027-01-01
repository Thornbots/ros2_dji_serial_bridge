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

use std::fs::File;
use std::os::unix::process::CommandExt;
use std::path::Path;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use nix::sys::prctl::set_pdeathsig;
use nix::sys::signal::{kill, Signal};
use nix::unistd::Pid;
use rclrs::{Executor, ExecutorCommands, SpinOptions};
use signal_hook::consts::{SIGINT, SIGTERM};

use crate::Result;

/// Set by SIGINT or SIGTERM, which then no longer end the process.
pub struct Interrupt(Arc<AtomicBool>);

impl Interrupt {
    pub fn install() -> Result<Self> {
        let flag = Arc::new(AtomicBool::new(false));
        for signal in [SIGINT, SIGTERM] {
            signal_hook::flag::register(signal, Arc::clone(&flag))?;
        }
        Ok(Self(flag))
    }

    pub fn is_set(&self) -> bool {
        self.0.load(Ordering::Relaxed)
    }

    pub fn check(&self) -> Result {
        if self.is_set() {
            return Err("interrupted".into());
        }
        Ok(())
    }
}

/// Spins an executor on its own thread until dropped.
pub struct Spinner {
    commands: Arc<ExecutorCommands>,
    thread: Option<JoinHandle<()>>,
}

impl Spinner {
    pub fn start(mut executor: Executor) -> Self {
        Self {
            commands: Arc::clone(executor.commands()),
            thread: Some(thread::spawn(move || {
                for error in executor.spin(SpinOptions::default()) {
                    eprintln!("executor: {error}");
                }
            })),
        }
    }
}

impl Drop for Spinner {
    fn drop(&mut self) {
        let Some(thread) = self.thread.take() else {
            return;
        };
        // spin() clears the halt flag when it starts, so one request can be lost.
        while !thread.is_finished() {
            self.commands.halt_spinning();
            thread::sleep(Duration::from_millis(1));
        }
        thread.join().ok();
    }
}

/// Stopped with SIGINT when dropped, and killed if it outlives `grace`.
pub struct Child {
    name: String,
    process: std::process::Child,
    grace: Duration,
}

impl Child {
    /// `on_parent_death` is sent to the child if this process dies first.
    pub fn start(
        name: &str,
        command: &mut Command,
        log: &Path,
        on_parent_death: Signal,
        grace: Duration,
    ) -> Result<Self> {
        let log = File::create(log)?;
        command.stdout(log.try_clone()?).stderr(log);
        // SAFETY: prctl is async-signal-safe and the closure doesn't allocate.
        unsafe { command.pre_exec(move || Ok(set_pdeathsig(on_parent_death)?)) };
        let process = command
            .spawn()
            .map_err(|e| format!("cannot start {name}: {e}"))?;
        Ok(Self {
            name: name.into(),
            process,
            grace,
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn pid(&self) -> Pid {
        Pid::from_raw(self.process.id() as i32)
    }

    pub fn running(&mut self) -> bool {
        matches!(self.process.try_wait(), Ok(None))
    }

    pub fn stop(&mut self) {
        if !self.running() {
            return;
        }
        kill(self.pid(), Signal::SIGINT).ok();
        let deadline = Instant::now() + self.grace;
        while self.running() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(10));
        }
        if self.running() {
            self.process.kill().ok();
            self.process.wait().ok();
        }
    }
}

impl Drop for Child {
    fn drop(&mut self) {
        self.stop();
    }
}
