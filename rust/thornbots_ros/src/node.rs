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

//! What rclcpp does for a node that rclrs leaves to us.

use std::error::Error;
use std::ffi::{c_char, c_void, CString};
use std::time::Duration;

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use rosidl_runtime_rs::Message;
use signal_hook::consts::{SIGINT, SIGTERM};
use signal_hook::iterator::Signals;

pub type Result<T = ()> = std::result::Result<T, Box<dyn Error>>;

const NS: i64 = 1_000_000_000;

/// Creates the node with rclcpp's parameter precedence. rclrs alone would ignore a launch or `-p`
/// override of anything a YAML file sets for the node by name.
pub fn create(executor: &Executor, name: &str) -> std::result::Result<Node, RclrsError> {
    let args: Vec<String> = std::env::args().collect();
    let winning = crate::overrides::winning(&args, name);
    executor.create_node(name.arguments(&winning.arguments))
}

pub fn param<T: ParameterVariant + 'static>(node: &Node, name: &str, default: T) -> Result<T> {
    let parameter = node
        .declare_parameter(name)
        .default(default)
        .mandatory()
        .map_err(|e| format!("parameter {name}: {e}"))?;
    let value = parameter.get();
    // Dropping the handle undeclares the parameter.
    std::mem::forget(parameter);
    Ok(value)
}

pub fn string_param(node: &Node, name: &str, default: &str) -> Result<String> {
    Ok(param::<std::sync::Arc<str>>(node, name, default.into())?.to_string())
}

/// A failed publish loses one message; the next may succeed.
pub fn publish<T: Message>(node: &Node, publisher: &Publisher<T>, message: T) {
    if let Err(error) = publisher.publish(message) {
        log_error!(
            (&**node).throttle(Duration::from_secs(1)),
            "publish on {}: {error}",
            publisher.topic_name()
        );
    }
}

/// `create_subscription` whose callback `chain_benchmark` can time.
pub fn subscribe<'a, T, P>(
    worker: &Worker<P>,
    options: impl Into<SubscriptionOptions<'a>>,
    mut callback: impl FnMut(&mut P, T) + Send + 'static,
) -> std::result::Result<WorkerSubscription<T, P>, RclrsError>
where
    T: Message,
    P: Send + Sync + 'static,
{
    let trace = CallbackTrace::new();
    let subscription = worker.create_subscription(options, move |state: &mut P, message: T| {
        trace.time(|| callback(state, message));
    })?;
    trace.name(&subscription.topic_name());
    Ok(subscription)
}

/// `create_timer_repeating` whose callback `chain_benchmark` can time.
pub fn timer<'a, P>(
    worker: &Worker<P>,
    options: impl IntoTimerOptions<'a>,
    mut callback: impl FnMut(&mut P) + Send + 'static,
) -> std::result::Result<WorkerTimer<P>, RclrsError>
where
    P: Send + Sync + 'static,
{
    let trace = CallbackTrace::new();
    let timer = worker.create_timer_repeating(options, move |state: &mut P| {
        trace.time(|| callback(state));
    })?;
    trace.name(&format!(
        "timer {} ms",
        timer.get_timer_period()?.as_millis()
    ));
    Ok(timer)
}

#[link(name = "tracetools")]
extern "C" {
    fn ros_trace_rclcpp_callback_register(callback: *const c_void, symbol: *const c_char);
    fn ros_trace_callback_start(callback: *const c_void, is_intra_process: bool);
    fn ros_trace_callback_end(callback: *const c_void);
}

/// The ros2_tracing calls rclcpp makes around a callback and rclrs doesn't.
/// The leaked byte's address identifies the callback and is never reused.
#[derive(Clone, Copy)]
struct CallbackTrace(&'static u8);

impl CallbackTrace {
    fn new() -> Self {
        Self(Box::leak(Box::new(0)))
    }

    fn key(self) -> *const c_void {
        std::ptr::from_ref(self.0).cast()
    }

    fn name(self, name: &str) {
        if let Ok(name) = CString::new(name) {
            // SAFETY: tracetools copies the string and never dereferences the key.
            unsafe { ros_trace_rclcpp_callback_register(self.key(), name.as_ptr()) };
        }
    }

    fn time(self, callback: impl FnOnce()) {
        // SAFETY: tracetools never dereferences the key.
        unsafe { ros_trace_callback_start(self.key(), false) };
        callback();
        // SAFETY: as above.
        unsafe { ros_trace_callback_end(self.key()) };
    }
}

/// Spins until SIGINT or SIGTERM, so a launch shutdown exits 0 as rclcpp nodes do.
pub fn spin(mut executor: Executor) -> Result {
    let commands = executor.commands().clone();
    let mut signals = Signals::new([SIGINT, SIGTERM])?;
    std::thread::spawn(move || {
        if signals.forever().next().is_some() {
            // `spin` clears a halt that comes before it starts.
            loop {
                commands.halt_spinning();
                std::thread::sleep(Duration::from_millis(50));
            }
        }
    });
    match executor.spin(SpinOptions::default()).into_iter().next() {
        Some(error) => Err(error.into()),
        None => Ok(()),
    }
}

pub fn nanoseconds(stamp: &Stamp) -> i64 {
    i64::from(stamp.sec) * NS + i64::from(stamp.nanosec)
}

pub fn seconds(stamp: &Stamp) -> f64 {
    nanoseconds(stamp) as f64 * 1e-9
}

pub fn stamp(nanoseconds: i64) -> Stamp {
    Stamp {
        sec: nanoseconds.div_euclid(NS) as i32,
        nanosec: nanoseconds.rem_euclid(NS) as u32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamps_round_trip_including_before_the_epoch() {
        for ns in [0, 1, 12_345_678_901, -1_700_000_000] {
            assert_eq!(nanoseconds(&stamp(ns)), ns);
        }
        let before = stamp(-1_700_000_000);
        assert_eq!((before.sec, before.nanosec), (-2, 300_000_000));
    }
}
