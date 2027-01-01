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
//! Pairs each UART frame with its simulation metadata, and holds it until the clock reaches its
//! delivery time. Any mismatch fails the session until restart.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use ros_env::builtin_interfaces::msg::Time;
use ros_env::dji_serial_bridge::msg::SimFrameMetadata;
use thornbots_ros::node;

use crate::protocol::{
    Header, MsgType, Pose, RefSys, CRC16_LEN, DEBUG_MAX_PAYLOAD, HEADER_LEN, MAX_FRAME, PING_LEN,
};

const MAX_PENDING: usize = 32;

#[derive(Debug, PartialEq)]
pub struct Failure {
    /// 0 when no metadata is to blame.
    pub frame_id: u64,
    pub reason: &'static str,
}

fn failure(frame_id: u64, reason: &'static str) -> Failure {
    Failure { frame_id, reason }
}

pub struct Lockstep {
    timeout: Duration,
    frames: VecDeque<(Vec<u8>, Instant)>,
    metadata: VecDeque<(SimFrameMetadata, Instant)>,
    last_id: u64,
    /// ns
    clock: i64,
    failed: bool,
}

fn is_valid(stamp: &Time) -> bool {
    stamp.sec >= 0 && stamp.nanosec < 1_000_000_000
}

impl Lockstep {
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            frames: VecDeque::new(),
            metadata: VecDeque::new(),
            last_id: 0,
            clock: 0,
            failed: false,
        }
    }

    pub fn failed(&self) -> bool {
        self.failed
    }

    /// True until a nonzero clock arrives.
    pub fn at_zero(&self) -> bool {
        self.clock == 0
    }

    fn fail<T>(&mut self, failure: Failure) -> Result<T, Failure> {
        self.failed = true;
        self.frames.clear();
        self.metadata.clear();
        Err(failure)
    }

    pub fn add_metadata(&mut self, m: SimFrameMetadata, now: Instant) -> Result<(), Failure> {
        if self.failed {
            return Ok(());
        }
        let valid = m.frame_id > self.last_id
            && is_valid(&m.header.stamp)
            && is_valid(&m.delivery_time)
            && node::nanoseconds(&m.delivery_time) >= node::nanoseconds(&m.header.stamp)
            && (HEADER_LEN + CRC16_LEN..=MAX_FRAME).contains(&m.frame.len())
            && self.metadata.len() < MAX_PENDING;
        if !valid {
            return self.fail(failure(
                m.frame_id,
                "invalid, out-of-order or overflowing metadata",
            ));
        }
        self.last_id = m.frame_id;
        self.metadata.push_back((m, now));
        Ok(())
    }

    pub fn add_frame(&mut self, frame: &[u8], now: Instant) -> Result<(), Failure> {
        if self.failed {
            return Ok(());
        }
        if self.frames.len() >= MAX_PENDING || frame.len() > MAX_FRAME {
            return self.fail(failure(0, "serial frame queue overflow or oversized frame"));
        }
        self.frames.push_back((frame.into(), now));
        Ok(())
    }

    pub fn set_clock(&mut self, stamp: &Time) -> Result<(), Failure> {
        if self.failed {
            return Ok(());
        }
        if !is_valid(stamp) {
            return self.fail(failure(0, "invalid ROS clock"));
        }
        let now = node::nanoseconds(stamp);
        if now < self.clock {
            return self.fail(failure(0, "ROS clock moved backwards"));
        }
        self.clock = now;
        Ok(())
    }

    fn expired(&self, arrived: Instant, now: Instant) -> bool {
        now.saturating_duration_since(arrived) >= self.timeout
    }

    pub fn check_timeouts(&mut self, now: Instant) -> Result<(), Failure> {
        let late = |front: Option<Instant>| front.is_some_and(|t| self.expired(t, now));
        if late(self.metadata.front().map(|m| m.1)) {
            let id = self.metadata.front().map_or(0, |m| m.0.frame_id);
            self.fail(failure(id, "serial frame timeout"))
        } else if late(self.frames.front().map(|f| f.1)) {
            self.fail(failure(0, "metadata timeout"))
        } else {
            Ok(())
        }
    }

    /// The next pair whose delivery time has come. Its `frame` is what the serial port received.
    pub fn next_due(&mut self, now: Instant) -> Result<Option<SimFrameMetadata>, Failure> {
        let (Some((frame, framed)), Some((meta, told))) =
            (self.frames.front(), self.metadata.front())
        else {
            return Ok(None);
        };
        let id = meta.frame_id;
        if self.expired(*framed, now) || self.expired(*told, now) {
            return self.fail(failure(id, "frame pairing timeout"));
        }
        if *frame != meta.frame || !is_supported(frame) {
            return self.fail(failure(id, "frame mismatch or unsupported payload"));
        }
        let delivery = node::nanoseconds(&meta.delivery_time);
        if self.clock < delivery {
            return Ok(None);
        }
        if self.clock > delivery {
            return self.fail(failure(id, "ROS clock overshot frame delivery"));
        }
        self.frames.pop_front();
        Ok(self.metadata.pop_front().map(|(meta, _)| meta))
    }
}

fn is_supported(frame: &[u8]) -> bool {
    let Some(header) = Header::read(frame) else {
        return false;
    };
    let length = usize::from(header.length);
    match MsgType::from_wire(header.msg_type) {
        Some(MsgType::Pose) => length == Pose::LEN,
        Some(MsgType::RefSys) => length == RefSys::LEN,
        Some(MsgType::Ping) => length == PING_LEN,
        Some(MsgType::Debug) => length <= DEBUG_MAX_PAYLOAD,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::frame;

    const TIMEOUT: Duration = Duration::from_millis(500);

    fn time(sec: i32) -> Time {
        Time { sec, nanosec: 0 }
    }

    fn ping(number: u8) -> Vec<u8> {
        frame(MsgType::Ping, 0, &[number])
    }

    fn metadata(frame_id: u64, frame: Vec<u8>) -> SimFrameMetadata {
        let mut m = SimFrameMetadata {
            frame_id,
            frame,
            delivery_time: time(43),
            ..Default::default()
        };
        m.header.stamp = time(42);
        m
    }

    #[test]
    fn a_pair_is_due_exactly_at_its_delivery_time() {
        let now = Instant::now();
        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.add_metadata(metadata(1, ping(7)), now).unwrap();
        lockstep.add_frame(&ping(7), now).unwrap();
        assert_eq!(lockstep.next_due(now), Ok(None));
        lockstep.set_clock(&time(43)).unwrap();
        assert_eq!(lockstep.next_due(now).unwrap().unwrap().frame_id, 1);
        assert_eq!(lockstep.next_due(now), Ok(None));
    }

    #[test]
    fn failures_latch() {
        let now = Instant::now();
        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.add_metadata(metadata(1, ping(7)), now).unwrap();
        lockstep.add_frame(&ping(8), now).unwrap();
        let mismatch = failure(1, "frame mismatch or unsupported payload");
        assert_eq!(lockstep.next_due(now), Err(mismatch));
        assert!(lockstep.failed());
        assert_eq!(lockstep.add_metadata(metadata(1, vec![]), now), Ok(()));
        assert_eq!(lockstep.set_clock(&time(-1)), Ok(()));
        assert_eq!(lockstep.next_due(now), Ok(None));
    }

    #[test]
    fn rejects_bad_metadata() {
        let now = Instant::now();
        let mut late = metadata(1, ping(7));
        late.delivery_time = time(41);
        for bad in [metadata(0, ping(7)), metadata(1, vec![0; 138]), late] {
            let mut lockstep = Lockstep::new(TIMEOUT);
            assert!(lockstep.add_metadata(bad, now).is_err());
        }
        let mut lockstep = Lockstep::new(TIMEOUT);
        for id in 1..=32 {
            lockstep.add_metadata(metadata(id, ping(7)), now).unwrap();
        }
        assert!(lockstep.add_metadata(metadata(33, ping(7)), now).is_err());
    }

    #[test]
    fn rejects_a_clock_that_goes_back_or_overshoots() {
        let now = Instant::now();
        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.set_clock(&time(5)).unwrap();
        let back = failure(0, "ROS clock moved backwards");
        assert_eq!(lockstep.set_clock(&time(4)), Err(back));

        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.add_metadata(metadata(1, ping(7)), now).unwrap();
        lockstep.add_frame(&ping(7), now).unwrap();
        lockstep.set_clock(&time(44)).unwrap();
        let overshot = failure(1, "ROS clock overshot frame delivery");
        assert_eq!(lockstep.next_due(now), Err(overshot));
    }

    #[test]
    fn half_a_pair_times_out() {
        let now = Instant::now();
        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.add_frame(&ping(7), now).unwrap();
        assert_eq!(lockstep.check_timeouts(now), Ok(()));
        let late = failure(0, "metadata timeout");
        assert_eq!(lockstep.check_timeouts(now + TIMEOUT), Err(late));

        let mut lockstep = Lockstep::new(TIMEOUT);
        lockstep.add_metadata(metadata(4, ping(7)), now).unwrap();
        let late = failure(4, "serial frame timeout");
        assert_eq!(lockstep.check_timeouts(now + TIMEOUT), Err(late));
    }
}
