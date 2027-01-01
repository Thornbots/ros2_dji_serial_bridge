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
//! Turns decisions into frames on the wire, and drops the ones that are too old to send.

use nix::errno::Errno;
use ros_env::builtin_interfaces::msg::Time;
use thornbots_ros::node;

use crate::freshness::{age_ms_saturated, fresh_age, stamp_age};
use crate::protocol::{self, MsgType};
use crate::tx_watchdog::TxWatchdog;

pub trait Wire {
    /// Bytes accepted but not yet sent.
    fn queued(&self) -> nix::Result<i32>;
    fn write(&self, bytes: &[u8]) -> nix::Result<usize>;
}

impl<W: Wire> Wire for std::sync::Arc<W> {
    fn queued(&self) -> nix::Result<i32> {
        (**self).queued()
    }

    fn write(&self, bytes: &[u8]) -> nix::Result<usize> {
        (**self).write(bytes)
    }
}

pub struct Outgoing {
    pub msg_type: MsgType,
    pub payload: Vec<u8>,
    pub decision: Option<Time>,
    pub detection: Option<Time>,
}

impl Outgoing {
    pub fn new(msg_type: MsgType, payload: &[u8]) -> Self {
        Self {
            msg_type,
            payload: payload.into(),
            decision: None,
            detection: None,
        }
    }
}

/// With `sim_tx_queue`, frames wait for the coordinator's flush and go out sorted, so a producer
/// race never decides what reaches the PTY.
#[derive(Default)]
pub struct TxQueue(Vec<Outgoing>);

impl TxQueue {
    pub fn push(&mut self, item: Outgoing) {
        self.0.push(item);
    }

    /// By type, then decision time, then arrival.
    pub fn take_sorted(&mut self) -> Vec<Outgoing> {
        let mut batch = std::mem::take(&mut self.0);
        batch.sort_by_key(|item| {
            let decision = item.decision.as_ref().map_or(0, node::nanoseconds);
            (item.msg_type, decision)
        });
        batch
    }
}

#[derive(Debug, PartialEq)]
pub enum Outcome {
    Sent {
        seq: u8,
        len: usize,
    },
    /// The port is being reopened.
    Closed,
    /// An expired or invalid decision, or a wire that is busy.
    Dropped,
    /// Never retried: a partial frame's CRC fails at the MCB, which resyncs.
    Short {
        written: nix::Result<usize>,
        len: usize,
    },
}

pub struct Transmitter<W> {
    /// None while the port is being reopened.
    pub port: Option<W>,
    pub watchdog: TxWatchdog,
    coordinated: bool,
    /// ns
    byte_wire: i64,
    /// ns; coordinated simulation only.
    wire_free: i64,
    seq: u8,
}

impl<W: Wire> Transmitter<W> {
    pub fn new(port: W, coordinated: bool, byte_wire: i64) -> Self {
        Self {
            port: Some(port),
            watchdog: TxWatchdog::new(byte_wire),
            coordinated,
            byte_wire,
            wire_free: 0,
            seq: 0,
        }
    }

    /// `now` is the ROS time and `steady` a monotonic one, ns. Callers hold the write lock, so `now`
    /// is read after any wait for it.
    pub fn send(
        &mut self,
        item: &Outgoing,
        now: impl FnOnce() -> i64,
        steady: impl FnOnce() -> i64,
    ) -> Outcome {
        let Some(port) = &self.port else {
            return Outcome::Closed;
        };
        let now = now();
        let seq = self.seq;
        self.seq = seq.wrapping_add(1);
        let mut frame = protocol::frame(item.msg_type, seq, &item.payload);
        if matches!(item.msg_type, MsgType::CvTarget | MsgType::TargetState) {
            // Drop, don't queue: a backlog would age the decision. In coordinated simulation the
            // queue reflects the relay's steps, not the wire, so the wire is modelled instead.
            let idle = || match self.coordinated {
                true => now >= self.wire_free,
                false => port.queued() == Ok(0),
            };
            if item.decision.is_none() || !idle() || !stamp_ages(item, now, &mut frame) {
                return Outcome::Dropped;
            }
        }
        let len = frame.len();
        let written = port.write(&frame);
        let complete = written == Ok(len);
        if matches!(written, Ok(_) | Err(Errno::EAGAIN)) {
            self.watchdog
                .on_write(written.unwrap_or(0), complete, steady());
        }
        if !complete {
            return Outcome::Short { written, len };
        }
        if self.coordinated {
            self.wire_free = self.wire_free.max(now) + len as i64 * self.byte_wire;
        }
        Outcome::Sent { seq, len }
    }
}

/// Writes TARGET_STATE's ages into `frame`. False if the decision must not be sent.
fn stamp_ages(item: &Outgoing, now: i64, frame: &mut [u8]) -> bool {
    let Some(state) = item.decision.as_ref().and_then(|t| fresh_age(t, now)) else {
        return false;
    };
    if item.msg_type != MsgType::TargetState {
        return true;
    }
    if item.payload.len() != protocol::TARGET_STATE_LEN {
        return false;
    }
    let detection = if protocol::is_clear(&item.payload) {
        0
    } else {
        match item.detection.as_ref().and_then(|t| stamp_age(t, now)) {
            Some(age) => age,
            None => return false,
        }
    };
    protocol::set_target_state_ages(frame, age_ms_saturated(state), age_ms_saturated(detection));
    true
}

#[cfg(test)]
mod tests {
    use std::cell::{Cell, RefCell};
    use std::sync::atomic::{AtomicI64, AtomicUsize, Ordering::SeqCst};
    use std::sync::{mpsc, Mutex};

    use ros_env::dji_serial_bridge::msg::{CVTarget, TargetState};

    use super::*;
    use crate::crc::{crc16, crc8};
    use crate::protocol::{pack_cv_target, pack_target_state, CRC8_COVERAGE, HEADER_LEN};

    const BYTE_WIRE: i64 = 86_805; // 115200 baud, 8N1

    #[derive(Default)]
    struct FakeWire {
        pending: Cell<i32>,
        ioctl_fails: Cell<bool>,
        blocked: Cell<bool>,
        short: Cell<bool>,
        emitted: RefCell<Vec<u8>>,
        writes: Cell<usize>,
    }

    impl Wire for FakeWire {
        fn queued(&self) -> nix::Result<i32> {
            match self.ioctl_fails.get() {
                true => Err(Errno::EIO),
                false => Ok(self.pending.get()),
            }
        }

        fn write(&self, bytes: &[u8]) -> nix::Result<usize> {
            self.writes.set(self.writes.get() + 1);
            if self.blocked.get() {
                return Err(Errno::EAGAIN);
            }
            *self.emitted.borrow_mut() = bytes.into();
            Ok(bytes.len() - usize::from(self.short.get()))
        }
    }

    struct Bridge {
        tx: Mutex<Transmitter<FakeWire>>,
        clock: AtomicI64,
        clock_reads: AtomicUsize,
    }

    impl Bridge {
        fn new(coordinated: bool) -> Self {
            Self {
                tx: Mutex::new(Transmitter::new(
                    FakeWire::default(),
                    coordinated,
                    BYTE_WIRE,
                )),
                clock: AtomicI64::new(1_000_000_000),
                clock_reads: AtomicUsize::new(0),
            }
        }

        fn at(&self, now: i64) -> &Self {
            self.clock.store(now, SeqCst);
            self
        }

        fn wire<T>(&self, f: impl FnOnce(&FakeWire) -> T) -> T {
            f(self.tx.lock().unwrap().port.as_ref().unwrap())
        }

        fn reset(&self) {
            self.tx.lock().unwrap().port = Some(FakeWire::default());
        }

        fn writes(&self) -> usize {
            self.wire(|wire| wire.writes.get())
        }

        fn emitted(&self) -> Vec<u8> {
            self.wire(|wire| wire.emitted.borrow().clone())
        }

        fn send(&self, item: &Outgoing) -> Outcome {
            let now = || {
                self.clock_reads.fetch_add(1, SeqCst);
                self.clock.load(SeqCst)
            };
            self.tx.lock().unwrap().send(item, now, || 0)
        }

        fn send_cv(&self, m: &CVTarget) -> Outcome {
            self.send(&cv_item(m))
        }

        fn send_state(&self, m: &TargetState) -> Outcome {
            self.send(&Outgoing {
                decision: Some(m.header.stamp.clone()),
                detection: Some(m.detection_stamp.clone()),
                ..Outgoing::new(MsgType::TargetState, &pack_target_state(m))
            })
        }

        /// Sends from another thread while the lock is held, and moves the clock before releasing it.
        fn send_after_waiting(&self, later: i64, send: impl FnOnce() + Send) {
            let reads = self.clock_reads.load(SeqCst);
            std::thread::scope(|scope| {
                let held = self.tx.lock().unwrap();
                let (started, ready) = mpsc::channel();
                scope.spawn(move || {
                    started.send(()).unwrap();
                    send();
                });
                ready.recv().unwrap();
                assert_eq!(self.clock_reads.load(SeqCst), reads);
                self.clock.store(later, SeqCst);
                drop(held);
            });
            assert_eq!(self.clock_reads.load(SeqCst), reads + 1);
        }
    }

    fn cv_item(m: &CVTarget) -> Outgoing {
        Outgoing {
            decision: Some(m.header.stamp.clone()),
            ..Outgoing::new(MsgType::CvTarget, &pack_cv_target(m))
        }
    }

    fn time(sec: i32, nanosec: u32) -> Time {
        Time { sec, nanosec }
    }

    fn cv_target() -> CVTarget {
        let mut m = CVTarget {
            x: 1.25,
            y: -2.5,
            z: 0.75,
            type_c_based_patrol: true,
            turn_to_hit: true,
            ..Default::default()
        };
        m.header.stamp = time(1, 0);
        m
    }

    fn target_state() -> TargetState {
        let mut m = TargetState {
            detection_stamp: time(1, 20_000_000),
            robot_track_id: 0x12345,
            confidence: 0.5,
            yaw: 0.25,
            yaw_rate: -0.75,
            radius: [0.2, 0.3],
            z_offset: [0.0, 0.05],
            valid: true,
            type_c_based_patrol: true,
            clear: false,
            ..Default::default()
        };
        m.header.stamp = time(1, 50_000_000);
        (m.center.x, m.center.y, m.center.z) = (1.0, 2.0, 3.0);
        (m.velocity.x, m.velocity.y, m.velocity.z) = (4.0, 5.0, 6.0);
        (m.acceleration.x, m.acceleration.y, m.acceleration.z) = (7.0, 8.0, 9.0);
        (m.panel.x, m.panel.y, m.panel.z) = (10.0, 11.0, 12.0);
        m
    }

    fn is_sent(outcome: &Outcome) -> bool {
        matches!(outcome, Outcome::Sent { .. })
    }

    fn short(frame: &[u8], at: usize) -> u16 {
        u16::from_le_bytes([frame[HEADER_LEN + at], frame[HEADER_LEN + at + 1]])
    }

    fn float(frame: &[u8], at: usize) -> f32 {
        let at = HEADER_LEN + at;
        f32::from_le_bytes(frame[at..at + 4].try_into().unwrap())
    }

    fn assert_sealed(frame: &[u8]) {
        let end = frame.len() - 2;
        assert_eq!(frame[4], crc8(&frame[..CRC8_COVERAGE]));
        assert_eq!(frame[end..], crc16(&frame[..end]).to_le_bytes());
    }

    #[test]
    fn cv_target_bytes() {
        let bridge = Bridge::new(false);
        let mut m = cv_target();
        for turn in [true, false] {
            bridge.reset();
            m.turn_to_hit = turn;
            assert!(is_sent(&bridge.send_cv(&m)));
            let frame = bridge.emitted();
            assert_eq!((bridge.writes(), frame.len()), (1, 22));
            assert_eq!(frame[..3], [0xa5, 13, 0]);
            assert_eq!([0, 4, 8].map(|at| float(&frame, at)), [m.x, m.y, m.z]);
            assert_eq!(frame[HEADER_LEN + 12], if turn { 6 } else { 2 });
            assert_sealed(&frame);
        }
    }

    #[test]
    fn stale_or_invalid_cv_targets_are_dropped() {
        let bridge = Bridge::new(false);
        let mut m = cv_target();
        for turn in [true, false] {
            m.turn_to_hit = turn;
            assert_eq!(bridge.at(2_000_000_000).send_cv(&m), Outcome::Dropped);
            assert_eq!(bridge.writes(), 0);
        }
        bridge.at(1_000_000_000);
        for stamp in [time(0, 0), time(-1, 0), time(1, 1), time(1, 1_000_000_000)] {
            m.header.stamp = stamp;
            assert_eq!(bridge.send_cv(&m), Outcome::Dropped);
        }
        let unstamped = Outgoing::new(MsgType::CvTarget, &[0; 13]);
        assert_eq!(bridge.send(&unstamped), Outcome::Dropped);
        assert_eq!(bridge.writes(), 0);
    }

    #[test]
    fn a_busy_or_unknown_queue_drops_decisions_but_not_pings() {
        let bridge = Bridge::new(false);
        let m = cv_target();
        bridge.wire(|wire| wire.pending.set(22));
        assert_eq!(bridge.send_cv(&m), Outcome::Dropped);
        bridge.reset();
        bridge.wire(|wire| wire.ioctl_fails.set(true));
        assert_eq!(bridge.send_cv(&m), Outcome::Dropped);
        assert_eq!(bridge.writes(), 0);

        bridge.reset();
        bridge.wire(|wire| wire.pending.set(22));
        let ping = Outgoing::new(MsgType::Ping, &[0]);
        assert!(is_sent(&bridge.send(&ping)));
        assert_eq!(bridge.writes(), 1);
    }

    #[test]
    fn the_clock_is_read_after_waiting_for_the_lock() {
        let bridge = Bridge::new(false);
        bridge.send_after_waiting(1_200_000_000, || {
            assert_eq!(bridge.send_cv(&cv_target()), Outcome::Dropped);
        });
        assert_eq!(bridge.writes(), 0);

        bridge.at(1_100_000_000);
        bridge.send_after_waiting(1_130_000_000, || {
            assert!(is_sent(&bridge.send_state(&target_state())));
        });
        let frame = bridge.emitted();
        assert_eq!(bridge.writes(), 1);
        assert_eq!((short(&frame, 72), short(&frame, 74)), (80, 110));
        bridge.at(1_250_000_000).reset();
        assert_eq!(bridge.send_state(&target_state()), Outcome::Dropped);
        assert_eq!(bridge.writes(), 0);
    }

    #[test]
    fn short_writes_are_reported_and_never_retried() {
        let bridge = Bridge::new(false);
        bridge.wire(|wire| wire.blocked.set(true));
        let blocked = Outcome::Short {
            written: Err(Errno::EAGAIN),
            len: 22,
        };
        assert_eq!(bridge.send_cv(&cv_target()), blocked);
        assert_eq!(bridge.writes(), 1);
        bridge.reset();
        bridge.wire(|wire| wire.short.set(true));
        let cut = Outcome::Short {
            written: Ok(21),
            len: 22,
        };
        assert_eq!(bridge.send_cv(&cv_target()), cut);
        assert_eq!(bridge.writes(), 1);
    }

    #[test]
    fn nothing_is_sent_while_the_port_is_closed() {
        let bridge = Bridge::new(false);
        bridge.tx.lock().unwrap().port = None;
        let ping = Outgoing::new(MsgType::Ping, &[0]);
        assert_eq!(bridge.send(&ping), Outcome::Closed);
        bridge.reset();
        assert_eq!(bridge.send(&ping), Outcome::Sent { seq: 0, len: 10 });
    }

    #[test]
    fn target_state_bytes() {
        let bridge = Bridge::new(false);
        bridge.at(1_100_000_000);
        let mut m = target_state();
        assert!(is_sent(&bridge.send_state(&m)));
        assert_eq!(bridge.clock_reads.load(SeqCst), 1);
        let frame = bridge.emitted();
        assert_eq!((bridge.writes(), frame.len()), (1, 89));
        assert_eq!(frame[..3], [0xa5, 80, 0]);
        assert_eq!(frame[5..7], [7, 0]);
        let expected = [
            1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 0.25, -0.75, 0.2, 0.3, 0.0, 0.05, 10.0,
            11.0, 12.0,
        ];
        for (i, expected) in expected.into_iter().enumerate() {
            assert_eq!(float(&frame, 4 * i), expected, "float {i}");
        }
        assert_eq!((short(&frame, 72), short(&frame, 74)), (50, 80));
        assert_eq!(short(&frame, 76), 0x2345);
        assert_eq!(frame[HEADER_LEN + 78..HEADER_LEN + 80], [128, 0x03]);
        assert_sealed(&frame);

        for bits in 0..8 {
            bridge.reset();
            m.valid = bits & 1 != 0;
            m.type_c_based_patrol = bits & 2 != 0;
            m.clear = bits & 4 != 0;
            assert!(is_sent(&bridge.send_state(&m)));
            assert_eq!(bridge.emitted()[HEADER_LEN + 79], bits);
        }

        let mut m = target_state();
        m.yaw = 7.0;
        m.confidence = 3.0;
        m.robot_track_id = 0xabcd_1234;
        bridge.send_state(&m);
        let frame = bridge.emitted();
        assert!((float(&frame, 36) - (7.0 - std::f32::consts::TAU)).abs() < 1e-5);
        assert_eq!((frame[HEADER_LEN + 78], short(&frame, 76)), (255, 0x1234));
    }

    #[test]
    fn target_state_ages() {
        let bridge = Bridge::new(false);
        let mut m = target_state();
        m.header.stamp = time(99, 900_000_000);
        m.detection_stamp = time(1, 0);
        bridge.at(100_000_000_000).send_state(&m);
        let frame = bridge.emitted();
        assert_eq!((short(&frame, 72), short(&frame, 74)), (100, 65_535));

        bridge.at(1_100_000_000);
        let mut m = target_state();
        for stamp in [
            time(0, 0),
            time(-1, 0),
            time(1, 1_000_000_000),
            time(1, 100_000_001), // future
            time(0, 900_000_000), // 200 ms
        ] {
            bridge.reset();
            m.header.stamp = stamp;
            assert_eq!(bridge.send_state(&m), Outcome::Dropped);
            assert_eq!(bridge.writes(), 0);
        }
        m.header.stamp = time(0, 900_000_001);
        assert!(is_sent(&bridge.send_state(&m)));
        assert_eq!(short(&bridge.emitted(), 72), 200);

        let mut m = target_state();
        for stamp in [
            time(0, 0),
            time(-1, 0),
            time(1, 100_000_001),
            time(1, 1_000_000_000),
        ] {
            bridge.reset();
            m.detection_stamp = stamp;
            assert_eq!(bridge.send_state(&m), Outcome::Dropped);
            assert_eq!(bridge.writes(), 0);
        }
    }

    #[test]
    fn a_clear_needs_no_detection_but_must_be_fresh() {
        let bridge = Bridge::new(false);
        bridge.at(1_100_000_000);
        let mut m = target_state();
        m.clear = true;
        m.valid = false;
        m.center.x = f64::NAN;
        for detection in [time(0, 0), time(-1, 0), time(1, 1_000_000_000)] {
            m.detection_stamp = detection;
            bridge.reset();
            m.header.stamp = time(1, 50_000_000);
            assert!(is_sent(&bridge.send_state(&m)));
            let frame = bridge.emitted();
            assert_eq!((short(&frame, 74), frame[HEADER_LEN + 79]), (0, 0x06));
            for stamp in [time(0, 900_000_000), time(1, 100_000_001), time(0, 0)] {
                bridge.reset();
                m.header.stamp = stamp;
                assert_eq!(bridge.send_state(&m), Outcome::Dropped);
                assert_eq!(bridge.writes(), 0);
            }
        }
    }

    #[test]
    fn target_state_faults_drop_or_fail() {
        let bridge = Bridge::new(false);
        bridge.at(1_100_000_000);
        let m = target_state();
        bridge.wire(|wire| wire.pending.set(89));
        assert_eq!(bridge.send_state(&m), Outcome::Dropped);
        bridge.reset();
        bridge.wire(|wire| wire.ioctl_fails.set(true));
        assert_eq!(bridge.send_state(&m), Outcome::Dropped);
        assert_eq!(bridge.writes(), 0);
        for blocked in [true, false] {
            bridge.reset();
            bridge.wire(|wire| {
                wire.blocked.set(blocked);
                wire.short.set(!blocked);
            });
            assert!(matches!(bridge.send_state(&m), Outcome::Short { .. }));
            assert_eq!(bridge.writes(), 1);
        }

        bridge.reset();
        let payload = [0; protocol::TARGET_STATE_LEN];
        let mut item = Outgoing::new(MsgType::TargetState, &payload);
        assert_eq!(bridge.send(&item), Outcome::Dropped);
        item.decision = Some(m.header.stamp.clone());
        assert_eq!(bridge.send(&item), Outcome::Dropped);
        item.detection = Some(m.detection_stamp.clone());
        item.payload.truncate(13);
        assert_eq!(bridge.send(&item), Outcome::Dropped);
        assert_eq!(bridge.writes(), 0);
    }

    #[test]
    fn coordinated_simulation_models_the_wire() {
        let bridge = Bridge::new(true);
        let wire_free = || bridge.tx.lock().unwrap().wire_free;
        let state = target_state();
        let mut idle = cv_target();
        idle.header.stamp = time(1, 50_000_000);
        bridge.wire(|wire| wire.pending.set(500));
        bridge.at(1_100_000_000).send_state(&state);
        assert_eq!((bridge.writes(), bridge.emitted().len()), (1, 89));
        let busy_until = 1_100_000_000 + 89 * BYTE_WIRE;
        assert_eq!(wire_free(), busy_until);
        assert_eq!(bridge.at(busy_until - 1).send_cv(&idle), Outcome::Dropped);
        assert_eq!(bridge.writes(), 1);
        assert!(is_sent(&bridge.at(busy_until).send_cv(&idle)));
        assert_eq!((bridge.writes(), bridge.emitted().len()), (2, 22));
        let free_at = busy_until + 22 * BYTE_WIRE;
        assert_eq!(wire_free(), free_at);
        bridge.reset();
        bridge.wire(|wire| wire.blocked.set(true));
        bridge.at(free_at).send_cv(&idle);
        assert_eq!(wire_free(), free_at);
    }

    #[test]
    fn a_queued_frame_keeps_its_decision_time() {
        let bridge = Bridge::new(true);
        let mut queue = TxQueue::default();
        queue.push(cv_item(&cv_target()));
        let batch = queue.take_sorted();
        assert_eq!(batch.len(), 1);
        assert_eq!(batch[0].msg_type, MsgType::CvTarget);
        assert_eq!(batch[0].decision, Some(time(1, 0)));
        assert!(is_sent(&bridge.send(&batch[0])));
        assert_eq!(bridge.writes(), 1);
        assert!(queue.take_sorted().is_empty());
    }

    #[test]
    fn a_flush_sorts_by_type_then_decision_then_arrival() {
        let item = |msg_type, sec, tag| Outgoing {
            decision: (sec > 0).then(|| time(sec, 0)),
            ..Outgoing::new(msg_type, &[tag])
        };
        let mut queue = TxQueue::default();
        for (msg_type, sec, tag) in [
            (MsgType::TargetState, 1, 5),
            (MsgType::CvTarget, 2, 3),
            (MsgType::Ping, 0, 4),
            (MsgType::CvTarget, 1, 1),
            (MsgType::CvTarget, 1, 2),
            (MsgType::NavGoal, 0, 0),
        ] {
            queue.push(item(msg_type, sec, tag));
        }
        let tags: Vec<u8> = queue.take_sorted().iter().map(|i| i.payload[0]).collect();
        assert_eq!(tags, [0, 1, 2, 3, 4, 5]);
    }
}
