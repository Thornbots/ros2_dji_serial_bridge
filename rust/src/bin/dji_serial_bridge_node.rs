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
use std::os::unix::fs::{FileTypeExt, MetadataExt};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, AtomicU8, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

use dji_serial_bridge_nodes::decoder::{Decoder, Event, Frame};
use dji_serial_bridge_nodes::lockstep::{Failure, Lockstep};
use dji_serial_bridge_nodes::protocol::{
    pack_cv_target, pack_point, pack_target_state, Header as FrameHeader, MsgType, Pose, RefSys,
    CRC16_LEN, HEADER_LEN, PING_LEN,
};
use dji_serial_bridge_nodes::serial::{
    baud_rate, describe, make_raw_8n1, wait, FlushArg, SerialPort,
};
use dji_serial_bridge_nodes::transmit::{Outcome, Outgoing, Transmitter, TxQueue, Wire};
use nix::errno::Errno;
use nix::poll::PollFlags;
use nix::sys::termios::BaudRate;
use nix::unistd::{access, AccessFlags};
use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as Stamp;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus, KeyValue};
use ros_env::dji_serial_bridge::msg::{
    CVTarget, DebugBlob, Ping, RefSysStatus, RobotPose, SimFrameAck, SimFrameMetadata, TargetState,
};
use ros_env::geometry_msgs::msg::PointStamped;
use ros_env::rosgraph_msgs::msg::Clock as ClockMessage;
use ros_env::std_msgs::msg::Header;
use thornbots_ros::node::{self, Result};

const SILENCE_WARN_POLLS: u64 = 100;
/// ns
const TX_CHECK_PERIOD: i64 = 50_000_000;
const THROTTLE: Duration = Duration::from_secs(1);
const SLOW_THROTTLE: Duration = Duration::from_secs(5);

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    // Every holder leaves its state usable, so a panic elsewhere must not stop the link.
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

#[derive(Default)]
struct Counters {
    bytes_rx: AtomicU64,
    frames_rx: AtomicU64,
    crc8_errors: AtomicU64,
    crc16_errors: AtomicU64,
    debug_pub: AtomicU64,
    pose_pub: AtomicU64,
    ref_sys_pub: AtomicU64,
    ping_pub: AtomicU64,
    nav_goal_tx: AtomicU64,
    cv_target_tx: AtomicU64,
    target_state_tx: AtomicU64,
    relocalize_tx: AtomicU64,
    ping_tx: AtomicU64,
    tx_short_writes: AtomicU64,
    tx_reopens: AtomicU64,
    silent_polls: AtomicU64,
}

/// Counts one more and returns the new total.
fn count(counter: &AtomicU64) -> u64 {
    counter.fetch_add(1, Relaxed) + 1
}

/// Lockstep simulation only.
struct Coordinator {
    lockstep: Mutex<Lockstep>,
    /// ns. rclrs updates the node clock on another thread, so it can lag behind this.
    clock: AtomicI64,
    ack: Publisher<SimFrameAck>,
    ready: Publisher<Header>,
    observed: Publisher<Header>,
}

/// What the read thread and the callbacks share.
struct Bridge {
    node: Node,
    clock: Clock,
    started: Instant,
    device: String,
    baudrate: i32,
    /// ns
    byte_wire: i64,
    debug_log: bool,
    running: AtomicBool,
    counters: Counters,
    tx: Mutex<Transmitter<Arc<SerialPort>>>,
    tx_dead: AtomicBool,
    last_odom_status: AtomicU8,
    last_pose: Mutex<Option<(f32, f32)>>,
    coordinator: Option<Coordinator>,
    pose: Publisher<RobotPose>,
    ref_sys: Publisher<RefSysStatus>,
    debug: Publisher<DebugBlob>,
    ping: Publisher<Ping>,
}

impl Bridge {
    /// ns, monotonic.
    fn steady(&self) -> i64 {
        self.started.elapsed().as_nanos() as i64
    }

    fn now(&self) -> i64 {
        let now = self.clock.now().nsec;
        match &self.coordinator {
            Some(coordinator) => now.max(coordinator.clock.load(Relaxed)),
            None => now,
        }
    }

    /// `at` replaces the clock, ns.
    fn emit(&self, item: &Outgoing, at: Option<i64>) -> bool {
        let mut tx = lock(&self.tx);
        let outcome = tx.send(item, || at.unwrap_or_else(|| self.now()), || self.steady());
        let id = item.msg_type as u16;
        match outcome {
            Outcome::Sent { seq, len } => {
                log_debug!(
                    &*self.node,
                    "send_frame: msg_type={id}  seq={seq}  payload={} B  frame={len} B  OK",
                    item.payload.len()
                );
                true
            }
            Outcome::Closed => false,
            Outcome::Dropped => {
                log_warn!(
                    (&*self.node)
                        .throttle(THROTTLE)
                        .throttle_clock(ThrottleClock::Clock(&self.clock)),
                    "Dropping expired/invalid CV_TARGET/TARGET_STATE or busy/unavailable serial TX \
                     queue"
                );
                false
            }
            Outcome::Short { written, len } => {
                let total = count(&self.counters.tx_short_writes);
                let (bytes, reason) = match written {
                    Ok(bytes) => (bytes as i64, "output queue full".into()),
                    Err(errno) => (-1, describe(errno)),
                };
                log_error!(
                    (&*self.node).throttle(THROTTLE),
                    "send_frame: short write for msg_type={id} ({bytes}/{len}): {reason} ({total} \
                     total)"
                );
                false
            }
        }
    }

    fn receive(&self, frame: &Frame) {
        let header = frame.header;
        log_debug!(
            &*self.node,
            "process_rx_buffer: valid frame  seq={}  msgType={}  dataLen={}",
            header.seq,
            header.msg_type,
            header.length
        );
        count(&self.counters.frames_rx);
        if let Some(coordinator) = &self.coordinator {
            let mut lockstep = lock(&coordinator.lockstep);
            let added = lockstep.add_frame(frame.bytes, Instant::now());
            self.advance(coordinator, &mut lockstep, added);
        } else if frame.send_start < 0 {
            log_warn!(
                &*self.node,
                "Dropping frame msgType={}: send start precedes clock zero",
                header.msg_type
            );
        } else {
            self.dispatch(header, frame.payload(), node::stamp(frame.send_start));
        }
    }

    /// Publishes every pair that is now due, or fails the session.
    fn advance(
        &self,
        coordinator: &Coordinator,
        lockstep: &mut Lockstep,
        added: std::result::Result<(), Failure>,
    ) {
        if let Err(failure) = added {
            return self.fail(coordinator, &failure);
        }
        loop {
            match lockstep.next_due(Instant::now()) {
                Ok(None) => return,
                Ok(Some(meta)) => self.deliver(coordinator, meta),
                Err(failure) => return self.fail(coordinator, &failure),
            }
        }
    }

    fn deliver(&self, coordinator: &Coordinator, meta: SimFrameMetadata) {
        if let Some(header) = FrameHeader::read(&meta.frame) {
            let payload = &meta.frame[HEADER_LEN..meta.frame.len() - CRC16_LEN];
            self.dispatch(header, payload, meta.header.stamp);
        }
        let mut ack = SimFrameAck {
            frame_id: meta.frame_id,
            published: true,
            ..Default::default()
        };
        ack.header.stamp = meta.delivery_time;
        node::publish(&self.node, &coordinator.ack, ack);
    }

    fn fail(&self, coordinator: &Coordinator, failure: &Failure) {
        log_error!(
            &*self.node,
            "Simulation frame coordination failed: {}",
            failure.reason
        );
        let mut ack = SimFrameAck {
            frame_id: failure.frame_id,
            published: false,
            reason: failure.reason.into(),
            ..Default::default()
        };
        ack.header.stamp = node::stamp(self.now());
        node::publish(&self.node, &coordinator.ack, ack);
    }

    fn dispatch(&self, header: FrameHeader, payload: &[u8], stamp: Stamp) {
        match MsgType::from_wire(header.msg_type) {
            Some(MsgType::Pose) => self.on_pose(payload, stamp),
            Some(MsgType::RefSys) => self.on_ref_sys(payload, stamp),
            Some(MsgType::Debug) => self.on_debug(payload, stamp),
            Some(MsgType::Ping) => self.on_ping(payload, stamp),
            _ => log_warn!(
                &*self.node,
                "Unexpected inbound msgType={} (len={}) — ignoring",
                header.msg_type,
                header.length
            ),
        }
    }

    fn wrong_length(&self, name: &str, payload: &[u8], expected: usize) {
        log_warn!(
            &*self.node,
            "{name}: unexpected payload length {} (expected {expected})",
            payload.len()
        );
    }

    fn on_pose(&self, payload: &[u8], stamp: Stamp) {
        let Some(raw) = Pose::read(payload) else {
            return self.wrong_length("POSE", payload, Pose::LEN);
        };
        *lock(&self.last_pose) = Some((raw.x, raw.y));
        let (status, name) = (raw.odom_status, odom_status_name(raw.odom_status));
        let previous = self.last_odom_status.swap(status, Relaxed);
        if status != previous {
            match status {
                0 => log_info!(
                    &*self.node,
                    "odom_status: back on odometry pods (was {previous}, {})",
                    odom_status_name(previous)
                ),
                2 => log_error!(
                    &*self.node,
                    "odom_status: 2 ({name}) — MCB x/y/vel have no source"
                ),
                _ => log_warn!(
                    &*self.node,
                    "odom_status: {status} ({name}) — MCB x/y/vel degraded by wheel slip"
                ),
            }
        }
        let total = count(&self.counters.pose_pub);
        if total == 1 {
            log_info!(
                &*self.node,
                "handle_pose: FIRST pose message published! x={:.3} y={:.3} vel_x={:.3} \
                 vel_y={:.3} pitch={:.3} yaw={:.3} odom_status={status} ({name})",
                raw.x,
                raw.y,
                raw.vel_x,
                raw.vel_y,
                raw.head_pitch,
                raw.head_yaw
            );
        } else {
            log_debug!(
                &*self.node,
                "handle_pose #{total}: x={:.3} y={:.3} vel_x={:.3} vel_y={:.3}",
                raw.x,
                raw.y,
                raw.vel_x,
                raw.vel_y
            );
        }
        let mut message = RobotPose {
            x: raw.x,
            y: raw.y,
            vel_x: raw.vel_x,
            vel_y: raw.vel_y,
            head_pitch: raw.head_pitch,
            head_yaw: raw.head_yaw,
            odom_status: status,
            ..Default::default()
        };
        message.header.stamp = stamp;
        message.header.frame_id = "odom".into();
        node::publish(&self.node, &self.pose, message);
    }

    fn on_ref_sys(&self, payload: &[u8], stamp: Stamp) {
        let Some(raw) = RefSys::read(payload) else {
            return self.wrong_length("REF_SYS", payload, RefSys::LEN);
        };
        let [blue, healing, reload, center, team_center, opponent_center, chassis, gimbal] =
            raw.flags;
        let total = count(&self.counters.ref_sys_pub);
        if self.debug_log {
            log_info!(
                (&*self.node).throttle(SLOW_THROTTLE),
                "[ref_sys RX #{total}] stage={} time_rem={} hp={} robot_id={} blue={} healing={} \
                 reload={} center={} team_center={} opp_center={} chassis_pwr={} gimbal_pwr={} \
                 delta_angle={:.1}",
                raw.game_stage,
                raw.stage_time_remaining,
                raw.robot_hp,
                raw.robot_id,
                u8::from(blue),
                u8::from(healing),
                u8::from(reload),
                u8::from(center),
                u8::from(team_center),
                u8::from(opponent_center),
                u8::from(chassis),
                u8::from(gimbal),
                raw.delta_angle_got_hit_in
            );
        }
        let mut message = RefSysStatus {
            game_stage: raw.game_stage,
            stage_time_remaining: raw.stage_time_remaining,
            robot_hp: raw.robot_hp,
            robot_id: raw.robot_id,
            delta_angle_got_hit_in: raw.delta_angle_got_hit_in,
            is_on_blue_team: blue,
            is_healing: healing,
            is_in_reload_zone: reload,
            is_in_center_zone: center,
            team_occupies_center: team_center,
            opponent_occupies_center: opponent_center,
            chassis_has_power: chassis,
            gimbal_has_power: gimbal,
            ..Default::default()
        };
        message.header.stamp = stamp;
        node::publish(&self.node, &self.ref_sys, message);
    }

    fn on_debug(&self, payload: &[u8], stamp: Stamp) {
        let mut message = DebugBlob {
            data: payload.into(),
            ..Default::default()
        };
        message.header.stamp = stamp;
        node::publish(&self.node, &self.debug, message);
        count(&self.counters.debug_pub);
    }

    fn on_ping(&self, payload: &[u8], stamp: Stamp) {
        let &[number] = payload else {
            return self.wrong_length("PING", payload, PING_LEN);
        };
        count(&self.counters.ping_pub);
        if self.debug_log {
            log_info!(&*self.node, "[ping RX] 0x{number:02x} ({number})");
        }
        let mut message = Ping {
            number,
            ..Default::default()
        };
        message.header.stamp = stamp;
        node::publish(&self.node, &self.ping, message);
    }
}

fn odom_status_name(status: u8) -> &'static str {
    match status {
        0 => "odometry pods",
        1 => "drivetrain odometry",
        2 => "i2c dead, no data",
        3 => "i2c dead, drivetrain odometry",
        _ => "undefined code",
    }
}

fn configure(node: &Node, port: &SerialPort, baudrate: i32) -> bool {
    let mut settings = match port.settings() {
        Ok(settings) => settings,
        Err(errno) => {
            log_error!(&**node, "tcgetattr failed: {}", describe(errno));
            return false;
        }
    };
    let rate = match baudrate {
        9600 | 19_200 | 38_400 | 57_600 | 115_200 | 230_400 | 460_800 | 921_600 | 2_000_000
        | 4_000_000 => baud_rate(baudrate.into()),
        _ => None,
    };
    let rate = rate.unwrap_or_else(|| {
        log_warn!(
            &**node,
            "Unsupported baudrate {baudrate}, falling back to 921600. A wrong line speed shows up \
             as CRC/framing errors, not as a port error, so check this first if frames won't \
             decode."
        );
        BaudRate::B921600
    });
    if let Err(errno) = make_raw_8n1(&mut settings, rate, 5).and_then(|()| port.apply(&settings)) {
        log_error!(&**node, "tcsetattr failed: {}", describe(errno));
        return false;
    }
    // Stale bytes only; a port that cannot flush still works.
    let _ = port.flush(FlushArg::TCIOFLUSH);
    true
}

/// Owns reading, and alone replaces the port. Writers see none and drop their frame, so closing and
/// opening never block them.
struct Reader {
    bridge: Arc<Bridge>,
    port: Option<Arc<SerialPort>>,
    decoder: Decoder,
    poll_ms: i32,
    /// ns, monotonic.
    next_tx_check: i64,
}

impl Reader {
    fn run(mut self) {
        let bridge = Arc::clone(&self.bridge);
        let (log, counters) = (&*bridge.node, &bridge.counters);
        let poll_ms = self.poll_ms;
        log_debug!(log, "read_loop: thread started (poll_ms={poll_ms})");
        while bridge.running.load(Relaxed) {
            if self.service_tx() {
                self.decoder.clear();
            }
            let seen = match wait(self.port.as_deref(), PollFlags::POLLIN, poll_ms) {
                Ok(seen) => seen,
                Err(Errno::EINTR) => continue,
                Err(errno) => {
                    log_error!(log, "poll() error: {}", describe(errno));
                    break;
                }
            };
            if seen.is_empty() {
                if count(&counters.silent_polls) == SILENCE_WARN_POLLS {
                    log_warn!(
                        log,
                        "read_loop: NO DATA from MCB for ~{} ms  (poll_ms={poll_ms} × \
                         {SILENCE_WARN_POLLS} polls).  Is the MCB powered/connected and \
                         transmitting?",
                        i64::from(poll_ms) * SILENCE_WARN_POLLS as i64
                    );
                }
                continue;
            }
            let mut failed = seen.contains(PollFlags::POLLIN) && !self.read();
            if seen.intersects(PollFlags::POLLERR | PollFlags::POLLHUP | PollFlags::POLLNVAL) {
                log_error!(
                    log,
                    "read_loop: poll() returned error event 0x{:x} on fd — serial device \
                     disconnected?",
                    seen.bits()
                );
                failed = true;
            }
            self.decode();
            if failed {
                // A simulation session never reconnects.
                if bridge.coordinator.is_some() {
                    break;
                }
                self.close();
                self.decoder.clear();
            }
        }
        log_info!(
            log,
            "read_loop: thread exiting  (bytes_rx={}  frames_rx={})",
            counters.bytes_rx.load(Relaxed),
            counters.frames_rx.load(Relaxed)
        );
    }

    /// False if the port is broken.
    fn read(&mut self) -> bool {
        let Some(port) = &self.port else {
            return true;
        };
        let (bridge, log) = (&self.bridge, &*self.bridge.node);
        let mut chunk = [0; 256];
        let n = match port.read(&mut chunk) {
            Ok(0) | Err(Errno::EAGAIN | Errno::EINTR) => return true,
            Ok(n) => n,
            Err(errno) => {
                log_error!(log, "read() error: {}", describe(errno));
                return false;
            }
        };
        let before = bridge.counters.bytes_rx.fetch_add(n as u64, Relaxed);
        let total = before + n as u64;
        if before == 0 {
            log_info!(log, "read_loop: first bytes received from MCB! ({n} B)");
        } else if before / 1024 != total / 1024 {
            log_debug!(
                log,
                "read_loop: {total} bytes total rx (latest chunk {n} B)"
            );
        }
        bridge.counters.silent_polls.store(0, Relaxed);
        self.decoder.push(&chunk[..n], bridge.now());
        true
    }

    fn decode(&mut self) {
        let Self {
            bridge, decoder, ..
        } = self;
        let log = &*bridge.node;
        while let Some(event) = decoder.next_event() {
            match event {
                Event::Frame(frame) => bridge.receive(&frame),
                Event::SkippedByte(byte) => log_debug!(
                    log,
                    "process_rx_buffer: skipping byte 0x{byte:02x} (not FRAME_HEAD 0xA5)"
                ),
                Event::BadCrc8 { header, expected } => {
                    count(&bridge.counters.crc8_errors);
                    log_warn!(
                        log.throttle(SLOW_THROTTLE),
                        "CRC8 mismatch (seq={}, got=0x{:02x} expected=0x{expected:02x}) — dropping \
                         byte",
                        header.seq,
                        header.crc8
                    );
                }
                Event::BadCrc16 {
                    header,
                    received,
                    expected,
                } => {
                    count(&bridge.counters.crc16_errors);
                    log_warn!(
                        log.throttle(SLOW_THROTTLE),
                        "CRC16 mismatch (seq={}, msgType={}, dataLen={}, got=0x{received:04x} \
                         expected=0x{expected:04x}) — dropping byte",
                        header.seq,
                        header.msg_type,
                        header.length
                    );
                }
            }
        }
        if let Some((have, need)) = decoder.partial() {
            log_debug!(
                log,
                "process_rx_buffer: partial frame (have {have} B, need {need} B) — waiting"
            );
        }
    }

    fn close(&mut self) {
        lock(&self.bridge.tx).port = None;
        if let Some(port) = self.port.take() {
            discard(&port);
        }
    }

    /// Reopens a dead or lost port. True if it tried.
    fn service_tx(&mut self) -> bool {
        // Coordinated simulation drains the PTY only at its own steps.
        if self.bridge.coordinator.is_some() {
            return false;
        }
        let now = self.bridge.steady();
        if now < self.next_tx_check {
            return false;
        }
        self.next_tx_check = now + TX_CHECK_PERIOD;

        let bridge = Arc::clone(&self.bridge);
        let (log, counters) = (&*bridge.node, &bridge.counters);
        let mut tx = lock(&bridge.tx);
        if let Some(port) = &self.port {
            let pending = port.queued().ok();
            let reopen = tx.watchdog.poll(pending.map(i64::from), now);
            let dead = tx.watchdog.dead();
            if bridge.tx_dead.swap(dead, Relaxed) && !dead {
                log_info!(log, "UART TX is accepting and draining bytes again");
            }
            if !reopen {
                return false;
            }
            let stalled = tx.watchdog.stalled() as f64 * 1e-9;
            tx.port = None;
            drop(tx);
            log_error!(
                log,
                "UART TX dead on '{}': no byte drained for {stalled:.1} s (queued={} B, short \
                 writes={}, reopen attempts={}); reopening the port",
                bridge.device,
                pending.unwrap_or(-1),
                counters.tx_short_writes.load(Relaxed),
                counters.tx_reopens.load(Relaxed)
            );
            discard(port);
            self.port = None;
        } else {
            if !tx.watchdog.retry_due(now) {
                return false;
            }
            drop(tx);
        }

        self.port = match SerialPort::open(&bridge.device) {
            Ok(port) => configure(&bridge.node, &port, bridge.baudrate).then(|| Arc::new(port)),
            Err(errno) => {
                log_error!(
                    log,
                    "Reopening '{}' failed: {}",
                    bridge.device,
                    describe(errno)
                );
                None
            }
        };
        let attempts = count(&counters.tx_reopens);
        let mut tx = lock(&bridge.tx);
        tx.port = self.port.clone();
        tx.watchdog.on_reopen(bridge.steady());
        drop(tx);
        if self.port.is_some() {
            log_warn!(
                log,
                "Serial port '{}' reopened (attempt {attempts})",
                bridge.device
            );
        }
        true
    }
}

/// Without this, closing waits up to 30 s for stuck output to drain.
fn discard(port: &SerialPort) {
    // A hung-up port has nothing left to flush.
    let _ = port.flush(FlushArg::TCOFLUSH);
}

/// Lockstep simulation only: when each decision was handled.
struct TxAcks {
    nav_goal: Publisher<Header>,
    cv_target: Publisher<Header>,
    target_state: Publisher<Header>,
    relocalize: Publisher<Header>,
    ping: Publisher<Header>,
}

/// The subscription and timer callbacks' state.
struct Callbacks {
    bridge: Arc<Bridge>,
    acks: Option<TxAcks>,
    queue: Option<(TxQueue, Publisher<Header>)>,
    diagnostics: Diagnostics,
    clock_publishers: usize,
    announce_ready: bool,
}

macro_rules! failed_to_send {
    ($bridge:expr, $name:literal) => {
        log_error!(
            (&*$bridge.node)
                .throttle(THROTTLE)
                .throttle_clock(ThrottleClock::Clock(&$bridge.clock)),
            concat!("Failed to send ", $name)
        )
    };
}

impl Callbacks {
    /// With a queue, true means queued.
    fn send(&mut self, item: Outgoing) -> bool {
        match &mut self.queue {
            Some((queue, _)) => {
                queue.push(item);
                true
            }
            None => self.bridge.emit(&item, None),
        }
    }

    fn ack(&self, pick: impl Fn(&TxAcks) -> &Publisher<Header>, stamp: Option<Stamp>) {
        if let Some(acks) = &self.acks {
            let header = Header {
                stamp: stamp.unwrap_or_else(|| node::stamp(self.bridge.now())),
                ..Default::default()
            };
            node::publish(&self.bridge.node, pick(acks), header);
        }
    }

    fn on_flush(&mut self, flush: Header) {
        let Some((queue, flushed)) = &mut self.queue else {
            return;
        };
        let at = node::nanoseconds(&flush.stamp);
        for item in queue.take_sorted() {
            self.bridge.emit(&item, Some(at));
        }
        node::publish(&self.bridge.node, flushed, flush);
    }

    fn on_nav_goal(&mut self, m: PointStamped) {
        let payload = pack_point(m.point.x, m.point.y);
        let sent = self.send(Outgoing::new(MsgType::NavGoal, &payload));
        self.ack(|acks| &acks.nav_goal, Some(m.header.stamp));
        if sent {
            count(&self.bridge.counters.nav_goal_tx);
        } else {
            failed_to_send!(self.bridge, "NAV_GOAL");
        }
    }

    fn on_cv_target(&mut self, m: CVTarget) {
        let sent = self.send(Outgoing {
            decision: Some(m.header.stamp.clone()),
            ..Outgoing::new(MsgType::CvTarget, &pack_cv_target(&m))
        });
        self.ack(|acks| &acks.cv_target, Some(m.header.stamp));
        if sent {
            count(&self.bridge.counters.cv_target_tx);
        } else {
            failed_to_send!(self.bridge, "CV_TARGET");
        }
    }

    fn on_target_state(&mut self, m: TargetState) {
        let sent = self.send(Outgoing {
            decision: Some(m.header.stamp.clone()),
            detection: Some(m.detection_stamp.clone()),
            ..Outgoing::new(MsgType::TargetState, &pack_target_state(&m))
        });
        self.ack(|acks| &acks.target_state, Some(m.header.stamp));
        if sent {
            count(&self.bridge.counters.target_state_tx);
        } else {
            failed_to_send!(self.bridge, "TARGET_STATE");
        }
    }

    fn on_relocalize(&mut self, m: PointStamped) {
        let (x, y) = (m.point.x, m.point.y);
        let sent = self.send(Outgoing::new(MsgType::Relocalize, &pack_point(x, y)));
        self.ack(|acks| &acks.relocalize, None);
        if !sent {
            failed_to_send!(self.bridge, "RELOCALIZE");
            return;
        }
        let total = count(&self.bridge.counters.relocalize_tx);
        let aim = match *lock(&self.bridge.last_pose) {
            Some((x, y)) => format!(" (last received): x={x:.3} y={y:.3}"),
            None => ": N/A (no ~/pose received yet)".into(),
        };
        log_info!(
            &*self.bridge.node,
            "[relocalize TX #{total}] raw aim pose{aim}  ->  navigation fix: x={x:.3} y={y:.3}"
        );
    }

    fn on_ping(&mut self, m: Ping) {
        let number = m.number;
        let sent = self.send(Outgoing::new(MsgType::Ping, &[number]));
        self.ack(|acks| &acks.ping, None);
        if !sent {
            failed_to_send!(self.bridge, "PING");
            return;
        }
        count(&self.bridge.counters.ping_tx);
        if self.bridge.debug_log {
            log_info!(&*self.bridge.node, "[ping TX] 0x{number:02x} ({number})");
        }
    }

    fn on_metadata(&mut self, m: SimFrameMetadata) {
        if let Some(coordinator) = &self.bridge.coordinator {
            let mut lockstep = lock(&coordinator.lockstep);
            let added = lockstep.add_metadata(m, Instant::now());
            self.bridge.advance(coordinator, &mut lockstep, added);
        }
    }

    fn on_clock(&mut self, m: ClockMessage) {
        let Some(coordinator) = &self.bridge.coordinator else {
            return;
        };
        let mut lockstep = lock(&coordinator.lockstep);
        if lockstep.failed() {
            return;
        }
        let set = lockstep.set_clock(&m.clock);
        if set.is_ok() {
            let now = node::nanoseconds(&m.clock);
            coordinator.clock.store(now, Relaxed);
            let header = Header {
                stamp: m.clock,
                ..Default::default()
            };
            node::publish(&self.bridge.node, &coordinator.observed, header.clone());
            if !lockstep.at_zero() {
                node::publish(&self.bridge.node, &coordinator.ready, header);
            }
        }
        self.bridge.advance(coordinator, &mut lockstep, set);
    }

    fn on_coordination_tick(&mut self, clock_topic: &str) {
        let Some(coordinator) = &self.bridge.coordinator else {
            return;
        };
        let mut lockstep = lock(&coordinator.lockstep);
        if lockstep.failed() {
            return;
        }
        if let Err(failure) = lockstep.check_timeouts(Instant::now()) {
            return self.bridge.fail(coordinator, &failure);
        }
        if !lockstep.at_zero() {
            return;
        }
        // rclrs has no matched event. The graph learns of a publisher just before the subscription
        // matches it, so report it one tick late.
        if std::mem::take(&mut self.announce_ready) {
            node::publish(&self.bridge.node, &coordinator.ready, Header::default());
        }
        let publishers = self.bridge.node.count_publishers(clock_topic).unwrap_or(0);
        if publishers != self.clock_publishers {
            self.clock_publishers = publishers;
            self.announce_ready = publishers > 0;
        }
    }

    fn log_summary(&self) {
        let (log, c) = (&*self.bridge.node, &self.bridge.counters);
        let get = |counter: &AtomicU64| counter.load(Relaxed);
        let (bytes, frames) = (get(&c.bytes_rx), get(&c.frames_rx));
        let (crc8, crc16) = (get(&c.crc8_errors), get(&c.crc16_errors));
        let (nav_goal, cv_target) = (get(&c.nav_goal_tx), get(&c.cv_target_tx));
        let (target_state, relocalize) = (get(&c.target_state_tx), get(&c.relocalize_tx));
        let ping = get(&c.ping_tx);
        if bytes == 0 && frames == 0 {
            log_warn!(
                log,
                "── DIAG ─────────────────────────────────────────────────\n  \
                 ⚠  NO BYTES RECEIVED YET from MCB!\n     \
                 Check: cable connected? MCB powered? baud rate matches?\n     \
                 silent_polls={}  (each poll_ms timeout = no data arriving)\n  \
                 RX  bytes=0  frames=0  crc8_err=0  crc16_err=0\n  \
                 PUB pose=0  ref_sys=0  ping=0  debug=0\n  \
                 TX  nav_goal={nav_goal}  cv_target={cv_target}  target_state={target_state}  \
                 relocalize={relocalize}\n      \
                 ping={ping}\n\
                 ─────────────────────────────────────────────────────────",
                get(&c.silent_polls)
            );
        } else if frames == 0 {
            log_warn!(
                log,
                "── DIAG ─────────────────────────────────────────────────\n  \
                 ⚠  BYTES arriving ({bytes}) but ZERO valid frames decoded!\n     \
                 Check: baud rate, frame head (0xA5), CRC settings\n     \
                 crc8_err={crc8}  crc16_err={crc16}\n  \
                 RX  bytes={bytes}  frames=0\n  \
                 PUB pose=0  ref_sys=0  ping=0  debug=0\n  \
                 TX  nav_goal={nav_goal}  cv_target={cv_target}  target_state={target_state}  \
                 relocalize={relocalize}\n      \
                 ping={ping}\n\
                 ─────────────────────────────────────────────────────────"
            );
        } else {
            log_info!(
                log,
                "── DIAG ─────────────────────────────────────────────────\n  \
                 ✓ RX  bytes={bytes}  frames={frames}  crc8_err={crc8}  crc16_err={crc16}\n  \
                 ✓ PUB pose={}  ref_sys={}  ping={}  debug={}\n    \
                 TX  nav_goal={nav_goal}  cv_target={cv_target}  target_state={target_state}  \
                 relocalize={relocalize}\n        \
                 ping={ping}\n\
                 ─────────────────────────────────────────────────────────",
                get(&c.pose_pub),
                get(&c.ref_sys_pub),
                get(&c.ping_pub),
                get(&c.debug_pub)
            );
        }
    }
}

/// What diagnostic_updater does for a C++ node.
struct Diagnostics {
    publisher: Publisher<DiagnosticArray>,
    name: String,
    bytes: u64,
    frames: u64,
    crc_errors: u64,
}

impl Diagnostics {
    fn publish(&self, bridge: &Bridge, mut status: DiagnosticStatus) {
        status.name = self.name.clone();
        let mut message = DiagnosticArray {
            status: vec![status],
            ..Default::default()
        };
        message.header.stamp = node::stamp(bridge.now());
        node::publish(&bridge.node, &self.publisher, message);
    }

    fn update(&mut self, bridge: &Bridge) {
        let c = &bridge.counters;
        let get = |counter: &AtomicU64| counter.load(Relaxed);
        let (bytes, frames) = (get(&c.bytes_rx), get(&c.frames_rx));
        let (crc8, crc16) = (get(&c.crc8_errors), get(&c.crc16_errors));
        let failed = bridge
            .coordinator
            .as_ref()
            .is_some_and(|coordinator| lock(&coordinator.lockstep).failed());
        let (level, message) = if failed {
            (
                DiagnosticStatus::ERROR,
                "Simulation frame coordination failed",
            )
        } else if bytes == self.bytes {
            (DiagnosticStatus::ERROR, "No bytes received in interval")
        } else if frames == self.frames {
            (
                DiagnosticStatus::ERROR,
                "Bytes received but no valid frames in interval",
            )
        } else if bridge.tx_dead.load(Relaxed) {
            (DiagnosticStatus::ERROR, "UART TX not draining")
        } else if crc8 + crc16 > self.crc_errors {
            (DiagnosticStatus::WARN, "CRC failures increased in interval")
        } else {
            (DiagnosticStatus::OK, "Serial frames arriving")
        };
        (self.bytes, self.frames, self.crc_errors) = (bytes, frames, crc8 + crc16);
        let values = [
            ("bytes_rx", bytes),
            ("frames_rx", frames),
            ("crc8_errors", crc8),
            ("crc16_errors", crc16),
            ("debug_msgs_pub", get(&c.debug_pub)),
            ("pose_msgs_pub", get(&c.pose_pub)),
            ("ref_sys_msgs_pub", get(&c.ref_sys_pub)),
            ("ping_msgs_pub", get(&c.ping_pub)),
            ("nav_goal_msgs_tx", get(&c.nav_goal_tx)),
            ("cv_target_msgs_tx", get(&c.cv_target_tx)),
            ("target_state_msgs_tx", get(&c.target_state_tx)),
            ("relocalize_msgs_tx", get(&c.relocalize_tx)),
            ("ping_msgs_tx", get(&c.ping_tx)),
            ("tx_short_writes", get(&c.tx_short_writes)),
            ("tx_reopens", get(&c.tx_reopens)),
            ("silent_polls", get(&c.silent_polls)),
        ];
        let values = values.map(|(key, value)| KeyValue {
            key: key.into(),
            value: value.to_string(),
        });
        let status = DiagnosticStatus {
            level,
            message: message.into(),
            hardware_id: bridge.device.clone(),
            values: values.into(),
            ..Default::default()
        };
        self.publish(bridge, status);
    }
}

fn open_port(node: &Node, device: &str, baudrate: i64) -> Result<SerialPort> {
    let metadata = std::fs::metadata(device).map_err(|error| {
        let reason = error
            .raw_os_error()
            .map_or_else(|| error.to_string(), |e| describe(Errno::from_raw(e)));
        log_fatal!(
            &**node,
            "Device '{device}' does not exist or cannot be stat'd: {reason}"
        );
        format!("Serial device not found: {device}")
    })?;
    if !metadata.file_type().is_char_device() {
        log_fatal!(
            &**node,
            "Path '{device}' exists but is NOT a character device (mode=0{:o})",
            metadata.mode()
        );
        return Err(format!("Not a character device: {device}").into());
    }
    match access(device, AccessFlags::R_OK | AccessFlags::W_OK) {
        Ok(()) => log_info!(&**node, "Device '{device}' exists and is readable/writable"),
        Err(errno) => log_warn!(
            &**node,
            "Permission check on '{device}' failed: {}  (try: sudo chmod a+rw {device}  OR  sudo \
             usermod -aG dialout $USER)",
            describe(errno)
        ),
    }
    let port = SerialPort::open(device).map_err(|errno| {
        format!(
            "DjiSerialBridge: failed to open {device}: {}",
            describe(errno)
        )
    })?;
    log_info!(
        &**node,
        "Serial port '{device}' opened (fd={})",
        port.raw_fd()
    );
    if !configure(node, &port, baudrate as i32) {
        return Err(format!("DjiSerialBridge: failed to configure serial port {device}").into());
    }
    log_info!(
        &**node,
        "Serial port configured: {baudrate} baud, 8N1, no flow control, raw mode"
    );
    Ok(port)
}

fn run() -> Result {
    let executor = Context::default_from_env()?.create_basic_executor();
    let node = node::create(&executor, "dji_serial_bridge")?;
    let int = |name, default: i64| node::param(&node, name, default);
    let flag = |name, default| node::param(&node, name, default);

    let device = node::string_param(&node, "device", "/dev/ttyTHS1")?;
    let baudrate = int("baudrate", 115_200)?;
    let poll_ms = int("read_poll_ms", 10)? as i32;
    let enforce_crc = flag("enforce_crc", true)?;
    let diag_s = int("diag_interval_s", 5)?;
    let debug_log = flag("debug_log", true)?;
    let coordinated = flag("sim_frame_metadata", false)?;
    let timeout_ms = int("sim_frame_timeout_ms", 1000)? as i32;
    let tx_queue = flag("sim_tx_queue", false)?;
    let clock = node.get_clock();
    let simulated_time = matches!(clock.clock_type(), ClockType::RosTime);
    if coordinated && (!simulated_time || !enforce_crc || timeout_ms <= 0) {
        return Err("sim_frame_metadata requires use_sim_time, CRC and positive timeout".into());
    }
    let diag_period =
        u64::try_from(diag_s).map_err(|_| "diag_interval_s must be nonnegative (0 disables)")?;
    // 8N1: 10 wire bits per byte.
    let byte_wire = 10 * 1_000_000_000 / baudrate.max(1);

    let port = Arc::new(open_port(&node, &device, baudrate)?);

    let pose = node.create_publisher("~/pose".sensor_data_qos())?;
    let ref_sys = node.create_publisher("~/ref_sys".sensor_data_qos())?;
    let debug = node.create_publisher("~/debug".sensor_data_qos())?;
    let ping = node.create_publisher("~/ping_from_mcb".keep_last(10))?;
    log_info!(
        &*node,
        "Publishers ready:  ~/pose  ~/ref_sys  ~/ping_from_mcb  ~/debug"
    );

    let header_publisher = |topic: &str| node.create_publisher::<Header>(topic.keep_last(100));
    let (mut coordinator, mut acks, mut queue) = (None, None, None);
    if coordinated {
        let latched = |topic: &str| {
            node.create_publisher::<Header>(topic.keep_last(1).reliable().transient_local())
        };
        coordinator = Some(Coordinator {
            lockstep: Mutex::new(Lockstep::new(Duration::from_millis(timeout_ms as u64))),
            clock: AtomicI64::new(0),
            ack: node.create_publisher("~/sim_frame_ack".keep_last(32))?,
            ready: latched("~/sim_clock_ready")?,
            observed: latched("~/sim_clock_observed")?,
        });
        acks = Some(TxAcks {
            nav_goal: header_publisher("~/tx_ack/nav_goal")?,
            cv_target: header_publisher("~/tx_ack/cv_target")?,
            target_state: header_publisher("~/tx_ack/target_state")?,
            relocalize: header_publisher("~/tx_ack/relocalize")?,
            ping: header_publisher("~/tx_ack/ping")?,
        });
        if tx_queue {
            queue = Some((TxQueue::default(), header_publisher("~/sim_tx_flushed")?));
        }
    }
    let queued = queue.is_some();

    let bridge = Arc::new(Bridge {
        node: Arc::clone(&node),
        clock,
        started: Instant::now(),
        device: device.clone(),
        baudrate: baudrate as i32,
        byte_wire,
        debug_log,
        running: AtomicBool::new(true),
        counters: Counters::default(),
        tx: Mutex::new(Transmitter::new(Arc::clone(&port), coordinated, byte_wire)),
        tx_dead: AtomicBool::new(false),
        last_odom_status: AtomicU8::new(0),
        last_pose: Mutex::new(None),
        coordinator,
        pose,
        ref_sys,
        debug,
        ping,
    });

    let period = node::param(&node, "diagnostic_updater.period", 1.0)?;
    let period = Duration::try_from_secs_f64(period)
        .map_err(|error| format!("diagnostic_updater.period: {error}"))?;
    let node_name = match flag("diagnostic_updater.use_fqn", false)? {
        true => node.fully_qualified_name(),
        false => node.name(),
    };
    let diagnostics = Diagnostics {
        publisher: node.create_publisher("/diagnostics".keep_last(1))?,
        name: format!("{node_name}: Serial link"),
        bytes: 0,
        frames: 0,
        crc_errors: 0,
    };
    let starting = DiagnosticStatus {
        message: "Node starting up".into(),
        ..Default::default()
    };
    diagnostics.publish(&bridge, starting);

    let worker = node.create_worker(Callbacks {
        bridge: Arc::clone(&bridge),
        acks,
        queue,
        diagnostics,
        clock_publishers: 0,
        announce_ready: false,
    });
    let _coordination = if coordinated {
        let clock = worker.create_subscription(
            "/clock".keep_last(1).best_effort(),
            |s: &mut Callbacks, m: ClockMessage| s.on_clock(m),
        )?;
        // The graph knows topics by their remapped name.
        let clock_topic = clock.topic_name();
        let metadata = worker.create_subscription(
            "~/sim_frame_metadata".keep_last(32),
            |s: &mut Callbacks, m: SimFrameMetadata| s.on_metadata(m),
        )?;
        let tick = worker
            .create_timer_repeating(Duration::from_millis(10), move |s: &mut Callbacks| {
                s.on_coordination_tick(&clock_topic)
            })?;
        Some((clock, metadata, tick))
    } else {
        None
    };
    let _flush = if queued {
        Some(worker.create_subscription(
            "~/sim_tx_flush".keep_last(100),
            |s: &mut Callbacks, m: Header| s.on_flush(m),
        )?)
    } else {
        None
    };
    let _nav_goal = worker.create_subscription(
        "~/nav_goal".keep_last(10),
        |s: &mut Callbacks, m: PointStamped| s.on_nav_goal(m),
    )?;
    let _cv_target = worker.create_subscription(
        "~/cv_target".sensor_data_qos(),
        |s: &mut Callbacks, m: CVTarget| s.on_cv_target(m),
    )?;
    let _target_state = worker.create_subscription(
        "~/target_state".sensor_data_qos(),
        |s: &mut Callbacks, m: TargetState| s.on_target_state(m),
    )?;
    let _relocalize = worker.create_subscription(
        "~/relocalize".keep_last(10),
        |s: &mut Callbacks, m: PointStamped| s.on_relocalize(m),
    )?;
    let _ping = worker.create_subscription(
        "~/ping_to_mcb".keep_last(10),
        |s: &mut Callbacks, m: Ping| s.on_ping(m),
    )?;
    log_info!(
        &*node,
        "Subscribers ready: ~/nav_goal  ~/cv_target  ~/target_state  ~/relocalize  ~/ping_to_mcb"
    );

    let _summary = if diag_period > 0 {
        let timer = worker
            .create_timer_repeating(Duration::from_secs(diag_period), |s: &mut Callbacks| {
                s.log_summary()
            })?;
        log_info!(&*node, "Diagnostic summary every {diag_s} s");
        Some(timer)
    } else {
        log_info!(&*node, "Diagnostic summary disabled");
        None
    };
    let _diagnostics = worker.create_timer_repeating(period.node_time(), |s: &mut Callbacks| {
        s.diagnostics.update(&s.bridge);
    })?;

    let reader = Reader {
        bridge: Arc::clone(&bridge),
        port: Some(port),
        decoder: Decoder::new(enforce_crc, bridge.byte_wire),
        poll_ms,
        next_tx_check: 0,
    };
    let reader = thread::Builder::new()
        .name("serial_read".into())
        .spawn(move || reader.run())?;
    log_info!(
        &*node,
        "═══════════════════════════════════════════════════════════\n  \
         MCB serial bridge READY\n  \
         device={device}  baud={baudrate}  enforce_crc={enforce_crc}  poll_ms={poll_ms}\n\
         ═══════════════════════════════════════════════════════════"
    );

    let result = node::spin(executor);
    bridge.running.store(false, Relaxed);
    if reader.join().is_err() {
        return Err("the read thread panicked".into());
    }
    result
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            log_fatal!("dji_serial_bridge", "Bridge failed: {error}");
            ExitCode::FAILURE
        }
    }
}
