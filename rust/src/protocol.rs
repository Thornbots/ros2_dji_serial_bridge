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
//! The MCB link's frames and payloads, mirrored by hand in the firmware's JetsonSubsystem.hpp.
//! Layouts: UART_PROTOCOL.md.

use std::f64::consts::PI;

use ros_env::dji_serial_bridge::msg::{CVTarget, TargetState};

use crate::crc::{crc16, crc8};

pub const FRAME_HEAD: u8 = 0xa5;
pub const HEADER_LEN: usize = 7;
pub const CRC8_COVERAGE: usize = 4;
pub const CRC16_LEN: usize = 2;
pub const DEBUG_MAX_PAYLOAD: usize = 128;
pub const MAX_FRAME: usize = HEADER_LEN + DEBUG_MAX_PAYLOAD + CRC16_LEN;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u16)]
pub enum MsgType {
    NavGoal = 0,
    CvTarget = 1,
    Pose = 2,
    RefSys = 3,
    Relocalize = 4,
    Ping = 5,
    Debug = 6,
    TargetState = 7,
}

impl MsgType {
    pub fn from_wire(id: u16) -> Option<Self> {
        Some(match id {
            0 => Self::NavGoal,
            1 => Self::CvTarget,
            2 => Self::Pose,
            3 => Self::RefSys,
            4 => Self::Relocalize,
            5 => Self::Ping,
            6 => Self::Debug,
            7 => Self::TargetState,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub length: u16,
    pub seq: u8,
    pub crc8: u8,
    pub msg_type: u16,
}

impl Header {
    /// None when `frame` is shorter than a header.
    pub fn read(frame: &[u8]) -> Option<Self> {
        let &[_, l0, l1, seq, crc8, t0, t1, ..] = frame else {
            return None;
        };
        Some(Self {
            length: u16::from_le_bytes([l0, l1]),
            seq,
            crc8,
            msg_type: u16::from_le_bytes([t0, t1]),
        })
    }
}

/// A complete frame, checksums included.
pub fn frame(msg_type: MsgType, seq: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(HEADER_LEN + payload.len() + CRC16_LEN);
    frame.push(FRAME_HEAD);
    frame.extend((payload.len() as u16).to_le_bytes());
    frame.push(seq);
    frame.push(crc8(&frame));
    frame.extend((msg_type as u16).to_le_bytes());
    frame.extend(payload);
    frame.extend(crc16(&frame).to_le_bytes());
    frame
}

/// NAV_GOAL and RELOCALIZE.
pub fn pack_point(x: f64, y: f64) -> [u8; 8] {
    let mut out = [0; 8];
    put_floats(&mut out, &[x as f32, y as f32]);
    out
}

pub fn pack_cv_target(m: &CVTarget) -> [u8; 13] {
    let mut out = [0; 13];
    put_floats(&mut out, &[m.x, m.y, m.z]);
    out[12] = (u8::from(m.type_c_based_patrol) << 1) | (u8::from(m.turn_to_hit) << 2);
    out
}

pub const TARGET_STATE_LEN: usize = 80;
const TARGET_STATE_AGES: usize = 72;
const TARGET_STATE_FLAGS: usize = 79;
const CLEAR: u8 = 0x04;

/// Both ages stay 0 until `set_target_state_ages`.
pub fn pack_target_state(m: &TargetState) -> [u8; TARGET_STATE_LEN] {
    let mut out = [0; TARGET_STATE_LEN];
    let (c, v, a, p) = (&m.center, &m.velocity, &m.acceleration, &m.panel);
    put_floats(
        &mut out,
        &[
            c.x as f32,
            c.y as f32,
            c.z as f32,
            v.x as f32,
            v.y as f32,
            v.z as f32,
            a.x as f32,
            a.y as f32,
            a.z as f32,
            wrap_yaw(f64::from(m.yaw)),
            m.yaw_rate,
            m.radius[0],
            m.radius[1],
            m.z_offset[0],
            m.z_offset[1],
            p.x as f32,
            p.y as f32,
            p.z as f32,
        ],
    );
    out[76..78].copy_from_slice(&(m.robot_track_id as u16).to_le_bytes());
    out[78] = confidence_to_u8(f64::from(m.confidence));
    out[TARGET_STATE_FLAGS] =
        u8::from(m.valid) | (u8::from(m.type_c_based_patrol) << 1) | (u8::from(m.clear) * CLEAR);
    out
}

pub fn is_clear(target_state: &[u8]) -> bool {
    target_state
        .get(TARGET_STATE_FLAGS)
        .is_some_and(|flags| flags & CLEAR != 0)
}

/// Writes the ages, ms, into a complete TARGET_STATE frame and reseals it.
pub fn set_target_state_ages(frame: &mut [u8], state: u16, detection: u16) {
    let at = HEADER_LEN + TARGET_STATE_AGES;
    frame[at..at + 2].copy_from_slice(&state.to_le_bytes());
    frame[at + 2..at + 4].copy_from_slice(&detection.to_le_bytes());
    let end = frame.len() - CRC16_LEN;
    let crc = crc16(&frame[..end]);
    frame[end..].copy_from_slice(&crc.to_le_bytes());
}

fn put_floats(out: &mut [u8], values: &[f32]) {
    for (slot, value) in out.chunks_exact_mut(4).zip(values) {
        slot.copy_from_slice(&value.to_le_bytes());
    }
}

/// Wraps to [-pi, pi) as an f32: an f64 just below pi must not round up to f32 pi.
pub fn wrap_yaw(yaw: f64) -> f32 {
    if !yaw.is_finite() {
        return yaw as f32;
    }
    let mut wrapped = (yaw + PI) % (2.0 * PI);
    if wrapped < 0.0 {
        wrapped += 2.0 * PI;
    }
    let wrapped = (wrapped - PI) as f32;
    if wrapped >= PI as f32 {
        -(PI as f32)
    } else {
        wrapped
    }
}

pub fn confidence_to_u8(confidence: f64) -> u8 {
    // Saturates, and NaN gives 0.
    (confidence * 255.0).round() as u8
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub vel_x: f32,
    pub vel_y: f32,
    pub head_pitch: f32,
    pub head_yaw: f32,
    pub odom_status: u8,
}

impl Pose {
    pub const LEN: usize = 25;

    pub fn read(payload: &[u8]) -> Option<Self> {
        if payload.len() != Self::LEN {
            return None;
        }
        let float = |i: usize| float_at(payload, 4 * i);
        Some(Self {
            x: float(0),
            y: float(1),
            vel_x: float(2),
            vel_y: float(3),
            head_pitch: float(4),
            head_yaw: float(5),
            odom_status: payload[24],
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RefSys {
    pub game_stage: u8,
    pub stage_time_remaining: u16,
    pub robot_hp: u16,
    pub robot_id: u8,
    pub delta_angle_got_hit_in: f32,
    /// Bit 7 first: blue team, healing, reload zone, centre zone, team holds centre, opponent
    /// holds centre, chassis power, gimbal power.
    pub flags: [bool; 8],
}

impl RefSys {
    pub const LEN: usize = 11;

    pub fn read(payload: &[u8]) -> Option<Self> {
        if payload.len() != Self::LEN {
            return None;
        }
        let short = |i: usize| u16::from_le_bytes([payload[i], payload[i + 1]]);
        Some(Self {
            game_stage: payload[0],
            stage_time_remaining: short(1),
            robot_hp: short(3),
            robot_id: payload[5],
            delta_angle_got_hit_in: float_at(payload, 6),
            flags: std::array::from_fn(|i| payload[10] >> (7 - i) & 1 == 1),
        })
    }
}

pub const PING_LEN: usize = 1;

fn float_at(bytes: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn yaw_wraps_to_minus_pi_up_to_pi() {
        let pi = PI as f32;
        assert_eq!(wrap_yaw(0.0), 0.0);
        assert_eq!(wrap_yaw(-PI), -pi);
        assert_eq!(wrap_yaw(PI), -pi);
        assert_eq!(wrap_yaw(PI - 1e-12), -pi);
        let near = |yaw, expected: f64, tolerance| {
            assert!((f64::from(wrap_yaw(yaw)) - expected).abs() < tolerance);
        };
        near(3.0 * PI / 2.0, -PI / 2.0, 1e-6);
        near(-3.0 * PI / 2.0, PI / 2.0, 1e-6);
        near(20.0 * PI + 0.5, 0.5, 1e-5);
        near(-20.0 * PI - 0.5, -0.5, 1e-5);
        assert!((-pi..pi).contains(&wrap_yaw(10.0)));
    }

    #[test]
    fn confidence_rounds_and_saturates() {
        for (confidence, byte) in [
            (-1.0, 0),
            (0.0, 0),
            (f64::NAN, 0),
            (0.5, 128),
            (0.2, 51),
            (1.0, 255),
            (7.0, 255),
        ] {
            assert_eq!(confidence_to_u8(confidence), byte, "{confidence}");
        }
    }

    #[test]
    fn inbound_payloads_need_their_exact_size() {
        assert_eq!(MAX_FRAME, 137);
        let mut payload = [0; 26];
        payload[..4].copy_from_slice(&1.5f32.to_le_bytes());
        payload[20..24].copy_from_slice(&(-2.5f32).to_le_bytes());
        payload[24] = 3;
        let pose = Pose::read(&payload[..25]).unwrap();
        assert_eq!((pose.x, pose.head_yaw, pose.odom_status), (1.5, -2.5, 3));
        assert!(Pose::read(&payload[..24]).is_none() && Pose::read(&payload).is_none());

        let mut payload = [2, 0x34, 0x12, 0x78, 0x56, 9, 0, 0, 0, 0, 0b1000_0001];
        payload[6..10].copy_from_slice(&123f32.to_le_bytes());
        let status = RefSys::read(&payload).unwrap();
        assert_eq!((status.game_stage, status.robot_id), (2, 9));
        assert_eq!(status.stage_time_remaining, 0x1234);
        assert_eq!(status.robot_hp, 0x5678);
        assert_eq!(status.delta_angle_got_hit_in, 123.0);
        assert!(status.flags[0] && status.flags[7]);
        assert!(!status.flags[1..7].contains(&true));
        assert!(RefSys::read(&payload[..10]).is_none());
    }
}
