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
//! Finds frames in the received bytes.

use crate::crc::{crc16, crc8};
use crate::protocol::{
    Header, CRC16_LEN, CRC8_COVERAGE, DEBUG_MAX_PAYLOAD, FRAME_HEAD, HEADER_LEN,
};

pub struct Decoder {
    enforce_crc: bool,
    /// ns
    byte_wire: i64,
    bytes: Vec<u8>,
    /// ns, the latest each byte can have arrived.
    arrived: Vec<i64>,
    /// Bytes before this are used up.
    start: usize,
}

#[derive(Debug, PartialEq)]
pub enum Event<'a> {
    Frame(Frame<'a>),
    SkippedByte(u8),
    BadCrc8 {
        header: Header,
        expected: u8,
    },
    BadCrc16 {
        header: Header,
        received: u16,
        expected: u16,
    },
}

#[derive(Debug, PartialEq)]
pub struct Frame<'a> {
    pub header: Header,
    /// The whole frame.
    pub bytes: &'a [u8],
    /// ns, when the MCB started sending; negative if that precedes clock zero.
    pub send_start: i64,
}

impl<'a> Frame<'a> {
    pub fn payload(&self) -> &'a [u8] {
        &self.bytes[HEADER_LEN..self.bytes.len() - CRC16_LEN]
    }
}

impl Decoder {
    pub fn new(enforce_crc: bool, byte_wire: i64) -> Self {
        Self {
            enforce_crc,
            byte_wire,
            bytes: Vec::with_capacity(512),
            arrived: Vec::with_capacity(512),
            start: 0,
        }
    }

    pub fn clear(&mut self) {
        self.bytes.clear();
        self.arrived.clear();
        self.start = 0;
    }

    /// Adds one read that returned at `now`, ns.
    pub fn push(&mut self, bytes: &[u8], now: i64) {
        self.bytes.drain(..self.start);
        self.arrived.drain(..self.start);
        self.start = 0;
        self.bytes.extend(bytes);
        // The bytes behind this one crossed the wire after it did.
        let behind = (0..bytes.len() as i64).rev();
        self.arrived
            .extend(behind.map(|behind| now - behind * self.byte_wire));
    }

    /// None when it needs more bytes.
    pub fn next_event(&mut self) -> Option<Event<'_>> {
        loop {
            let rest = &self.bytes[self.start..];
            if rest.len() < HEADER_LEN + CRC16_LEN {
                return None;
            }
            if rest[0] != FRAME_HEAD {
                self.start += 1;
                return Some(Event::SkippedByte(rest[0]));
            }
            let header = Header::read(rest)?;
            let expected = crc8(&rest[..CRC8_COVERAGE]);
            if expected != header.crc8 && self.enforce_crc {
                self.start += 1;
                return Some(Event::BadCrc8 { header, expected });
            }
            // A longer length is a false head that passed CRC8; waiting for it would silence the link.
            if usize::from(header.length) > DEBUG_MAX_PAYLOAD {
                self.start += 1;
                continue;
            }
            let end = HEADER_LEN + usize::from(header.length);
            let total = end + CRC16_LEN;
            if rest.len() < total {
                return None;
            }
            let received = u16::from_le_bytes([rest[end], rest[end + 1]]);
            let expected = crc16(&rest[..end]);
            if received != expected && self.enforce_crc {
                self.start += 1;
                return Some(Event::BadCrc16 {
                    header,
                    received,
                    expected,
                });
            }
            let first = self.start;
            self.start += total;
            return Some(Event::Frame(Frame {
                header,
                bytes: &self.bytes[first..self.start],
                send_start: self.arrived[self.start - 1] - total as i64 * self.byte_wire,
            }));
        }
    }

    /// Bytes held and needed, once `next_event` stopped inside a frame.
    pub fn partial(&self) -> Option<(usize, usize)> {
        let rest = &self.bytes[self.start..];
        if rest.len() < HEADER_LEN + CRC16_LEN {
            return None;
        }
        let length = Header::read(rest)?.length;
        Some((rest.len(), HEADER_LEN + usize::from(length) + CRC16_LEN))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{frame, MsgType, Pose};

    const BYTE_WIRE: i64 = 86_805;

    #[derive(Default)]
    struct Received {
        debug: Vec<(Vec<u8>, i64)>,
        poses: usize,
        crc16_errors: usize,
    }

    fn feed(decoder: &mut Decoder, bytes: &[u8], received: &mut Received) {
        // One byte per push gives every byte the same arrival time.
        for byte in bytes {
            decoder.push(&[*byte], 1_000_000_000);
            while let Some(event) = decoder.next_event() {
                match event {
                    Event::Frame(frame) if frame.header.msg_type == MsgType::Debug as u16 => {
                        let data = frame.payload().to_vec();
                        received.debug.push((data, frame.send_start));
                    }
                    Event::Frame(frame) if frame.header.msg_type == MsgType::Pose as u16 => {
                        received.poses += 1;
                    }
                    Event::BadCrc16 { .. } => received.crc16_errors += 1,
                    _ => {}
                }
            }
        }
    }

    #[test]
    fn debug_frames_survive_splits_false_heads_and_bad_checksums() {
        let mut decoder = Decoder::new(true, BYTE_WIRE);
        let mut received = Received::default();
        let payload = [0, 0xa5, 0xff, 0, 6];
        let bytes = frame(MsgType::Debug, 0, &payload);
        feed(&mut decoder, &bytes[..8], &mut received);
        assert!(received.debug.is_empty());
        feed(&mut decoder, &bytes[8..], &mut received);
        let sent = 1_000_000_000 - bytes.len() as i64 * BYTE_WIRE;
        assert_eq!(received.debug, [(payload.to_vec(), sent)]);

        feed(&mut decoder, &frame(MsgType::Debug, 0, &[]), &mut received);
        assert!(received.debug[1].0.is_empty());
        let maximum = [0x81; DEBUG_MAX_PAYLOAD];
        feed(
            &mut decoder,
            &frame(MsgType::Debug, 0, &maximum),
            &mut received,
        );
        assert_eq!(received.debug[2].0, maximum);
        assert_eq!(received.debug.len(), 3);
        let too_long = [0x81; DEBUG_MAX_PAYLOAD + 1];
        feed(
            &mut decoder,
            &frame(MsgType::Debug, 0, &too_long),
            &mut received,
        );
        assert_eq!(received.debug.len(), 3);

        let mut oversized = frame(MsgType::Debug, 0, &[]);
        oversized[1..3].fill(0xff);
        oversized[4] = crc8(&oversized[..CRC8_COVERAGE]);
        feed(&mut decoder, &oversized, &mut received);
        feed(&mut decoder, &bytes, &mut received);
        assert_eq!(received.debug.len(), 4);

        let mut bad = bytes.clone();
        *bad.last_mut().unwrap() ^= 1;
        feed(&mut decoder, &bad, &mut received);
        feed(
            &mut decoder,
            &frame(MsgType::Pose, 0, &[0; Pose::LEN]),
            &mut received,
        );
        assert_eq!(received.debug.len(), 4);
        assert_eq!(received.crc16_errors, 1);
        assert_eq!(received.poses, 1);
    }

    #[test]
    fn frames_in_one_read_start_a_frame_apart() {
        let mut decoder = Decoder::new(true, BYTE_WIRE);
        let ping = frame(MsgType::Ping, 0, &[1]);
        decoder.push(&[ping.clone(), ping.clone()].concat(), 1_000_000_000);
        let mut starts = Vec::new();
        while let Some(Event::Frame(frame)) = decoder.next_event() {
            starts.push(frame.send_start);
        }
        let wire = ping.len() as i64 * BYTE_WIRE;
        assert_eq!(starts, [1_000_000_000 - 2 * wire, 1_000_000_000 - wire]);
    }

    #[test]
    fn reports_a_partial_frame() {
        let mut decoder = Decoder::new(true, BYTE_WIRE);
        decoder.push(&frame(MsgType::Debug, 0, &[0; 20])[..12], 0);
        assert!(decoder.next_event().is_none());
        assert_eq!(decoder.partial(), Some((12, 29)));
    }
}
