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
//! `serial_debug`'s own frame parser, which prints what it finds.

use std::io::{self, Write};

use crate::crc::{crc8, CRC16};
use crate::protocol::{Header, CRC16_LEN, CRC8_COVERAGE, FRAME_HEAD, HEADER_LEN};

const MAX_LENGTH: usize = 4096;

/// Not the DJI CRC16, on purpose: see README.md#constraints.
fn crc16(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, byte| {
        (crc >> 8) ^ CRC16[usize::from((crc as u8 ^ byte) & 15)]
    })
}

pub fn hex(bytes: &[u8], separator: &str) -> String {
    let digits: Vec<String> = bytes.iter().map(|byte| format!("{byte:02x}")).collect();
    digits.join(separator)
}

/// A RELOCALIZE to (5, 3).
pub fn test_frame(sequence: u8) -> Vec<u8> {
    let mut frame = vec![FRAME_HEAD, 8, 0, sequence];
    frame.push(crc8(&frame));
    frame.extend([4, 0]);
    frame.extend(5f32.to_le_bytes());
    frame.extend(3f32.to_le_bytes());
    frame.extend(crc16(&frame).to_le_bytes());
    frame
}

#[derive(Default)]
pub struct FrameParser {
    pub frames: usize,
    pub bad_crc8: usize,
    pub bad_crc16: usize,
    pub desyncs: usize,
    buffer: Vec<u8>,
}

impl FrameParser {
    pub fn append(&mut self, bytes: &[u8], out: &mut impl Write) -> io::Result<()> {
        self.buffer.extend(bytes);
        while self.buffer.len() >= HEADER_LEN {
            let Some(sync) = self.buffer.iter().position(|byte| *byte == FRAME_HEAD) else {
                writeln!(out, "[DESYNC] discarded {} bytes", self.buffer.len())?;
                self.desyncs += 1;
                self.buffer.clear();
                return Ok(());
            };
            if sync > 0 {
                let garbage = hex(&self.buffer[..sync], " ");
                writeln!(out, "[GARBAGE] skipped {sync} bytes: {garbage}")?;
                self.desyncs += 1;
                self.buffer.drain(..sync);
            }
            let Some(header) = Header::read(&self.buffer) else {
                return Ok(());
            };
            let expected = crc8(&self.buffer[..CRC8_COVERAGE]);
            if expected != header.crc8 {
                writeln!(
                    out,
                    "[BAD CRC8] recv=0x{:02X} calc=0x{expected:02X} header={}",
                    header.crc8,
                    hex(&self.buffer[..HEADER_LEN], " ")
                )?;
                self.bad_crc8 += 1;
                self.buffer.remove(0);
                continue;
            }
            let end = HEADER_LEN + usize::from(header.length);
            let total = end + CRC16_LEN;
            if total > MAX_LENGTH {
                writeln!(out, "[BAD LENGTH] {total}")?;
                self.buffer.remove(0);
                continue;
            }
            if self.buffer.len() < total {
                return Ok(());
            }
            let received = u16::from_le_bytes([self.buffer[end], self.buffer[end + 1]]);
            let expected = crc16(&self.buffer[..end]);
            if received != expected {
                writeln!(
                    out,
                    "[BAD CRC16] recv=0x{received:04X} calc=0x{expected:04X}\nframe: {}",
                    hex(&self.buffer[..total], " ")
                )?;
                self.bad_crc16 += 1;
                self.buffer.remove(0);
                continue;
            }
            self.frames += 1;
            writeln!(
                out,
                "[FRAME OK] seq={:3} msg=0x{:04X} len={:3} payload={}",
                header.seq,
                header.msg_type,
                header.length,
                hex(&self.buffer[HEADER_LEN..end], " ")
            )?;
            self.buffer.drain(..total);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const VALID: &str = "[FRAME OK] seq= 42 msg=0x0004 len=  8 payload=00 00 a0 40 00 00 40 40\n";

    fn parse(parser: &mut FrameParser, bytes: &[u8]) -> String {
        let mut out = Vec::new();
        parser.append(bytes, &mut out).unwrap();
        String::from_utf8(out).unwrap()
    }

    #[test]
    fn matches_python_bytes_and_fragmented_frames() {
        let frame = test_frame(42);
        assert_eq!(
            hex(&frame, " "),
            "a5 08 00 2a bb 04 00 00 00 a0 40 00 00 40 40 10 74"
        );
        let mut parser = FrameParser::default();
        assert_eq!(parse(&mut parser, &frame[..6]), "");
        assert_eq!(parse(&mut parser, &frame[6..]), VALID);
        assert_eq!(parser.frames, 1);
        assert_eq!(parser.bad_crc8 + parser.bad_crc16 + parser.desyncs, 0);
    }

    #[test]
    fn matches_python_garbage_and_desync_output() {
        let frame = [b"abc".as_slice(), &test_frame(42)].concat();
        let mut parser = FrameParser::default();
        assert_eq!(
            parse(&mut parser, &frame),
            format!("[GARBAGE] skipped 3 bytes: 61 62 63\n{VALID}")
        );
        assert_eq!(
            parse(&mut parser, b"abcdefgh"),
            "[DESYNC] discarded 8 bytes\n"
        );
        assert_eq!((parser.frames, parser.desyncs), (1, 2));
    }

    #[test]
    fn matches_python_corrupt_header_output() {
        let mut frame = test_frame(42);
        frame[4] ^= 1;
        let mut parser = FrameParser::default();
        assert_eq!(
            parse(&mut parser, &frame),
            "[BAD CRC8] recv=0xBA calc=0xBB header=a5 08 00 2a ba 04 00\n\
             [DESYNC] discarded 16 bytes\n"
        );
        assert_eq!((parser.bad_crc8, parser.frames), (1, 0));
    }

    #[test]
    fn matches_python_corrupt_trailer_output() {
        let mut frame = test_frame(42);
        *frame.last_mut().unwrap() ^= 1;
        let mut parser = FrameParser::default();
        assert_eq!(
            parse(&mut parser, &frame),
            "[BAD CRC16] recv=0x7510 calc=0x7410\n\
             frame: a5 08 00 2a bb 04 00 00 00 a0 40 00 00 40 40 10 75\n\
             [DESYNC] discarded 16 bytes\n"
        );
        assert_eq!((parser.bad_crc16, parser.frames), (1, 0));
    }
}
