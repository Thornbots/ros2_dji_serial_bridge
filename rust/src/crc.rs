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
//! The DJI frame checksums: CRC-8 and CRC-16, both reflected and seeded with all ones.

const fn table(polynomial: u16) -> [u16; 256] {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut value = i as u16;
        let mut bit = 0;
        while bit < 8 {
            value = (value >> 1) ^ if value & 1 == 1 { polynomial } else { 0 };
            bit += 1;
        }
        table[i] = value;
        i += 1;
    }
    table
}

static CRC8: [u16; 256] = table(0x8c);
pub(crate) static CRC16: [u16; 256] = table(0x8408);

pub fn crc8(bytes: &[u8]) -> u8 {
    bytes
        .iter()
        .fold(0xff, |crc, byte| CRC8[usize::from(crc ^ byte)] as u8)
}

pub fn crc16(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, byte| {
        (crc >> 8) ^ CRC16[usize::from(crc as u8 ^ byte)]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_the_published_check_values() {
        // CRC-16/MCRF4XX, and CRC-8/MAXIM's polynomial seeded with 0xff.
        assert_eq!(crc16(b"123456789"), 0x6f91);
        assert_eq!(crc8(&[0xa5, 8, 0, 42]), 0xbb);
        assert_eq!((crc8(&[]), crc16(&[])), (0xff, 0xffff));
    }

    #[test]
    fn tables_match_taproot() {
        assert_eq!(CRC8[..8], [0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83]);
        assert_eq!(
            CRC8[248..],
            [0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35]
        );
        assert_eq!(CRC16[..4], [0x0000, 0x1189, 0x2312, 0x329b]);
        assert_eq!(CRC16[252..], [0x3de3, 0x2c6a, 0x1ef1, 0x0f78]);
    }
}
