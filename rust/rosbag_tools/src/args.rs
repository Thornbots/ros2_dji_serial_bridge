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

//! `std::stoi` and `std::stod`: leading spaces and trailing text are ignored.

fn digits(text: &str) -> usize {
    text.bytes().take_while(u8::is_ascii_digit).count()
}

fn sign(text: &str) -> usize {
    usize::from(text.starts_with(['+', '-']))
}

pub fn integer(text: &str) -> Result<i32, &'static str> {
    let text = text.trim_start();
    let end = sign(text) + digits(&text[sign(text)..]);
    text[..end].parse().map_err(|_| "stoi")
}

pub fn real(text: &str) -> Result<f64, &'static str> {
    let text = text.trim_start();
    let start = sign(text);
    let lower = text[start..].to_ascii_lowercase();
    if let Some(word) = ["infinity", "inf", "nan"]
        .iter()
        .find(|word| lower.starts_with(**word))
    {
        return text[..start + word.len()].parse().map_err(|_| "stod");
    }
    let mut end = start + digits(&text[start..]);
    if text[end..].starts_with('.') {
        end += 1 + digits(&text[end + 1..]);
    }
    if text[end..].starts_with(['e', 'E']) {
        let exponent = end + 1 + sign(&text[end + 1..]);
        let length = digits(&text[exponent..]);
        if length > 0 {
            end = exponent + length;
        }
    }
    text[..end].parse().map_err(|_| "stod")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_parse_as_the_cpp_library_does() {
        assert_eq!(integer(" +12x"), Ok(12));
        assert_eq!(integer("-3.9"), Ok(-3));
        for bad in ["", "x", "-", "99999999999"] {
            assert!(integer(bad).is_err(), "{bad}");
        }
        for (text, value) in [
            ("4", 4.0),
            (" -2.5s", -2.5),
            (".5", 0.5),
            ("3.", 3.0),
            ("1e3e", 1000.0),
            ("2e", 2.0),
            ("2e+", 2.0),
            ("-INFx", f64::NEG_INFINITY),
        ] {
            assert_eq!(real(text), Ok(value), "{text}");
        }
        assert!(real("nan").unwrap().is_nan());
        for bad in ["", "x", ".", "-", "e5"] {
            assert!(real(bad).is_err(), "{bad}");
        }
    }
}
