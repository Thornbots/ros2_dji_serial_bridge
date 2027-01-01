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
//! Raw 8N1 serial ports.

use std::io;
use std::os::fd::{AsFd, AsRawFd, OwnedFd, RawFd};

use nix::errno::Errno;
use nix::fcntl::{open, OFlag};
use nix::libc;
use nix::poll::{poll, PollFd, PollFlags, PollTimeout};
use nix::sys::stat::Mode;
pub use nix::sys::termios::FlushArg;
use nix::sys::termios::{
    cfmakeraw, cfsetspeed, tcflush, tcgetattr, tcsetattr, BaudRate, ControlFlags, InputFlags,
    LocalFlags, OutputFlags, SetArg, SpecialCharacterIndices, Termios,
};
use nix::unistd;

use crate::transmit::Wire;

mod ioctl {
    use nix::libc;

    nix::ioctl_read_bad!(tiocoutq, libc::TIOCOUTQ, libc::c_int);
    nix::ioctl_read_bad!(fionread, libc::FIONREAD, libc::c_int);
}

/// glibc's wording, without the error number that `io::Error` adds.
pub fn describe(errno: Errno) -> String {
    let text = io::Error::from(errno).to_string();
    match text.rfind(" (os error ") {
        Some(end) => text[..end].into(),
        None => text,
    }
}

pub fn baud_rate(baud: i64) -> Option<BaudRate> {
    use BaudRate::*;
    Some(match baud {
        50 => B50,
        75 => B75,
        110 => B110,
        134 => B134,
        150 => B150,
        200 => B200,
        300 => B300,
        600 => B600,
        1200 => B1200,
        1800 => B1800,
        2400 => B2400,
        4800 => B4800,
        9600 => B9600,
        19_200 => B19200,
        38_400 => B38400,
        57_600 => B57600,
        115_200 => B115200,
        230_400 => B230400,
        460_800 => B460800,
        500_000 => B500000,
        576_000 => B576000,
        921_600 => B921600,
        1_000_000 => B1000000,
        1_152_000 => B1152000,
        1_500_000 => B1500000,
        2_000_000 => B2000000,
        2_500_000 => B2500000,
        3_000_000 => B3000000,
        3_500_000 => B3500000,
        4_000_000 => B4000000,
        _ => return None,
    })
}

/// Never blocks: a decision must not age inside a write.
pub struct SerialPort(OwnedFd);

impl SerialPort {
    /// Opens the port without configuring it.
    pub fn open(device: &str) -> nix::Result<Self> {
        let flags = OFlag::O_RDWR | OFlag::O_NOCTTY | OFlag::O_NONBLOCK;
        open(device, flags, Mode::empty()).map(Self)
    }

    /// Opens a port for the command-line tools, which refuse an unknown baud rate.
    pub fn open_configured(device: &str, baud: i32) -> Result<Self, String> {
        let port = Self::open(device).map_err(describe)?;
        let mut options = port.settings().map_err(describe)?;
        let rate = baud_rate(baud.into()).ok_or_else(|| format!("unsupported baudrate {baud}"))?;
        make_raw_8n1(&mut options, rate, 0).map_err(describe)?;
        port.apply(&options).map_err(describe)?;
        Ok(port)
    }

    pub fn settings(&self) -> nix::Result<Termios> {
        tcgetattr(&self.0)
    }

    pub fn apply(&self, settings: &Termios) -> nix::Result<()> {
        tcsetattr(&self.0, SetArg::TCSANOW, settings)
    }

    pub fn flush(&self, queue: FlushArg) -> nix::Result<()> {
        tcflush(&self.0, queue)
    }

    pub fn read(&self, buffer: &mut [u8]) -> nix::Result<usize> {
        unistd::read(&self.0, buffer)
    }

    /// Bytes received but not yet read.
    pub fn waiting(&self) -> nix::Result<i32> {
        let mut count: libc::c_int = 0;
        // SAFETY: FIONREAD writes one int, and the descriptor is open.
        unsafe { ioctl::fionread(self.0.as_raw_fd(), &mut count) }?;
        Ok(count)
    }

    pub fn raw_fd(&self) -> RawFd {
        self.0.as_raw_fd()
    }
}

impl Wire for SerialPort {
    fn queued(&self) -> nix::Result<i32> {
        let mut count: libc::c_int = 0;
        // SAFETY: TIOCOUTQ writes one int, and the descriptor is open.
        unsafe { ioctl::tiocoutq(self.0.as_raw_fd(), &mut count) }?;
        Ok(count)
    }

    fn write(&self, bytes: &[u8]) -> nix::Result<usize> {
        unistd::write(&self.0, bytes)
    }
}

/// What happened to `port` within `timeout_ms` (negative: forever); empty after a timeout. Without a
/// port it just waits.
pub fn wait(
    port: Option<&SerialPort>,
    events: PollFlags,
    timeout_ms: i32,
) -> nix::Result<PollFlags> {
    let timeout = PollTimeout::try_from(timeout_ms).unwrap_or(PollTimeout::NONE);
    let mut fds: Vec<PollFd> = port
        .map(|port| PollFd::new(port.0.as_fd(), events))
        .into_iter()
        .collect();
    if poll(&mut fds, timeout)? == 0 {
        return Ok(PollFlags::empty());
    }
    let seen = fds.first().and_then(PollFd::revents);
    Ok(seen.unwrap_or(PollFlags::POLLERR))
}

/// `read_timeout` is VTIME, in tenths of a second.
pub fn make_raw_8n1(settings: &mut Termios, rate: BaudRate, read_timeout: u8) -> nix::Result<()> {
    cfmakeraw(settings);
    cfsetspeed(settings, rate)?;
    settings.input_flags &=
        !(InputFlags::IGNBRK | InputFlags::IXON | InputFlags::IXOFF | InputFlags::IXANY);
    settings.output_flags = OutputFlags::empty();
    settings.local_flags = LocalFlags::empty();
    settings.control_flags &= !(ControlFlags::CSIZE
        | ControlFlags::PARENB
        | ControlFlags::PARODD
        | ControlFlags::CSTOPB
        | ControlFlags::CRTSCTS);
    settings.control_flags |= ControlFlags::CS8 | ControlFlags::CLOCAL | ControlFlags::CREAD;
    settings.control_chars[SpecialCharacterIndices::VMIN as usize] = 0;
    settings.control_chars[SpecialCharacterIndices::VTIME as usize] = read_timeout;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use nix::pty::openpty;
    use nix::sys::termios::cfgetispeed;
    use nix::unistd::ttyname;

    #[test]
    fn configures_raw_8n1_and_moves_bytes() {
        let pty = openpty(None, None).unwrap();
        let path = ttyname(&pty.slave).unwrap();
        let port = SerialPort::open_configured(path.to_str().unwrap(), 115_200).unwrap();
        let options = port.settings().unwrap();
        assert_eq!(cfgetispeed(&options), BaudRate::B115200);
        let control = options.control_flags;
        assert_eq!(control & ControlFlags::CSIZE, ControlFlags::CS8);
        let off = ControlFlags::PARENB | ControlFlags::CSTOPB | ControlFlags::CRTSCTS;
        assert!(!control.intersects(off));
        let cooked = LocalFlags::ICANON | LocalFlags::ECHO;
        assert!(!options.local_flags.intersects(cooked));
        let bytes = b"\x00\xa5\r\n";
        assert_eq!(port.write(bytes), Ok(4));
        let mut received = [0; 4];
        assert_eq!(unistd::read(&pty.master, &mut received), Ok(4));
        assert_eq!(&received, bytes);
    }

    #[test]
    fn errors_read_like_glibc() {
        let missing = SerialPort::open_configured("/nonexistent/tty", 115_200);
        assert_eq!(missing.err().unwrap(), "No such file or directory");
        let pty = openpty(None, None).unwrap();
        let path = ttyname(&pty.slave).unwrap();
        let odd = SerialPort::open_configured(path.to_str().unwrap(), 12_345);
        assert_eq!(odd.err().unwrap(), "unsupported baudrate 12345");
    }
}
