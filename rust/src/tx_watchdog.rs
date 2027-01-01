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
//! Notices a UART that accepts bytes but never sends them.

/// Dead means queued bytes did not shrink for a whole window. An absent MCB still drains the queue
/// (no flow control), so it never looks dead. All times are ns.
pub struct TxWatchdog {
    window: i64,
    accepted: i64,
    last_pending: i64,
    stalled_since: i64,
    stalled: i64,
    first_failure: i64,
    failed_writes: u32,
    dead: bool,
    backoff: i64,
    last_reopen: i64,
    next_reopen: i64,
}

const MIN_BACKOFF: i64 = 1_000_000_000;
const MAX_BACKOFF: i64 = 30_000_000_000;
const MIN_FAILED_WRITES: u32 = 3;

impl TxWatchdog {
    pub fn new(byte_wire: i64) -> Self {
        Self {
            // The driver may report a 4096-byte DMA transfer only once it ends: allow for two.
            window: (2 * 4096 * byte_wire).max(1_000_000_000),
            accepted: 0,
            last_pending: 0,
            stalled_since: 0,
            stalled: 0,
            first_failure: 0,
            failed_writes: 0,
            dead: false,
            backoff: MIN_BACKOFF,
            last_reopen: 0,
            next_reopen: 0,
        }
    }

    pub fn on_write(&mut self, accepted: usize, complete: bool, now: i64) {
        self.accepted += accepted as i64;
        if complete {
            self.failed_writes = 0;
        } else {
            if self.failed_writes == 0 {
                self.first_failure = now;
            }
            self.failed_writes = self.failed_writes.saturating_add(1);
        }
    }

    /// `pending` None: queue size unknown. Returns true to reopen now.
    pub fn poll(&mut self, pending: Option<i64>, now: i64) -> bool {
        let pending = pending.unwrap_or(0).max(0);
        if pending > 0 {
            let moved = pending < self.last_pending + self.accepted;
            if moved || self.last_pending == 0 {
                self.stalled_since = now;
            }
            if moved {
                self.failed_writes = 0;
                self.dead = false;
            }
            if now - self.stalled_since >= self.window {
                self.dead = true;
            }
        } else if self.failed_writes >= MIN_FAILED_WRITES && now - self.first_failure >= self.window
        {
            self.dead = true;
        } else if self.failed_writes == 0 && self.accepted > 0 {
            self.dead = false;
        }
        self.stalled = if pending > 0 {
            now - self.stalled_since
        } else if self.failed_writes > 0 {
            now - self.first_failure
        } else {
            0
        };
        self.last_pending = pending;
        self.accepted = 0;
        if !self.dead && now - self.last_reopen >= 2 * MAX_BACKOFF {
            self.backoff = MIN_BACKOFF;
        }
        self.dead && self.stalled >= self.window && self.retry_due(now)
    }

    pub fn on_reopen(&mut self, now: i64) {
        self.last_reopen = now;
        self.next_reopen = now + self.backoff;
        self.backoff = (2 * self.backoff).min(MAX_BACKOFF);
        self.last_pending = 0;
        self.accepted = 0;
        self.failed_writes = 0;
    }

    pub fn retry_due(&self, now: i64) -> bool {
        now >= self.next_reopen
    }

    pub fn dead(&self) -> bool {
        self.dead
    }

    pub fn stalled(&self) -> i64 {
        self.stalled
    }

    pub fn window(&self) -> i64 {
        self.window
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: i64 = 1_000_000;
    const BYTE: i64 = 10 * 1_000_000_000 / 115_200;

    struct Link {
        dog: TxWatchdog,
        now: i64,
        queue: i64,
        dead: bool,
        reopens: u32,
    }

    impl Link {
        const CAPACITY: i64 = 4095;

        fn new(dead: bool) -> Self {
            Self {
                dog: TxWatchdog::new(BYTE),
                now: 5000 * MS,
                queue: 0,
                dead,
                reopens: 0,
            }
        }

        fn step(&mut self, frames: usize) {
            for _ in 0..frames {
                let took = (Self::CAPACITY - self.queue).min(17);
                self.queue += took;
                self.dog.on_write(took as usize, took == 17, self.now);
            }
            self.now += 50 * MS;
            if !self.dead {
                self.queue = (self.queue - 50 * MS / BYTE).max(0);
            }
            if self.dog.poll(Some(self.queue), self.now) {
                self.reopens += 1;
                self.queue = 0;
                self.dog.on_reopen(self.now);
            }
        }
    }

    #[test]
    fn draining_link_never_reopens_even_when_overloaded() {
        let mut link = Link::new(false);
        for _ in 0..20 * 60 {
            link.step(3);
        }
        for _ in 0..20 * 60 {
            link.step(100);
        }
        assert_eq!(link.reopens, 0);
        assert!(!link.dog.dead());
    }

    #[test]
    fn dead_from_open_is_caught_long_before_the_queue_fills() {
        let mut link = Link::new(true);
        let mut steps = 0;
        while link.reopens == 0 && steps < 100 {
            link.step(1);
            steps += 1;
        }
        assert_eq!(link.reopens, 1);
        assert!(steps <= 22, "{steps}");
        assert!(link.dog.dead());
        link.dead = false;
        link.step(1);
        assert!(!link.dog.dead());
    }

    #[test]
    fn idle_link_is_not_dead() {
        let mut link = Link::new(true);
        for _ in 0..20 * 60 {
            link.step(0);
        }
        assert_eq!(link.reopens, 0);
    }

    #[test]
    fn permanent_fault_backs_off_to_thirty_seconds() {
        let mut link = Link::new(true);
        for _ in 0..20 * 31 {
            link.step(1);
        }
        assert!((4..=6).contains(&link.reopens), "{}", link.reopens);
        let before = link.reopens;
        for _ in 0..20 * 300 {
            link.step(1);
        }
        let more = link.reopens - before;
        assert!((8..=11).contains(&more), "{more}");
    }

    #[test]
    fn unknown_queue_needs_repeated_failures_across_the_window() {
        for pending in [Some(0), None] {
            let mut dog = TxWatchdog::new(BYTE);
            let now = 5000 * MS;
            dog.on_write(0, false, now);
            assert!(!dog.poll(pending, now + 10_000 * MS));
            dog.on_write(17, true, now);
            for _ in 0..3 {
                dog.on_write(0, false, now);
            }
            assert!(!dog.poll(pending, now + 999 * MS));
            assert!(dog.poll(pending, now + 1000 * MS));
        }
    }

    #[test]
    fn slow_baud_widens_the_window() {
        assert_eq!(TxWatchdog::new(BYTE).window(), 1000 * MS);
        assert!(TxWatchdog::new(10 * 1_000_000_000 / 9600).window() > 8000 * MS);
    }
}
