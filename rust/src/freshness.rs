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
//! How old a decision is when it reaches the wire.

use ros_env::builtin_interfaces::msg::Time;
use thornbots_ros::node;

/// ns. Exactly this old is expired.
const MAX_AGE: i64 = 200_000_000;

/// ns; None for an invalid, zero or future stamp.
pub fn stamp_age(stamp: &Time, now: i64) -> Option<i64> {
    if stamp.sec < 0 || stamp.nanosec >= 1_000_000_000 || now <= 0 {
        return None;
    }
    let stamp = node::nanoseconds(stamp);
    (stamp > 0 && stamp <= now).then(|| now - stamp)
}

pub fn fresh_age(stamp: &Time, now: i64) -> Option<i64> {
    stamp_age(stamp, now).filter(|age| *age < MAX_AGE)
}

pub fn age_ms_saturated(age_ns: i64) -> u16 {
    const MS: i64 = 1_000_000;
    ((age_ns + MS / 2) / MS).min(i64::from(u16::MAX)) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    fn time(sec: i32, nanosec: u32) -> Time {
        Time { sec, nanosec }
    }

    #[test]
    fn ages_round_to_milliseconds_and_saturate() {
        assert_eq!(age_ms_saturated(0), 0);
        assert_eq!(age_ms_saturated(1_499_999), 1);
        assert_eq!(age_ms_saturated(1_500_000), 2);
        assert_eq!(age_ms_saturated(65_535 * 1_000_000), 65_535);
        assert_eq!(age_ms_saturated(65_536 * 1_000_000), 65_535);
        assert_eq!(age_ms_saturated(1_000_000_000_000), 65_535);
    }

    #[test]
    fn stamp_age_rejects_future_and_zero_stamps() {
        assert_eq!(stamp_age(&time(1, 0), 1_050_000_000), Some(50_000_000));
        assert_eq!(stamp_age(&time(1, 1), 1_000_000_000), None);
        assert_eq!(stamp_age(&time(0, 0), 1_000_000_000), None);
    }

    #[test]
    fn fresh_means_younger_than_200_ms() {
        let fresh = |sec, nanosec, now| fresh_age(&time(sec, nanosec), now).is_some();
        assert!(fresh(1, 0, 1_000_000_000));
        assert!(fresh(1, 0, 1_199_999_999));
        assert!(!fresh(1, 0, 1_200_000_000));
        assert!(!fresh(1, 0, 2_000_000_000));
        assert!(!fresh(0, 0, 1_000_000_000));
        assert!(!fresh(-1, 0, 1_000_000_000));
        assert!(!fresh(1, 1_000_000_000, 1_000_000_000));
        assert!(!fresh(1, 1, 1_000_000_000));
        assert!(!fresh(1, 0, 0));
        assert!(!fresh(1, 0, -1));
        assert!(fresh(0, 1, 1));
        assert!(!fresh(1, 0, 1_700_000_000_000_000_000));
        assert!(!fresh(1_700_000_000, 0, 1_000_000_000));
    }
}
