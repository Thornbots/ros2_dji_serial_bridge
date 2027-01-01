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
#ifndef DJI_SERIAL_BRIDGE__CV_TARGET_FRESHNESS_HPP_
#define DJI_SERIAL_BRIDGE__CV_TARGET_FRESHNESS_HPP_

#include <cstdint>

namespace dji_bridge
{
inline bool stamp_age_ns(int32_t sec, uint32_t nanosec, int64_t now_ns, int64_t * age_ns)
{
  constexpr int64_t kSecondNs = 1000000000LL;
  if (sec < 0 || nanosec >= kSecondNs || now_ns <= 0) {
    return false;
  }
  const int64_t stamp_ns = static_cast<int64_t>(sec) * kSecondNs + nanosec;
  if (stamp_ns <= 0 || stamp_ns > now_ns) {
    return false;
  }
  *age_ns = now_ns - stamp_ns;
  return true;
}

// Exactly 200 ms is expired.
inline bool cv_target_is_fresh(int32_t sec, uint32_t nanosec, int64_t now_ns)
{
  constexpr int64_t kMaxAgeNs = 200000000LL;
  int64_t age_ns = 0;
  return stamp_age_ns(sec, nanosec, now_ns, &age_ns) && age_ns < kMaxAgeNs;
}

inline uint16_t age_ms_saturated(int64_t age_ns)
{
  constexpr int64_t kMs = 1000000LL;
  const int64_t ms = (age_ns + kMs / 2) / kMs;
  return ms > 65535 ? static_cast<uint16_t>(65535) : static_cast<uint16_t>(ms);
}
}  // namespace dji_bridge

#endif  // DJI_SERIAL_BRIDGE__CV_TARGET_FRESHNESS_HPP_
