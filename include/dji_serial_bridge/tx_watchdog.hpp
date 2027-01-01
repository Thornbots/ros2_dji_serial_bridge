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

#ifndef DJI_SERIAL_BRIDGE__TX_WATCHDOG_HPP_
#define DJI_SERIAL_BRIDGE__TX_WATCHDOG_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace dji_bridge
{

// Dead means queued bytes did not shrink for a whole window. An absent MCB still drains
// the queue (no flow control), so it never looks dead.
class TxWatchdog
{
public:
  static constexpr int64_t kMinBackoffNs = 1000000000LL;
  static constexpr int64_t kMaxBackoffNs = 30000000000LL;
  static constexpr int kMinFailedWrites = 3;

  // The driver may report a 4096-byte DMA transfer only once it ends: allow for two.
  explicit TxWatchdog(int64_t byte_wire_ns)
  : window_ns_(std::max<int64_t>(1000000000LL, 2 * 4096 * byte_wire_ns)) {}

  void on_write(size_t accepted, bool complete, int64_t now_ns)
  {
    accepted_ += static_cast<int64_t>(accepted);
    if (complete) {
      failed_writes_ = 0;
    } else if (failed_writes_++ == 0) {
      first_failure_ns_ = now_ns;
    }
  }

  // pending < 0: queue size unknown. Returns true to reopen now.
  bool poll(int64_t pending, int64_t now_ns)
  {
    if (pending > 0) {
      const bool moved = pending < last_pending_ + accepted_;
      if (moved || last_pending_ <= 0) {stalled_since_ns_ = now_ns;}
      if (moved) {
        failed_writes_ = 0;
        dead_ = false;
      }
      if (now_ns - stalled_since_ns_ >= window_ns_) {dead_ = true;}
    } else if (failed_writes_ >= kMinFailedWrites && now_ns - first_failure_ns_ >= window_ns_) {
      dead_ = true;
    } else if (failed_writes_ == 0 && accepted_ > 0) {
      dead_ = false;
    }
    stalled_ns_ = pending > 0 ? now_ns - stalled_since_ns_ :
      failed_writes_ > 0 ? now_ns - first_failure_ns_ : 0;
    last_pending_ = std::max<int64_t>(pending, 0);
    accepted_ = 0;
    if (!dead_ && now_ns - last_reopen_ns_ >= 2 * kMaxBackoffNs) {backoff_ns_ = kMinBackoffNs;}
    return dead_ && stalled_ns_ >= window_ns_ && retry_due(now_ns);
  }

  void on_reopen(int64_t now_ns)
  {
    last_reopen_ns_ = now_ns;
    next_reopen_ns_ = now_ns + backoff_ns_;
    backoff_ns_ = std::min(2 * backoff_ns_, kMaxBackoffNs);
    last_pending_ = 0;
    accepted_ = 0;
    failed_writes_ = 0;
  }

  bool retry_due(int64_t now_ns) const {return now_ns >= next_reopen_ns_;}
  bool dead() const {return dead_;}
  int64_t stalled_ns() const {return stalled_ns_;}
  int64_t window_ns() const {return window_ns_;}

private:
  int64_t window_ns_;
  int64_t accepted_{0};
  int64_t last_pending_{0};
  int64_t stalled_since_ns_{0};
  int64_t stalled_ns_{0};
  int64_t first_failure_ns_{0};
  int failed_writes_{0};
  bool dead_{false};
  int64_t backoff_ns_{kMinBackoffNs};
  int64_t last_reopen_ns_{0};
  int64_t next_reopen_ns_{0};
};

}  // namespace dji_bridge

#endif  // DJI_SERIAL_BRIDGE__TX_WATCHDOG_HPP_
