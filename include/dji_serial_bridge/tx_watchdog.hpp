// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef DJI_SERIAL_BRIDGE__TX_WATCHDOG_HPP_
#define DJI_SERIAL_BRIDGE__TX_WATCHDOG_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace dji_bridge
{

// Decides when a serial port's TX is dead and may be reopened. Pure state: the
// caller supplies steady time and the output queue size and does the I/O.
// Dead means queued bytes did not shrink for a whole window. The UART has no
// flow control, so an absent MCB still drains the queue and never looks dead.
// Drivers that report no queue size (a pty) count as dead only when at least
// three writes in a row fail across a whole window. see README.md, "Dead TX"
class TxWatchdog
{
public:
  static constexpr int64_t kMinBackoffNs = 1000000000LL;
  static constexpr int64_t kMaxBackoffNs = 30000000000LL;
  static constexpr int kMinFailedWrites = 3;

  // The driver may report a whole 4096-byte DMA transfer only once it ends, so
  // the window covers two of them at slow baud rates.
  explicit TxWatchdog(int64_t byte_wire_ns)
  : window_ns_(std::max<int64_t>(1000000000LL, 2 * 4096 * byte_wire_ns)) {}

  // accepted: bytes the driver took; complete: the whole frame was taken.
  void on_write(size_t accepted, bool complete, int64_t now_ns)
  {
    accepted_ += static_cast<int64_t>(accepted);
    if (complete) {
      failed_writes_ = 0;
    } else if (failed_writes_++ == 0) {
      first_failure_ns_ = now_ns;
    }
  }

  // pending: output queue size, or negative if unknown. True: reopen now.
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
    // A link that has run clean for a while earns a fast first retry again.
    if (!dead_ && now_ns - last_reopen_ns_ >= 2 * kMaxBackoffNs) {backoff_ns_ = kMinBackoffNs;}
    return dead_ && stalled_ns_ >= window_ns_ && retry_due(now_ns);
  }

  // After each reopen attempt, successful or not. dead() stays set until bytes move.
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
  int64_t accepted_{0};          // since the last poll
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
