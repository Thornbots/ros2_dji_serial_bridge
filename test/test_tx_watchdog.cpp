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

#include <gtest/gtest.h>

#include "dji_serial_bridge/tx_watchdog.hpp"

using dji_bridge::TxWatchdog;

namespace
{
constexpr int64_t kMs = 1000000LL;
constexpr int64_t kByteNs = 10 * 1000000000LL / 115200;

struct Link
{
  TxWatchdog dog{kByteNs};
  int64_t now = 5000 * kMs, queue = 0, capacity = 4095;
  bool dead = false;
  int reopens = 0;

  void step(int frames)
  {
    for (int i = 0; i < frames; ++i) {
      const int64_t took = std::min<int64_t>(17, capacity - queue);
      queue += took;
      dog.on_write(static_cast<size_t>(took), took == 17, now);
    }
    now += 50 * kMs;
    if (!dead) {queue = std::max<int64_t>(0, queue - 50 * kMs / kByteNs);}
    if (dog.poll(queue, now)) {
      ++reopens;
      queue = 0;
      dog.on_reopen(now);
    }
  }
};
}  // namespace

TEST(TxWatchdog, DrainingLinkNeverReopensEvenWhenOverloaded)
{
  Link link;
  for (int i = 0; i < 20 * 60; ++i) {
    link.step(3);
  }
  for (int i = 0; i < 20 * 60; ++i) {
    link.step(100);
  }
  EXPECT_EQ(link.reopens, 0);
  EXPECT_FALSE(link.dog.dead());
}

TEST(TxWatchdog, DeadFromOpenIsCaughtLongBeforeTheQueueFills)
{
  Link link;
  link.dead = true;
  int steps = 0;
  while (link.reopens == 0 && steps < 100) {
    link.step(1);
    ++steps;
  }
  EXPECT_EQ(link.reopens, 1);
  EXPECT_LE(steps, 22);
  EXPECT_TRUE(link.dog.dead());
  link.dead = false;
  link.step(1);
  EXPECT_FALSE(link.dog.dead());
}

TEST(TxWatchdog, IdleLinkIsNotDead)
{
  Link link;
  link.dead = true;
  for (int i = 0; i < 20 * 60; ++i) {
    link.step(0);
  }
  EXPECT_EQ(link.reopens, 0);
}

TEST(TxWatchdog, PermanentFaultBacksOffToThirtySeconds)
{
  Link link;
  link.dead = true;
  for (int i = 0; i < 20 * 31; ++i) {
    link.step(1);
  }
  EXPECT_GE(link.reopens, 4);
  EXPECT_LE(link.reopens, 6);
  const int before = link.reopens;
  for (int i = 0; i < 20 * 300; ++i) {
    link.step(1);
  }
  EXPECT_GE(link.reopens - before, 8);
  EXPECT_LE(link.reopens - before, 11);
}

TEST(TxWatchdog, UnknownQueueNeedsRepeatedFailuresAcrossTheWindow)
{
  for (const int64_t pending : {int64_t{0}, int64_t{-1}}) {
    TxWatchdog dog{kByteNs};
    int64_t now = 5000 * kMs;
    dog.on_write(0, false, now);
    EXPECT_FALSE(dog.poll(pending, now + 10000 * kMs));
    dog.on_write(17, true, now);
    for (int i = 0; i < 3; ++i) {
      dog.on_write(0, false, now);
    }
    EXPECT_FALSE(dog.poll(pending, now + 999 * kMs));
    EXPECT_TRUE(dog.poll(pending, now + 1000 * kMs));
  }
}

TEST(TxWatchdog, SlowBaudWidensTheWindow)
{
  EXPECT_EQ(TxWatchdog{kByteNs}.window_ns(), 1000 * kMs);
  EXPECT_GT(TxWatchdog{10 * 1000000000LL / 9600}.window_ns(), 8000 * kMs);
}
