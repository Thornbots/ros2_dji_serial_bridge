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

#pragma once

// Mirrored by hand in the firmware's JetsonSubsystem.hpp. Layouts: UART_PROTOCOL.md.

#include <cstdint>
#include <cstddef>

static constexpr uint8_t FRAME_HEAD = 0xA5;

enum class McbMsgType : uint16_t
{
  NAV_GOAL   = 0,
  CV_TARGET  = 1,
  POSE       = 2,
  REF_SYS    = 3,
  RELOCALIZE = 4,
  DEBUG      = 6,
  PING       = 5,
  TARGET_STATE = 7,
};

static constexpr size_t DEBUG_MAX_PAYLOAD = 128;

struct __attribute__((packed)) FrameHeader
{
  uint8_t  head;
  uint16_t dataLength;
  uint8_t  seq;
  uint8_t  crc8;
  uint16_t msgType;
};
static_assert(sizeof(FrameHeader) == 7, "FrameHeader must be exactly 7 bytes");

static constexpr size_t CRC8_COVERAGE = offsetof(FrameHeader, crc8);

struct __attribute__((packed)) PosePayload
{
  float   x;
  float   y;
  float   vel_x;
  float   vel_y;
  float   head_pitch;
  float   head_yaw;
  uint8_t odom_status;
};
static_assert(sizeof(PosePayload) == 25, "PosePayload size mismatch");

struct __attribute__((packed)) RefSysPayload
{
  uint8_t  game_stage;
  uint16_t stage_time_remaining;
  uint16_t robot_hp;
  uint8_t  robot_id;
  float    delta_angle_got_hit_in;
  uint8_t  booleans;
};
static_assert(sizeof(RefSysPayload) == 11, "RefSysPayload size mismatch");

struct __attribute__((packed)) NavGoalPayload
{
  float x;
  float y;
};
static_assert(sizeof(NavGoalPayload) == 8, "NavGoalPayload size mismatch");

struct __attribute__((packed)) CvTargetPayload
{
  float    x;
  float    y;
  float    z;
  uint8_t  flags;
};
static_assert(sizeof(CvTargetPayload) == 13, "CvTargetPayload size mismatch");
static_assert(offsetof(CvTargetPayload, flags) == 12, "CvTargetPayload flags offset");

struct __attribute__((packed)) TargetStatePayload
{
  float    center[3];
  float    velocity[3];
  float    acceleration[3];
  float    yaw;
  float    yaw_rate;
  float    radius[2];
  float    z_offset[2];
  float    panel[3];
  uint16_t state_age_ms;
  uint16_t detection_age_ms;
  uint16_t track_id;
  uint8_t  confidence;
  uint8_t  flags;
};
static_assert(sizeof(TargetStatePayload) == 80, "TargetStatePayload size mismatch");
static_assert(offsetof(TargetStatePayload, yaw) == 36, "TargetStatePayload yaw offset");
static_assert(offsetof(TargetStatePayload, yaw_rate) == 40, "TargetStatePayload yaw_rate offset");
static_assert(offsetof(TargetStatePayload, radius) == 44, "TargetStatePayload radius offset");
static_assert(offsetof(TargetStatePayload, z_offset) == 52, "TargetStatePayload z_offset offset");
static_assert(offsetof(TargetStatePayload, panel) == 60, "TargetStatePayload panel offset");
static_assert(offsetof(TargetStatePayload, state_age_ms) == 72,
  "TargetStatePayload state_age offset");
static_assert(offsetof(TargetStatePayload, detection_age_ms) == 74,
  "TargetStatePayload detection_age offset");
static_assert(offsetof(TargetStatePayload, track_id) == 76, "TargetStatePayload track_id offset");
static_assert(offsetof(TargetStatePayload, confidence) == 78,
  "TargetStatePayload confidence offset");
static_assert(offsetof(TargetStatePayload, flags) == 79, "TargetStatePayload flags offset");

struct __attribute__((packed)) RelocalizePayload
{
  float x;
  float y;
};
static_assert(sizeof(RelocalizePayload) == 8, "RelocalizePayload size mismatch");

struct __attribute__((packed)) PingPayload
{
  uint8_t number;
};
static_assert(sizeof(PingPayload) == 1, "PingPayload size mismatch");
