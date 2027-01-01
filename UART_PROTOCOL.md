# MCB ↔ Jetson UART protocol

The contract for MCB firmware, this bridge and the sim MCB emulator. Structs:
`include/dji_serial_bridge/dji_protocol.hpp` and MCBV3's `JetsonSubsystem.hpp`.
Change all three together
([firmware coordination](README.md#mcb-firmware-coordination)); there is no
old-format fallback or version negotiation.

## Framing

Little-endian, packed, no padding; 115200 baud 8N1.

```
[0]      0xA5         frame head
[1-2]    dataLength   payload byte count (uint16_t)
[3]      seq          sequence counter; not checked on receive
[4]      crc8         CRC-8 over bytes [0..3]
[5-6]    msgType      message ID (uint16_t)
[7..N]   payload      dataLength bytes
[N+1,2]  crc16        CRC-16 over bytes [0..N] (uint16_t)
```

Frame size is payload + 9; offsets below are from the payload start. CRCs are
Taproot's DJI ones (`crc_dji.cpp`): CRC-8 poly 0x31 (0x8C reflected), init 0xFF;
CRC-16 poly 0x1021 (0x8408 reflected), init 0xFFFF; both reflected, no final XOR. The Jetson increments
`seq`, the MCB sends 0. No link-level acknowledgement, retransmission or flow
control; only RELOCALIZE is acknowledged (PING 7).

## Message types

| ID | Name | Direction | Payload struct | Bytes | ROS topic | ROS type | Rate |
|---|---|---|---|---|---|---|---|
| 0 | `NAV_GOAL` | Jetson → MCB | `NavGoalPayload` | 8 | `~/nav_goal` | `geometry_msgs/PointStamped` | on publish |
| 1 | `CV_TARGET` | Jetson → MCB | `CvTargetPayload` | 13 | `~/cv_target` | `CVTarget` | on publish, idle only |
| 2 | `POSE` | MCB → Jetson | `PosePayload` | 25 | `~/pose` | `RobotPose` | 100 Hz |
| 3 | `REF_SYS` | MCB → Jetson | `RefSysPayload` | 11 | `~/ref_sys` | `RefSysStatus` | 10 Hz |
| 4 | `RELOCALIZE` | Jetson → MCB | `RelocalizePayload` | 8 | `~/relocalize` | `geometry_msgs/PointStamped` | on correction |
| 5 | `PING` | both | `PingPayload` | 1 | `~/ping_to_mcb`, `~/ping_from_mcb` | `Ping` | on publish / echo |
| 6 | `DEBUG` | MCB → Jetson | opaque | 0–128 | `~/debug` | `DebugBlob` | best effort |
| 7 | `TARGET_STATE` | Jetson → MCB | `TargetStatePayload` | 80 | `~/target_state` | `TargetState` | events + 5 Hz |

Unqualified types are `dji_serial_bridge/msg`. Topics are in the bridge's
private namespace. NAV_GOAL, RELOCALIZE and PING are reliable, depth 10; the rest use
SensorDataQoS. The MCB nominally sends POSE every 10 ms and a REF_SYS after every tenth, in
the same slot: a skipped POSE would hold up the pictures that wait for it. Both
sides drop an unknown `msgType` or a wrong-size payload; the bridge logs it.

![Field frame, team starts and robot frames, top view](docs/field_frame.svg)

All coordinates are [REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
metres and radians, field-aligned: x toward blue's base, y left, z up. Both
teams boot facing +y (chassis heading π/2).

- **Raw aim `odom`** (POSE, CV_TARGET, TARGET_STATE): continuous pod odometry,
  origin at the boot position. RELOCALIZE and team selection never move it.
- **Absolute field frame** (NAV_GOAL, RELOCALIZE): field-centred (`map`, or
  team-start `nav_odom` while mapping). The MCB keeps a translation-only offset
  from raw odometry and ignores NAV_GOAL and autonomous routes until its first
  RELOCALIZE.

---

## Jetson → MCB

One frame per ROS message, sent from the subscriber callback. Fields are copied
unclamped unless stated.

### MCB receive

The MCB keeps one latest-value mailbox each for NAV_GOAL, CV_TARGET and
RELOCALIZE: only the newest unconsumed frame applies, and a wrong-size payload
replaces nothing. Unconsumed NAV_GOAL expires after 500 ms, CV_TARGET after
200 ms; RELOCALIZE never. **These limits end once a command is consumed: an accepted
NAV_GOAL has no expiry by default, so losing the Jetson doesn't stop the robot.** An idle
look holds for 200 ms from when CV_TARGET is consumed. TARGET_STATE has assignment and clear mailboxes; a
clear is delivered before a later assignment. PING: see [PING](#ping-id5--link-check-and-relocalize-acknowledgement). Except for RELOCALIZE, a
successful Jetson write does not prove the MCB applied a command.

### NAV_GOAL (id=0) — navigation goal

`x` float32 at 0, `y` float32 at 4: absolute field goal, m, from `point.x/y`.
`point.z` and the header are discarded.

### CV_TARGET (id=1) — idle look point

`x`, `y`, `z` float32 at 0, 4, 8 (raw aim `odom`, m); `flags` uint8 at 12. Bit 1
`type_c_based_patrol` permits firmware patrol once the point expires (clear
stops it); bit 2 `turn_to_hit` permits turning toward a hit. Bits 0, 3–7: 0.

A point for the gimbal to look at, never a target or fire request. The Jetson
sends it only while it holds no target state younger than its target timeout
([idle looks](../thornbots_pkg/README.md#point_to_cv_target)). The MCB holds it
200 ms, behind any held target. [Freshness](#jetson--mcb-freshness) applies.

### TARGET_STATE (id=7) — tracked enemy armor model

| Off | Size | Type | Field | From |
|---|---|---|---|---|
| 0 | 12 | float32×3 | `center` | m |
| 12 | 12 | float32×3 | `velocity` | m/s |
| 24 | 12 | float32×3 | `acceleration` | m/s² |
| 36 | 4 | float32 | `yaw` | rad, wrapped to `[-pi, pi)` |
| 40 | 4 | float32 | `yaw_rate` | rad/s, + CCW |
| 44 | 8 | float32×2 | `radius` | m |
| 52 | 8 | float32×2 | `z_offset` | m |
| 60 | 12 | float32×3 | `panel` | m |
| 72 | 2 | uint16 | `state_age_ms` | write time − `header.stamp` |
| 74 | 2 | uint16 | `detection_age_ms` | write time − `detection_stamp` |
| 76 | 2 | uint16 | `track_id` | low 16 bits of `robot_track_id` |
| 78 | 1 | uint8 | `confidence` | `round(confidence × 255)`, clamped |
| 79 | 1 | uint8 | `flags` | bit 0 `valid`, 1 `type_c_based_patrol`, 2 `clear` (overrides `valid`); 3–7 zero |

Vectors are x, y, z in raw aim `odom` at the state's stamp. Panel k is at
`center + radius[k % 2]·(cos(yaw + k·pi/2), sin(yaw + k·pi/2), 0) + (0, 0, z_offset[k % 2])`.
The bridge writes both ages (rounded ms, saturating) at the
[write boundary](#jetson--mcb-freshness). The MCB owns chase, panel choice,
ballistics and shot timing ([planner](../firmware/MCBV3/README.md#mcbv3-aiming-planner))
and makes no hit turn while assigned.

#### Target assignment, update and clear

`thornbots_pkg`'s target manager decides (`target_manager_core.cpp`); the bridge
sends one frame per manager message.

- **Assign** (`valid`) once the selected track's propagated YOLO confidence
  reaches `assign_confidence`, model and covariance are finite (variances
  ≥ 0), and each standard deviation (largest axis) with a nonzero limit is
  within it: position `max_assign_position_std_m`, velocity `max_assign_velocity_std_mps`,
  yaw rate `max_assign_yaw_rate_std_rps` (all 0, off, by default). No dwell.
- A new track id that qualifies to assign replaces the assignment directly.
- **Update** (`valid`) at once for drift beyond
  `drift_tolerance_m`, else **refresh** at 5 Hz while detections arrive. Drift
  compares the last frame sent, propagated with the MCB's model, with the current
  estimate (center or matched panel, now and `drift_horizon_s` ahead). Don't
  raise it toward 100 mm: the held model sits off the 67.5 mm panel half-width.
- **Clear** at once when confidence falls to `clear_confidence`, a standard
  deviation exceeds its limit × `uncertainty_clear_ratio` (1.5), the track is
  retired, the numbers become invalid or a new track doesn't qualify. A filter reset
  that keeps the same id clears before reassigning.
  A clear has `valid=0`, zero model and confidence, the released track id and a
  fresh decision stamp; its detection age is 0.
- Assignments carry the model's `header.stamp` and original `detection_stamp`;
  only a real prediction (with covariance) may restamp, never a refresh.

The MCB:

- accepts an assignment only if center, velocity, acceleration, panel, yaw, yaw rate and
  offsets are finite and radii finite and non-negative; a rejected one doesn't refresh the
  0.6 s deadline;
- on `clear`, releases the target whatever the other fields, cancels unissued
  shots and resets the planner;
- ignores frames with neither `valid` nor `clear`;
- propagates by `state_age_ms` + 7.7 ms airtime + time since receipt;
- releases the target to WAITING FOR TARGET **0.6 s** (inclusive) after the
  last accepted assignment frame, on its receipt clock. CV_TARGET and malformed
  frames neither extend nor end that;
- does not gate firing on `confidence` or `detection_age_ms`, and receives no
  covariance: the Jetson handles all uncertainty, whichever estimator produces it.

### Jetson → MCB freshness

At the final write boundary the bridge drops a CV_TARGET or TARGET_STATE, with
no replacement, unless:

- its stamp (CVTarget's decision stamp; TargetState's `header.stamp`) is nonzero,
  has seconds ≥ 0 and nanoseconds in [0, 1e9), is not in the future, and is
  under 200 ms old;
- an assignment's `detection_stamp` is nonzero, well formed and not in the future;
- the serial output queue is empty (in coordinated sim, the modelled wire is free).

The check runs under the write mutex just before one nonblocking write; EAGAIN
and short writes fail and are never retried. Producers and bridge must share
the ROS clock and `use_sim_time`; there is no future tolerance or wall-time
fallback.

### RELOCALIZE (id=4) — lidar position fix

`x` float32 at 0, `y` float32 at 4: absolute field position, m, predicted to
firmware application time, from `point.x/y`; `point.z` and the header are
discarded. The MCB sets its navigation offset so its position equals the fix
(never adds a delta); raw POSE and aim don't move. The first fix enables
autonomous navigation. A nonfinite fix, or one arriving while pod coordinates are nonfinite,
is rejected without acknowledgement. Once applied, the MCB sends PING 7 within 100 ms if the
UART is idle, once, never retried, else drops it; acknowledgements for fixes applied meanwhile
coalesce, and a 7 cannot identify its fix. The
[relay](../thornbots_pkg/README.md#mcb_relay) gates and repeats fixes.

---

## MCB → Jetson

The bridge scans for `0xA5` and drops frames failing CRC-8 or CRC-16 (both
only when `enforce_crc`) or the size check; a header claiming more than 128 bytes is
skipped as a false head. Every message's `header.stamp` is the frame's send
start: the read time of its last byte minus its wire time (10 bits/byte at
`baudrate`) and that of later bytes in the same `read()`. USB latency is not
removed. A send start before clock zero is dropped.
[Sim capture metadata](README.md#simulation-capture-metadata) replaces the stamp.

### POSE (id=2) — chassis pose and gimbal angles

| Off | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 0 | 4 | float32 | `x` | chassis x, raw aim `odom`, m |
| 4 | 4 | float32 | `y` | chassis y, raw aim `odom`, m |
| 8 | 4 | float32 | `vel_x` | m/s |
| 12 | 4 | float32 | `vel_y` | m/s |
| 16 | 4 | float32 | `head_pitch` | gimbal world pitch, rad, down positive ([base tilt](../firmware/MCBV3/README.md#base-tilt)) |
| 20 | 4 | float32 | `head_yaw` | gimbal field yaw, rad, CCW, in `(-2pi, 2pi)` |
| 24 | 1 | uint8 | `odom_status` | source of x/y/vel |

`odom_status`: 0 `ODOM_PODS` (healthy pods); 1 `ODOM_DRIVETRAIN` (drivetrain,
drifts with slip; reserved); 2 `ODOM_I2C_DEAD` (no source: ignore x/y/vel);
3 `ODOM_I2C_DEAD_DRIVETRAIN` (drivetrain after pod loss; reserved). Sentry sends
2 before its first pod read and once the last is 500 ms old, else 0; frozen pods
still report 0. Robots without odometry send zeros with 2. The angles don't
depend on it. `head_yaw` is an `fmod` and can be negative: wrap it if you need
`[0, 2pi)`. The bridge passes the code through and logs transitions.

### Proposed: POSE chassis yaw

Not implemented: append float32 `chassis_yaw` (rad, same sense and zero as
`head_yaw`) and `chassis_yaw_rate` (rad/s) at 25 and 29; until then
`RobotPose.chassis_yaw` is published as 0.

### REF_SYS (id=3) — referee system status

| Off | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 0 | 1 | uint8 | `game_stage` | referee game stage |
| 1 | 2 | uint16 | `stage_time_remaining` | s |
| 3 | 2 | uint16 | `robot_hp` | current HP |
| 5 | 1 | uint8 | `robot_id` | red-team numbering (hero = 1, never 101) |
| 6 | 4 | float32 | `delta_angle_got_hit_in` | rad from chassis heading at send time to the last hit, CCW +, `[-pi, pi]`; 123 = none since the previous REF_SYS |
| 10 | 1 | uint8 | `booleans` | below |

`booleans`, bit 7 to 0: `is_on_blue_team`, `is_healing`, `is_in_reload_zone`
(restoration or exchange zone), `is_in_center_zone`, `team_occupies_center`,
`opponent_occupies_center`, `chassis_has_power`, `gimbal_has_power`. The MCB
keeps the latest hit bearing until a REF_SYS carrying it is sent.

### DEBUG (id=6) — opaque firmware debug

0–128 opaque bytes, `dataLength` exact, published unchanged on `~/debug` and
stamped like POSE; decode offline against the firmware revision. Loss is
allowed; nothing acknowledges it. Firmware sends debug only if it and one POSE
fit before the second next telemetry deadline, so it delays at most one
telemetry frame by ≤ 10 ms. [Caller rules](../firmware/MCBV3/README.md#opaque-debug-blobs).

---

## Either direction

### PING (id=5) — link check and RELOCALIZE acknowledgement

`number` uint8 at 0. Jetson → MCB on `~/ping_to_mcb` (header discarded), MCB →
Jetson on `~/ping_from_mcb`, stamped like POSE.

- **0**, Jetson → MCB once per wall second (`thornbots_pkg`'s `mmm` node):
  link check. Sentry echoes it only while its mapping mode is idle.
- **7**, MCB → Jetson only: RELOCALIZE applied ([RELOCALIZE](#relocalize-id4--lidar-position-fix));
  `mcb_relay` consumes it. The Jetson never sends or echoes 7.
- **1–4 and 6** belong to the unused sentry mapping mode (`MappingMachine.hpp`,
  `mmm_core.cpp`). Don't reuse them while that code remains.

Non-sentry MCBs echo the latest unconsumed PING unchanged; earlier ones can be lost. Sentry ignores unknown
numbers.

---

`PanelDetection`, `PanelDetectionArray`, `ArmorKeypoints` and
`ArmorKeypointsArray` are ROS-internal. The sim
[MCB emulator](../sim/README.md#mcb-emulator)'s motor pipe adds no UART message.
