# ros2_dji_serial_bridge

C++ ROS 2 node that translates the DJI-framed UART protocol of the MCB (main
control board) to and from ROS 2 topics. It makes no decisions.

**Wire formats, frames, rates and freshness rules: [`UART_PROTOCOL.md`](UART_PROTOCOL.md).**
Read it before touching `dji_protocol.hpp` or a `msg/` file that crosses the link.

## Usage

The ROS package is `dji_serial_bridge`; the directory is `ros2_dji_serial_bridge`.
`colcon build --packages-select ros2_dji_serial_bridge` selects nothing and
succeeds. On a robot, `thornbots_pkg`'s `auto.launch.py` starts the node.

```bash
ros2 launch dji_serial_bridge dji_bridge.launch.py device:=/dev/ttyUSB0 baudrate:=115200

# With the bridge running: wait for ~/pose and ~/ref_sys
ros2 run dji_serial_bridge test_bridge                       # config + live check, 10s timeout
ros2 run dji_serial_bridge test_bridge --config-only         # config check, no ROS graph
ros2 run dji_serial_bridge test_bridge --timeout 30          # slow MCB startup
ros2 run dji_serial_bridge test_bridge --device /dev/ttyUSB0 --baudrate 115200

# With the bridge stopped: raw hex dump. Always pass --baud; it defaults to 921600
ros2 run dji_serial_bridge serial_debug /dev/ttyTHS1 --baud 115200
ros2 run dji_serial_bridge serial_debug /dev/ttyTHS1 --baud 115200 --log rx.bin
```

`serial_debug --tx` sends a `RELOCALIZE` to (5, 3) every second, which moves the
MCB's navigation position. Never use it on a robot that is driving.

`colcon test --packages-select dji_serial_bridge` needs no hardware or running
ROS graph.

## Topics and parameters

One topic per message ID, two for `PING`, in the node's private namespace. Names,
types and directions: [message table](UART_PROTOCOL.md#message-types).

Defaults are in `config/dji_bridge_params.yaml`. Only `device`, `baudrate` and
`debug_log` are launch arguments. Change the others in the YAML or pass a whole
replacement file with `params_file:=`; `diag_interval_s:=0` on the command line
is silently ignored. `debug_log` logs REF_SYS (at most every 5 s) and every PING.

`~/debug` carries opaque firmware bytes. The startup recorder saves it in normal
and match bags; decode offline against the firmware that produced it
([DEBUG](UART_PROTOCOL.md#debug-id6--opaque-firmware-debug)).

## Diagnostics

A text summary logs every `diag_interval_s` (0 disables only the text).
`/diagnostics` has a `Serial link` status with every counter, each second. Inspect
it with `ros2 topic echo /diagnostics` or `rqt_robot_monitor`. Levels compare
with the previous update:

| Level | Observation during the interval | Likely cause |
| --- | --- | --- |
| ERROR | No new bytes | cable, power, or stopped sender |
| ERROR | New bytes but no new valid frames | baud, framing or CRC mismatch |
| ERROR | Valid frames arrive, but queued TX bytes do not drain | [dead TX](#dead-tx) |
| WARN | Valid frames arrive, but CRC failures increase | noisy or corrupt link |
| OK | Valid frames arrive without new CRC failures | healthy transport |

Missing pose traffic alone does not change the level: check `pose_msgs_pub`.

### Dead TX

After a cold boot `ttyTHS1` can accept bytes that never leave the Jetson while
RX works; the cause is unknown
([#58](https://github.com/Thornbots/ros2_dji_serial_bridge/issues/58)). If queued
bytes do not shrink for 1 s, the bridge logs an ERROR, discards the queue and
reopens the port, backing off from 1 s to 30 s. See `tx_reopens` and
`tx_short_writes` in `/diagnostics`.

- An unplugged or unpowered MCB does not trigger it: without flow control the
  UART shifts bytes out regardless.
- Bytes that leave the kernel queue but never reach the MCB are not detected.
- Frames sent while the port is closed are dropped. No frame is ever retried.

A port that reports a read error or hangup (an unplugged USB adapter) is reopened
with the same backoff, so it can take 30 s to come back.

<a id="where-the-firmware-stands"></a>

## MCB firmware coordination

Every payload struct is mirrored by hand in MCBV3's `JetsonSubsystem.hpp`
(`firmware/MCBV3`). A size mismatch fails the receiver's length check and that
topic just stops; a field that changes meaning under the same size is not caught
at all. So a wire change is one commit in each repo, plus the sim MCB emulator,
landed and deployed together.

The MCB owns planning, fire decisions and shot timing
([MCBV3 aiming](../firmware/MCBV3/README.md#aim-and-navigation-odometry)). The
in-stack [`mmm` node](../thornbots_pkg/README.md#mcb-mapping-machine) owns the
Jetson side of PING. Sim runs the same firmware C++ against this bridge
([MCB emulator](../sim/README.md#mcb-emulator)).

### Aim and navigation frames

- POSE, CV_TARGET and TARGET_STATE use continuous raw aim odometry. NAV_GOAL and
  RELOCALIZE use corrected navigation odometry. RELOCALIZE moves only the MCB's
  navigation offset, so corrections never move aim; raw drift still does.
- `root` is heading-fixed and gimbal yaw is world yaw, so aiming needs no chassis
  yaw. POSE does not carry it and the bridge publishes 0
  ([proposal](UART_PROTOCOL.md#proposed-pose-chassis-yaw)).
- Roles in full: [UART_PROTOCOL](UART_PROTOCOL.md#message-types). Hardware checks:
  [ROBOT_TESTS](../docs/ROBOT_TESTS.md#moving-aim).

## Constraints

- `dji_serial_bridge_node.cpp`, serial port: keep `O_NONBLOCK` and never retry a
  frame. A blocked or repeated write sends the MCB a decision that has aged past
  its [freshness check](UART_PROTOCOL.md#jetson--mcb-freshness).
- `baudrate` must match the firmware. An unsupported value falls back to 921600
  with a warning, and shows up only as CRC and framing errors.
- `config/dji_bridge_params.yaml`: keep the `/**` key. With a node name that does
  not match, every value is silently ignored.
- `diagnostic_frames.hpp` `crc16`: it repeats a 16-entry table and is not the DJI
  CRC16. Don't trust `serial_debug`'s CRC16 verdict or expect the MCB to accept
  its `--tx` frames; the hex and byte logs are fine. The tests pin this behavior.
- `crc_dji.*` is generated by Taproot (GPL-3). Don't edit or lint it.
- Producers and the bridge must share one ROS clock and `use_sim_time`, or every
  CV_TARGET and TARGET_STATE is dropped.

## Simulation capture metadata

For simulators that feed the bridge through a PTY; sim's
[coordinated UART fixtures](../sim/README.md#coordinated-uart-fixtures) use it. Set
`sim_frame_metadata:=true` with `use_sim_time:=true` and `enforce_crc:=true`. UART
bytes do not change, and the robot path is unaffected.

**MCB to Jetson.** Publish `~/sim_frame_metadata` (`SimFrameMetadata`, reliable) in
serial-frame order. The bridge pairs each CRC-valid frame with its metadata, in
either arrival order, waits until its clock reaches `delivery_time`, publishes the
message with the capture stamp and then emits `~/sim_frame_ack` (`SimFrameAck`).

- At most 32 frames or metadata items may be pending. A mismatch, an unsupported
  frame, bad or out-of-order metadata, overflow, a clock that overshoots or goes
  backwards, or an item unmatched after `sim_frame_timeout_ms` of wall time (even
  while paused) fails the session until the bridge restarts. The failure ack has
  `published=false` and a reason, and `/diagnostics` reports ERROR.
- Producers must also time out on missing acks.
- `~/sim_clock_ready` reports 0 once the bridge's clock subscription matches a
  publisher, then each nonzero time. Only `~/sim_clock_observed` (transient local)
  proves a sample was received, including zero.

**Jetson to MCB.** Each decision publishes its stamp (`now()` for RELOCALIZE and
PING) on `~/tx_ack/{nav_goal,cv_target,target_state,relocalize,ping}`, reliable.

- The ack follows the write or the drop, so it does not prove transmission.
- CV_TARGET and TARGET_STATE drop while an earlier frame would still be on the
  wire (frame size x 10 / `baudrate`, in sim time). This replaces the output-queue
  check, because the simulator drains the PTY only at its own steps.
- With `sim_tx_queue`, the ack means queued. The coordinator sends
  `~/sim_tx_flush`; the bridge writes that batch in sorted order and publishes
  `~/sim_tx_flushed` with the hold stamp.
- Dead-TX recovery is off, and a read error stops reading instead of reconnecting.
