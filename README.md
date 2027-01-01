# ros2_dji_serial_bridge

Rust ROS 2 node that translates the MCB's (main control board) DJI-framed UART
protocol to and from ROS 2 topics. It makes no decisions.

**Wire formats, frames, rates and freshness rules: [`UART_PROTOCOL.md`](UART_PROTOCOL.md).**
Read it before touching `rust/src/protocol.rs` or a `msg/` file that crosses the link.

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

# With the bridge stopped: raw hex dump. Always pass --baud; it defaults to 921600
ros2 run dji_serial_bridge serial_debug /dev/ttyTHS1 --baud 115200 --log rx.bin
```

`serial_debug --tx` sends a RELOCALIZE to (5, 3) every second. Its CRC16 is
wrong, so the MCB drops it today; never use it on a driving robot, because with
a correct CRC it moves the MCB's navigation position.

`colcon test --packages-select dji_serial_bridge` needs no hardware or ROS graph.

## Topics and parameters

One topic per message ID, two for PING, in the node's private namespace:
[message table](UART_PROTOCOL.md#message-types). Defaults are in
`config/dji_bridge_params.yaml`. Only `device`, `baudrate` and `debug_log` are
launch arguments; change others in the YAML or pass a whole file with
`params_file:=` (e.g. `diag_interval_s:=0` on the command line is ignored).
`~/debug` is recorded in normal and match bags
([DEBUG](UART_PROTOCOL.md#debug-id6--opaque-firmware-debug)).

## Diagnostics

`/diagnostics` has a `Serial link` status with every counter, each second
(`ros2 topic echo /diagnostics` or `rqt_robot_monitor`); a text summary logs
every `diag_interval_s`. Levels compare with the previous update:

- ERROR, no new bytes: cable, power, or stopped sender.
- ERROR, bytes but no valid frames: baud, framing or CRC mismatch.
- ERROR, queued TX bytes don't drain: [dead TX](#dead-tx).
- WARN, CRC failures increase: noisy link.

Missing pose traffic alone doesn't change the level: check `pose_msgs_pub`.

### Dead TX

After a cold boot `ttyTHS1` can accept bytes that never leave the Jetson while
RX works ([#58](https://github.com/Thornbots/ros2_dji_serial_bridge/issues/58)).
If queued bytes don't shrink for 1 s, the bridge logs an ERROR, discards the
queue and reopens the port, backing off from 1 s to 30 s (`tx_reopens`,
`tx_short_writes`). A read error or hangup (unplugged USB adapter) reopens the
same way, so recovery can take 30 s. It does not detect an unplugged or
unpowered MCB, or bytes lost after the kernel queue. Frames sent while the port
is closed are dropped.

<a id="where-the-firmware-stands"></a>

## MCB firmware coordination

Every payload struct is mirrored by hand in MCBV3's `JetsonSubsystem.hpp`. A size
mismatch makes the receiver drop that message (the bridge logs it); a changed meaning at the
same size is not caught at all. So a wire change is one commit in each repo plus
the sim MCB emulator, landed and deployed together. The MCB owns planning and
firing ([MCBV3](../firmware/MCBV3/README.md#aim-and-navigation-odometry)). Sim runs the firmware C++ against this bridge
([MCB emulator](../sim/README.md#mcb-emulator)).

### Aim and navigation frames

Aim messages use raw odometry and navigation messages the corrected field frame,
so a RELOCALIZE never moves aim ([frames](UART_PROTOCOL.md#message-types)). POSE
carries no chassis yaw and the bridge publishes 0
([proposal](UART_PROTOCOL.md#proposed-pose-chassis-yaw)). Hardware checks:
[ROBOT_TESTS](../docs/ROBOT_TESTS.md#moving-aim).

## Constraints

- `rust/src/serial.rs`: keep `O_NONBLOCK` and never retry a
  frame. A blocked or repeated write sends the MCB a decision that has aged past
  its [freshness check](UART_PROTOCOL.md#jetson--mcb-freshness).
- `baudrate` must match the firmware. An unsupported value falls back to 921600
  with a warning and shows up only as CRC and framing errors.
- `config/dji_bridge_params.yaml`: keep the `/**` key, or every value is
  silently ignored.
- `rust/src/diagnostic_frames.rs` `crc16` uses a 16-entry table and is not the DJI CRC16.
  Don't trust `serial_debug`'s CRC16 verdict; its hex and byte logs are fine.
  The tests pin this behavior.
- Serial calls go through libc (`nix`), not raw system calls: `test/fake_uart.cpp`
  fakes a dead UART by preloading over them.
- Producers and the bridge must share one ROS clock and `use_sim_time`, or every
  CV_TARGET and TARGET_STATE is dropped.

## Rust nodes

The nodes are the Cargo crate in [`rust/`](rust): `src/` holds the parts without
ROS handles and their tests, `src/bin/` one file per executable. This package
also owns what every Thornbots package with Rust nodes shares:

- **`thornbots_rust_nodes()`**, from
  [`cmake/thornbots_rust.cmake`](cmake/thornbots_rust.cmake), builds a package's
  `rust/` crate, installs the named binaries and registers `cargo test`, rustfmt
  and clippy with `colcon test`. `find_package(dji_serial_bridge)` provides it:

  ```cmake
  find_package(dji_serial_bridge REQUIRED)
  thornbots_rust_nodes(NODES my_node)
  ```

- **`OWN_INTERFACES`** is for a crate that uses its own package's messages. Cargo
  finds messages through `AMENT_PREFIX_PATH`, but a package's own are not
  installed while it builds, so the helper stages them in
  `<build>/rust_prefix` and puts that first.
- **[`thornbots_ros`](rust/thornbots_ros)** is the crate for what rclcpp and tf2
  do and rclrs does not: parameters, spinning until SIGINT, stamps, callbacks that
  `chain_benchmark` can time, and transform lookups. Depend on it by path.
- **[`rosbag_tools`](rust/rosbag_tools)** reads and writes MCAP bags. Convert sqlite3
  bags with `ros2 bag convert` first.

The toolchain is Ubuntu's `cargo-1.97`, `rustc-1.97`, `rustfmt-1.97` and `rust-1.97-clippy`,
which the images include. Each crate's `Cargo.lock` is committed; robots build offline from
the crates in their image, so a changed lock file needs a new image. rclrs promises no API
stability, so its version is pinned exactly.

To run Cargo by hand, source an install of this package first. Node-clock timers need
`.node_time()`: a plain `Duration` follows the wall clock, even in simulation.

rclrs has no matched event, so in lockstep `~/sim_clock_ready` comes from counting
`/clock` publishers in the graph every 10 ms.

## Simulation capture metadata

For simulators that feed the bridge through a PTY, such as sim's
[MCB emulator](../sim/README.md#mcb-emulator). Needs
`sim_frame_metadata:=true`, `use_sim_time:=true` and `enforce_crc:=true`. UART
bytes and the robot path are unchanged.

**MCB to Jetson.** Publish `~/sim_frame_metadata` (reliable) in serial-frame
order. The bridge pairs each CRC-valid frame with its metadata, waits until its
clock reaches `delivery_time`, publishes with the capture stamp, then sends
`~/sim_frame_ack`.

- At most 32 frames or metadata items may be pending. A mismatch, unsupported
  frame, bad or out-of-order metadata, overflow, a clock that overshoots or goes
  back, or an item unmatched after `sim_frame_timeout_ms` of wall time (even
  paused) fails the session until restart: the ack has `published=false` and a
  reason, and `/diagnostics` reports ERROR. Producers must time out on missing acks.
- `~/sim_clock_ready` reports 0 once the graph shows a `/clock` publisher, then each
  nonzero time; only `~/sim_clock_observed` (transient local) proves a sample,
  including zero, arrived.

**Jetson to MCB.** Each decision's stamp (`now()` for RELOCALIZE and PING) is
published on `~/tx_ack/{nav_goal,cv_target,target_state,relocalize,ping}`
after the write or drop, so it doesn't prove transmission. CV_TARGET and
TARGET_STATE drop while an earlier frame would still be on the modelled wire.
With `sim_tx_queue` the ack means queued: the coordinator sends `~/sim_tx_flush`,
the bridge writes that batch in sorted order and publishes `~/sim_tx_flushed`.
Dead-TX recovery is off, and a read error stops reading instead of reconnecting.

## Licence

[GPL 3.0](LICENSE) or later. The messages in `msg` are under
[Apache 2.0](https://www.apache.org/licenses/LICENSE-2.0), so nodes that link NVIDIA's closed libraries can use them.
