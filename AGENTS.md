# ros2_dji_serial_bridge

Follow [workspace rules](../AGENTS.md). ROS package: `dji_serial_bridge`.

- Read [UART_PROTOCOL](UART_PROTOCOL.md) before changing a wire struct or message,
  and [firmware coordination](README.md#mcb-firmware-coordination) before changing
  a payload: the firmware and sim emulator change with it.
- Nodes are Rust; read [Rust nodes](README.md#rust-nodes) before changing
  `cmake/thornbots_rust.cmake` or `rust/thornbots_ros`: other packages use both.
- Keep it a pure translator. Outgoing application logic belongs in
  `thornbots_pkg`'s `mcb_relay`.
- Read [Constraints](README.md#constraints) before touching serial writes or the
  `serial_debug` CRC.
