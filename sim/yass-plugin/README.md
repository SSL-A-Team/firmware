# yass firmware plugin

Runs the A-Team robot body controller for simulated robots in
[yass](https://github.com/SSL-A-Team/yass). Each simulated robot:

- speaks the robot radio protocol to the software's `ateam_radio_bridge`: a
  discovery hello on `224.4.20.69:42069`, then `BasicControl` and
  `ParameterCommand` packets in and basic/extended telemetry out, on its own
  loopback address (`127.0.0.2` for robot 0, `127.0.0.3` for robot 1, ...).
- runs the firmware's `robot-motion` (the same control context and
  `ateam_controls` calculations as the control board) every 1 ms yass frame.
- takes ideal encoder and IMU readings from the simulator state, and drives the
  simulated body at the local velocity of the commanded wheel speeds. Kick,
  chip and dribbler requests map to yass kick and dribbler commands.

The software stack is unchanged: run `ateam_radio_bridge` instead of
`ateam_ssl_simulation_radio_bridge`, and the vision bridge on yass's vision
port.

## Build

From the firmware repo root:

```shell
make sim--yass-plugin        # -> sim/yass-plugin/target/release/libateam_yass_plugin.so
make sim--yass-plugin--test  # end-to-end radio test against a fake bridge
```

It builds with the stable Rust toolchain (1.85 or newer) or in `nix develop`.
`libclang` is needed for the packet bindings.

## Use

Reference the plugin in a yass config:

```yaml
blue_team:
  firmware:
    lib: /path/to/firmware/sim/yass-plugin/target/release/libateam_yass_plugin.so
    name: ateam_firmware
  robot_count: 6
vision_plugins:
- lib: libyass_standard_plugins.so
  name: league_proto_vision
```

```shell
yass_headless -c ateam.yaml
ros2 run ateam_radio_bridge radio_bridge_node
```

Options (all optional, under `firmware:`):

| Key | Default | |
|---|---|---|
| `robot_ips` | `127.0.0.(2 + id)` | Per-robot radio address, indexed by robot id. Must be distinct. |
| `discovery_address`, `discovery_port` | `224.4.20.69`, `42069` | The radio bridge's discovery group and port. |
| `multicast_interface` | `127.0.0.1` | Interface hellos are sent on. |
| `coms_hash` | this build's `software-communication` commit | Packet version sent in the hello (8 hex digits). The radio bridge ignores robots whose hash differs from its own. |
| `vision_min_latency_ms` | `10` | Vision latency the estimator assumes (the real camera pipeline uses 56 ms). |
| `wheel_slip_comp` | `0` | Wheel slip feed-forward; the simulated drive does not slip. |
| `sticky_dribbler` | `true` | Dribbler holds the ball instead of spinning it. |
| `chip_angle_deg` | `45` | Chip angle. |

## Notes

- yass must step at 1 ms (`yass_headless` does). The robot clock is wall time,
  like the vision timestamps, so the simulation should keep up with real time.
- Without a game controller the radio bridge sends HALT, and the robots brake,
  as on hardware.
- The yass plugin interface passes structs by value, so `yass-corelib` in
  `Cargo.toml` must match the yass build the plugin is loaded into.
