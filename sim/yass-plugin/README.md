# yass firmware plugin

Runs the A-Team robot body controller for simulated robots in
[yass](https://github.com/SSL-A-Team/yass). Each simulated robot:

- speaks the robot radio protocol to the software's `ateam_radio_bridge`: a
  discovery hello on `224.4.20.69:42069`, then `BasicControl` and
  `ParameterCommand` packets in and basic/extended telemetry out, on its own
  loopback address (`127.0.0.2` for robot 0, `127.0.0.3` for robot 1, ...).
- runs the control board's per-tick sequence every 1 ms yass frame: one radio
  packet, then `ateam_common::control::control_tick` (the `ateam-controls` body
  controller on the radio protocol, the same code as the control board), which
  picks the maneuver (motors off, active brake or the commanded maneuver) and
  returns the motor mode, wheel speed setpoints and feed-forward currents.
- sends each wheel's speed setpoint and feed-forward current to an emulated
  wheel motor board (`motor-controller/bin/wheel-torque`): 4000-count encoder
  with a 100 Hz low-pass, P velocity loop (0.3 A/(rad/s), 1.57 rad/s
  anti-jitter) plus the feed-forward current, 6.65 A clamp, and an ideal current
  loop limited by the bus voltage.
  With `wheel_vel_control_enabled` off, or while active braking, the motors run
  current only, as on hardware.
- turns the motor currents into a body acceleration with a drive and floor
  model (torque through the drive efficiency, Coulomb friction scaled by the
  omni-wheel roller direction, stiction, wheel slip, per-wheel traction with
  load transfer, drive vibration) and commands it to yass as a local
  acceleration. yass integrates it and resolves collisions.
- takes the IMU from the simulator state and the wheel speeds from the emulated
  motor boards. Kick, chip and dribbler requests map to yass kick and dribbler
  commands.

The software stack is unchanged: run `ateam_radio_bridge` instead of
`ateam_ssl_simulation_radio_bridge`, and the vision bridge on yass's vision
port.

## Build

From the firmware repo root:

```shell
make sim--yass-plugin        # -> sim/yass-plugin/target/release/libateam_yass_plugin.so
make sim--yass-plugin--test  # unit tests and an end-to-end radio test against a fake bridge
```

It builds with the stable Rust toolchain or in `nix develop`. `libclang` is
needed for the packet bindings.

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
| `controller_params` | none | Controller radio parameters applied at startup, by `ParameterName`, e.g. `VISION_TIMING: [0.056, 0.13]`. The estimator assumes the real 56 ms vision latency by default: add it with `sensors.vision_latency_ms` or lower `VISION_TIMING`. |
| `plant` | the controller's model | Simulated drive and floor (`src/plant.rs`): `mass_kg`, `iz_kgm2`, `motor_torque_constant_nmpa`, `coulomb_xy_n`, `coulomb_w_nm`, `efficiency_xy`, `efficiency_w`, `efficiency_y_ratio`, `wheel_torque_scale`, `static_friction_mult`, wheel slip (`wheel_slip_rads_per_a`, `slip_speed_x/y`, `slip_speed_wheel`), `com_offset_m`, drive vibration (`vibration_force_n`, `vibration_torque_nm`, `vibration_hz`, `vibration_q`), traction (`traction_mu` (0 = unlimited grip), `traction_kinetic_ratio`, `com_height_m`, `wheel_inertia_kgm2`). |
| `motor` | the wheel firmware constants | Emulated motor board: `encoder_counts`, `encoder_lpf_hz`, `vel_kp_a_per_rads`, `vel_anti_jitter_rads`, `current_limit_a`, `bus_voltage_v`, `resistance_ohm`, `ke_v_per_rads`. |
| `sensors` | ideal | Sensor and radio imperfections (`src/sensors.rs`): `radio_latency_ms`, `radio_jitter_ms` (inbound), `telemetry_latency_ms`, `telemetry_jitter_scale` (outbound: minimum delay plus a multiple of the real robot's measured telemetry delay trace, `config/telemetry_delay_robot2.txt`, replayed in order), `vision_latency_ms`, `vision_jitter_ms`, `vision_drop_prob`, `vision_noise_xy_m`, `vision_noise_th_rad`, `gyro_noise_radps`, `gyro_bias_radps`, `accel_noise_mps2`, `accel_bias_mps2`, `accel_lpf`, `seed`. |
| `com_offset_m` | `[-0.0017, 0]` | yass body center of mass relative to the pose origin (robot frame). yass rotates bodies about the center of mass; the plugin moves the robot about its origin, as the drive does. The default is for yass's default robot shape. |
| `log_dir` | off | Per-robot logs: `blue<id>.csv` (1 kHz controller and simulator signals) and `blue<id>_hfcap_stages_<n>.log` (controller stage captures in the control board's `hf-capture-stages` format, one per continuous tracking segment). |
| `sticky_dribbler` | `true` | Dribbler holds the ball instead of spinning it. |
| `chip_angle_deg` | `45` | Chip angle. |

## Scenarios

`examples/scenarios.rs` checks the controller in `yass_headless` without the
software stack. It acts as the radio bridge (hello, vision forwarded with an
emulated 56 ms pipeline latency, `GlobalPosition` commands at 100 Hz) and runs
the host controller simulation's stage scenarios (hold, 180 deg turn, 0.5 m
forward, 0.5 m sideways, 0.4/0.4 m with a 90 deg turn), each in a fresh yass
process. It reports settle time, final error, tracking lag, path deviation,
peak motor current and time spent current limited:

```shell
cargo build --release
cargo run --release --example scenarios -- --yass-dir ~/workspace/yass/target/release
```

`--plant host` uses the host simulation's heavier plant, `--vision-noise MM MRAD`
adds vision noise, and `--compare DIR` scores host simulation stage CSVs
alongside. The stage captures can be checked stage by stage:

```shell
python3 controls/analysis/hf_stage_check.py \
  sim/yass-plugin/target/scenarios/x_forward/blue0_hfcap_stages_000.log --mode track
```

With noise-free vision a pure x or y move has no rotation at all, which leaves
two checks of `hf_stage_check.py` without samples (NaN); add `--vision-noise`.

## Replaying real captures

`examples/replay.rs` runs the same robot core (controller, motor boards,
plant, sensors) without yass or the software stack against a recorded command
stream, much faster than real time, and writes the telemetry the simulated
robot would have sent. `tools/` turns a capture bag (extracted with the
capture's `bag_extract.py`) into replay inputs and scores sim against real per
move and direction (tracking, overshoot, heading deviation, settle time,
current, hold jitter, vision timing):

```shell
python3 tools/bag_to_replay.py star1_amax15.npz --out /tmp/star1
cargo run --release --example replay -- --config robot.yaml \
    --commands /tmp/star1.cmd.csv --init $(cat /tmp/star1.init) --out /tmp/star1.sim.csv
python3 tools/compare.py /tmp/star1 --sim /tmp/star1.sim.csv
```

`--config` takes the same keys as the yass `firmware:` block.

## Robot profile

`config/robot2.yaml` is robot 2 as captured on 15-16 Dec 2026: its controller
radio parameters, and the plant and sensors fitted to the captures (drive
efficiency by axis, Coulomb and viscous friction, encoder speed slip, drive
vibration, vision latency and noise, and a per-wheel traction limit with load
transfer for wheel slip at high accelerations). Paste it under `firmware:` in
the yass config, or pass it to the replay as `--config`.

## Live replay and fitting

- `tools/live_replay.py` plays a capture's driver commands
  (`/robot_motion_commands/robot<R>`) with `ros2 bag play` through the running
  radio bridge to the robot in yass (teleported to the capture's start pose
  through yass's control port) and records its extended telemetry in the
  replay output format. Nothing else may command the robot (no kenobi). It
  moves the ball off the replay area and puts the game controller in
  FORCE_START for the replay (`--gc`, `--gc-command`; STOP afterwards): the
  bridge forwards STOP to the robot, which caps its speed at the stop-state
  limit (1.25 m/s), and the captures ran in play.
- `tools/score_runs.py` scores many runs: rms sim - real of pose, heading,
  speed and tracking error, and per-move metrics by experiment, direction and
  acceleration (sim time aligned on the firmware trajectory).
- `tools/fit_plant.py` fits config parameters with offline replays of many
  captures in parallel (Nelder-Mead; `--param plant.x=x0:lo:hi`, `--seeds N`
  averages the noise), logging every evaluation and scoring held-out captures.

To watch a capture next to the simulated robot, relay the real robot's raw
vision into the live stack as an unused id (`tools/ghost_vision.py`) and play
the capture's commands and vision together:

```shell
python3 tools/ghost_vision.py --robot 2 --as-id 8 &
ros2 bag play BAG --topics /robot_motion_commands/robot2 /vision_messages \
    --remap /vision_messages:=/ghost/vision_messages
```

(Remapping the bag's `/blue_team/robot2` to another id flickers: the live
vision filter publishes every id, unseen ones as not visible.)

## Notes

- yass must step at 1 ms (`yass_headless` does). The robot clock is simulated
  time (the sum of the frame periods); vision capture timestamps, which arrive
  on the wall clock, are mapped to it through the recent frames (`clock.rs`).
  The software stack runs on the wall clock, so yass should still keep up with
  real time.
- Without a game controller the radio bridge sends HALT, and the robots brake,
  as on hardware.
- The yass plugin interface passes structs by value, so `yass-corelib` in
  `Cargo.toml` must match the yass build the plugin is loaded into.
