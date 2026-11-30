# Body controller on-robot test plan

Validates the body controller on branch `dev/nick/controls-simplify` (control board +
wheel motor firmware + `controls` submodule) on a real robot, stage by stage, before
it is trusted on the field. The aim is twofold:

1. **No motor or board damage**, at any point, including with a sensor or firmware
   fault (Phase 0 is a hard gate).
2. **Every controller stage provably does what the design says**, isolated from the
   stages around it, with the calibration values it depends on measured first.

Work through the phases in order. Each test lists its purpose, setup, firmware
build, commands, what to look at, pass criteria, and what a failure points at.
Record results in the table at the end. When a test fails, stop and fix before
moving on: later phases assume the earlier ones passed.

## Contents

- [Controller stages](#controller-stages)
- [Setup and tools](#setup-and-tools)
- [General safety rules](#general-safety-rules)
- [Phase 0: build, flash, and motor protection (gate)](#phase-0-build-flash-and-motor-protection-gate)
- [Phase 1: calibration isolation](#phase-1-calibration-isolation)
- [Phase 2: output stages on the stand (S7-S13)](#phase-2-output-stages-on-the-stand-s7-s13)
- [Phase 3: closed-loop stages on the floor (S1-S6)](#phase-3-closed-loop-stages-on-the-floor-s1-s6)
- [Phase 4: integrated performance](#phase-4-integrated-performance)
- [Results](#results)

## Controller stages

Stage numbers are used throughout (firmware comments, the 1 kHz stage capture, the
checkers and the Foxglove stage view).

| Stage | What | Where |
|---|---|---|
| S1 | Heading target PT1 (T = 0.1 s; target jumps > 0.05 rad pass through) | `maneuvers/global_position.rs` |
| S2 | Trajectory re-solved every tick from the current reference state; angular velocity limit min(2.94 m/s² / \|v_xy\|, max) | `control_context.rs`, `maneuvers/global_position.rs` |
| S3 | Reference acceleration: XY from the previous tick's plan at t = dt (0 on a fresh start); θ from Δω/dt, clamped | `control_context.rs` |
| S4 | Tracking error (reference − estimate) and anti-jitter scales (error / threshold, ≤ 1; 10 mm, 0.01 rad) | `calc_tracking_setpoints` |
| S5 | Feedback: XY P (K 8, saturates at 2 m/s) → robot frame; θ P (K 8, ≤ 8 rad/s) plus rate feedback 2·(ω_ref − ω_gyro); all scaled by S4 | `calc_tracking_setpoints` |
| S6 | Tracking output (robot frame): reference velocity rotated by the heading error + feedback; acceleration × S4 scale | `calc_tracking_setpoints` |
| S7 | Rotation compensation (rotate back by ω·dt/2), body velocity clamp → `vel_u`, `accel_u` | `body_controller.rs` |
| S8 | Feed-forward: (accel + friction(vel_u)/m) / efficiency, formed as an acceleration part and a friction part | `body_controller.rs`, `robot_model.rs` |
| S9 | Kinematics: wheel speeds from `vel_u`; wheel FF current from S8 | `robot_model.rs` |
| S10 | Wheel FF current slope limit (0.37 A per 1 ms tick); per-wheel clamp 6.63 A | `body_controller.rs`, `control_task.rs` |
| S11 | Encoder model: XY command pre-compensated by inverting a first-order lag (K, T·\|u\| + 1 ms), 10 iterations | `encoder_model.rs` |
| S12 | Wheel speed loop on the motor board (4000-count encoder, 100 Hz LPF, 1.034 A/(rad/s), anti-jitter 1.45 rad/s) | `motor-controller/bin/wheel-torque` |
| S13 | Motor current: FF + speed loop, clamp 6.65 A, I²t (11.3 A²s above 2.16 A), model voltage cap | `motor-controller/common/6step_current.c` |
| S14 | Robot (plant) | |
| S15 | State estimator (unchanged by this work; validated only where the stages depend on it) | `ateam-controls/src/state_estimation.rs` |

## Setup and tools

**Hardware**: fully assembled robot; robot stand (wheels spin freely, robot cannot
touch the floor); optional tethered ST-Link to the control board (needed for the
1 kHz capture and the defmt log); field with vision and the software stack; bench
supply with current readout or a DC clamp meter for Phase 0; IR thermometer or
thermocouple; kitchen scale and lever (Phase 1.4, optional).

**Firmware builds** (from the firmware repo root, in `nix develop`). The wheel motor
image is embedded in the control board image, so build it first whenever
`motor-controller/` changes:

```
make motor-controller--wheel-torque
cd control-board
cargo run --release --features no-private-credentials --bin control                 # normal
cargo run --release --features no-private-credentials,stage-test --bin control      # + stage bypass
cargo run --release --features no-private-credentials,hf-capture-stages --bin control        # + 1 kHz stage capture
cargo run --release --features no-private-credentials,stage-test,hf-capture-stages --bin control
```

`cargo run` flashes through the ST-Link and prints the defmt log; tee it to a file
(`... | tee /tmp/rtt.log`) when capturing. Flash the normal build (no `stage-test`,
no capture) before any free driving outside these tests.

| Feature | Adds | Use |
|---|---|---|
| `stage-test` | Stage bypass mask on radio parameter 10 (`FF_WHEEL_SLIP_COMP`, F32 0-255; survives controller resets, cleared on reboot) | isolate a stage by switching it off |
| `hf-capture-stages` | 1 kHz capture of 59 stage signals (1.6 s) starting 3.8 s after the motors enable, dumped over RTT as `HFCAP` rows | exact stage-by-stage check |
| `hf-capture` | 1 kHz actuator capture (24 signals, 2.5 s) | noise spectra |

Bypass bits: ENC_MODEL 1, ACCEL_FF 2, FRICTION_FF 4, ROT_COMP 8, XY_FB 16, W_FB 32,
ANTI_JITTER 64, SLOPE_LIMIT 128. Set with

```
ros2 service call /set_firmware_param ateam_msgs/srv/SetFirmwareParameter "{robot_id: 2, parameter_id: 10, data: [32]}"
```

Other radio parameters used here (live until reboot): `PHYS_FRICTION_MODEL` (5:
coulomb_lin, coulomb_ang, viscous_lin, viscous_ang, eff_lin, eff_ang),
`FB_POS_LINEAR` (6: K, MAX, ANTI_JITTER), `FB_POS_ANGULAR` (7: K, MAX, ANTI_JITTER,
VEL_K). A write resets the controller. The wheel speed loop is switched by the radio
bridge: `ros2 param set /radio_bridge controls_enabled.wheel_vel false` (motors run
pure current feed-forward).

**Software** (all in `controls/analysis/`, run from `controls/` with the workspace
sourced, extended telemetry DIP switch on):

| Tool | Does |
|---|---|
| `ros_scripts/stand_test.py` | Stand sequences (`kinematics`, `speed-step`, `accel`, `hold`) with a safety monitor; sets the bypass mask and wheel loop; `--analyze` prints per-plateau wheel speed checks |
| `ros_scripts/small_move_test.py` | Tethered position moves (±0.25 m box) with a safety monitor |
| `ros_scripts/replan_test.py`, `theta_ramp_test.py`, `vel_test.py` | Replanning, rotation ramps, velocity commands |
| `ros_scripts/telem_record.py` | Record extended telemetry (incl. trajectory, `vel_u`, `accel_u`) to npz |
| `telem_stage_check.py` | Stage checks visible at 100 Hz (S9, S11 gain, S12, S13 limits and voltage cap) |
| `hf_capture_decode.py`, `hf_stage_check.py` | Decode a 1 kHz capture; recompute every stage S4-S11 from its captured inputs and report residuals |
| `stage_model.py` | Python mirror of the stages used by both checkers |
| `calibration/*.py` | Vision latency / noise / age smoke test, efficiency and friction, encoder model fit |
| `foxglove/controls_stages.json` | Foxglove stage view (`/analysis_stages`); the existing `controls_analysis_*.json` views for position / velocity / acceleration |

The checkers were verified against the host simulation of this controller: all
checks pass on simulated captures, and a deliberately wrong efficiency, feedback
gain or bypass claim fails exactly the expected stage.

## General safety rules

- Until Phase 0 passes, the robot is on the stand or on the bench only.
- On the floor, always use a test script with a safety monitor (tether box, speed,
  current, telemetry and vision staleness); keep a hand on the e-stop / kill switch.
  The firmware stops the robot itself 0.5 s after commands stop.
- After any test that drove high current, touch-check (or IR) motors and the JST
  ACHF phase and ZE power connectors. These connectors are rated 2.5 A and 2 A per
  contact, below the 6.65 A burst limit: only short bursts are fine (Phase 0.6).
- Abort and investigate on: any `master_error`, any `wheel FF current clamped`
  warning outside Phase 0.5, unexpected `torque_limited`, motor or connector too hot
  to hold, burning smell, or any wheel spinning that should not.
- Note the robot ID and firmware commit for every recording.

## Phase 0: build, flash, and motor protection (gate)

### 0.1 Builds and versions

All four control board variants (normal, `stage-test`, `hf-capture-stages`, both) and
the wheel image build without new warnings. Flash the normal build. Read back
parameters 5, 6, 7 (`/get_firmware_param`) and check they match the compiled
defaults (friction 2.57 N / 0.097 N·m, efficiency 0.72 / 0.72; XY 8 / 2 / 0.01; θ 8 /
8 / 0.01 / 2). On the normal build, parameter 10 must be rejected.

### 0.2 Current clamp and I²t (motor board)

Purpose: the wheel firmware never applies more than 6.65 A, and falls back to the
continuous rating after its I²t budget.

Setup: wheel stalled (lever-and-scale fixture or wheel held by the stand clamp),
`profile-wheel-torque-level` (or `profile-wheel-torque`) control board image, bench
supply current or clamp meter on one motor lead.

1. Command 3 A, then 6 A, then 8 A, each for 1 s. Measured phase current follows
   the setpoint up to 6.65 A and is clamped there (8 A → ≤ 6.65 A).
2. Command 6.6 A held for 3 s. Expect full current for ~0.29 s
   (11.3 A²s / (6.65² − 2.16²) A²), then a drop to ≤ 2.2 A continuous.
3. Wait 10 s, repeat: the budget recovers (it is not latched).

Fail → wheel firmware limits (`main.h`, `6step_current.c`): do not continue.

### 0.3 Voltage cap, normal and with a current-sense fault

Purpose: the model voltage cap (V ≤ R·(1.25·|I_cmd| + 0.5 A) + back-EMF) bounds the
motor current even if the current sense reads wrong.

1. Normal image, stand, `stand_test.py --test accel --wheel-loop off`, then
   `telem_stage_check.py` on the recording: "motor voltage command − voltage cap"
   ≤ 0.5 V; the cap is rarely active (< 5 % of rows).
2. Fault injection: in `motor-controller/bin/wheel-torque/motor_config.h` uncomment
   `#define CS_FAULT_INJECT_PCT 50U` (the build prints a `#warning`), rebuild the
   wheel image and the control board, flash. The current sense now reads half the
   real current, so without the cap the loop would drive twice the command. Wheel
   stalled, command 1 A then 2 A for 1 s each (bench current readout):
   - expected real current ≤ 1.25·I + 0.5 A (≤ 1.75 A, ≤ 3.0 A), not 2 A / 4 A;
   - with the wheel free on the stand, the wheel speed stays bounded
     (back-EMF term) and the current does not run away.
3. Comment the define back out, rebuild, reflash, and confirm the warning is gone.
   **Never leave the fault build on a robot.**

Residual risk to note: with a sense failure the cap still allows ~8.8 A for ~0.3 s
and ~3.2-3.5 A continuous; there is no latched sense-fault detection yet.

### 0.4 Control board per-wheel FF clamp

Purpose: the control board clamps each wheel's FF current to 6.63 A (and logs
`wheel FF current clamped`) instead of dropping all four wheels.

Stand, `stage-test` + `hf-capture-stages` build, wheel loop off:
`stand_test.py --test accel --accel 6 --pulse 0.15 --wheel-loop off`. In the decoded
capture (`hf_capture_decode.py --out cap.npz`), `iff*` saturates at ±6.63 A while
`itgt*` exceeds it, `itot*` ≤ 6.65 A, and the defmt log shows the rate-limited
warning. `hf_stage_check.py --mode open` passes S10.

### 0.5 Command loss and stop

With the robot on the stand running `stand_test.py --test kinematics --bypass 32`
(stage-test build), kill the script (Ctrl-C) mid-plateau and, separately, stop the
radio bridge. The wheels stop within 0.5 s of the last command. Also check the
script's own trips: unplug the radio link (telemetry stale) and confirm BCM_OFF.

### 0.6 Thermal

Floor, tethered, `small_move_test.py --dx 0.2 --cycles 20 --hold 0.5 --amax 3`
(about 1 min). Immediately after, measure motor case and the JST ACHF / ZE connector
housings. Pass: connectors < 60 °C, motors < 70 °C. Repeat after Phase 4 with its
hardest move set.

## Phase 1: calibration isolation

Several values the controller depends on are nominal or were scaled from the
reference design, not measured on this robot. Measure them before judging the
stages: a stage that looks wrong is often a wrong calibration value.

| Value | Status | Test |
|---|---|---|
| Wheel order, sign, radius, geometry | nominal | 1.3 |
| Encoder counts, hall / encoder agreement | nominal | 1.3 |
| Motor torque constant 0.0335 N·m/A, current sense | datasheet | 1.4 |
| Speed loop gain / anti-jitter (scaled) | not tuned here | 1.5 |
| Mass 2.7 kg, inertia 0.008 kg·m² | nominal | 1.6 |
| Friction 2.57 N / 0.097 N·m, efficiency 0.72 / 0.72 | scaled from the reference | 1.7 |
| Encoder model K, T | untuned starting point | 1.8 |
| Gyro bias, vision latency / noise / age | per robot / setup | 1.1, 1.2 |

### 1.1 IMU at rest

Robot still on the floor, 30 s: `telem_record.py -r N --duration 30 --out rest.npz`.
Gyro mean |bias| < 0.01 rad/s and std < 0.005 rad/s; estimate heading drift
< 1°/min with vision off. Otherwise recalibrate the IMU (hold ENTER while powering
on, robot upright and still).

### 1.2 Vision: latency, noise, age smoke test

Run once per field setup (any robot), in this order (`calibration/README.md`):

1. `calibration/vision_noise.py` — vision noise at rest (expect ~1 mm, ~0.01 rad).
2. `calibration/vision_latency.py` — two fast rotations; |shift| ≤ 3 ms means
   `DEFAULT_VISION_MIN_LATENCY_US` is right.
3. **Vision age smoke test**: `calibration/vision_age_smoke.py --home=... --heading-ref ...`
   (10 s at rest, then one rotation out and back). `vision_insert_age_us` should be
   the wall time from the camera exposure to the robot receiving the measurement.
   The robot estimates the clock offset assuming its fastest packet took the minimum
   latency, so the test checks plausibility, not an absolute truth:
   - A. distribution: min age ≈ min latency (± 5 ms), spread p95 − p5 between 1 and
     40 ms, p99 below the 130 ms acceptance, no trend over time (< 0.05 ms/s, i.e.
     no clock drift), < 2 % rejected as too old;
   - B. host leg: host receive − SSL-Vision `t_capture` (when the vision PC clock is
     synced to the host). The robot's median age minus this must be positive and
     < 30 ms (the radio leg plus any camera delay before `t_capture`); a negative
     value means the age is underestimated;
   - C. motion: the vision heading at its EKF time lines up with the integrated
     gyro within 5 ms.
   Also glance at the ages in the Foxglove `controls_analysis_robot_time.json`
   view (`vision_age_accepted_ms`) for steps after reboots or vision restarts.

### 1.3 Wheel kinematics and encoders (stand)

`stage-test` build. Velocity plateaus ±x, ±y (0.5 m/s), ±w (4 rad/s, needs W_FB
bypassed because the gyro reads 0 on the stand):

```
python3 analysis/ros_scripts/stand_test.py -r N --test kinematics --bypass 32
python3 analysis/ros_scripts/stand_test.py --analyze analysis/data/stand/stand_kinematics_*.npz
```

Pass: every wheel's plateau speed within 5 % of `vel2wheel · cmd` with the right
sign; speed error (setpoint − encoder) rms < 0.5 rad/s on plateaus; hall speed
agrees with the encoder within 2 % (Foxglove stage view, wheel speed panels). Watch
the robot: +x spins the wheels so the robot would drive forward, +w
counter-clockwise. Failure: negative ratio → motor or encoder sign; a wheel at ~0
with another too high → swapped motor order; all off by the same factor → wheel
radius or encoder counts.

### 1.4 Torque constant and current sense (bench)

`profile-wheel-torque` (no fixture): the current-sense estimates agree with each
other and with the setpoint within 10 % from 0.5 A to 6 A.
`profile-wheel-torque-level` (lever on a scale, optional): torque / current within
10 % of 0.0335 N·m/A. If off by more, set `DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT`
(or test live with parameter 4) and note it: Kt scales every FF current.

### 1.5 Speed loop (stand)

`hf-capture` (actuator set) build, ST-Link attached:

```
python3 analysis/ros_scripts/stand_test.py -r N --test speed-step --bypass 1   # stage-test + hf-capture: enc model off
python3 analysis/hf_capture_decode.py /tmp/rtt.log --out step.npz --plot
```

The capture starts 3.8 s after the motors enable; the speed-step sequence puts the
first step inside the capture window. Look for: rise to 90 % within ~30 ms of a
0.5 m/s step, overshoot < 20 %, no sustained oscillation, no limit cycle at
standstill (wheel speed noise < 0.3 rad/s rms at rest, `hold` test). Also run
`telem_stage_check.py` on the stand recording: the speed-loop gain fit is
informational (1.03 nominal). Oscillation → lower the gain in
`motor-controller/bin/wheel-torque/main.h`; sluggish → check the encoder LPF.

### 1.6 Mass and inertia

Weigh the robot (battery in): within 5 % of 2.7 kg, else set `DEFAULT_PHYS_MASS`.
Inertia stays nominal unless Phase 4 rotation tracking shows a consistent
acceleration-phase error (then estimate it from open-loop rotation accelerations in
1.7).

### 1.7 Friction and efficiency (floor)

`calibration/efficiency_friction.py` (fit, then `--validate` candidates through
parameter 5). Additional isolation run, open loop with no friction FF and no speed
loop, so the robot's response is the plant alone:

```
ros2 param set /radio_bridge controls_enabled.wheel_vel false
ros2 service call /set_firmware_param ... "{robot_id: N, parameter_id: 5, data: [0, 0, 0, 0, 1, 1]}"
```

then gentle `LOCAL_ACCEL_OPEN_LOOP` pulses (`vel_test.py` / `stand_test.py`-style
sequences on the floor, tethered, 0.5-1.5 m/s²): breakaway current per direction
(wheels start turning) and the slope of a(F) give Coulomb and efficiency
independently of the closed-loop fit. Agreement within 20 % with the fit; restore
parameter 5 and the wheel loop afterwards (reboot restores both).

### 1.8 Encoder model K, T (floor)

`calibration/encoder_model_fit.py --home=... --heading-ref ...` (three tethered
moves). Prints K, T per axis and the rms of the current values. Change
`ENC_MODEL_K` / `ENC_MODEL_T` only if the fit is clearly better and repeats over two
runs.

## Phase 2: output stages on the stand (S7-S13)

On the stand the feedback stages see almost nothing (no vision, gyro ≈ 0), so the
output path can be checked in isolation with open-loop and velocity commands. Use
the `stage-test` + `hf-capture-stages` build with the ST-Link, logging RTT to a file.

### 2.1 Exact stage check, open loop

```
python3 analysis/ros_scripts/stand_test.py -r N --test accel        # capture covers the first pulses
python3 analysis/hf_stage_check.py /tmp/rtt.log --mode open --plot open.png
```

Every check passes: S0 no skipped ticks; S7 `vel_u` = rot(−ω·dt/2)·vel_track; S8
accel FF = accel_u / 0.72 and friction FF from `vel_u` (roller direction factor,
1 cm/s and 1 mrad/s deadbands); S9 kinematic wheel speeds and FF current; S10 slope
limit (max step 0.37 A) and clamp; S11 encoder model replay; S13 total current ≤
6.65 A. Residual plots should be quantization noise only.

Repeat with `--test kinematics --bypass 32` and `--mode vel --bypass 32`, and with
`--wheel-loop off` (then S13 total current = FF current).

### 2.2 Bypass A/B, one stage at a time

For each bit, run the same `accel` (or `kinematics`) sequence with the bit set, run
`hf_stage_check.py ... --bypass <mask>` (the checker models the bypass) and look for
the expected signature in the capture / Foxglove stage view:

| Bypass | Expected signature |
|---|---|
| ENC_MODEL (1) | sent wheel speeds = kinematic wheel speeds; the noise gain line reads ~1× instead of ~8× |
| ACCEL_FF (2) | `ffacc_*` = 0; FF current only during motion (friction); wheels lag more on the stand |
| FRICTION_FF (4) | `fffric_*` = 0; on the floor (Phase 3) the robot lags at constant speed |
| ROT_COMP (8) | `vu` = `vtrk` exactly (on the stand ω_est ≈ 0, so no visible change: confirm on the floor) |
| SLOPE_LIMIT (128) | FF current steps in one tick |
| W_FB (32) | `rate_fb_w` = 0, `vtrk_w` = reference ω |

Each run must still pass all checks with the matching `--bypass`, and must fail
the bypassed stage's check when run without `--bypass` (a bypass bit that does
nothing would pass both).

### 2.3 Telemetry-level check and Foxglove

On every stand recording run `telem_stage_check.py` (expect all PASS: steady-state
S11 gain x 1.000 / y 1.053, S9 FF = setpoint with the wheel loop off, S13 limits,
voltage cap margin) and open the recording (or the live robot) in Foxglove with
`foxglove/controls_stages.json`: FF current tracks the measured current with the
loop off; the speed-loop share stays small on plateaus; voltage command stays below
the cap model line.

## Phase 3: closed-loop stages on the floor (S1-S6)

Floor, vision on, tethered, `stage-test` + `hf-capture-stages` build with the
ST-Link where a capture is needed (the capture starts 3.8 s after motors enable: start
the move about 3.5 s after sending the first command, or use `--hold 3.5`).
Everything through `small_move_test.py` / `replan_test.py` / `theta_ramp_test.py`.

### 3.1 Exact stage check, closed loop

`small_move_test.py --dx 0.2 --cycles 1 --hold 3.5` then
`hf_stage_check.py /tmp/rtt.log --mode track`: all S4-S11 checks pass (anti-jitter
scales, XY P in the robot frame, θ P and rate feedback, tracking velocity and
acceleration, then the output stages). Repeat with a sideways move and with
`--dx 0.15 --dy 0.15 --dtheta-deg 90`.

### 3.2 Standstill hold and anti-jitter (S4)

Robot holding position 20 s, Foxglove stage view: errors stay inside 10 mm /
0.01 rad (so the scales sit below 1); no limit cycle (wheel current noise < 0.3 A
rms; no audible buzz); heading hold does not toggle friction FF continuously (look
at `fffric_w` in a capture). A/B with ANTI_JITTER (64) bypassed: holding gets
noisier (expected) but not unstable.

### 3.3 Heading target filter (S1)

`theta_ramp_test.py` and small rotation steps (5°, 15°, 90°) in position mode. In a
capture or the position view: a target change < 0.05 rad is low-passed (T = 0.1 s,
reference heading follows a first-order curve); a larger step passes straight to
the trajectory. Fail → `OrientTargetLag` in `global_position.rs`.

### 3.4 Per-tick re-solve and reference acceleration (S2, S3)

`replan_test.py` (target moves while driving): reference position and velocity
stay continuous through every replan (no steps in the Foxglove trajectory curves);
S3: in a capture, `ref_a*` matches the finite difference of `ref_v*` within
quantization and is 0 on the first tick after a fresh start. Arrival: the reference
settles without bang-bang chatter at the target.

### 3.5 Centripetal limit (S2)

`small_move_test.py --dx 0.2 --dtheta-deg 90 --vmax 1.5` and a sine sweep: in the
capture, |ref_vw| ≤ 2.94 / |ref_vxy| whenever the linear speed is above ~0.2 m/s.

### 3.6 Feedback isolation (S5)

- XY_FB (16) bypassed: the robot follows the trajectory by feed-forward only and
  drifts; the tracking error grows roughly with friction mismatch. This bounds how
  much the feedback is doing.
- Gain check: hold position, give the robot a small push (2-3 cm); the error decays
  with a time constant ~1/K = 0.125 s (XY) without overshoot beyond a few mm.
- Saturation: error > 0.25 m (MAX / K) with vision restarts the trajectory from the
  estimate (push the robot ~30 cm while holding, inside the tether box): the
  reference jumps to the estimate instead of a 2 m/s correction.

### 3.7 Rotation compensation (S7)

Drive a straight line while rotating (`--dx 0.2 --dtheta-deg 90`), with and without
ROT_COMP (8): without it the path bows sideways during rotation; with it the
sideways error is smaller.

### 3.8 Divergence recovery

Hold position and block the robot by hand: past the divergence thresholds (1 m,
1.57 rad, 5 m/s, 10 rad/s) the robot brakes and resets rather than pushing at full
current. With the default thresholds this is hard to trigger safely inside the
tether box: lower them through parameter `ERROR_TRACKING_DIVERGENCE_THRESHOLD` for
the test (e.g. 0.05 m).

## Phase 4: integrated performance

Normal build (no stage-test). Move set at increasing acceleration limits, tethered:

```
python3 analysis/ros_scripts/small_move_test.py -r N --dx 0.2 --cycles 3 --amax {1,2,3}
python3 analysis/ros_scripts/small_move_test.py -r N --dy 0.2 --cycles 3 --amax {1,2,3}
python3 analysis/ros_scripts/small_move_test.py -r N --dx 0.15 --dy 0.15 --dtheta-deg 90 --cycles 3
```

(`calibration/common.py: run_move_set` reports the same metrics.) Compare with the
host simulation of this controller at 2 m/s²: forward 0.5 m tracking lag ~15 mm,
sideways ~20 mm, settle ~0.95 s. Pass for a first field release: XY tracking rms
within 2× the simulation, final error < 5 mm, heading error < 2°, no
`torque_limited` outside the acceleration phases, no trips, Phase 0.6 thermal check
passes afterwards. Then A/B the calibration candidates from Phase 1 through radio
parameters on this set before changing compiled constants.

## Results

| Test | Robot | Commit | Date | Result | Notes / values |
|---|---|---|---|---|---|
| 0.1 builds, params |  |  |  |  |  |
| 0.2 clamp, I²t |  |  |  |  |  |
| 0.3 voltage cap (normal / fault) |  |  |  |  |  |
| 0.4 FF clamp |  |  |  |  |  |
| 0.5 command loss |  |  |  |  |  |
| 0.6 thermal |  |  |  |  |  |
| 1.1 IMU |  |  |  |  |  |
| 1.2 vision latency / noise / age |  |  |  |  |  |
| 1.3 kinematics |  |  |  |  |  |
| 1.4 Kt, current sense |  |  |  |  |  |
| 1.5 speed loop |  |  |  |  |  |
| 1.6 mass |  |  |  |  |  |
| 1.7 friction, efficiency |  |  |  |  |  |
| 1.8 encoder model |  |  |  |  |  |
| 2.1 stage check open / vel |  |  |  |  |  |
| 2.2 bypass A/B |  |  |  |  |  |
| 2.3 telemetry check |  |  |  |  |  |
| 3.1 stage check closed loop |  |  |  |  |  |
| 3.2 hold, anti-jitter |  |  |  |  |  |
| 3.3 heading filter |  |  |  |  |  |
| 3.4 re-solve, ref accel |  |  |  |  |  |
| 3.5 centripetal limit |  |  |  |  |  |
| 3.6 feedback isolation |  |  |  |  |  |
| 3.7 rotation compensation |  |  |  |  |  |
| 3.8 divergence recovery |  |  |  |  |  |
| 4 move set |  |  |  |  |  |
