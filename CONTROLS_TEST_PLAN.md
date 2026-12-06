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
| S12 | Wheel speed loop on the motor board (4000-count encoder, 100 Hz LPF, 0.3 A/(rad/s), anti-jitter 1.57 rad/s) | `motor-controller/bin/wheel-torque` |
| S13 | Motor current: FF + speed loop, clamp 6.65 A, I²t (11.3 A²s above 2.12 A) | `motor-controller/common/6step_current.c` |
| S14 | Robot (plant) | |
| S15 | State estimator (unchanged by this work; validated only where the stages depend on it) | `ateam-controls/src/state_estimation.rs` |

## Setup and tools

**Hardware**: fully assembled robot; robot stand (wheels spin freely, robot cannot
touch the floor); optional tethered ST-Link to the control board (needed for the
1 kHz capture and the defmt log); field with vision and the software stack; bench
supply with current readout or a DC clamp meter for Phase 0; IR thermometer or
thermocouple; kitchen scale and lever (Phase 1.4, optional).

**Firmware builds** (from the firmware repo root, in `nix develop`). Flash through
`make`: it rebuilds the wheel and kicker images, embeds their image hashes in the
control board ELF, then flashes that ELF with `probe-rs run` (which prints the defmt
log). Plain `cargo run` relinks without the hashes, so the motor boards keep their old
image without any warning.

```
make control-board--control--run                                                           # normal
make control-board--control--run additional_control_cargo_flags=--features=stage-test       # + stage bypass
make control-board--control--run additional_control_cargo_flags=--features=hf-capture-stages # + 1 kHz stage capture
make control-board--control--run additional_control_cargo_flags=--features=stage-test,hf-capture-stages
```

`make` builds with the private WiFi credentials (the public ones are placeholders);
add `NO_ATEAM_WIFI_CREDENTIALS=true` only when the private credentials are missing.
Tee the output to a file when capturing (`... | tee /tmp/rtt.log`, or run it under
`script -qfec '...' /tmp/rtt.log` to keep the colors). Flash the normal build (no
`stage-test`, no capture) before any free driving outside these tests. The radio
bridge needs a game controller out of HALT (local multicast GC: bringup with
`gc_use_multicast:=true`, FORCE START).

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
coulomb_lin, viscous_lin, coulomb_ang, viscous_ang, eff_lin, eff_ang),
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
| `telem_stage_check.py` | Stage checks visible at 100 Hz (S9, S11 gain, S12, S13 limits and current tracking) |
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
  current, telemetry and vision staleness).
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
defaults (friction 3.97 N / 0.097 N·m, efficiency 0.72 / 0.72; XY 8 / 2 / 0.01; θ 8 /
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
   (11.3 A²s / (6.65² − 2.12²) A²), then a drop to ≤ 2.15 A continuous.
3. Wait 10 s, repeat: the budget recovers (it is not latched).

Fail → wheel firmware limits (`main.h`, `6step_current.c`): do not continue.

### 0.3 Voltage cap (N/A)

Removed. The model voltage cap added on this branch was taken out of the wheel
firmware: the motor needs more voltage than the R/Ke model predicts at speed
(effective loop resistance ~1.1 Ω below 120 rad/s, rising to ~1.8 Ω at
~380 rad/s), so the cap bound at full current during normal acceleration, and the
current sense is trusted instead. Measured current tracking the setpoint is still
checked by `telem_stage_check.py` (S13).

### 0.4 Control board per-wheel FF clamp

Purpose: the control board clamps each wheel's FF current to 6.63 A (and logs
`wheel FF current clamped`) instead of dropping all four wheels.

Floor, tethered, `stage-test` + `hf-capture-stages` build, wheel loop off:
`stand_test.py --test accel --floor --accel 6 --pulse 0.03 --settle 3.9 --wheel-loop off`
(on the stand the free wheels pass the speed trip immediately; `--settle 3.9` puts
the first pulse inside the capture, and the wheels slip at 6 m/s², so analyze the
window before the trip with `--t0/--t1`). In the decoded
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
| Friction 3.97 N / 0.097 N·m, efficiency 0.72 / 0.72 | robot 2 fit + A/B (Dec 2) | 1.7 |
| Encoder model K, T | untuned starting point | 1.8 |
| Gyro bias, vision latency / noise / age | per robot / setup | 1.1, 1.2 |

### 1.1 IMU at rest

Robot still on the floor, 30 s: `telem_record.py -r N --duration 30 --out rest.npz`.
Gyro mean |bias| < 0.01 rad/s and std < 0.005 rad/s; estimate heading drift
< 1°/min with vision off. Otherwise recalibrate the IMU (hold ENTER while powering
on, robot upright and still).

### 1.2 Vision: latency, noise, age smoke test

Run once per field setup (any robot), in this order (`calibration/README.md`):

1. `calibration/vision_latency.py` — two fast rotations; |shift| ≤ 3 ms means
   `DEFAULT_VISION_MIN_LATENCY_US` is right. First: the noise step's moving
   comparison depends on the latency.
2. `calibration/vision_noise.py` — vision noise at rest (expect ~1 mm, ~0.01 rad).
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
informational (0.30 nominal). Oscillation → lower the gain in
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
1 cm/s and 10 mrad/s deadbands); S9 kinematic wheel speeds and FF current; S10 slope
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
measured current tracking the setpoint) and open the recording (or the live robot) in Foxglove with
`foxglove/controls_stages.json`: FF current tracks the measured current with the
loop off; the speed-loop share stays small on plateaus.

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

## Open issues

- **Control loop scheduling lag.** The defmt log shows `control loop scheduling
  lagged. Expected 1000us loop period, but got 1200-1330us` (and the matching
  ErrorTelemetry), from radio connect onwards, with the motors on or off; the count
  varies from none to dozens per boot. Already present at 31d65c1. Not defmt output
  (RTT is non-blocking and almost nothing else logs while idle). Suspect another task
  on the main cooperative executor (radio first: UART receive, CRC, telemetry
  packing; then power, IMU, kicker) running ~200-330 us between awaits. To do: time
  each task's poll, or move the control task to its own interrupt executor.
  During a radio reconnect the log also showed `radio loop is connected and taking
  >10ms to complete ... Loop execution time 197644` (us).
- **Angular friction FF chatter (worked around, revisit).** With gyro noise in
  `vel_u_w` (0.01-0.09 rad/s) above the 1 mrad/s deadband, the ω Coulomb FF
  (±16.85 rad/s² at the motors, ±0.31 / ±0.43 A per wheel) flipped sign nearly every
  tick, at rest (3.2) and while driving, where it excited wheel bursts past the
  60 rad/s monitor (0.6). Changed: the friction FF now takes its direction from the
  reference velocity (`ManeuverSetpoints::body_vel_ref`, no feedback) instead of
  `vel_u`. Revisit: the root cause may be elsewhere (gyro noise level, rate-feedback
  gain/anti-jitter in velocity mode, the 1 mrad/s / 1 cm/s deadbands, or the wheel
  bursts themselves).
  Follow-up (Phase 4): with the direction from the reference only, holds stuck
  5-10 mm / ~0.6° short (no friction FF for the position-feedback correction).
  `body_vel_ref` now includes the position P terms (xy and θ) and excludes only the
  angular rate feedback (the gyro-noise path). That put θ P (8·e·|e|/0.01 rad) on
  the 1 mrad/s ω deadband at ~1.1 mrad error, inside vision noise: a 20 s hold
  showed ~6 friction toggles/s (0.3 A steps, 7.7 current sign flips/s/wheel). The ω
  deadband is raised to 10 mrad/s (≈3.5 mrad error, matching the 1 cm/s xy
  deadband's ≈3.5 mm).
- **S8 checker edge case (resolved).** The half-Coulomb tick in the 0.4 capture was
  a row lost to RTT overflow and filled by interpolation. The decoder now saves a
  `valid` mask and `hf_stage_check.py` excludes lost rows from every check.
- **ROS shared-memory delivery stalls (host setup).** After a long bringup session
  with many short-lived test nodes, new subscribers saw the radio bridge's publishers
  but received no messages and service replies timed out (2026-12-02, twice, ~8 min
  each), while the bridge was still exchanging packets with the robot. Forcing UDP
  (`export FASTDDS_BUILTIN_TRANSPORTS=UDPv4` in the test shell) restored it
  immediately; restarting the bringup should too. If test scripts see no telemetry,
  check this first.
- **Vision age ~15 s oscillation.** Applied vision ages (`vision_insert_age_us`)
  swing in a bounded band (median 64-74 ms, p5 56-69 ms) with a period of roughly
  15 s, robot 2, 2026-12-02. Not clock drift (robot vs host 15 ppm; host leg
  t_capture -> host receive steady at 10.0 ms). Hypothesis: beat between the camera
  frame rate and the radio bridge's 60 Hz command timer (vision is only forwarded on a
  command send, so each frame waits 0-16.7 ms). If so it is real latency, correctly
  estimated (gyro alignment +1 ms). To check: log the bridge's send time per forwarded
  vision sample and compare (send - t_capture) against the robot's age; if confirmed,
  consider forwarding vision as soon as it arrives.
- **Wheel bursts while driving (not the friction chatter).** After the friction
  fix, the 0.6 move at 2 m/s² still tripped the 60 rad/s monitor in cycle 3: front
  wheels at 2-4x their kinematic speed (FR 61 vs 16 rad/s) at ~3 A per wheel,
  varying sample to sample. The clean 20-cycle run with ω friction zeroed was luck.
  Next: 1 kHz capture during a 2 m/s² move (wmeas vs kinematic per tick) to tell slip
  from encoder glitches; check floor and rollers.
- **Wheel-speed spikes while driving.** Single-sample (10 ms) excursions >10 rad/s
  from the kinematic speed on all wheels (~3 % of samples) during 2 m/s² moves;
  none at rest. Check encoder velocity estimate vs real slip (1.3 / 1.5).
- **Motor board freezes (investigate).** Robot 2's BL motor board stopped
  responding twice: during 0.4 (2026-12-02; reseating the connector and reflashing
  recovered it) and at the start of the 2 m/s² sideways move in
  `move_set_check.py` (2026-12-04, after `fwd` at 2 m/s² ran normally). Its
  telemetry froze on one packet (current setpoint 0, encoder 0, bus and motor
  voltage command both 22.82 V) and stayed frozen at idle until power cycle.
  Suspect the wheel firmware hanging on its 100 ms command timeout (`COMP_MODE` in
  `system.h`); also check the connector / supply under high current (it froze on
  the highest-current move). Safety gap: neither the control board nor the test
  scripts' safety monitor detect a frozen motor board; the controller kept driving
  the other three wheels, BR ran at the 6.65 A clamp into its I²t limit, and the
  robot oscillated ±0.05 m / ±0.5 rad around the hold (recording
  `/tmp/move_set_side_2.npz`). To do: find the cause; add stale-motor-telemetry
  detection (control board: stop or flag; safety monitor: BCM_OFF).

## Results

| Test | Robot | Commit | Date | Result | Notes / values |
|---|---|---|---|---|---|
| 0.1 builds, params | 2 | 31d65c1 | 2026-11-30 | PASS | All 4 variants + wheel image build; all warnings predate a170858. Params 5/6/7 = defaults; 10 rejected ("Invalid parameter name."). Flashed with private credentials (public ones have no real SSID). |
| 0.2 clamp, I²t | 2 (FL) | 31d65c1 + preset mode | 2026-11-30 | PASS (firmware sense) | Stall pulses. 3 A tracked (mean 2.99 A). Applied setpoint clamped to 6.65 A for an 8 A command. torque_limited / drop to 2.16 A at 363 ms (6 A, predicted 361), 288 ms (8 A→6.65, predicted 286), 293 and 299 ms (6.6 A, predicted 291). Mean measured current 2.11-2.29 A after the drop. Budget recovered by the second 6.6 A pulse 3.3 s after the 8 A pulse (not latched). Sense ripple ±0.4 A at stall; peak estimate 7.03 A. No external meter reading (accepted on firmware sense by Nick). |
| 0.3 voltage cap | 2 | — | 2026-11-30 | N/A | Cap removed from the wheel firmware (bound at full current during normal acceleration; current sense trusted). Found while testing it: the wheel speed loop limit-cycled at ±6.65 A (gain lowered to 100 mA/(rad/s), anti-jitter 1.57 rad/s) and BCM_OFF / timeouts left the loop running (motors now switched off); the hall direction decode was swapped relative to the commutation tables (fixed; it also inverted the model current estimate). |
| 0.4 FF clamp | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | Floor, tethered (`stand_test.py --test accel --floor --accel 6 --pulse 0.03 --settle 3.9 --wheel-loop off`; the stand spins free wheels past the trip). FR target 7.83 A → iff 6.63 A; slope 0.37 A/tick; itot ≤ 6.63 A; `wheel FF current clamped` logged. `hf_stage_check --mode open --t0 0.10 --t1 0.175` (before the slip trip): S0, S7-S11 consistency, S10 (sent current, max step 0.369 A), S13 pass. Open-mode S6 w, S8 friction xy and S11 replay fail (checker never validated in open mode; see 2.1). Wheels slip at 6 m/s² (~3-4 N/wheel traction). |
| 0.5 command loss | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | Script stops publishing (bridge timeout → BCM_OFF) and BCM_OFF: all wheels to MOTOR_OFF (mct 0), after the stop-path fix (before it, the wheel speed loop kept running on BCM_OFF). Bringup killed mid-hold (floor, loop on): last telemetry at robot t 333.730 s, firmware locked out at 334.370 s (~0.64 s), then radio reconnect; stand_test tripped on stale telemetry → BCM_OFF. |
| 0.6 thermal | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | `small_move_test.py --home=0.3,0,3.14 --heading-ref 3.14 --dx -0.2 --cycles 20 --hold 0.8 --vmax 1.0 --amax 2 --box 0.4` (radio param 5 with coulomb_ang = 0): 20 cycles, no trip, |I| rms 1.6 A, max 4.3 A; motor and connector temperatures fine (Nick). At --amax 3, and at 2 with the angular friction FF on, single wheels burst past the 60 rad/s monitor (ω friction FF flipping ±16.85 rad/s² every tick during moves). With it off, single-sample wheel-speed spikes (>10 rad/s off kinematic, ~3 % of samples, all wheels) remain: follow up in 1.3 / 1.5. --hold 0.5 with the default --vmax 0.3 never completes a 0.2 m stroke. |
| 1.1 IMU | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | 30 s at rest, motors off: gyro mean -0.18 mrad/s (< 10), std 1.6 mrad/s (< 5); gyro-only drift -0.62 °/min (< 1); fused heading slope -0.013 °/min, ptp 3.7 mrad. |
| 1.2 vision latency / noise / age | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS (B informational) | Noise at rest 0.2-0.3 mm, 0.12°; estimate error at rest 0.6-1.1 mm, moving 1.0-3.2 mm (--amax 1.5). Latency: shift +4/+5 ms then -1/-2 ms (not repeatable, inside ±3 on the repeat): keep 56 ms. Age smoke: A ages p1 56 / p50 68 / p99 99 ms, 0 rejected; the "+0.32 ms/s trend" is a bounded ~15 s oscillation (median 64-74 ms over 90 s; robot vs host clock 15 ppm), consistent with the bridge forwarding vision only on its 60 Hz command timer. B: host leg 10.0 ms, robot median age − host leg 58 ms (> 30): radio + pre-t_capture camera delay; end-to-end age is gyro-validated (C: +1 ms). C PASS. |
| 1.3 kinematics |  |  |  |  |  |
| 1.4 Kt, current sense |  |  |  |  |  |
| 1.5 speed loop |  |  |  |  |  |
| 1.6 mass |  |  |  |  |  |
| 1.7 friction, efficiency | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS (compiled into defaults after Phase 4) | Fit (176 moving samples, --amax 1.5): efficiency_xy 0.90, coulomb_xy 3.97 N (compiled 0.72 / 2.57 N). A/B on the move set (2 repeats; XY track rms / heading / reach 5 mm): current 13.6-14.2 mm / 0.82-1.01° / some moves never reached; 3.97 N + eff 0.90: 9.8-10.5 mm / 0.87-0.89° / 0.69 s; 3.97 N + eff 0.72: 8.8 mm / 0.84° / 0.82 s. Coulomb 3.97 N clearly better; efficiency 0.72 vs 0.90 a tradeoff near noise. Candidate PHYS_FRICTION_MODEL 3.97,0,0.097,0,0.72,0.72 (apply via param 5; confirm in Phase 4 before compiling). Open-loop isolation run not done (no floor pulse script for it). |
| 1.8 encoder model | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS (keep constants) | With param 5 = 3.97 N / 0.72, two runs (--amax 1.5): x K 1.03 / 1.02, y K 0.92 / 0.87, T 0 (grid edge; 100 Hz cannot resolve T); rms 52-107 mm/s vs 59-123 with current K, T. K matches the current values; T change not justified at this resolution (check with a 1 kHz capture). An earlier run with the 2.57 N friction fitted K 0.56-0.79: that was the friction FF shortfall. |
| 2.1 stage check open / vel |  |  |  |  |  |
| 2.2 bypass A/B |  |  |  |  |  |
| 2.3 telemetry check |  |  |  |  |  |
| 3.1 stage check closed loop | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | stage-test + hf-capture-stages, param 5 = 3.97 N / 0.72 (`--phys coulomb_xy=3.97`), --amax 1.5 --vmax 1.0 --hold 3.5: +x 0.2 m, +y 0.2 m, (0.15, 0.15, 90°) all 23/23 (S0, S4-S11, S13). RTT overflow lost 380-724 of 1600 rows per capture (excluded). Peak total motor current 6.26 A on the sideways move; speed-loop gain fit 0.27-0.30 A/(rad/s). |
| 3.2 hold, anti-jitter | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | Rerun with friction direction = reference + position P and the 10 mrad/s ω deadband: 20 s hold xy rms 0.16 mm (max 0.39), heading 1.45 mrad (max 3.0), wheel current 0 A, 0 sign flips (with the 1 mrad/s deadband: 7.7 flips/s/wheel, 0.3 A steps). Stage check on (0.15, 0.15, 90°) 23/23. Earlier: 20 s position hold (friction FF from the reference): xy error rms 0.18 mm (max 0.40), heading 1.09 mrad; wheel current 0 A, 0 sign flips, wheels still. ANTI_JITTER bypassed (64): xy 0.14 mm, heading 0.77 mrad, small current sign flips 1.9/s/wheel, stable. Before the friction fix the wheel FF current flipped sign ~55/s (position) / ~63/s (velocity 0) at ±0.31-0.43 A. |
| 3.3 heading filter | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | 2° step (< 0.05 rad, filtered): reference 50 / 83 / 94 % at 0.1 / 0.2 / 0.3 s, first-order fit T 89 ms (design 100 ms). 15° step (> 0.05 rad, passes through): bang-bang S-curve, 8 / 40 / 80 / 100 % at 0.1 / 0.2 / 0.3 / 0.5 s (2·sqrt(0.26 rad / 6 rad/s²) = 0.42 s), no first-order tail. From 100 Hz telemetry (trajectory heading); the 1 kHz capture window starts 3.8 s after enable, after the step. |
| 3.4 re-solve, ref accel | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS | `replan_test.py --axis x --amax 1.5` (re-noised carrot every packet, 9 reversals, 15 s, no trip): reference speed ≤ 0.31 m/s (vmax 0.3), reference acceleration over 60 ms windows max 1.53 m/s² (amax 1.5), so no steps at any replan. S3 from the capture: ref_a = d(ref_v)/dt within the 1 m/s² per LSB quantization (median 0), 0 on the target-change tick. Capture 23/23 in track mode. |
| 3.5 centripetal limit | 2 | 31d65c1 + local fixes | 2026-12-02 | NOT TESTABLE (tethered) | The limit binds only above v·ω = 2.94 (e.g. 0.8 m/s with 3.7 rad/s). The tether monitor trips at 0.8 m/s / 4 rad/s, floor traction allows ~1.5-2 m/s², and turns are capped at 90°: rotation peaks while v is still small, so ω trips the monitor before the limit binds (tried --dx 0.3 --dtheta-deg 90 --wmax 6 --alphamax 20: gyro trip at 4.16 rad/s). Needs a larger area. In the (0.15, 0.15, 90°) move, |ω| ≤ 0.36 of the limit. |
| 3.6 feedback isolation | 2 | 31d65c1 + local fixes | 2026-12-02 | PARTIAL | XY_FB bypassed (16), +0.2 m moves, 2 cycles, --amax 1.5: tracking rms 31.9 mm (max 52.2) on feed-forward alone vs 13.9 mm (max 26.2) with feedback, so the FF carries most of the motion and the feedback halves the error. Push tests (2-3 cm decay ~0.125 s; >0.25 m restart from the estimate) not done: need a hand on the robot. |
| 3.7 rotation compensation | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS (stage exact, effect below noise) | A/B (+0.2 m with 90°, 2 cycles, --amax 1.5): lateral error rms 8.9 mm (max 18.0) with ROT_COMP, 8.4 mm (max 16.6) bypassed; along-track 12.6 / 12.4 mm. At ω ≤ 2 rad/s the compensation is ω·dt/2 ≈ 1 mrad (~1 mm/s sideways at 1 m/s), so no bow is expected at these speeds. The stage itself checks exactly (S7 in 3.1). |
| 3.8 divergence recovery |  |  |  |  |  |
| 4 move set | 2 | 31d65c1 + local fixes | 2026-12-02 | PASS (1-2 m/s²; 3 m/s² slips) | Normal build, radio param 5 = `3.97,0,0.097,0,0.72,0.72`, friction direction = reference + position P (no rate feedback), ω friction deadband 10 mrad/s; `phase4_move_set.py --amax 1 2` (+x 0.2 m, +y 0.2 m, (0.15, 0.15, 90°); 3 cycles, 1.5 s holds). 1 m/s²: XY track rms 6.3 / 10.0 / 5.8 mm, reach 5 mm 0.78-0.89 s, final 3.2-3.4 mm, 0.19-0.23° (diag90 0.77°: the 90° turn still finishing 0.3 s before the hold ends; 0.0-0.35° at the end). 2 m/s²: 10.3 / 25.6 / 10.4 mm (side 2.83° heading rms), reach 0.65-0.88 s, final 2.9-3.4 mm, 0.20-0.23°. No torque_limited while holding, no trips. Final errors sit at the friction deadbands (≈3.5 mm / 3.5 mrad of P error); before the friction-direction fix holds stuck 5-10 mm / ~0.6° short. 3 m/s² trips on wheel slip (floor traction ~3-4 N per wheel). |
