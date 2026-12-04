# Robot bring-up and calibration

Step-by-step setup for a robot running the new body controller on a new robot and/or a
new vision setup, from flashing to an accepted robot. Each step says what to run, what
to expect, and what to change when it fails. Reference values from robot 2 on the
A-Team lab field are given at each step and collected in
[Reference values](#reference-values) at the end.

- **Per vision setup** (cameras, camera settings, vision PC, SSL-Vision version): steps
  7.1-7.3, on any one robot.
- **Per robot**: everything else.

Details of each calibration script: [`controls/analysis/calibration/README.md`](controls/analysis/calibration/README.md).
Detailed controller validation (stage checks, stand tests, motor protection):
[`CONTROLS_TEST_PLAN.md`](CONTROLS_TEST_PLAN.md).

Total time: about 1.5 h for a new vision setup and robot, 45 min for another robot.

## 1. What you need

- **Code**, built: firmware `dev/nick/controls-simplify` (with the `controls`
  submodule, `git submodule update --init --recursive`) and software
  `dev/nick/new-controls` (`ateam_ws`, `colcon build`). See [`SETUP.md`](SETUP.md) for the
  firmware toolchain (Nix).
- **Robot**: charged battery, robot ID set, **extended telemetry on** (control board
  DIP switch 0; the scripts record the extended telemetry stream).
- **ST-Link** on the control board: needed to flash and for the defmt log.
- **Field**: vision running and seeing the robot, ±0.4 m clear around a home position.
- **Kitchen scale** (step 8.1).

## 2. Shell setup (every terminal)

```
source /opt/ros/jazzy/setup.bash
source ~/workspace/ateam_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
cd ~/workspace/firmware/controls        # scripts run from controls/
R=2                                      # your robot ID
```

`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` avoids a Fast DDS shared-memory stall: after a long
session with many short-lived test nodes, new subscribers stop receiving the radio
bridge's topics. Set it in **every** shell, including the one running the bringup and
`foxglove_bridge`.

## 3. Flash the robot

From the firmware root, in a separate terminal (it stays attached and prints the defmt
log):

```
cd ~/workspace/firmware
script -qfec 'nix develop --command make control-board--control--run' /tmp/rtt.log
```

`make` rebuilds the wheel and kicker images and embeds their hashes in the control
board image; the control board then reflashes any motor board whose image differs.
Do not flash with plain `cargo run`: it skips the hash embed, so the motor boards
silently keep their old image. Without the private WiFi credentials repo, add
`NO_ATEAM_WIFI_CREDENTIALS=true` (the public credentials are placeholders, so the robot
will not join the field network).

Expect: build, `Programming ✔`, then the boot log ending in `radio connected`. The
`rust-lld ... not a multiple of alignment (8)` linker warning is known.

## 4. Start the stack

```
ros2 launch ateam_bringup bringup_physical_core.launch.py gc_use_multicast:=true
```

The radio bridge only drives robots out of HALT: run a game controller (local GC with
`gc_use_multicast:=true`) and set FORCE START. On a different network, set
`vision_interface_address` / `radio_interface_address` / `gc_interface_address`, and
`team_name`, to match.

Check the link:

```
ros2 topic hz /robot_feedback/extended/robot$R     # ~100 Hz
ros2 topic hz /robot_feedback/basic/robot$R        # ~100 Hz
ros2 topic hz /blue_team/robot$R                   # vision, or /yellow_team/...
```

Read back the controller parameters; they must match the compiled defaults:

```
python3 -c "import sys; sys.path.insert(0,'analysis/calibration'); from common import get_param
for p in (5, 6, 7): print(p, get_param($R, p))"
```

| Param | Meaning | Default |
|---|---|---|
| 5 `PHYS_FRICTION_MODEL` | coulomb_lin N, viscous_lin, coulomb_ang N·m, viscous_ang, eff_lin, eff_ang | 3.97, 0, 0.097, 0, 0.72, 0.72 |
| 6 `FB_POS_LINEAR` | K 1/s, MAX m/s, ANTI_JITTER m | 8, 2, 0.01 |
| 7 `FB_POS_ANGULAR` | K 1/s, MAX rad/s, ANTI_JITTER rad, VEL_K | 8, 8, 0.01, 2 |

Robot 2: topics at 100 Hz; parameters 5 / 6 / 7 read back as the defaults.

## 5. Stop check

Every floor test runs through a script with a safety monitor that sends BCM_OFF on a
trip; the firmware also stops on its own 0.5 s after commands stop. Check it once:

1. Home the robot and hold position:
   `python3 analysis/ros_scripts/small_move_test.py -r $R --home=X,Y,TH --heading-ref TH --dx 0 --dy 0 --dtheta-deg 0 --cycles 1 --hold 20`
2. Mid-hold, Ctrl-C the script. Within ~0.6 s the wheels go limp: the robot rolls
   freely when pushed by hand.

Robot 2: Ctrl-C → BCM_OFF, all four wheels MOTOR_OFF; killing the bringup instead locked the firmware out ~0.64 s after the last telemetry.

## 6. IMU

Robot still on the floor, motors off, vision on:

```
python3 analysis/calibration/imu_rest_check.py -r $R
```

Pass: gyro |mean| < 10 mrad/s, std < 5 mrad/s, gyro-alone drift < 1°/min. If it fails,
recalibrate: power on holding ENTER with the robot upright and still (BACK erases the
stored calibration), then rerun. The accelerometer bias is learned at standstill by
the state estimator; nothing to do.

Robot 2: gyro mean −0.18 mrad/s, std 1.6 mrad/s, gyro-alone drift −0.62°/min; fused heading slope −0.013°/min, ptp 3.7 mrad.

## 7. Vision (per vision setup)

All moves are tethered around `--home=X,Y,TH` (the robot returns there; ±0.25 m /
±95° box). Pick a home in open field, `TH` the robot's current heading.

### 7.1 Noise and EKF measurement std

```
python3 analysis/calibration/vision_noise.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5 \
    --r-values 0.05,0.1 0.01,0.01 0.003,0.005
```

Prints vision noise at rest, then for each candidate measurement std (`lin_m,ang_rad`)
the estimate error against vision while moving and at rest. Choose the largest std
whose moving error is close to the best; set `DEFAULT_EKF_VISION_VAR_M` /
`_RAD` (std², `controls/ateam-controls/src/defaults.rs`). A constant at-rest offset
is a bias, not noise.

Robot 2: vision noise at rest 0.2-0.3 mm, 0.12°; estimate error at rest 0.6-1.1 mm, moving 1.0-3.2 mm. Kept std 0.01 m / 0.01 rad.

### 7.2 Latency

```
python3 analysis/calibration/vision_latency.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5
```

Two fast rotations; compares vision heading with the gyro. |shift| ≤ 3 ms: leave
`DEFAULT_VISION_MIN_LATENCY_US` alone. Otherwise set it to the recommendation, reflash,
and rerun until it is within ±3 ms twice.

Robot 2: shift +4 / +5 ms, then −1 / −2 ms on the repeat (not repeatable at this level): kept 56 ms.

### 7.3 Vision age smoke test

```
python3 analysis/calibration/vision_age_smoke.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5
```

Checks the age the robot assigns each vision frame (A: distribution, B: host leg,
C: gyro alignment). A and C must pass. B is informational. A slow (~15 s period)
oscillation of the median age by ~10 ms is known (open issue).

Robot 2: A ages p1 56 / median 68 / p99 99 ms, 0 rejected; B host leg 10 ms, robot median − host leg 58 ms; C +1 ms.

## 8. Robot

### 8.1 Mass

Weigh the robot with the battery. Within 5 % of 2.7 kg: nothing to do. Otherwise set
`DEFAULT_PHYS_MASS` (`defaults.rs`) and pass `--mass` to step 8.2.

Robot 2: not weighed; nominal 2.7 kg.

### 8.2 Friction and efficiency

```
python3 analysis/calibration/efficiency_friction.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5
```

Fits `m·a = efficiency·F_motor − k(direction)·coulomb` on forward, sideways and
diagonal moves. The fitted Coulomb force is a starting point: validate it against the
default with the move set before changing anything:

```
python3 analysis/calibration/efficiency_friction.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5 \
    --skip-fit --validate 3.97,0,0.097,0,0.72,0.72 <coulomb>,0,0.097,0,0.72,0.72
```

`--validate` sets each candidate as parameter 5 (live until reboot) and reports XY
tracking rms, heading rms and time to 5 mm. Keep the default unless a candidate is
clearly better (> ~1 mm) on both repeats.

Robot 2: fit efficiency 0.90, Coulomb 3.97 N (176 moving samples). Validation: 3.97 N / 0.72 tracked 8.8 mm rms, 0.84°, 0.82 s to 5 mm; the previous 2.57 N 13.6-14.2 mm with some moves never within 5 mm; 3.97 N / 0.90 9.8-10.5 mm. Adopted 3.97 N / 0.72.

### 8.3 Encoder model

```
python3 analysis/calibration/encoder_model_fit.py -r $R --home=X,Y,TH --heading-ref TH --amax 1.5
```

Prints the fitted wheel-response gain K per axis and the rms with the current values.
Change `ENC_MODEL_K` / `ENC_MODEL_T`
(`control-board/src/motion/params/controller_params.rs`) only if the fit is clearly
better and repeats on a second run.

Robot 2: K x 1.03 / 1.02, y 0.92 / 0.87 over two runs (T at the grid edge; 100 Hz cannot resolve it): matches the current values, kept.

## 9. Acceptance

### 9.1 Move set

```
python3 analysis/calibration/move_set_check.py -r $R --home=X,Y,TH --heading-ref TH --amax 1 2
```

Forward, sideways and diagonal + 90° moves (0.2 m), 3 cycles each, at 1 and 2 m/s².
Per run: XY tracking rms, heading rms, time to within 5 mm, final error at the end of
the holds, `torque_limited` while holding, and trips.

Pass: no trips, no `torque_limited` while holding, final error ≤ ~4 mm / 0.3° (the
friction deadbands leave up to ~3.5 mm / 3.5 mrad), XY tracking ≤ ~10 mm at 1 m/s².
3 m/s² slips the wheels on carpet (traction ~3-4 N per wheel).

Robot 2 (no trips, no `torque_limited` while holding):

| Move | amax | XY rms | Heading rms | To 5 mm | Final |
|---|---|---|---|---|---|
| fwd 0.2 m | 1 | 6.3 mm | 0.15° | 0.78 s | 3.4 mm, 0.23° |
| side 0.2 m | 1 | 10.0 mm | 0.29° | 0.89 s | 3.2 mm, 0.19° |
| diag + 90° | 1 | 5.8 mm | 2.33° | 0.81 s | 3.3 mm, 0.77°\* |
| fwd 0.2 m | 2 | 10.3 mm | 0.53° | 0.66 s | 3.4 mm, 0.23° |
| side 0.2 m | 2 | 25.6 mm | 2.83° | 0.88 s | 3.3 mm, 0.20° |
| diag + 90° | 2 | 10.4 mm | 1.12° | 0.65 s | 2.9 mm, 0.23° |

\* the 90° turn was still finishing in the measured window; 0.0-0.35° at the end of
the holds.

### 9.2 Hold

20 s position hold (step 5 command, no Ctrl-C), recorded alongside:

```
python3 analysis/ros_scripts/telem_record.py -r $R --duration 26 --out /tmp/hold.npz &
python3 analysis/ros_scripts/small_move_test.py -r $R --home=X,Y,TH --heading-ref TH --dx 0 --dy 0 --dtheta-deg 0 --cycles 1 --hold 10
```

The wheels must be still and quiet (no buzzing or twitching).

Robot 2: XY error rms 0.16 mm (max 0.39), heading 1.45 mrad rms (max 3.0); wheel current 0 A, no sign flips.

### 9.3 Thermal

Right after the move set, touch (or IR) each motor and the motor / power connectors:
motors < 70 °C, connectors < 60 °C.

Robot 2: 20 cycles of 0.2 m at 2 m/s²: motors and connectors fine to the touch.

## 10. Roll out

Values marked per vision setup go into `controls/ateam-controls/src/defaults.rs` for
every robot. Per-robot values that differ from the defaults: discuss before changing
the shared defaults (all robots use one set). Then flash every robot (step 3) and spot
check one with step 9.1.

## Reference values

Robot 2, A-Team lab field (carpet), measured 2026-12-02 on firmware
`dev/nick/controls-simplify`. Fill in your column as you go.

| Step | Value | Default | Robot 2 | Your robot |
|---|---|---|---|---|
| 4 | Telemetry rate | | 100 Hz | |
| 4 | Param 5 / 6 / 7 | compiled defaults | match | |
| 5 | Wheels off after Ctrl-C | ≤ 0.6 s | yes | |
| 6 | Gyro mean / std | < 10 / < 5 mrad/s | −0.18 / 1.6 mrad/s | |
| 6 | Gyro-alone drift | < 1°/min | −0.62°/min | |
| 7.1 | Vision noise at rest | | 0.2-0.3 mm, 0.12° | |
| 7.1 | EKF vision std | 0.01 m, 0.01 rad | kept | |
| 7.2 | Latency shift | ±3 ms | +4/+5, then −1/−2 ms | |
| 7.2 | `DEFAULT_VISION_MIN_LATENCY_US` | 56 ms | kept | |
| 7.3 | Age p1 / median / p99 | | 56 / 68 / 99 ms | |
| 7.3 | Gyro alignment (C) | ±5 ms | +1 ms | |
| 8.1 | Mass | 2.7 kg | not weighed | |
| 8.2 | Fit efficiency / Coulomb | 0.72 / 3.97 N | 0.90 / 3.97 N | |
| 8.2 | Validated parameter 5 | 3.97,0,0.097,0,0.72,0.72 | same | |
| 8.3 | Encoder K x / y | 1.0 / 0.95 | 1.02-1.03 / 0.87-0.92 | |
| 9.1 | XY rms, 1 m/s² (fwd/side/diag) | ≤ ~10 mm | 6.3 / 10.0 / 5.8 mm | |
| 9.1 | XY rms, 2 m/s² | | 10.3 / 25.6 / 10.4 mm | |
| 9.1 | Final error | ≤ ~4 mm, 0.3° | 2.9-3.4 mm, 0.19-0.23° | |
| 9.2 | 20 s hold XY / heading rms | | 0.16 mm / 1.45 mrad | |
| 9.2 | Hold wheel current | ~0 A | 0 A | |
| 9.3 | Motor / connector temperature | < 70 / < 60 °C | fine to the touch | |

## Troubleshooting

- **No telemetry / scripts record nothing**: extended telemetry DIP switch off, or DDS
  (step 2 export missing in some shell; restart the bringup with it set).
- **Robot does not move**: GC not in FORCE START (HALT), or no vision for the robot.
- **Trip "telemetry stale"**: WiFi stall over 0.8 s; rerun.
- **Trip on wheel speed / current at 3 m/s²**: wheel slip on carpet; use ≤ 2 m/s².
- **Flash fails, `Target voltage (VAPP) is 0.00 V`**: robot off or ST-Link not on the
  control board header.
- **Motor board frozen** (one wheel's telemetry stops updating): reseat its connector,
  reflash (step 3).
- **Foxglove plots empty**: `foxglove_bridge` also needs the UDPv4 export; set the
  layout's `robot` variable to your robot ID.
