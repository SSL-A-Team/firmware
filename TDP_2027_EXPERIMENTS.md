# TDP 2027 motion experiments: runbook

How to collect the data and figures for the TDP motion section. Scripts are in
[controls/analysis/tdp/](controls/analysis/tdp/); **every command runs from `controls/`** in a
ROS-sourced shell unless noted.

> **Port in progress (2026-12-06).** This branch, `dev/will/tdp_2027_simplify` (same name in
> firmware, controls and software), runs the experiments on Nick's `dev/nick/controls-simplify`
> controller. The stage-by-stage controller description and Nick's robot 2 results are in
> [CONTROLS_TEST_PLAN.md](CONTROLS_TEST_PLAN.md); bring-up is in [ROBOT_BRINGUP.md](ROBOT_BRINGUP.md).
> Simplify removes wheel slip compensation, the direction-preserving FF current budget, the
> control-board thermal mirror and capability-aware planning, so E1, E2 and the E6 images only
> exist on the model-search stack (`dev/will/tdp_2027_prep`, where the robot 3 data of
> 2026-12-05 was collected). **The plan below still has the model-search framing**: which items
> run on which stack is not decided yet. Tooling: `TDP_STACK=model-search` makes the figure
> scripts use the model-search constants (default `simplify`).

## Plan

Two items in about 10 LNCS pages. TDPs weigh reproducibility, so each item needs equations,
parameter values, procedure and validation.

| Item | Claim | Figures | Experiments |
|---|---|---|---|
| **A. Feed-forward controller and how to calibrate it** (~4 pp) | One pipeline (profile, fit, A/B on tracking error) identifies friction, efficiency and slip without roll-outs. Friction scales with omni-roller speed k(dir); excess wheel speed is linear in current, and compensating for it cuts tracking error | `friction_direction`, `fit_efficiency`, `fit_slip`, `sweep_slip`, `sweep_slip_fleet`, per-robot parameter table | E1, E3, E5 |
| **B. Current limiting matched to the motors** (~3 pp) | A direction-preserving current budget, an I²t thermal mirror and feasible-acceleration planning keep the robot on its path where per-wheel clipping curves it | `feasible_accel_polar`, `budget_vs_clip` (done, model); `field_accel_polar`, `field_deviation`, `field_thermal`, `sweep_caps`, `ablation_*` | E0, E2, F1–F3, E6 |

Pages: shared context (structure, relation to TIGERs) 1.5, A 4, B 3, results/limitations/lessons
1 (including the motor-controller commutation and interrupt-load bugs), slack 0.5.

**Order:** bench smoke test (§2b) → E1, E3, E2 → F1–F3 → E6 → E5. **Everything is untethered.**
If neither F2 nor E6 happens, drop B: run A at ~7 pages with a fuller calibration walkthrough.

Previous plan: see the appendix.

---

## 0. Ask Nick for his logs

None of the November 2026 data is committed. If Nick has these, some figures only need plotting:

| What | Where | Makes |
|---|---|---|
| Breakaway runs | `analysis/data/friction_profile/*.npz` (or `../data/...`) | `friction_direction` |
| Constant-speed runs | `analysis/data/plateau_profile/*.npz` | `friction_direction` |
| Move-set logs | `analysis/data/small_move/*.npz` | paths, tracking (candidate per file not recorded) |
| Calibration recordings | `/tmp/calib.npz` (last run only) | one `fit_*` figure |

---

## 1. Nick's code

```
controls/analysis/
  ros_scripts/            ROS nodes that drive the robot; all share small_move_test.py's safety monitor
    small_move_test.py    out-and-back BCM_GLOBAL_POSITION moves; the test harness
    theta_ramp_test.py    rotation ramps
    stand_test.py         stand sequences (kinematics, speed-step, accel, hold); sets bypass mask, wheel loop
    friction_profile.py   breakaway: open-loop accel ramp per direction (restored for the TDP; Nick deleted it)
    plateau_profile.py    kinetic: constant velocity per direction, vision vs encoder speed (restored)
    telem_record.py       extended telemetry -> .npz (incl. trajectory, vel_u, accel_u)
  calibration/            fit scripts (common.py: move set, recorder, param get/set, move_tracking);
                          efficiency_friction.py, encoder_model_fit.py, vision_*.py, imu_rest_check.py
  telem_stage_check.py, hf_stage_check.py, stage_model.py   per-stage checks (CONTROLS_TEST_PLAN.md)
  tdp/                    TDP scripts and figures (figures/model-search/: made on the old stack)
```

**Safety monitor** (`small_move_test.py`, 200 Hz): sends `BCM_OFF` and latches if the robot
leaves the area (`TDP_AREA`, §2; ±0.25 m around field (0, 0) without it), turns > 95° from
`--heading-ref`, exceeds 0.8 m/s (`TDP_MAX_SPEED`) or 4 rad/s, a wheel exceeds 6.8 A (the
wheel firmware clamps at 6.65 A) or 60 rad/s, a motor reports an error, or telemetry/vision is
stale > 0.8 s.

**Radio parameters** are live until reboot, so they A/B values without reflashing:

| ID | Name | Values (compiled) |
|---|---|---|
| 5 | `PHYS_FRICTION_MODEL` | coulomb_xy, viscous_xy, coulomb_w, viscous_w, eff_xy, eff_w (3.97, 0, 0.097, 0, 0.72, 0.72) |
| 6 | `FB_POS_LINEAR` | K, MAX, anti-jitter (8, 2, 0.01) |
| 7 | `FB_POS_ANGULAR` | K, MAX, anti-jitter, rate K (8, 8, 0.01, 2) |
| 10 | `STAGE_BYPASS` | **stage-test builds only** (rejected otherwise): bypass mask, ENC_MODEL 1, ACCEL_FF 2, FRICTION_FF 4, ROT_COMP 8, XY_FB 16, W_FB 32, ANTI_JITTER 64, SLOPE_LIMIT 128 (0) |

Compiled in now (no radio parameter): wheel speed loop (P 0.3 A/(rad/s), anti-jitter 1.57 rad/s),
per-wheel FF clamp 6.63 A, FF slope limit 0.37 A per 1 ms, wheel current clamp 6.65 A with I²t
(11.3 A²s above 2.124 A, then the continuous limit), encoder model K/T. Ids 8 and 9 are still in
the header but ignored. The header's comment on id 5 lists the values in the wrong order; the
firmware uses the order above.

Model-search ids (for its recordings' `params_*.json`): friction 6, pose feedback 15/16, wheel
loop 17, FF cap 18, slip 19.

`config.py` handles them by name: `show`, `set`, `defaults`, `friction-off`, `bypass STAGE...`,
`snapshot`, plus `wheel-loop on|off` (a bridge parameter), the play override and play parameters.

**Tracking metric** (`common.move_tracking`): RMS of |trajectory − estimate| while moving, and
time to within 5 mm. It compares against the *estimate*, not vision; say so in the paper.

---

## 2. Setup

### One-time (per machine)

- ROS 2 **Jazzy** on Ubuntu 24.04. ROS `software` repo (`~/ateam/software/ateam_ws/src/software`)
  on **`dev/will/tdp_2027_simplify`** (Nick's `dev/nick/new-controls` plus `TdpMotionPlay`), then
  `git submodule update --init --recursive`. (Model-search stack: `dev/will/tdp-2027-motion`.)
- Build in a plain terminal, not `nix develop`. `rosdep` silently skips packages on 24.04, so
  install by hand: `sudo apt install -y python3-clang ros-jazzy-ompl nlohmann-json3-dev
  libprotobuf-dev protobuf-compiler`; Rust ≥ 1.85 via rustup. Then
  `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`.
- Use the **firmware's** `controls` checkout for everything: the ROS branch pins an older
  controls commit without the TDP tooling or the restored profilers.
- scipy in the ROS environment (for Nick's `efficiency_friction.py`).

### Per robot

- Flash this branch's firmware (`util/tdp-images.sh build`, then `flash shipped`; the `stage`
  image for E6). Model-search firmware doesn't match this bridge's protocol, and the other way round.
- Extended telemetry on (control board DIP switch 0).
- IMU calibrated: hold ENTER while powering on, upright and still. Stored in flash.

### Per session

```bash
source /opt/ros/jazzy/setup.bash; source ~/ateam/software/ateam_ws/install/setup.bash
cd <firmware>/controls && mkdir -p analysis/data/tdp
eval "$(python3 analysis/tdp/config.py area field)"     # or: area patch; in every test shell
ros2 launch ateam_bringup bringup_physical_core.launch.py    # + kenobi for F1–F3: bringup_physical_game
ros2 topic hz /robot_feedback/extended/robot2               # ~100 Hz
analysis/tdp/bag.sh e1_slip_r2 2                            # own terminal; Ctrl-C after the last test
```

- **Area:** `config.py area NAME` exports `TDP_AREA` (the safety monitor's box, for every script
  and subprocess), `TDP_HOME` (area center, heading 180°) and `TDP_HEADING`, and sets the play's
  area if kenobi is running. `--max-speed 1.5` raises the monitor's speed trip. Areas are in
  `analysis/tdp/areas.json`: `field` (lines 4470 × 2615 mm) and `patch`.
  **TODO: patch size, center (vision coordinates) and yaw**; `area patch` refuses to run until
  they're filled in. Vision reports the full field either way.
- **Untethered safety:** the backstops are the monitor's `BCM_OFF` (robot coasts), the firmware's
  0.5 s command timeout, and the e-stop or GC HALT in your hand.
- **Bag:** start it after the stack and before the first test. It writes
  `analysis/data/tdp/bags/NAME_<date>_<time>/` (zstd MCAP: feedback, commands, vision, referee,
  kenobi state, `/parameter_events`, `/rosout`) with `params_start.json` / `params_end.json`
  (firmware parameters aren't ROS parameters, so the bag alone misses them). The start snapshot
  takes ~20 s. Convert slices for the figure scripts:
  ```bash
  python3 analysis/tdp/bag2npz.py <bag> --list
  python3 analysis/tdp/bag2npz.py <bag> -r 2 --start 14:07:30 --end 14:10 --out part.npz   # also unix t_start/t_end from sweep.py
  ```
- Record battery voltage, robot, field and firmware commit (`git -C .. describe --always --dirty`)
  in `--note`.
- File naming: `analysis/data/tdp/<experiment>_r<robot>.{npz,json}`. `sweep.py` appends to an
  existing JSON; use a new name after changing the robot.
- The `fig_*.py` scripts need only numpy and matplotlib and run anywhere.

---

## 2b. Bench smoke test

Before the first session and after any firmware or stack change. Robot on a stand, all wheels
clear, bench supply at pack voltage with a few amps of current limit, kicker never armed.
~1.5 min.

```bash
ros2 launch ateam_bringup bringup_physical_core.launch.py   # vision off, or robot out of view
python3 analysis/tdp/bench_smoke.py -r 2                    # asks before spinning the wheels
python3 analysis/tdp/bench_smoke.py -r 2 --no-motion        # comms and logging only
```

Output: `analysis/data/tdp/bench/<date>_r<robot>/` (`report.json`, `bench_live.npz`, the bag).
Exit code 1 on any FAIL.

| Phase | Checks |
|---|---|
| preflight | bridge, telemetry, radio connected, vision seen |
| link (idle and moving) | telemetry rate ≥ 80 Hz, gaps (~0.5 s radio stalls are WARN), packet loss from sequence numbers, error flags, bus voltage |
| parameters | all read and equal to compiled; stand values set and read back; service round trip |
| motion | 8 `BCM_LOCAL_VELOCITY` segments (±x, ±y, ±w, ±diagonal), `BCM_OFF` between. Setpoints vs kinematic model (frame/order/sign: FAIL), wheel tracking, `torque_limited`, current, command round trip, supply sag |
| restore | compiled values restored and verified, also after Ctrl-C or a trip |
| logging | bag closed, ≥ 99 % of live telemetry, runs to the end, commands recorded, both snapshots complete and the end one compiled |

**On a stand the estimate diverges from the trajectory:** the gyro sees no rotation and vision (if
it sees the robot) pins the position, so the firmware's divergence check (1 m, 1.57 rad, 5 m/s,
10 rad/s) can brake mid-move. Hence velocity mode only (position modes need vision), segments of
0.45 m and 1.2 rad, and `BCM_OFF` between them. A segment that collapses anyway reports *held*
(WARN), not a wheel fault. Friction FF is zeroed during the test (with the angular rate
feedback), since unloaded wheels only fight it. The encoder model scales and leads the sent XY wheel speeds; the
15 % setpoint tolerance covers it.

Stops on > 40 rad/s, > 4.2 A (deliberately below the 6.65 A clamp: unloaded wheels need far
less), a motor error, telemetry stale 0.5 s, or Ctrl-C. Ported to the new parameter ids but not
yet run on simplify; tested against a
simulated robot only.

---

## 3. Experiments

Times are rough (a move is 10–15 s with holds).

### E0. Model figures, item B (done on model-search)

```bash
TDP_STACK=model-search python3 analysis/tdp/fig_model.py --out analysis/tdp/figures/model-search
python3 analysis/tdp/fig_model.py --out analysis/tdp/figures      # simplify constants
```

| | |
|---|---|
| ![feasible acceleration](controls/analysis/tdp/figures/model-search/feasible_accel_polar.png) | ![budget vs clip](controls/analysis/tdp/figures/model-search/budget_vs_clip.png) |

Model-search numbers:

- **Feasible acceleration:** forward 1.86 m/s², sideways 0.95, diagonal 0.84. Derated to 1.9 A,
  sideways is **0** (friction uses the whole budget; only the planner's 0.3 m/s² floor is left).
  Worth a sentence, and a check on a hot robot.
- **Budget vs clipping** at 3 m/s²: clipping gets more acceleration but up to **51° off direction**
  with **7.7 rad/s²** of unwanted yaw; the budget stays on direction. `--limit 2.5`: 80°.
- `friction_direction_model` is the fallback if E3 doesn't happen.

Model predictions until F2/E6 back them up.

**On simplify** (per-wheel FF clamp 6.63 A, which *is* per-wheel clipping, and no planner cap):
feasible forward 4.57 m/s², sideways 3.30, diagonal 2.63; with the motor I²t spent (2.124 A)
0.70 / 0.06 / 0.14. At 3 m/s² clipping costs only 5° of direction because the clamp is far
away. Traction is the real limit now: Nick saw the wheels slip at 3 m/s² on carpet (~3–4 N per
wheel, CONTROLS_TEST_PLAN.md phase 4), so a simplify item B would be about traction and the
motor-board I²t, not the budget.

### E1. Wheel slip, item A (~25 min) → `fit_slip`, `sweep_slip` — **model-search only**

Simplify has no slip compensation (and id 19 doesn't exist), so the sweep can't run there. The
`slip-linear` recording still works on simplify and is a clean S1 for §6 (no compensation in the
setpoint). `wheel_slip.py` was deleted on simplify; it's on `dev/will/tdp_2027_prep`.

```bash
python3 analysis/tdp/record.py slip-linear   --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --out analysis/data/tdp/slip_linear_r2.npz
python3 analysis/tdp/record.py slip-rotation --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --out analysis/data/tdp/slip_rotation_r2.npz
python3 analysis/tdp/sweep.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --repeats 3 \
    --out analysis/data/tdp/slip_sweep_r2.json --note "robot 2, lab carpet, 24.8 V" \
    --candidate 0:19=0 --candidate 0.8:19=0.8 --candidate 1.2:19=1.2 --candidate 1.6:19=1.6
python3 analysis/tdp/fig_fits.py slip analysis/data/tdp/slip_linear_r2.npz --rotation analysis/data/tdp/slip_rotation_r2.npz
python3 analysis/tdp/fig_sweep.py analysis/data/tdp/slip_sweep_r2.json --metric xy_rms_mm --xlabel "slip gain K ((rad/s)/A)" --name sweep_slip
```

Expected (Nick, robot 2): linear K ≈ 1.0, rotation ≈ 0; XY RMS 10.0 mm at K=0, 7.3 mm at K=1.2.
Cross-check K with `python3 analysis/calibration/wheel_slip.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING"`.
If K=0 vs 1.2 is within the error bars, add repeats.

**Caveat:** the recordings above run with the compiled K = 1.2 active, so the fit partly measures
the compensation itself. See §6 before quoting the fitted K.

### E2. Current caps, item B (~20 min) → `sweep_caps` — **model-search only**

Simplify compiles the caps in (ids 8/9 are ignored), so a cap sweep needs one image per cap.
Robot 3 data for this is done (`analysis/tdp/figures/model-search/r3/sweep_caps*`).

FF cap (18) and the wheel loop's total cap (4th value of 17) change together. Quote the
candidates (`;`). Don't exceed 3.5/4.0: 4.0/4.5 hit the 4.2 A trip.

```bash
python3 analysis/tdp/sweep.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --repeats 3 \
    --out analysis/data/tdp/caps_sweep_r2.json \
    --candidate "2.7/3.0:18=2.7;17=400,0,1.5,3.0" \
    --candidate "3.0/3.5:18=3.0;17=400,0,1.5,3.5" \
    --candidate "3.5/4.0:18=3.5;17=400,0,1.5,4.0"
python3 analysis/tdp/fig_sweep.py analysis/data/tdp/caps_sweep_r2.json \
    --metric reach_5mm_s slip_p95_mps --xlabel "FF / total cap (A)" --name sweep_caps
```

Expected: 15–25 % faster moves from 2.7/3.0 to 3.5/4.0.

### E3. Friction and efficiency, item A (~30 min) → `friction_direction`, `fit_efficiency`

The profilers need friction FF zeroed and have no `--home`: place the robot near `$TDP_HOME`.
Pass `--out` (their default lands outside `controls/`).

```bash
python3 analysis/tdp/config.py friction-off -r 2
python3 analysis/ros_scripts/friction_profile.py -r 2 --dirs 0,30,45,60,90,120,135,150,w --reps 4 \
    --out analysis/data/friction_profile
python3 analysis/ros_scripts/plateau_profile.py -r 2 --dirs 0,30,45,60,90,120,135,150,w --speeds 0.1,0.2 \
    --out analysis/data/plateau_profile
python3 analysis/tdp/config.py defaults -r 2
python3 analysis/tdp/config.py show -r 2         # all compiled, wheel_vel True
python3 analysis/tdp/record.py fit-moves --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --out analysis/data/tdp/fit_moves_r2.npz
python3 analysis/tdp/fig_friction.py --breakaway analysis/data/friction_profile/*.npz --plateau analysis/data/plateau_profile/*.npz
python3 analysis/tdp/fig_fits.py efficiency analysis/data/tdp/fit_moves_r2.npz
python3 analysis/calibration/efficiency_friction.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING" \
    --no-run --out analysis/data/tdp/fit_moves_r2.npz      # cross-check η and C
```

- `friction_profile.py` turns the wheel loop off and back on. If it crashes, `config.py wheel-loop on`;
  otherwise every later test runs feed-forward only.
- The claim is that force / k(dir) is flat (Nick: ~5.3 N; robot 3 on model-search: 6.1 N, spread
  0.28 raw → 0.26 normalized). The script prints raw vs normalized spread.
- Simplify compiles in Nick's robot 2 fit, 3.97 N / η 0.72 (A/B'd in CONTROLS_TEST_PLAN.md 1.7).
  Robot 3 on model-search fit 4.40 N / 0.722. To A/B on simplify:
  `sweep.py ... --candidate "3.97:PHYS_FRICTION_MODEL=3.97,0,0.097,0,0.72,0.72" --candidate "4.4:PHYS_FRICTION_MODEL=4.4,0,0.097,0,0.72,0.72"`.
- The friction model itself (k(dir), Coulomb, efficiency) is the same on both stacks; only the
  low-speed shape changed (step above 0.01 m/s instead of a ramp), so E3 data from either stack
  supports item A.

### E5. More robots, item A (~1 day) → `sweep_slip_fleet`, parameter table

E1 and E3 with `-r N` and `_rN` names (IMU calibration first). Report each robot's η, C and K;
if they differ by more than the fit spread, say per-robot calibration is needed. On simplify, E3
only (no K); add `calibration/encoder_model_fit.py` for the per-robot encoder model K/T.

```bash
python3 analysis/tdp/fig_sweep.py analysis/data/tdp/slip_sweep_r{2,3,5}.json --labels "robot 2" "robot 3" "robot 5" \
    --metric xy_rms_mm --xlabel "slip gain K ((rad/s)/A)" --name sweep_slip_fleet
```

### E6s. Stage bypass ablation (simplify, ~1 h) → `ablation_tracking`, `ablation_paths`

Replaces the image ablation below on simplify: a `stage-test` build switches individual
controller stages off over the radio (`STAGE_BYPASS`, id 10), so one image and one battery cover
every configuration, interleaved and shuffled by `sweep.py`.

```bash
util/tdp-images.sh build && util/tdp-images.sh flash stage      # firmware root, nix develop
python3 analysis/tdp/config.py show -r 2                          # STAGE_BYPASS readable = stage build
python3 analysis/tdp/sweep.py -r 2 --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --repeats 3 --amax 2.0 \
    --moves 0,0.2,0 0.15,0.15,90 0.15,-0.15,-90 \
    --out analysis/data/tdp/bypass_r2.json --note "stage build, robot 2" \
    --candidate "full:bypass=" --candidate "no_accel_ff:bypass=ACCEL_FF" \
    --candidate "no_friction_ff:bypass=FRICTION_FF" --candidate "no_enc_model:bypass=ENC_MODEL" \
    --candidate "no_xy_fb:bypass=XY_FB" --candidate "no_rot_comp:bypass=ROT_COMP"
python3 analysis/tdp/fig_sweep.py analysis/data/tdp/bypass_r2.json \
    --metric xy_rms_mm heading_rms_deg reach_5mm_s --xlabel "stage bypassed" --name ablation_tracking
util/tdp-images.sh flash shipped                                  # always finish with this
```

- Nick's results (robot 2, CONTROLS_TEST_PLAN.md 3.6/3.7): FF alone 31.9 mm vs 13.9 mm with
  feedback; rotation compensation below noise at ω ≤ 2 rad/s. Expect the FF stages to dominate.
- `--amax 2.0`: 3 m/s² slips on carpet with this controller.
- `sweep.py` restores the mask to its starting value; `config.py defaults` clears it too.
- Not yet run. `fig_sweep.py` orders the x axis by label; check the figure reads well.

### E6. Ablation with small moves, item B (~½ day) → `ablation_tracking`, `ablation_paths` — **model-search only**

The planner caps acceleration at 0.9 × feasible, so the budget rarely saturates; the ablation
also needs the cap off. Three firmware images (cargo features; ablation images log
`TDP ABLATION BUILD` at boot):

| Image | Planner cap | FF budget |
|---|---|---|
| `shipped` | on | direction-preserving |
| `nocap` | off | direction-preserving |
| `clip` | off | per-wheel clip (slip compensation still sees the unclipped command; say so) |

From the firmware root of `dev/will/tdp_2027_prep` (this branch's `tdp-images.sh` builds the
simplify variants instead), in `nix develop`, probe attached:

```bash
util/tdp-images.sh build           # build/tdp-images/<commit>/control-{shipped,nocap,clip}.{elf,bin}
util/tdp-images.sh flash nocap
util/tdp-images.sh flash shipped   # always finish with this
```

Per image (same label as the image):

```bash
CFG=nocap
python3 analysis/tdp/sweep.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --repeats 3 --amax 3.0 \
    --moves 0,0.2,0 0.15,0.15,90 0.15,-0.15,-90 \
    --out analysis/data/tdp/ablation_r2.json --candidate "$CFG:" --note "ablation $CFG"
python3 analysis/tdp/fig_sweep.py analysis/data/tdp/ablation_r2.json \
    --metric xy_rms_mm heading_rms_deg --xlabel "config" --name ablation_tracking
python3 analysis/tdp/fig_paths.py "shipped=<file>" "no planner cap=<file>" "per-wheel clip=<file>" --name ablation_paths
```

`nocap` and `clip` should track worse and `clip` should yaw: start with `--repeats 1`. A lower FF
cap on every config (`--candidate "$CFG:18=2.7"`) saturates sooner. Run the images back to back
on one battery.

### F1–F3. Field scale, item B (~½ day) → `field_*`

**`TdpMotionPlay`** (kenobi, `ateam_kenobi/src/plays/test_plays/tdp_motion_play.*`) drives one robot
through straight `GlobalPosition` moves, planner skipped, inside the area minus `margin_m` (0.3 m).
Patterns and `heading_deg` are in the area's frame; kenobi logs the usable rectangle at start
(field, defense areas avoided: ±1.44 × ±1.01 m).

| Pattern | Moves | Use |
|---|---|---|
| `star` | center → radius → center, `star_directions` directions | acceleration vs direction (F1, F2) |
| `sprint_x` / `_y` / `_diag` | end to end | thermal soak (F3) |
| `tour` | corners, turning 90° per side | translation + rotation (optional) |

Parameters: `config.py play-params --show`. They're read when the play is selected.

- **Defense areas:** kenobi stops non-goalie robots entering them. The play avoids them by
  default; to use them (the patch overlaps one), make the robot our goalie in the GC and set
  `avoid_defense_areas=false`. The play refuses to start otherwise.
- **Safety:** only the test robot on the field. The play sends Stop and latches *ABORTED* above
  `abort_speed_mps` (3 m/s), outside the area, or with the robot lost > 0.3 s; re-select to restart.
  GC HALT always wins. GC in **Force Start** (Stop imposes 1.25 m/s). First run: `accel=1.5 vel=1.0`.

```bash
ros2 launch ateam_bringup bringup_physical_game.launch.py          # terminal 1
analysis/tdp/bag.sh f1_star_shipped 2                              # terminal 2; Ctrl-C when "done"
eval "$(python3 analysis/tdp/config.py area field)"                # terminal 3
python3 analysis/tdp/config.py play-params robot_id=2 pattern=star star_directions=24 accel=3.0 vel=2.0 dwell_s=1.0
python3 analysis/tdp/config.py play TdpMotionPlay
python3 analysis/tdp/config.py play                                # clear the override
python3 analysis/tdp/bag2npz.py analysis/data/tdp/bags/f1_star_shipped_<date>_<time> -r 2 \
    --out analysis/data/tdp/field_star_shipped_r2.npz
```

(`field_record.py -r 2 --out ...` records the same format live, without a bag.)

- **F1** (`shipped`, ~3 min): `star`, 24 directions (12 miss the notches near 45°/135°),
  `accel=3.0`. Achieved acceleration should sit on 0.9 × model; forward ≈ 2× sideways.
  On simplify there is no planner cap: achieved acceleration is limited by traction (slip
  above ~2–3 m/s²), not the clamp model (`fig_field.py`'s model line is the 6.63 A clamp there).
  Start at `accel=2.0`.
- **F2** (~10 min + flashing, **model-search only**): F1 with `nocap` and `clip`. `nocap` should reach the full model value
  but track worse; `clip` should deviate where `budget_vs_clip` predicts. Name them
  `field_star_{shipped,nocap,clip}_r2.npz`. **TODO:** `fig_field.py` doesn't yet flag moves cut short
  by divergence recovery.
- **F3** (`shipped`, ~3 min): `pattern=sprint_x cycles=15 dwell_s=0 accel=3.0 vel=2.0`. Model-search:
  the replayed I²t should climb and the FF limit derate toward 1.9 A, with `torque_limited` staying
  off. Simplify: the thermal limit is only on the motor board (11.3 A²s above 2.124 A, then hard
  to 2.124 A), and `torque_limited` *is* that limit being hit; the replay (`TDP_STACK` default)
  mirrors it. Expect `torque_limited` to come on in a soak, with the robot falling behind its
  trajectory rather than curving. Stop if
  a motor is too hot to touch.

```bash
python3 analysis/tdp/fig_field.py shipped=analysis/data/tdp/field_star_shipped_r2.npz \
    nocap=analysis/data/tdp/field_star_nocap_r2.npz clip=analysis/data/tdp/field_star_clip_r2.npz
python3 analysis/tdp/fig_field.py soak=analysis/data/tdp/field_soak_r2.npz --thermal --name-prefix soak_
```

`fig_field.py` prints and saves (`field_moves_<label>.json`) one row per move: direction in the
robot frame, planned/achieved/model acceleration, cross-track and heading deviation, tracking RMS,
time to target, peak current. The thermal replay uses 100 Hz currents (the firmware integrates at 1 kHz).

---

## 4. Figures

| Item | Figure (`controls/analysis/tdp/figures/`) | Script | Status |
|---|---|---|---|
| B | `feasible_accel_polar`, `budget_vs_clip` | `fig_model.py` | done on model-search (`figures/model-search/`) |
| A | `friction_direction_model` | `fig_model.py` | done (fallback) |
| A | `fit_slip`, `sweep_slip` | `fig_fits.py slip`, `fig_sweep.py` | model-search: robot 3 preliminary (`model-search/r3/`; see §6 caveat) |
| B | `sweep_caps` | `fig_sweep.py` | model-search: robot 3 done (`model-search/r3/`) |
| A | `friction_direction`, `fit_efficiency` | `fig_friction.py`, `fig_fits.py efficiency` | model-search: robot 3 preliminary; either stack |
| A | `sweep_slip_fleet`, parameter table | `fig_sweep.py` | E5 |
| B | `ablation_tracking`, `ablation_paths` | `fig_sweep.py`, `fig_paths.py` | E6 (model-search) or E6s (simplify) |
| B | `field_accel_polar`, `field_deviation`, `field_paths` | `fig_field.py` | F1, F2 |
| B | `soak_field_thermal` | `fig_field.py --thermal` | F3 |

Figures made on model-search live under `figures/model-search/`; regenerate them with
`TDP_STACK=model-search`.

All write `.pdf` and `.png` at LNCS width and print their numbers; quote the printed numbers.

## 5. Gotchas

- **Radio parameters are lost on reboot.** `sweep.py` and `bench_smoke.py` restore them;
  Nick's `common.validate()` doesn't.
- **"telemetry stale" trips:** the radio stalls ~0.5 s every 1–2 min. Rerun; `sweep.py` counts them.
- **No telemetry:** check the DIP switch, then restart the bridge.
- **Bag QoS:** kenobi's commands are `TRANSIENT_LOCAL`, the scripts' `VOLATILE`; a bare
  `ros2 bag record` drops one of them. Use `bag.sh` (per-topic overrides).
- **Stopping a recorder from a script:** background jobs ignore `SIGINT`; use `SIGTERM`.
- **Don't use Nick's `telem_bag2np.py`:** float32 jitters the robot clock ±2.5 % after ~80 min uptime.
  `bag2npz.py` keeps float64.
- `tdp_common.py` copies constants from `defaults.rs`, `controller_params.rs`, `control_task.rs`
  and the wheel firmware's `main.h` (model-search: `wheel_thermal.rs`), per stack; update it if
  they change. `TDP_STACK=model-search` for figures from old-stack data.
- **Parameter ids differ between stacks** (friction 6 → 5, etc.). Old JSON/snapshots record ids;
  `sweep.py` now records names and the stack too. Don't run a model-search `config.py` against
  simplify firmware or the other way round: it writes the wrong parameters.
- **Stage-test builds** accept id 10 as the bypass mask; never drive a match on one. `config.py
  show` says which build is flashed (id 10 readable or not).
- **Bench smoke** is ported but not yet run on simplify.
- Telemetry `i_meas` is unsigned (|i_sp|, r = 0.95). Fit against `i_sp`.
- For a reviewer-proof hold number, also give the vision-measured error (vision noise at rest:
  0.2 mm / 0.08°).

---

## 6. Future: is slip compensation really lead/lag? (open, revisit)

Not in the current plan. Do this before the paper claims that excess wheel speed is linear in
current (item A) or before choosing between slip compensation and Nick's encoder model.

### Question

Two corrections from Nick's branches overlap:

| | Slip gain (`WHEEL_SLIP_COMP`, model-search) | Encoder model (`ENC_MODEL_K/T`, `dev/nick/controls-simplify`) |
|---|---|---|
| Correction | wheel setpoint += K · linear FF current | invert a first-order lag: u ≈ (v + T·\|v\|·a) / K |
| Gap it targets | encoder → ground (wheel outruns the floor) | setpoint → encoder (fit from setpoints and encoders only) |
| While accelerating | ∝ m·a, about the same at any speed | ∝ \|v\|·a, near zero at low speed |
| At constant speed | ∝ friction current, about the same at any speed | ∝ v·(1/K − 1): 0 in x (K 1.0), 5 % in y (K 0.95) |
| Rotation | off (linear part only) | off (XY only) |

While accelerating, K = 1.2 is equivalent to a velocity lead of about 40–50 ms. T·|v| is
25–48 ms at 0.5 m/s. The 0.2 m E1 moves peak near 0.5 m/s, so the two can't be told apart
there. They differ when accelerating at low speed and when cruising.

Hypotheses: **slip** (wheel creeps over the floor ∝ force), **droop** (the P-only wheel loop
falls short ∝ current the feed-forward doesn't supply), **lag** (dynamic, ∝ a or |v|·a),
**gain** (∝ v).

### What robot 3 data shows (2026-12-05)

`python3 analysis/tdp/slip_vs_lag.py analysis/data/tdp/slip_linear_r3.npz analysis/data/tdp/fit_moves_r3.npz`

| Fit | encoder − kinematic (gap2) | setpoint − encoder (gap1) |
|---|---|---|
| K · current | R² 0.46–0.50, K 0.53–0.57 | R² 0.47–0.49, K 0.51–0.52 |
| τ · acceleration (lag) | R² 0.07–0.09 | R² 0.22–0.26 |
| c · speed (gain) | R² 0.19–0.23 | |
| all three | no better than current alone | |

- Current explains both gaps better than acceleration, even though current and acceleration
  correlate only 0.43–0.45 (the friction part of the current decouples them).
- The estimate lags the encoders by about 18 ms. Aligning them lowers K to 0.42–0.45, so
  about 20 % of the fitted K is timing.
- K is 0.51–0.57 while accelerating and 0.65–0.71 while decelerating (decel R² is low).
- Too few constant-speed samples (14–18) to test the key prediction.
- **The fit is circular.** Both recordings ran with `WHEEL_SLIP_COMP` = 1.2 (`params_start.json`
  of the `e1_slip_r3` and `e3_fitmoves_r3` bags). The setpoint already contained 1.2·I, and the
  loop delivered only part of it (gap1 ≈ 0.52·I). So gap2 partly measures the compensation
  itself. `record.py slip-linear` and Nick's `wheel_slip.py` never zero param 19, so Nick's
  robot 2 K ≈ 1.0 probably has the same problem.
- Nick's encoder fit points the same way: T was unresolvable (fit to 0) and K_y 0.9. With the
  friction feed-forward too low it fit K 0.56–0.79. His "encoder gain" may be the same
  force-shaped residual, expressed in terms of velocity instead of current.

### Experiments

Model-search stack unless noted. Use `-r <robot>` everywhere. Restore param 19 afterwards
(`config.py defaults`).

**On simplify** most of this gets easier: there is no slip compensation, so any `slip-linear` /
`fit-moves` recording is already a clean S1, and a `stage-test` build can bypass the encoder
model (`bypass=ENC_MODEL`), which makes the slip-off × encoder-model-off/on half of S6 a plain
`sweep.py` run. Comparing the two stacks still needs model-search for the slip-on half.

| # | What | Time | Decides |
|---|---|---|---|
| S1 | **E1 with slip compensation off.** `config.py set -r N WHEEL_SLIP_COMP 0`, then `record.py slip-linear` and `fit-moves`; repeat at 1.2. Run `slip_vs_lag.py` on both. | 15 min | Real slip if gap2 ≈ K·I with 19=0; the old K was mostly the compensation feeding itself if gap2 collapses. Fixes the E1 method either way. |
| S2 | **Constant-speed ladder.** Long straight moves at 0.2 / 0.4 / 0.6 (/ 0.8) m/s, a = 2, along x, y and diagonal; repeat with friction FF off (changes current at the same speed). Ground truth: velocity differentiated from vision at the plateau (latency doesn't matter at constant speed). | 20 min | gap2 flat in speed and tracking friction current (sideways > forward) → slip/droop. gap2 ∝ v → gain (encoder K). gap2 ≈ 0 → pure lag; the slip gain is only acting as lead. |
| S3 | **Accelerate from different speeds.** Velocity steps 0 → 0.2 → 0.4 → 0.6 m/s at the same acceleration, and the matching decelerations. | 10 min | Slip: same jump at every step, accel > decel. T·\|v\| lag: lead grows with the starting speed, symmetric in accel/decel. |
| S4 | **Ballast.** +0.5–1 kg, `PHYS_INERTIA` (param 4) updated so the FF current scales; same move set. | 20 min | gap2 scales with mass → force-driven (slip/droop). Unchanged → kinematic (lag). Cleanest single separator. |
| S5 | **Stand step response** (either stack): wheel speed steps with the wheels unloaded (`bench_smoke.py`, or `stand_test.py --test speed-step` on simplify). | 5 min | Unloaded setpoint→encoder lag. If ≪ 10 ms, gap1 on the floor is load droop, and the encoder model's T·\|u\| is modelling load, not lag. |
| S6 | **2×2 tracking A/B** (only if the paper keeps slip): slip {0, 1.2} × encoder lag compensation {off, on}. Lag compensation needs a cargo feature for `EncLagMode::FeedforwardOnly` with simplify's K/T. Move set plus the S2/S3 profiles, tracking error scored separately for accel / cruise / hold. | 1 h + image | Redundant if either alone gets most of the gain (interaction ≈ −main effect). |

**Free first step:** split the existing `e1_slip_r3` sweep bag by phase. If K = 1.2 only helps
while accelerating, it is acting as lead.

**Order:** S1 and S5 first (about 20 min, S1 is needed anyway), then S2 and S4. Run S3 and S6
only if those are ambiguous. S2 fits the patch up to about 0.6 m/s.

**TODO:** S2/S3 need a velocity-profile preset (`record.py` has only 0.2 m position moves) and
a vision-derived plateau speed in `slip_vs_lag.py`.

---

## Appendix: previous plan (2026-11-22)

Three highlights instead of two items: current limiting (~2 pp; E0, E2, E6), friction/efficiency
identification (~2 pp; E3, E5), wheel-slip feed-forward (~1 pp; E1, E5), and an optional estimator
section (~1 pp; E4). Superseded 2026-11-24: slip moved into item A, the estimator was dropped, and
E7 (untethered, full field) became F1–F3.

**E4 (dropped): vision latency** → `fit_latency`. Heading residual vs assumed latency; gyro and
encoder minima should agree (Nick: 56 ms). Depends on the camera setup.

```bash
python3 analysis/tdp/record.py latency --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --out analysis/data/tdp/latency_r2.npz
python3 analysis/tdp/fig_fits.py latency analysis/data/tdp/latency_r2.npz
python3 analysis/calibration/vision_latency.py --home="$TDP_HOME" --heading-ref "$TDP_HEADING" --no-run --out analysis/data/tdp/latency_r2.npz
```
