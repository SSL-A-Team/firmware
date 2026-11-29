use ateam_controls::{Vector3f, Vector4f};

//////////////////////////////////
//  trajectory tracking control  //
//////////////////////////////////

// Trajectory tracking feedback, computed in the robot (local) frame. Position error is
// fed into the velocity setpoint (the wheel velocity loops do the correcting); the
// wheel torque path carries the trajectory acceleration feed-forward plus friction
// compensation for the commanded velocity. Inside the anti-jitter threshold both the
// feedback and the acceleration feed-forward are scaled linearly to zero. With vision,
// the trajectory restarts from the estimate when the XY error exceeds MAX / K (where
// the XY position feedback saturates).

/// [K (1/s), MAX (m/s), ANTI_JITTER (m)]: v_xy += clamp(K * pos_err_xy, MAX).
/// Radio-tunable as `POS_FB_XY`.
// MAX lowered from 2.0 m/s while bringing up (a 0.3 m vision jump otherwise
// commands 2 m/s; see controls/analysis/feedback_sim.py).
pub const POS_FB_XY: Vector3f = Vector3f::new(8.0, 0.3, 0.01);

/// [POS_K (1/s), POS_MAX (rad/s), ANTI_JITTER (rad), VEL_K]:
/// w += clamp(POS_K * theta_err, POS_MAX) + VEL_K * (w_traj - w_est).
/// Radio-tunable as `POS_FB_W`.
// POS_MAX lowered from 8 rad/s while bringing up. VEL_K = 2 (0.5 performed the
// same once the motor commutation bug was fixed).
pub const POS_FB_W: Vector4f = Vector4f::new(8.0, 2.0, 0.01, 2.0);

/// Wheel velocity loop on the motor controllers [KP (mA/(rad/s)), KI (mA/rad),
/// ANTI_JITTER (rad/s), MAX_CURRENT (A)]. P-only (KI = 0).
/// MAX_CURRENT caps the total (feed-forward + loop) wheel current on the motor; the
/// motor's I2T budget keeps the long-term average at its continuous rating.
/// Radio-tunable as `WHEEL_VEL_FB`; periodically re-sent to the motors.
///
/// KP is in mA/(rad/s). Measured on robot 2 with 1 kHz captures after fixing the
/// motor's speed scaling and stale-commutation bugs (which had caused the earlier
/// 50-67 Hz ringing): no instability up to 400; >20 Hz current noise 0.03 A at 100,
/// ~0.1 A at 200, ~0.15 A at 300. Heading tracking on 0.2 m + 90 deg moves: 3.0 deg
/// RMS at 100, 1.4 at 200, 0.9-1.35 at 300. Hold accuracy (3-6 mm) is independent of KP.
/// KP 400 (Nov 12, wheel velocity loop enabled): vs 200, streamed-target position
/// tracking 7.8 -> 5.3 mm / 0.80 -> 0.58 deg RMS and heading holds without stiction
/// stalls; 600 only added current noise. >20 Hz current noise ~0.28 A RMS (encoder
/// speed quantization x KP), thermally negligible.
/// MAX_CURRENT 4.0 A; 4.5 A mostly added wheel slip.
pub const WHEEL_VEL_FB: Vector4f = Vector4f::new(400.0, 0.0, 1.5, 4.0);

/// [ERROR_POS_LINEAR (m), ERROR_POS_ANGULAR (rad), ERROR_VEL_LINEAR (m/s), ERROR_VEL_ANGULAR (rad/s)]
/// Trajectory-vs-estimate errors above which closed-loop tracking is considered
/// diverged, triggering divergence recovery (active brake, then reset).
/// Radio-tunable as `TRACKING_DIVERGENCE_THRESHOLD`.
pub const TRACKING_DIVERGENCE_THRESHOLD: Vector4f = Vector4f::new(1.0, 1.57, 5.0, 10.0);

/// Maximum wheel current change per second for the feed-forward torque output
/// (0.5 A per 1 ms control tick).
pub const WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S: f32 = 500.0;

/// Maximum centripetal acceleration (m/s^2) for position moves: the angular
/// trajectory's velocity limit is min(MAX_CENTRIPETAL_ACC / |v_xy|, max angular
/// velocity), with v_xy the trajectory's linear velocity, re-evaluated every tick.
pub const MAX_CENTRIPETAL_ACC: f32 = 4.0;

/// Encoder (wheel velocity response) model, per local axis [x, y]: first-order lag
/// with gain K and time constant T * |u| + 1 ms. The local XY velocity command is
/// pre-compensated by inverting this model (see encoder_model.rs).
pub const ENC_MODEL_K: [f32; 2] = [0.95, 0.95];
pub const ENC_MODEL_T: [f32; 2] = [0.095, 0.095];

/// Maximum magnitude of the body-level velocity output [linear (m/s), angular (rad/s)].
/// Clamped before conversion to wheel velocity setpoints.
pub const BODY_VEL_CLAMP_LINEAR: f32 = 10.0; // m/s
pub const BODY_VEL_CLAMP_ANGULAR: f32 = 5.0 * core::f32::consts::TAU; // rad/s (5 RPS), approx. 31.5 rad/s

/// IMU gyroscope full-scale ceiling (BMI088, 2000 deg/s range).
/// BODY_VEL_CLAMP_ANGULAR must stay below this — the KF cannot observe angular
/// velocities beyond this limit, so the state estimate would saturate and drift.
const IMU_GYRO_MAX_RAD_S: f32 = 2000.0 * core::f32::consts::PI / 180.0;
const _: () = assert!(
    BODY_VEL_CLAMP_ANGULAR <= IMU_GYRO_MAX_RAD_S,
    "BODY_VEL_CLAMP_ANGULAR exceeds IMU gyroscope maximum (2000 deg/s)"
);

/// Maximum linear speed (m/s) applied during SSL stop state.
/// Set below the 1.5 m/s rule limit to provide a safety buffer.
/// Applied after control policy output so feedback loops cannot overshoot.
pub const STOP_STATE_LINEAR_SPEED_LIMIT: f32 = 1.25; // m/s (SSL rule limit: 1.5 m/s)

/// Active brake controller parameters (halt and emergency-stop states).
/// Uses raw encoder velocity only — no KF state — so it is robust against
/// state estimator divergence.
///
/// Per-wheel braking current (A): I = clamp(-BRAKE_KP * ω, ±BRAKE_MAX_CURRENT_A)
///
/// Kp derivation: BRAKE_MAX_CURRENT_A / ω_expected_max, targeting current
/// saturation at the top of the expected play-speed range. With 1.0 A and
/// ~100 rad/s typical motor-shaft speed at play speed: Kp ≈ 0.01 A/(rad/s).
///
/// BRAKE_ANTI_JITTER_RADS: output is linearly scaled to zero below this
/// threshold (via PidController anti-jitter) to avoid fighting encoder
/// quantization noise near rest.
///
/// BRAKE_MAX_CURRENT_A must stay below MAX_CURRENT_MA / 1000 (5 A).
pub const BRAKE_KP: f32 = 0.01; // A / (rad/s)
pub const BRAKE_ANTI_JITTER_RADS: f32 = 5.0; // rad/s
pub const BRAKE_MAX_CURRENT_A: f32 = 1.0; // A

/// Trajectory divergence recovery: per-wheel speed (rad/s) below which all
/// wheels are considered stopped, and the number of consecutive ticks they must
/// stay below it for active braking to be "finished" (1 kHz, 1 tick = 1 ms). Once stopped, the controller resets and resumes from the fresh state
/// estimate.
pub const TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL: f32 = 50.0; // rad/s
pub const TRACKING_DIVERGENCE_RECOVERY_REST_TICKS: u32 = 1;

// Vision outlier gate parameters.
//
// BASE_RADIUS is derived from the worst-case prediction error between a valid
// vision measurement and the KF's dead-reckoned position:
//
//   base_radius = v_max * (N_miss * T_vision + T_latency) + slack
//
//   v_max      = 3.0 m/s  (DEFAULT_MAX_VEL_LINEAR)
//   N_miss     = 3         consecutive missed vision packets tolerated
//   T_vision   = 1/60 s   SSL-Vision camera rate
//   T_latency  = 0.150 s  measured worst-case camera→KF pipeline latency
//   slack      = 0.005 m  encoder dead-reckoning error over that window
//
// EXPAND_RATE controls how fast the gate grows when no valid update is received,
// allowing a robot that has been physically repositioned to eventually re-enter
// the gate. At 2.0 m/s the gate reaches the full half-field diagonal (~6 m)
// in ~3 s, which is realistic for a person carrying a robot across the field.
//
// SEED_SAMPLES and SEED_POS_STD_THRESH_M control the startup stability check:
// the robot must receive SEED_SAMPLES consecutive vision measurements whose
// positional standard deviation is below the threshold before the KF is seeded,
// implicitly requiring the robot to be near-stationary at boot.
