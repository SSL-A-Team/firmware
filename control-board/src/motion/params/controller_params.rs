use ateam_controls::defaults::{
    DEFAULT_PHYS_MASS, DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT, DEFAULT_PHYS_R,
};
use ateam_controls::{Vector3f, Vector4f};

//////////////////////////////////
//  hardware scaling             //
//////////////////////////////////

// The controller parameters start from a reference direct-drive robot design. Values
// that depend on the hardware are scaled from the reference by the ratio of the
// hardware property they depend on; everything else is kept as is.
//
// Reference robot: 2.78 kg, wheel radius 32 mm, Nanotec DF45L024048 (65 W): torque
// constant 0.0369 N*m/A, peak current 9.5 A; 23040-count encoder.
// Ours: mass / wheel radius / torque constant from ateam_controls::defaults, Nanotec
// DF45M024053-A2 (50 W): 0.0335 N*m/A, peak current 7.0 A; 4000-count encoder.
const REF_MASS_KG: f32 = 2.78;
const REF_WHEEL_RADIUS_M: f32 = 0.032;
const REF_MOTOR_KM_NM_PER_A: f32 = 0.0369;
const REF_MOTOR_PEAK_CURRENT_A: f32 = 9.5;
/// DF45M024053-A2 datasheet peak current.
pub const MOTOR_PEAK_CURRENT_A: f32 = 7.0;

/// Peak current ratio (ours / reference).
const PEAK_CURRENT_RATIO: f32 = MOTOR_PEAK_CURRENT_A / REF_MOTOR_PEAK_CURRENT_A;
/// Ratio of the peak linear acceleration one wheel's peak force gives the robot,
/// I_peak * Km / (r * m) (ours / reference).
const PEAK_ACCEL_RATIO: f32 = (MOTOR_PEAK_CURRENT_A * DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT
    / (DEFAULT_PHYS_R * DEFAULT_PHYS_MASS))
    / (REF_MOTOR_PEAK_CURRENT_A * REF_MOTOR_KM_NM_PER_A / (REF_WHEEL_RADIUS_M * REF_MASS_KG));
/// Wheel current per wheel speed that gives the same body velocity-loop bandwidth,
/// m * r^2 / Km (ours / reference): a wheel speed error dv/r produces force
/// Kp * Km / r^2 * dv against mass m.
const VEL_LOOP_GAIN_RATIO: f32 = (DEFAULT_PHYS_MASS * DEFAULT_PHYS_R * DEFAULT_PHYS_R
    / DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT)
    / (REF_MASS_KG * REF_WHEEL_RADIUS_M * REF_WHEEL_RADIUS_M / REF_MOTOR_KM_NM_PER_A);

/// Wheel current limit (A): the reference clamps the motor current at 9.02 A, 95% of
/// its motor's peak current; the same fraction of ours (6.65 A).
pub const WHEEL_CURRENT_LIMIT_A: f32 = 9.02 / REF_MOTOR_PEAK_CURRENT_A * MOTOR_PEAK_CURRENT_A;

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
// Untuned starting point (MAX was 0.3 on the previous controller). With MAX / K =
// 0.25 m the trajectory restart threshold is 25 cm.
pub const POS_FB_XY: Vector3f = Vector3f::new(8.0, 2.0, 0.01);

/// [POS_K (1/s), POS_MAX (rad/s), ANTI_JITTER (rad), VEL_K]:
/// w += clamp(POS_K * theta_err, POS_MAX) + VEL_K * (w_traj - w_est).
/// Radio-tunable as `POS_FB_W`.
// Untuned starting point (POS_MAX was 2 on the previous controller).
pub const POS_FB_W: Vector4f = Vector4f::new(8.0, 8.0, 0.01, 2.0);

/// Wheel velocity loop on the motor controllers [KP (mA/(rad/s)), KI (mA/rad),
/// ANTI_JITTER (rad/s), MAX_CURRENT (A)]. P-only (KI = 0).
/// MAX_CURRENT caps the total (feed-forward + loop) wheel current on the motor; the
/// motor's I2T budget keeps the long-term average at its continuous rating.
/// Radio-tunable as `WHEEL_VEL_FB`; periodically re-sent to the motors.
///
/// Scaled from the reference speed loop (P only, 1.100 A/(rad/s), anti-jitter 5
/// encoder counts = 1.364 rad/s):
/// - KP for the same body velocity-loop bandwidth (VEL_LOOP_GAIN_RATIO): ~1034.
/// - ANTI_JITTER for the same body speed (x reference / our wheel radius): ~1.45.
/// - MAX_CURRENT = WHEEL_CURRENT_LIMIT_A.
/// Our encoder is ~6x coarser (4000 vs 23040 counts/rev; the motor low-passes the
/// speed at 100 Hz), so the same gain puts more quantization noise on the current
/// (KP 400 measured ~0.28 A RMS above 20 Hz on robot 2).
pub const WHEEL_VEL_FB: Vector4f = Vector4f::new(
    1100.0 * VEL_LOOP_GAIN_RATIO,
    0.0,
    1.364 * REF_WHEEL_RADIUS_M / DEFAULT_PHYS_R,
    WHEEL_CURRENT_LIMIT_A,
);

/// [ERROR_POS_LINEAR (m), ERROR_POS_ANGULAR (rad), ERROR_VEL_LINEAR (m/s), ERROR_VEL_ANGULAR (rad/s)]
/// Trajectory-vs-estimate errors above which closed-loop tracking is considered
/// diverged, triggering divergence recovery (active brake, then reset).
/// Radio-tunable as `TRACKING_DIVERGENCE_THRESHOLD`.
pub const TRACKING_DIVERGENCE_THRESHOLD: Vector4f = Vector4f::new(1.0, 1.57, 5.0, 10.0);

/// Maximum wheel current change per second for the feed-forward torque output: the
/// reference's 0.5 A per 1 ms tick scaled by the peak current ratio (same time from
/// zero to full scale), ~0.37 A/ms.
pub const WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S: f32 = 500.0 * PEAK_CURRENT_RATIO;

/// Maximum centripetal acceleration (m/s^2) for position moves: the angular
/// trajectory's velocity limit is min(MAX_CENTRIPETAL_ACC / |v_xy|, max angular
/// velocity), with v_xy the trajectory's linear velocity, re-evaluated every tick.
/// The reference's 4.0 m/s^2 scaled by the peak acceleration ratio, ~2.94 m/s^2.
pub const MAX_CENTRIPETAL_ACC: f32 = 4.0 * PEAK_ACCEL_RATIO;

/// Encoder (wheel velocity response) model, per local axis [x, y]: first-order lag
/// with gain K and time constant T * |u| + 1 ms. The local XY velocity command is
/// pre-compensated by inverting this model (see encoder_model.rs).
/// Untuned starting point.
pub const ENC_MODEL_K: [f32; 2] = [1.0, 0.95];
pub const ENC_MODEL_T: [f32; 2] = [0.05, 0.095];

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
