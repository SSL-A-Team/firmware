use ateam_controls::defaults::{
    DEFAULT_PHYS_MASS, DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT, DEFAULT_PHYS_R,
    DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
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
const MOTOR_PEAK_CURRENT_A: f32 = 7.0;

/// Peak current ratio (ours / reference).
const PEAK_CURRENT_RATIO: f32 = MOTOR_PEAK_CURRENT_A / REF_MOTOR_PEAK_CURRENT_A;
/// Ratio of the peak linear acceleration one wheel's peak force gives the robot,
/// I_peak * Km / (r * m) (ours / reference).
const PEAK_ACCEL_RATIO: f32 = (MOTOR_PEAK_CURRENT_A * DEFAULT_PHYS_MOTOR_TORQUE_CONSTANT
    / (DEFAULT_PHYS_R * DEFAULT_PHYS_MASS))
    / (REF_MOTOR_PEAK_CURRENT_A * REF_MOTOR_KM_NM_PER_A / (REF_WHEEL_RADIUS_M * REF_MASS_KG));

/// Per-wheel feed-forward current clamp on the control board (A): the reference
/// clamps each motor's current command at 9.0 A of its 9.5 A peak motor; the same
/// fraction of ours (~6.63 A).
pub const WHEEL_FF_CURRENT_LIMIT_A: f32 = 9.0 / REF_MOTOR_PEAK_CURRENT_A * MOTOR_PEAK_CURRENT_A;

// The wheel velocity loop (gain, anti-jitter) and wheel current limit (95% of motor
// peak) are scaled the same way and compiled into the wheel motor firmware
// (motor-controller/bin/wheel-torque/main.h).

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
/// BRAKE_MAX_CURRENT_A must stay below WHEEL_FF_CURRENT_LIMIT_A.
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

/// Heading target smoothing for position moves (see global_position.rs): low-pass
/// time constant of the heading target, and the per-tick target change above which
/// the target is applied without filtering.
pub const HEADING_TARGET_TAU_S: f32 = 0.1;
pub const HEADING_TARGET_JUMP_RAD: f32 = 0.05;

/// Time without a control packet before motor commands are locked out.
pub const COMMAND_TIMEOUT_S: f32 = 0.5;

/// -3 dB cutoff of the firmware low-pass filter on the X and Y accelerations (imu_task),
/// rejecting motor and wheel vibration before the state estimator uses them.
pub const IMU_ACCEL_LPF_CUTOFF_HZ: f32 = 40.0;
/// Sample rate (Hz) of the firmware accel low-pass filter: the IMU output data
/// rate (the control board checks its IMU configuration against it).
pub const IMU_ACCEL_SAMPLE_RATE_HZ: f32 = 1600.0;

/// Controller parameters settable at runtime over the radio (robot_parameters.h). The
/// defaults are the compiled constants above.
#[derive(Clone, Copy, Debug)]
pub struct ControlParams {
    /// Encoder model gain per local axis [x, y] (ENC_MODEL).
    pub enc_model_k: [f32; 2],
    /// Encoder model time constant per unit speed, s / (m/s), per local axis [x, y].
    pub enc_model_t: [f32; 2],
    /// Feed-forward wheel current slope limit, A/s (FF_WHEEL_CURRENT_SLOPE_LIMIT).
    pub wheel_current_slope_limit_a_per_s: f32,
    /// Centripetal acceleration limit for position moves, m/s^2 (MAX_CENTRIPETAL_ACC).
    pub max_centripetal_acc: f32,
    /// Bang-bang trajectory X/Y time sync angle precision, rad (TRAJ_XY_SYNC).
    pub traj_xy_sync_angle_precision: f32,
    /// Heading target low-pass time constant, s (HEADING_TARGET_FILTER).
    pub heading_target_tau_s: f32,
    /// Heading target change per tick that bypasses the filter, rad.
    pub heading_target_jump_rad: f32,
    /// Body velocity output clamps, m/s and rad/s (BODY_VEL_LIMIT).
    pub body_vel_clamp_linear: f32,
    pub body_vel_clamp_angular: f32,
    /// Linear speed limit during the SSL stop state, m/s.
    pub stop_state_linear_speed_limit: f32,
    /// Active brake gain A/(rad/s), anti-jitter rad/s and current clamp A (ACTIVE_BRAKE).
    pub brake_kp: f32,
    pub brake_anti_jitter_rads: f32,
    pub brake_max_current_a: f32,
    /// Divergence recovery rest wheel speed, rad/s, and ticks (TRACKING_DIVERGENCE_RECOVERY).
    pub recovery_rest_wheel_vel_radps: f32,
    pub recovery_rest_ticks: u32,
    /// Time without a control packet before motor commands are locked out, s (COMMAND_TIMEOUT).
    pub command_timeout_s: f32,
    /// IMU X/Y acceleration low-pass cutoff, Hz (IMU_ACCEL).
    pub imu_accel_lpf_cutoff_hz: f32,
}

impl Default for ControlParams {
    fn default() -> Self {
        Self {
            enc_model_k: ENC_MODEL_K,
            enc_model_t: ENC_MODEL_T,
            wheel_current_slope_limit_a_per_s: WHEEL_CURRENT_SLOPE_LIMIT_A_PER_S,
            max_centripetal_acc: MAX_CENTRIPETAL_ACC,
            traj_xy_sync_angle_precision: DEFAULT_XY_TRAJ_SYNC_ANGLE_PRECISION,
            heading_target_tau_s: HEADING_TARGET_TAU_S,
            heading_target_jump_rad: HEADING_TARGET_JUMP_RAD,
            body_vel_clamp_linear: BODY_VEL_CLAMP_LINEAR,
            body_vel_clamp_angular: BODY_VEL_CLAMP_ANGULAR,
            stop_state_linear_speed_limit: STOP_STATE_LINEAR_SPEED_LIMIT,
            brake_kp: BRAKE_KP,
            brake_anti_jitter_rads: BRAKE_ANTI_JITTER_RADS,
            brake_max_current_a: BRAKE_MAX_CURRENT_A,
            recovery_rest_wheel_vel_radps: TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL,
            recovery_rest_ticks: TRACKING_DIVERGENCE_RECOVERY_REST_TICKS,
            command_timeout_s: COMMAND_TIMEOUT_S,
            imu_accel_lpf_cutoff_hz: IMU_ACCEL_LPF_CUTOFF_HZ,
        }
    }
}
