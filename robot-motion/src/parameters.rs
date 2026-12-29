//! Radio parameters of the body controller: which parameter names it handles, their
//! data format, and reading and writing them on the control context.

use ateam_common_packets::bindings::{ParameterCommand, ParameterDataFormat, ParameterName};
use ateam_controls::controller::context::{vision_accept_radius_slack, ControlContext};
use ateam_controls::controller::params::IMU_ACCEL_SAMPLE_RATE_HZ;
use ateam_controls::defaults::{
    DEFAULT_MAX_VEL_LINEAR, DEFAULT_VISION_BUFF_LEN, EKF_MEAS_LEN, EKF_STATE_LEN,
};
use ateam_controls::state_estimation::Odometer;
use ateam_controls::{sqrtf, Vector3f, Vector4f};
use nalgebra::{SMatrix, SVector};

/// Longest command timeout settable over the radio (s).
const MAX_COMMAND_TIMEOUT_S: f32 = 5.0;

/// Data format of the parameter `name`, or `None` if the body controller doesn't handle it.
pub fn expected_format(name: ParameterName::Type) -> Option<ParameterDataFormat::Type> {
    use ParameterDataFormat::*;
    match name {
        ParameterName::PHYS_WHEEL => Some(VEC4_F32),
        ParameterName::PHYS_INERTIA => Some(VEC2_F32),
        ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => Some(F32),
        ParameterName::FRICTION_MODEL => Some(VEC4_F32),
        ParameterName::EFFICIENCY => Some(VEC2_F32),
        ParameterName::EKF_PROCESS_STD => Some(VEC3_F32),
        ParameterName::EKF_MEASUREMENT_STD => Some(VEC3_F32),
        ParameterName::EKF_DELAY => Some(VEC2_F32),
        ParameterName::IMU_ACCEL => Some(VEC3_F32),
        ParameterName::VISION_TIMING => Some(VEC2_F32),
        ParameterName::VISION_GATE => Some(VEC5_F32),
        ParameterName::ENC_STANDSTILL => Some(VEC2_F32),
        ParameterName::ENC_MODEL => Some(VEC4_F32),
        ParameterName::FB_POS => Some(VEC7_F32),
        ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT => Some(F32),
        ParameterName::MAX_CENTRIPETAL_ACC => Some(F32),
        ParameterName::TRAJ_XY_SYNC => Some(F32),
        ParameterName::HEADING_TARGET_FILTER => Some(VEC2_F32),
        ParameterName::BODY_VEL_LIMIT => Some(VEC3_F32),
        ParameterName::ACTIVE_BRAKE => Some(VEC3_F32),
        ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => Some(VEC4_F32),
        ParameterName::TRACKING_DIVERGENCE_RECOVERY => Some(VEC2_F32),
        ParameterName::COMMAND_TIMEOUT => Some(F32),
        #[cfg(feature = "stage-test")]
        ParameterName::DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK => Some(F32),
        // TODO: the motor controller parameters (FB_WHEEL_VEL, ENC_VEL_FILTER,
        // WHEEL_CURRENT_LIMIT) are not forwarded to the wheels yet, and the IMU
        // calibration ids (IMU_GYRO_CAL, IMU_ACCEL_CAL) are reserved.
        _ => None,
    }
}

pub fn read_param(ctx: &ControlContext, name: ParameterName::Type, reply: &mut ParameterCommand) {
    let phys = ctx.robot_model.get_params();
    let ekf = ctx.state_estimator.ekf.get_params();
    let vision = ctx.state_estimator.vision_filter.get_params();
    let se = ctx.state_estimator.params;
    let p = &ctx.params;
    match name {
        ParameterName::PHYS_WHEEL => {
            reply.data.vec4_f32 = [phys.alpha_rad, phys.beta_rad, phys.l_m, phys.r_m];
        }
        ParameterName::PHYS_INERTIA => {
            reply.data.vec2_f32 = [phys.mass_kg, phys.iz_kgm2];
        }
        ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => {
            reply.data.f32_ = phys.motor_torque_constant_nmpa;
        }
        ParameterName::FRICTION_MODEL => {
            reply.data.vec4_f32 = [
                phys.coulomb_xy_n,
                phys.coulomb_w_nm,
                phys.viscous_xy_nspm,
                phys.viscous_w_nmsprad,
            ];
        }
        ParameterName::EFFICIENCY => {
            reply.data.vec2_f32 = [phys.efficiency_xy, phys.efficiency_w];
        }
        ParameterName::EKF_PROCESS_STD => {
            // Q diag = [pos_lin, pos_lin, pos_ang, vel_lin, vel_lin] (variances)
            reply.data.vec3_f32 = [
                sqrtf(ekf.q[(0, 0)]),
                sqrtf(ekf.q[(2, 2)]),
                sqrtf(ekf.q[(3, 3)]),
            ];
        }
        ParameterName::EKF_MEASUREMENT_STD => {
            // R diag = [vision_lin, vision_lin, vision_ang] (variances)
            reply.data.vec3_f32 = [
                sqrtf(ekf.r[(0, 0)]),
                sqrtf(ekf.r[(2, 2)]),
                sqrtf(ekf.zupt_var),
            ];
        }
        ParameterName::EKF_DELAY => {
            reply.data.vec2_f32 = [ekf.ekf_delay_us as f32 * 1e-6, ekf.corr_coef];
        }
        ParameterName::IMU_ACCEL => {
            reply.data.vec3_f32 = [
                p.imu_accel_lpf_cutoff_hz,
                se.accel_bias_max_gyro_radps,
                se.accel_bias_tau_s,
            ];
        }
        ParameterName::VISION_TIMING => {
            reply.data.vec2_f32 = [
                vision.min_latency_us as f32 * 1e-6,
                vision.max_age_acceptance_us as f32 * 1e-6,
            ];
        }
        ParameterName::VISION_GATE => {
            reply.data.vec5_f32 = [
                vision.seed_samples as f32,
                sqrtf(vision.accept_variance_m2),
                vision_accept_radius_slack(&vision),
                vision.accept_radius_rate_mps,
                vision.inactive_threshold_us as f32 * 1e-6,
            ];
        }
        ParameterName::ENC_STANDSTILL => {
            reply.data.vec2_f32 = [
                se.encoder_standstill_mps,
                ctx.state_estimator
                    .odometer
                    .get_params()
                    .encoder_standstill_w_radps,
            ];
        }
        ParameterName::ENC_MODEL => {
            reply.data.vec4_f32 = [
                p.enc_model_k[0],
                p.enc_model_k[1],
                p.enc_model_t[0],
                p.enc_model_t[1],
            ];
        }
        ParameterName::FB_POS => {
            // pos_fb_xy = [K, MAX, ANTI_JITTER], pos_fb_w = [K, MAX, ANTI_JITTER, VEL_K]
            reply.data.vec7_f32 = [
                ctx.pos_fb_xy[0],
                ctx.pos_fb_w[0],
                ctx.pos_fb_xy[1],
                ctx.pos_fb_w[1],
                ctx.pos_fb_xy[2],
                ctx.pos_fb_w[2],
                ctx.pos_fb_w[3],
            ];
        }
        ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT => {
            reply.data.f32_ = p.wheel_current_slope_limit_a_per_s;
        }
        ParameterName::MAX_CENTRIPETAL_ACC => {
            reply.data.f32_ = p.max_centripetal_acc;
        }
        ParameterName::TRAJ_XY_SYNC => {
            reply.data.f32_ = p.traj_xy_sync_angle_precision;
        }
        ParameterName::HEADING_TARGET_FILTER => {
            reply.data.vec2_f32 = [p.heading_target_tau_s, p.heading_target_jump_rad];
        }
        ParameterName::BODY_VEL_LIMIT => {
            reply.data.vec3_f32 = [
                p.body_vel_clamp_linear,
                p.body_vel_clamp_angular,
                p.stop_state_linear_speed_limit,
            ];
        }
        ParameterName::ACTIVE_BRAKE => {
            reply.data.vec3_f32 = [p.brake_kp, p.brake_anti_jitter_rads, p.brake_max_current_a];
        }
        ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
            reply.data.vec4_f32 = ctx.tracking_divergence_thresh.into();
        }
        ParameterName::TRACKING_DIVERGENCE_RECOVERY => {
            reply.data.vec2_f32 = [
                p.recovery_rest_wheel_vel_radps,
                p.recovery_rest_ticks as f32,
            ];
        }
        ParameterName::COMMAND_TIMEOUT => {
            reply.data.f32_ = p.command_timeout_s;
        }
        #[cfg(feature = "stage-test")]
        ParameterName::DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK => {
            reply.data.f32_ = ctx.stage_bypass as f32;
        }
        _ => {}
    }
}

/// Applies a parameter write. Invalid values (non-finite, out of range, or an
/// inconsistent state estimator configuration) leave the parameter unchanged; the
/// caller reads the parameter back into the reply.
pub fn write_param(ctx: &mut ControlContext, cmd: &ParameterCommand) {
    let non_negative = |v: &[f32]| v.iter().all(|x| x.is_finite() && *x >= 0.0);
    let positive = |v: &[f32]| v.iter().all(|x| x.is_finite() && *x > 0.0);
    let us = |s: f32| libm::roundf(s * 1e6) as u64;

    let ekf = ctx.state_estimator.ekf.get_params();
    let vision = ctx.state_estimator.vision_filter.get_params();
    let odometer = ctx.state_estimator.odometer.get_params();
    match cmd.parameter_name {
        ParameterName::PHYS_WHEEL => {
            let v = unsafe { cmd.data.vec4_f32 };
            let mut p = ctx.robot_model.get_params();
            p.alpha_rad = v[0];
            p.beta_rad = v[1];
            p.l_m = v[2];
            p.r_m = v[3];
            let _ = ctx.robot_model.update_params(p);
        }
        ParameterName::PHYS_INERTIA => {
            let v = unsafe { cmd.data.vec2_f32 };
            let mut p = ctx.robot_model.get_params();
            p.mass_kg = v[0];
            p.iz_kgm2 = v[1];
            let _ = ctx.robot_model.update_params(p);
        }
        ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => {
            let v = unsafe { cmd.data.f32_ };
            let mut p = ctx.robot_model.get_params();
            p.motor_torque_constant_nmpa = v;
            let _ = ctx.robot_model.update_params(p);
        }
        ParameterName::FRICTION_MODEL => {
            let v = unsafe { cmd.data.vec4_f32 };
            let mut p = ctx.robot_model.get_params();
            p.coulomb_xy_n = v[0];
            p.coulomb_w_nm = v[1];
            p.viscous_xy_nspm = v[2];
            p.viscous_w_nmsprad = v[3];
            let _ = ctx.robot_model.update_params(p);
        }
        ParameterName::EFFICIENCY => {
            let v = unsafe { cmd.data.vec2_f32 };
            let mut p = ctx.robot_model.get_params();
            p.efficiency_xy = v[0];
            p.efficiency_w = v[1];
            let _ = ctx.robot_model.update_params(p);
        }
        ParameterName::EKF_PROCESS_STD => {
            let v = unsafe { cmd.data.vec3_f32 };
            if positive(&v) {
                // Q diag = [pos_lin, pos_lin, pos_ang, vel_lin, vel_lin] (variances)
                let mut ekf = ekf;
                ekf.q = SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::from_diagonal(&SVector::<
                    f32,
                    EKF_STATE_LEN,
                >::from(
                    [
                    v[0] * v[0],
                    v[0] * v[0],
                    v[1] * v[1],
                    v[2] * v[2],
                    v[2] * v[2],
                ]
                ));
                ctx.rebuild_state_estimator(ekf, vision, odometer);
            }
        }
        ParameterName::EKF_MEASUREMENT_STD => {
            let v = unsafe { cmd.data.vec3_f32 };
            if positive(&v) {
                // R diag = [vision_lin, vision_lin, vision_ang] (variances)
                let mut ekf = ekf;
                ekf.r = SMatrix::<f32, EKF_MEAS_LEN, EKF_MEAS_LEN>::from_diagonal(&SVector::<
                    f32,
                    EKF_MEAS_LEN,
                >::from(
                    [
                    v[0] * v[0],
                    v[0] * v[0],
                    v[1] * v[1],
                ]
                ));
                ekf.zupt_var = v[2] * v[2];
                ctx.rebuild_state_estimator(ekf, vision, odometer);
            }
        }
        ParameterName::EKF_DELAY => {
            let v = unsafe { cmd.data.vec2_f32 };
            if positive(&v) {
                // whole control ticks
                let mut ekf = ekf;
                let ticks = libm::roundf(v[0] * 1e6 / ekf.dt_us as f32) as u32;
                ekf.ekf_delay_us = ticks * ekf.dt_us;
                ekf.corr_coef = v[1];
                ctx.rebuild_state_estimator(ekf, vision, odometer);
            }
        }
        ParameterName::IMU_ACCEL => {
            let v = unsafe { cmd.data.vec3_f32 };
            if positive(&v) && v[0] < 0.5 * IMU_ACCEL_SAMPLE_RATE_HZ {
                ctx.params.imu_accel_lpf_cutoff_hz = v[0];
                ctx.state_estimator.params.accel_bias_max_gyro_radps = v[1];
                ctx.state_estimator.params.accel_bias_tau_s = v[2];
            }
        }
        ParameterName::VISION_TIMING => {
            let v = unsafe { cmd.data.vec2_f32 };
            if non_negative(&v) {
                // the gate radius slack is kept, its base follows the max age
                let slack = vision_accept_radius_slack(&vision);
                let mut vision = vision;
                vision.min_latency_us = us(v[0]);
                vision.max_age_acceptance_us = us(v[1]);
                vision.accept_radius_base_m = DEFAULT_MAX_VEL_LINEAR * v[1] + slack;
                ctx.rebuild_state_estimator(ekf, vision, odometer);
            }
        }
        ParameterName::VISION_GATE => {
            let v = unsafe { cmd.data.vec5_f32 };
            if non_negative(&v) && v[0] >= 1.0 {
                let mut vision = vision;
                vision.seed_samples = (libm::roundf(v[0]) as usize).min(DEFAULT_VISION_BUFF_LEN);
                vision.accept_variance_m2 = v[1] * v[1];
                vision.accept_radius_base_m =
                    DEFAULT_MAX_VEL_LINEAR * vision.max_age_acceptance_us as f32 * 1e-6 + v[2];
                vision.accept_radius_rate_mps = v[3];
                vision.inactive_threshold_us = us(v[4]);
                ctx.rebuild_state_estimator(ekf, vision, odometer);
            }
        }
        ParameterName::ENC_STANDSTILL => {
            let v = unsafe { cmd.data.vec2_f32 };
            if non_negative(&v) {
                ctx.state_estimator.params.encoder_standstill_mps = v[0];
                let mut odometer = odometer;
                odometer.encoder_standstill_w_radps = v[1];
                ctx.state_estimator.odometer = Odometer::new(odometer);
            }
        }
        ParameterName::ENC_MODEL => {
            let v = unsafe { cmd.data.vec4_f32 };
            if positive(&v[0..2]) && non_negative(&v[2..4]) {
                ctx.params.enc_model_k = [v[0], v[1]];
                ctx.params.enc_model_t = [v[2], v[3]];
            }
        }
        ParameterName::FB_POS => {
            let v = unsafe { cmd.data.vec7_f32 };
            if non_negative(&v) {
                ctx.pos_fb_xy = Vector3f::new(v[0], v[2], v[4]);
                ctx.pos_fb_w = Vector4f::new(v[1], v[3], v[5], v[6]);
            }
        }
        ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT => {
            let v = unsafe { cmd.data.f32_ };
            if positive(&[v]) {
                ctx.params.wheel_current_slope_limit_a_per_s = v;
            }
        }
        ParameterName::MAX_CENTRIPETAL_ACC => {
            let v = unsafe { cmd.data.f32_ };
            if positive(&[v]) {
                ctx.params.max_centripetal_acc = v;
            }
        }
        ParameterName::TRAJ_XY_SYNC => {
            let v = unsafe { cmd.data.f32_ };
            if non_negative(&[v]) {
                ctx.params.traj_xy_sync_angle_precision = v;
            }
        }
        ParameterName::HEADING_TARGET_FILTER => {
            let v = unsafe { cmd.data.vec2_f32 };
            if positive(&v[0..1]) && non_negative(&v[1..2]) {
                ctx.params.heading_target_tau_s = v[0];
                ctx.params.heading_target_jump_rad = v[1];
            }
        }
        ParameterName::BODY_VEL_LIMIT => {
            let v = unsafe { cmd.data.vec3_f32 };
            if positive(&v) {
                ctx.params.body_vel_clamp_linear = v[0];
                ctx.params.body_vel_clamp_angular = v[1];
                ctx.params.stop_state_linear_speed_limit = v[2];
            }
        }
        ParameterName::ACTIVE_BRAKE => {
            let v = unsafe { cmd.data.vec3_f32 };
            if non_negative(&v) {
                ctx.params.brake_kp = v[0];
                ctx.params.brake_anti_jitter_rads = v[1];
                ctx.params.brake_max_current_a = v[2];
            }
        }
        ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
            let v = unsafe { cmd.data.vec4_f32 };
            if positive(&v) {
                ctx.tracking_divergence_thresh = Vector4f::new(v[0], v[1], v[2], v[3]);
            }
        }
        ParameterName::TRACKING_DIVERGENCE_RECOVERY => {
            let v = unsafe { cmd.data.vec2_f32 };
            if non_negative(&v) && v[1] >= 1.0 {
                ctx.params.recovery_rest_wheel_vel_radps = v[0];
                ctx.params.recovery_rest_ticks = libm::roundf(v[1]) as u32;
            }
        }
        ParameterName::COMMAND_TIMEOUT => {
            let v = unsafe { cmd.data.f32_ };
            // bounded: this is the lockout when the radio link is lost
            if positive(&[v]) && v <= MAX_COMMAND_TIMEOUT_S {
                ctx.params.command_timeout_s = v;
            }
        }
        #[cfg(feature = "stage-test")]
        ParameterName::DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK => {
            let v = unsafe { cmd.data.f32_ };
            if (0.0..=255.0).contains(&v) {
                ctx.stage_bypass = v as u32;
                log_warn!("STAGE TEST: bypass mask {=u32:#x}", ctx.stage_bypass);
            }
        }
        _ => {}
    }
}
