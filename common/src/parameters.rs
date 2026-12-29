//! The controller's radio parameters: which parameter names the controller handles,
//! their data format, and reading and writing them through the `ControlContext`
//! parameter getters and setters.

use ateam_common_packets::bindings::{
    ParameterCommand, ParameterCommandCode::*, ParameterDataFormat, ParameterName,
};
use ateam_controls::controller::context::ControlContext;
use ateam_controls::maneuvers::ActiveManeuver;

/// Data format of the parameter `name`, or `None` if the controller doesn't handle it.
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

/// Apply a parameter read or write. A write resets the controller (and turns the
/// motors off until the next command starts a maneuver). Replies with the values in
/// effect (an invalid write leaves them unchanged), or a NACK.
pub fn apply(
    ctx: &mut ControlContext,
    active: &mut ActiveManeuver,
    cmd: &ParameterCommand,
) -> Result<ParameterCommand, ParameterCommand> {
    let mut reply = *cmd;
    if cmd.command_code != PCC_READ && cmd.command_code != PCC_WRITE {
        log_warn!("asked to apply a command without an actionable command code");
        return Err(reply);
    }
    let Some(fmt) = expected_format(cmd.parameter_name) else {
        log_warn!(
            "unexpected parameter name {}, cannot apply command",
            cmd.parameter_name
        );
        reply.command_code = PCC_NACK_INVALID_NAME;
        return Err(reply);
    };

    if cmd.command_code == PCC_WRITE {
        log_info!("Writing parameter {}", cmd.parameter_name);
        if cmd.data_format != fmt {
            reply.command_code = PCC_NACK_INVALID_TYPE_FOR_NAME;
            return Err(reply);
        }
        write(ctx, cmd);
        ctx.reset();
        *active = ActiveManeuver::Off;
    } else {
        log_info!("Reading parameter {}", cmd.parameter_name);
    }
    reply.data_format = fmt;
    read(ctx, cmd.parameter_name, &mut reply);
    reply.command_code = PCC_ACK;
    Ok(reply)
}

fn read(ctx: &ControlContext, name: ParameterName::Type, reply: &mut ParameterCommand) {
    let d = &mut reply.data;
    match name {
        ParameterName::PHYS_WHEEL => d.vec4_f32 = ctx.phys_wheel(),
        ParameterName::PHYS_INERTIA => d.vec2_f32 = ctx.phys_inertia(),
        ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => d.f32_ = ctx.phys_motor_torque_constant(),
        ParameterName::FRICTION_MODEL => d.vec4_f32 = ctx.friction_model(),
        ParameterName::EFFICIENCY => d.vec2_f32 = ctx.efficiency(),
        ParameterName::EKF_PROCESS_STD => d.vec3_f32 = ctx.ekf_process_std(),
        ParameterName::EKF_MEASUREMENT_STD => d.vec3_f32 = ctx.ekf_measurement_std(),
        ParameterName::EKF_DELAY => d.vec2_f32 = ctx.ekf_delay(),
        ParameterName::IMU_ACCEL => d.vec3_f32 = ctx.imu_accel(),
        ParameterName::VISION_TIMING => d.vec2_f32 = ctx.vision_timing(),
        ParameterName::VISION_GATE => d.vec5_f32 = ctx.vision_gate(),
        ParameterName::ENC_STANDSTILL => d.vec2_f32 = ctx.enc_standstill(),
        ParameterName::ENC_MODEL => d.vec4_f32 = ctx.enc_model(),
        ParameterName::FB_POS => d.vec7_f32 = ctx.fb_pos(),
        ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT => d.f32_ = ctx.ff_wheel_current_slope_limit(),
        ParameterName::MAX_CENTRIPETAL_ACC => d.f32_ = ctx.max_centripetal_acc(),
        ParameterName::TRAJ_XY_SYNC => d.f32_ = ctx.traj_xy_sync(),
        ParameterName::HEADING_TARGET_FILTER => d.vec2_f32 = ctx.heading_target_filter(),
        ParameterName::BODY_VEL_LIMIT => d.vec3_f32 = ctx.body_vel_limit(),
        ParameterName::ACTIVE_BRAKE => d.vec3_f32 = ctx.active_brake(),
        ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
            d.vec4_f32 = ctx.tracking_divergence_threshold()
        }
        ParameterName::TRACKING_DIVERGENCE_RECOVERY => d.vec2_f32 = ctx.brake_rest(),
        ParameterName::COMMAND_TIMEOUT => d.f32_ = ctx.command_timeout(),
        #[cfg(feature = "stage-test")]
        ParameterName::DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK => d.f32_ = ctx.stage_bypass as f32,
        _ => {}
    }
}

fn write(ctx: &mut ControlContext, cmd: &ParameterCommand) {
    let d = cmd.data;
    // SAFETY: the data format matches the name (checked by `apply`); every union member
    // is a plain f32 array.
    let valid = unsafe {
        match cmd.parameter_name {
            ParameterName::PHYS_WHEEL => ctx.set_phys_wheel(d.vec4_f32),
            ParameterName::PHYS_INERTIA => ctx.set_phys_inertia(d.vec2_f32),
            ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => ctx.set_phys_motor_torque_constant(d.f32_),
            ParameterName::FRICTION_MODEL => ctx.set_friction_model(d.vec4_f32),
            ParameterName::EFFICIENCY => ctx.set_efficiency(d.vec2_f32),
            ParameterName::EKF_PROCESS_STD => ctx.set_ekf_process_std(d.vec3_f32),
            ParameterName::EKF_MEASUREMENT_STD => ctx.set_ekf_measurement_std(d.vec3_f32),
            ParameterName::EKF_DELAY => ctx.set_ekf_delay(d.vec2_f32),
            ParameterName::IMU_ACCEL => ctx.set_imu_accel(d.vec3_f32),
            ParameterName::VISION_TIMING => ctx.set_vision_timing(d.vec2_f32),
            ParameterName::VISION_GATE => ctx.set_vision_gate(d.vec5_f32),
            ParameterName::ENC_STANDSTILL => ctx.set_enc_standstill(d.vec2_f32),
            ParameterName::ENC_MODEL => ctx.set_enc_model(d.vec4_f32),
            ParameterName::FB_POS => ctx.set_fb_pos(d.vec7_f32),
            ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT => {
                ctx.set_ff_wheel_current_slope_limit(d.f32_)
            }
            ParameterName::MAX_CENTRIPETAL_ACC => ctx.set_max_centripetal_acc(d.f32_),
            ParameterName::TRAJ_XY_SYNC => ctx.set_traj_xy_sync(d.f32_),
            ParameterName::HEADING_TARGET_FILTER => ctx.set_heading_target_filter(d.vec2_f32),
            ParameterName::BODY_VEL_LIMIT => ctx.set_body_vel_limit(d.vec3_f32),
            ParameterName::ACTIVE_BRAKE => ctx.set_active_brake(d.vec3_f32),
            ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
                ctx.set_tracking_divergence_threshold(d.vec4_f32)
            }
            ParameterName::TRACKING_DIVERGENCE_RECOVERY => ctx.set_brake_rest(d.vec2_f32),
            ParameterName::COMMAND_TIMEOUT => ctx.set_command_timeout(d.f32_),
            #[cfg(feature = "stage-test")]
            ParameterName::DEBUG_CONTROL_STAGE_BYPASS_BIT_MASK => ctx.set_stage_bypass(d.f32_),
            _ => true,
        }
    };
    if !valid {
        log_warn!(
            "rejected invalid values for parameter {}",
            cmd.parameter_name
        );
    }
}
