//! Radio parameter read/write for the body controller.

use crate::radio::RobotMotion;
use ateam_common_packets::bindings::{
    ParameterCommand, ParameterCommandCode::*, ParameterDataFormat, ParameterName,
};
use ateam_controls::body_control::params::{
    AngularPositionFeedback, ControllerParams, DivergenceThresholds, LinearPositionFeedback,
    WheelVelocityLoop, MAX_WHEEL_CURRENT_A,
};
use ateam_controls::ControlsError;

/// Data format of the parameter `name`, or `None` if the body controller does
/// not handle it.
pub fn expected_format(name: ParameterName::Type) -> Option<ParameterDataFormat::Type> {
    match name {
        ParameterName::EKF_PROCESS_STD => Some(ParameterDataFormat::VEC3_F32),
        ParameterName::EKF_MEASUREMENT_STD => Some(ParameterDataFormat::VEC2_F32),
        ParameterName::PHYS_WHEEL => Some(ParameterDataFormat::VEC4_F32),
        ParameterName::PHYS_INERTIA => Some(ParameterDataFormat::VEC2_F32),
        ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => Some(ParameterDataFormat::F32),
        ParameterName::PHYS_FRICTION_MODEL => Some(ParameterDataFormat::VEC6_F32),
        ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => Some(ParameterDataFormat::VEC4_F32),
        ParameterName::FB_POS_LINEAR => Some(ParameterDataFormat::VEC3_F32),
        ParameterName::FB_POS_ANGULAR => Some(ParameterDataFormat::VEC4_F32),
        ParameterName::FB_WHEEL_VEL => Some(ParameterDataFormat::VEC4_F32),
        ParameterName::FF_WHEEL_CURRENT_LIMIT => Some(ParameterDataFormat::F32),
        ParameterName::FF_WHEEL_SLIP_COMP => Some(ParameterDataFormat::F32),
        ParameterName::VISION_SEED_SAMPLES => Some(ParameterDataFormat::F32),
        _ => None,
    }
}

impl RobotMotion {
    fn read_param(&self, name: ParameterName::Type, reply: &mut ParameterCommand) {
        let c = &self.context;
        let phys = c.physical_params();
        let p = c.params();
        match name {
            ParameterName::EKF_PROCESS_STD => reply.data.vec3_f32 = c.ekf_process_std(),
            ParameterName::EKF_MEASUREMENT_STD => reply.data.vec2_f32 = c.ekf_measurement_std(),
            ParameterName::PHYS_WHEEL => {
                reply.data.vec4_f32 = [phys.alpha_rad, phys.beta_rad, phys.l_m, phys.r_m];
            }
            ParameterName::PHYS_INERTIA => reply.data.vec2_f32 = [phys.mass_kg, phys.iz_kgm2],
            ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => {
                reply.data.f32_ = phys.motor_torque_constant_nmpa;
            }
            ParameterName::PHYS_FRICTION_MODEL => {
                reply.data.vec6_f32 = [
                    phys.coulomb_xy_n,
                    phys.viscous_xy_nspm,
                    phys.coulomb_w_nm,
                    phys.viscous_w_nmsprad,
                    phys.efficiency_xy,
                    phys.efficiency_w,
                ];
            }
            ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
                let d = p.divergence;
                reply.data.vec4_f32 = [d.pos_linear, d.pos_angular, d.vel_linear, d.vel_angular];
            }
            ParameterName::VISION_SEED_SAMPLES => {
                reply.data.f32_ = c.vision_seed_samples() as f32;
            }
            ParameterName::FB_POS_LINEAR => {
                let f = p.pos_fb_linear;
                reply.data.vec3_f32 = [f.k, f.max, f.anti_jitter];
            }
            ParameterName::FB_POS_ANGULAR => {
                let f = p.pos_fb_angular;
                reply.data.vec4_f32 = [f.k, f.max, f.anti_jitter, f.k_vel];
            }
            ParameterName::FB_WHEEL_VEL => {
                let w = p.wheel_vel_loop;
                reply.data.vec4_f32 = [w.kp, w.ki, w.anti_jitter, w.max_current];
            }
            ParameterName::FF_WHEEL_CURRENT_LIMIT => reply.data.f32_ = p.wheel_ff_current_limit,
            ParameterName::FF_WHEEL_SLIP_COMP => reply.data.f32_ = p.wheel_slip_comp,
            _ => unreachable!(),
        }
    }

    fn write_param(&mut self, cmd: &ParameterCommand) -> Result<(), ControlsError> {
        let c = &mut self.context;
        let mut phys = c.physical_params();
        let mut p: ControllerParams = c.params();
        // SAFETY: the data format was checked against the parameter name.
        unsafe {
            match cmd.parameter_name {
                ParameterName::EKF_PROCESS_STD => return c.set_ekf_process_std(cmd.data.vec3_f32),
                ParameterName::EKF_MEASUREMENT_STD => {
                    return c.set_ekf_measurement_std(cmd.data.vec2_f32)
                }
                ParameterName::PHYS_WHEEL => {
                    let [alpha, beta, l, r] = cmd.data.vec4_f32;
                    (phys.alpha_rad, phys.beta_rad, phys.l_m, phys.r_m) = (alpha, beta, l, r);
                    return c.set_physical_params(phys);
                }
                ParameterName::PHYS_INERTIA => {
                    [phys.mass_kg, phys.iz_kgm2] = cmd.data.vec2_f32;
                    return c.set_physical_params(phys);
                }
                ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => {
                    phys.motor_torque_constant_nmpa = cmd.data.f32_;
                    return c.set_physical_params(phys);
                }
                ParameterName::PHYS_FRICTION_MODEL => {
                    [
                        phys.coulomb_xy_n,
                        phys.viscous_xy_nspm,
                        phys.coulomb_w_nm,
                        phys.viscous_w_nmsprad,
                        phys.efficiency_xy,
                        phys.efficiency_w,
                    ] = cmd.data.vec6_f32;
                    return c.set_physical_params(phys);
                }
                ParameterName::VISION_SEED_SAMPLES => {
                    let v = cmd.data.f32_;
                    if !v.is_finite() {
                        return Err(ControlsError::InvalidInput);
                    }
                    c.set_vision_seed_samples(libm::roundf(v) as usize);
                    return Ok(());
                }
                ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
                    let [pos_linear, pos_angular, vel_linear, vel_angular] = cmd.data.vec4_f32;
                    p.divergence =
                        DivergenceThresholds { pos_linear, pos_angular, vel_linear, vel_angular };
                }
                ParameterName::FB_POS_LINEAR => {
                    let [k, max, anti_jitter] = cmd.data.vec3_f32;
                    p.pos_fb_linear = LinearPositionFeedback { k, max, anti_jitter };
                }
                ParameterName::FB_POS_ANGULAR => {
                    let [k, max, anti_jitter, k_vel] = cmd.data.vec4_f32;
                    p.pos_fb_angular = AngularPositionFeedback { k, max, anti_jitter, k_vel };
                }
                ParameterName::FB_WHEEL_VEL => {
                    let [kp, ki, anti_jitter, max_current] = cmd.data.vec4_f32;
                    // Clamp rather than reject large limits; non-finite still fails validation.
                    let max_current = if max_current.is_finite() {
                        max_current.min(MAX_WHEEL_CURRENT_A)
                    } else {
                        max_current
                    };
                    p.wheel_vel_loop = WheelVelocityLoop { kp, ki, anti_jitter, max_current };
                }
                ParameterName::FF_WHEEL_CURRENT_LIMIT => p.wheel_ff_current_limit = cmd.data.f32_,
                ParameterName::FF_WHEEL_SLIP_COMP => p.wheel_slip_comp = cmd.data.f32_,
                _ => unreachable!(),
            }
        }
        c.set_params(p)
    }
}

impl RobotMotion {
    /// Whether the body controller handles the parameter `name`.
    pub fn has_parameter(&self, name: ParameterName::Type) -> bool {
        expected_format(name).is_some()
    }

    /// Apply a radio parameter read or write. Writes reset the controller.
    /// Returns the reply to send: `Ok` with `PCC_ACK`, or `Err` with a NACK
    /// code (unchanged command code if it was not a read or write).
    pub fn apply_parameter(
        &mut self,
        param_cmd: &ParameterCommand,
    ) -> Result<ParameterCommand, ParameterCommand> {
        let mut reply = *param_cmd;

        if param_cmd.command_code != PCC_READ && param_cmd.command_code != PCC_WRITE {
            crate::log_warn!("asked to apply a command without an actionable command code");
            return Err(reply);
        }

        let fmt = match expected_format(param_cmd.parameter_name) {
            Some(f) => f,
            None => {
                crate::log_warn!(
                    "unexpected parameter name {}, cannot apply command",
                    param_cmd.parameter_name
                );
                reply.command_code = PCC_NACK_INVALID_NAME;
                return Err(reply);
            }
        };

        if param_cmd.command_code == PCC_READ {
            crate::log_info!("Reading parameter {}", param_cmd.parameter_name);
            reply.data_format = fmt;
            self.read_param(param_cmd.parameter_name, &mut reply);
        } else {
            crate::log_info!("Writing parameter {}", param_cmd.parameter_name);
            if param_cmd.data_format != fmt {
                reply.command_code = PCC_NACK_INVALID_TYPE_FOR_NAME;
                return Err(reply);
            }
            // Invalid values are ignored (the packet format has no value NACK).
            if let Err(_e) = self.write_param(param_cmd) {
                crate::log_warn!(
                    "rejected value for parameter {}: {}",
                    param_cmd.parameter_name,
                    _e
                );
            }
            self.reset();
        }

        reply.command_code = PCC_ACK;
        Ok(reply)
    }
}
