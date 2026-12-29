//! The robot body controller (`ateam_controls`) on the radio packets: runs the commanded
//! maneuver, handles the controller's radio parameters and fills the body control
//! telemetry.

use crate::maneuvers::{maneuver_telemetry, requires_vision, ManeuverManager};
use crate::parameter_interface::ParameterInterface;
use crate::parameters::{expected_format, read_param, write_param};
use ateam_common_packets::bindings::BodyControlMode::{BCM_ESTOP_BRAKE, BCM_OFF};
use ateam_common_packets::bindings::{
    BasicControl, BodyControlExtendedTelemetry, BodyControlTelemetry, ParameterCommand,
    ParameterCommandCode::*, ParameterName,
};
use ateam_common_packets::radio::ManeuverExtendedTelemetry;
use ateam_controls::controller::body_controller::BodyController as Controller;
use ateam_controls::trajectory::Trajectory;
use ateam_controls::{z_rotation_mat, ControlsError, Vector3f, Vector4f};

pub struct BodyController {
    /// The body controller.
    pub controller: Controller,
    pub maneuver_manager: ManeuverManager,
    pub telemetry: BodyControlTelemetry,
    pub debug_telemetry: BodyControlExtendedTelemetry,
}

impl BodyController {
    pub fn new(dt: f32) -> BodyController {
        BodyController {
            controller: Controller::new(dt),
            maneuver_manager: ManeuverManager::new(),
            telemetry: Default::default(),
            debug_telemetry: Default::default(),
        }
    }

    /// Set the microsecond clock `control_update` times its stages with when
    /// `trace` is set. Without one the trace is not logged.
    pub fn set_trace_clock(&mut self, clock: fn() -> u64) {
        self.controller.set_trace_clock(clock);
    }

    pub fn reset(&mut self) {
        self.controller.reset();
        self.maneuver_manager.reset();
        self.telemetry = Default::default();
        self.debug_telemetry = Default::default();
    }

    pub fn vision_active(&self) -> bool {
        self.controller.vision_active()
    }

    /// True while recovering from a trajectory divergence (e.g. a collision); the
    /// control task should command the active brake. Reset happens automatically
    /// once the wheels stop.
    pub fn tracking_divergence_recovery_active(&self) -> bool {
        self.controller.tracking_divergence_recovery_active()
    }

    /// True when the control task should command the active brake instead of the
    /// maneuver outputs: divergence recovery, or a vision-required maneuver is
    /// commanded while vision is inactive.
    pub fn active_brake_requested(&self) -> bool {
        self.controller.active_brake_requested()
    }

    /// Run one control tick on the last radio command. `t_us` is the robot clock
    /// (microseconds), the time base vision capture timestamps are related to.
    /// Returns whether the output velocity was clamped.
    pub fn control_update(
        &mut self,
        t_us: u64,
        last_command: BasicControl,
        vision_pos_meas: Vector3f,
        vision_t_capture_host_us: u64,
        vision_update: bool,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
        trace: bool,
    ) -> Result<bool, ControlsError> {
        let mode = last_command.body_control_mode;
        let cmd = last_command.get_maneuver_command();
        // While halted, or with the motors off or braking, the maneuver is held: its
        // trajectory clock and telemetry don't progress, and it replans from the
        // current estimate when released.
        let hold =
            last_command.game_state_in_halt() != 0 || mode == BCM_OFF || mode == BCM_ESTOP_BRAKE;
        let maneuver_manager = &mut self.maneuver_manager;
        let vel_clamped = self.controller.control_update(
            t_us,
            last_command.game_state_in_stop() != 0,
            hold,
            requires_vision(&cmd),
            |ctx| maneuver_manager.tick(mode, cmd, ctx),
            vision_pos_meas,
            vision_t_capture_host_us,
            vision_update,
            wheel_vel_meas,
            imu_gyro_theta_meas,
            imu_accel_x_meas,
            imu_accel_y_meas,
            trace,
        )?;
        let maneuver_telem = if self.controller.maneuvers_held {
            self.maneuver_manager.reset();
            ManeuverExtendedTelemetry::Off
        } else {
            maneuver_telemetry(&cmd)
        };
        self.fill_debug_telemetry(vision_pos_meas, maneuver_telem);
        Ok(vel_clamped)
    }

    fn fill_debug_telemetry(
        &mut self,
        vision_pos_meas: Vector3f,
        maneuver_telem: ManeuverExtendedTelemetry,
    ) {
        let c = &self.controller;
        let ctx = &c.control_context;

        // Report vision in telemetry when the buffered EKF applies the
        // measurement. A measurement present at the horizon but too old to use
        // is reported via `vision_old` instead of `vision_update`.
        let applied_vision = ctx.applied_vision_measurement();
        let vision_update = matches!(applied_vision, Some((_, _, true)));
        let vision_old = matches!(applied_vision, Some((_, _, false)));
        let vision_insert_age_us = applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0);
        let vision_pos = applied_vision
            .map(|(meas, _, _)| meas)
            .unwrap_or(vision_pos_meas);

        let traj_sample = ctx.trajectory.as_ref().map(|t| t.sample());
        self.debug_telemetry = BodyControlExtendedTelemetry {
            _bitfield_align_1: Default::default(),
            _bitfield_1: BodyControlExtendedTelemetry::new_bitfield_1(
                vision_update as u8,
                vision_old as u8,
                Default::default(),
            ),
            _reserved2: Default::default(),
            vision_insert_age_us,
            // Corrected IMU measurements as used by the state estimator.
            imu_gyro_w: ctx.imu_input.z,
            imu_accel_xy: [ctx.imu_input.x, ctx.imu_input.y],
            vision_pos: vision_pos.into(),
            pos_ekf: c.state_prediction.fixed_rows::<3>(0).into(),
            vel_ekf: c.state_prediction.fixed_rows::<3>(3).into(),
            pos_est: ctx.state_estimate.fixed_rows::<3>(0).into(),
            vel_est: ctx.state_estimate_vel_local.into(),
            traj_pos: traj_sample
                .map(|(state, _)| {
                    let pos: Vector3f = state.fixed_rows::<3>(0).into();
                    pos.into()
                })
                .unwrap_or_default(),
            traj_vel: traj_sample
                .map(|(state, _)| {
                    let vel: Vector3f = state.fixed_rows::<3>(3).into();
                    vel.into()
                })
                .unwrap_or_default(),
            traj_accel: c.body_accel_out.into(),
            // Global frame (the local output turned at the estimated heading).
            vel_u: (z_rotation_mat(ctx.state_estimate.z) * c.body_vel_out).into(),
            accel_u: c.accel_u_local.into(),
            ..self.debug_telemetry
        };
        self.debug_telemetry.set_maneuver_telemetry(maneuver_telem);
    }

    pub fn get_wheel_velocities(&self) -> Vector4f {
        self.controller.get_wheel_velocities()
    }

    pub fn get_wheel_torques(&self) -> Vector4f {
        self.controller.get_wheel_torques()
    }

    pub fn get_wheel_currents(&self) -> Vector4f {
        self.controller.get_wheel_currents()
    }

    pub fn get_control_telem(&self) -> BodyControlTelemetry {
        self.telemetry
    }

    pub fn get_control_debug_telem(&self) -> BodyControlExtendedTelemetry {
        self.debug_telemetry
    }
}

impl ParameterInterface for BodyController {
    fn processes_cmd(&self, param_cmd: &ParameterCommand) -> bool {
        self.has_name(param_cmd.parameter_name)
    }

    fn has_name(&self, param_name: ParameterName::Type) -> bool {
        expected_format(param_name).is_some()
    }

    fn apply_command(
        &mut self,
        param_cmd: &ParameterCommand,
    ) -> Result<ParameterCommand, ParameterCommand> {
        let mut reply = *param_cmd;

        if param_cmd.command_code != PCC_READ && param_cmd.command_code != PCC_WRITE {
            log_warn!("asked to apply a command without an actionable command code");
            return Err(reply);
        }

        let fmt = match expected_format(param_cmd.parameter_name) {
            Some(f) => f,
            None => {
                log_warn!(
                    "unexpected parameter name {}, cannot apply command",
                    param_cmd.parameter_name
                );
                reply.command_code = PCC_NACK_INVALID_NAME;
                return Err(reply);
            }
        };

        if param_cmd.command_code == PCC_READ {
            log_info!("Reading parameter {}", param_cmd.parameter_name);
            reply.data_format = fmt;
            read_param(
                &self.controller.control_context,
                param_cmd.parameter_name,
                &mut reply,
            );
        } else {
            log_info!("Writing parameter {}", param_cmd.parameter_name);
            if param_cmd.data_format != fmt {
                reply.command_code = PCC_NACK_INVALID_TYPE_FOR_NAME;
                return Err(reply);
            }
            write_param(&mut self.controller.control_context, param_cmd);
            self.controller.reload_params();
            self.reset();
            // reply with the values in effect (an invalid write leaves them unchanged)
            reply.data_format = fmt;
            read_param(
                &self.controller.control_context,
                param_cmd.parameter_name,
                &mut reply,
            );
        }

        reply.command_code = PCC_ACK;
        Ok(reply)
    }
}
