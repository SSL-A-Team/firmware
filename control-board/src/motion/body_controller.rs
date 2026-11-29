use crate::motion::control_context::{ControlContext, ManeuverSetpoints, TrackingDivergenceState};
use crate::motion::maneuvers::{requires_vision, ManeuverManager};
use crate::motion::params::controller_params::{
    BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_LINEAR, STOP_STATE_LINEAR_SPEED_LIMIT,
};
use ateam_controls::body_control::output_stage::OutputStage;
use crate::parameter_interface::ParameterInterface;
use ateam_common_packets::bindings::BodyControlMode::{BCM_ESTOP_BRAKE, BCM_OFF};
use ateam_common_packets::bindings::{
    BasicControl, BodyControlExtendedTelemetry, BodyControlTelemetry, ParameterCommand,
    ParameterCommandCode::*, ParameterName,
};
use ateam_common_packets::radio::ManeuverExtendedTelemetry;
use ateam_controls::trajectory::Trajectory;
use ateam_controls::{ControlsError, Vector3f, Vector4f};
use embassy_time::Instant;

// ---------------------------------------------------------------------------
// BodyController
// ---------------------------------------------------------------------------

pub struct BodyController {
    pub control_context: ControlContext,
    pub maneuver_manager: ManeuverManager,
    pub body_vel_out: Vector3f,
    pub body_accel_out: Vector3f,
    pub wheel_vel_out: Vector4f,
    pub wheel_torque_out: Vector4f,
    /// Slope-limited wheel current output (A).
    pub wheel_current_out: Vector4f,
    output_stage: OutputStage,
    pub telemetry: BodyControlTelemetry,
    pub debug_telemetry: BodyControlExtendedTelemetry,
    /// Commanded maneuver requires vision and vision is inactive: maneuvers are
    /// held and the control task active-brakes.
    pub vision_hold: bool,
}

impl BodyController {
    pub fn new(dt: f32) -> BodyController {
        BodyController {
            control_context: ControlContext::new(dt),
            maneuver_manager: ManeuverManager::new(),
            vision_hold: false,
            body_vel_out: Vector3f::default(),
            body_accel_out: Vector3f::default(),
            wheel_vel_out: Vector4f::default(),
            wheel_torque_out: Vector4f::default(),
            wheel_current_out: Vector4f::default(),
            output_stage: OutputStage::new(dt),
            telemetry: Default::default(),
            debug_telemetry: Default::default(),
        }
    }

    pub fn reset(&mut self) {
        self.control_context.reset();
        self.maneuver_manager.reset();
        self.body_vel_out = Vector3f::default();
        self.body_accel_out = Vector3f::default();
        self.wheel_vel_out = Vector4f::default();
        self.wheel_torque_out = Vector4f::default();
        self.wheel_current_out = Vector4f::default();
        self.output_stage.reset();
        self.telemetry = Default::default();
        self.debug_telemetry = Default::default();
    }

    pub fn vision_active(&self) -> bool {
        self.control_context.vision_active()
    }

    /// True while recovering from a trajectory divergence (e.g. a collision); the
    /// control task should command the active brake. Reset happens automatically
    /// once the wheels stop.
    pub fn tracking_divergence_recovery_active(&self) -> bool {
        self.control_context.tracking_divergence_state == TrackingDivergenceState::Recovering
    }

    /// True when the control task should command the active brake instead of the
    /// maneuver outputs: divergence recovery, or a vision-required maneuver is
    /// commanded while vision is inactive.
    pub fn active_brake_requested(&self) -> bool {
        self.tracking_divergence_recovery_active() || self.vision_hold
    }

    pub fn control_update(
        &mut self,
        last_command: BasicControl,
        vision_pos_meas: Vector3f,
        vision_t_capture_host_us: u64,
        vision_update: bool,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
        trace: bool,
    ) -> Result<(bool, bool), ControlsError> {
        let t_start = Instant::now();

        let state_prediction = self.control_context.update_state_estimate(
            vision_pos_meas,
            vision_t_capture_host_us,
            vision_update,
            wheel_vel_meas,
            imu_gyro_theta_meas,
            imu_accel_x_meas,
            imu_accel_y_meas,
        )?;

        let t_after_state_est = Instant::now();

        // While the robot is halted (SSL HALT game state), recovering from a
        // trajectory divergence (e.g. a collision), or commanded into a maneuver
        // that requires vision while vision is inactive, the control task ignores the
        // maneuver outputs and commands the active brake instead. Progressing the
        // maneuver anyway would keep advancing its trajectory clock and publish
        // telemetry (trajectory position/vel, commanded velocity/accel, maneuver state)
        // implying motion the robot is not performing, which is confusing to
        // observe. Hold the maneuver in a reset state and emit zero setpoints;
        // when the state clears, the maneuver re-enters and replans from the
        // current state estimate.
        //
        // The divergence-recovery state is read before running its state machine
        // below, so it reflects the decision made on the previous tick.
        self.vision_hold = requires_vision(&last_command.get_maneuver_command())
            && !self.control_context.vision_active();
        let hold_maneuvers = self.vision_hold
            || last_command.game_state_in_halt() != 0
            || self.control_context.tracking_divergence_state
                == TrackingDivergenceState::Recovering
            || last_command.body_control_mode == BCM_OFF
            || last_command.body_control_mode == BCM_ESTOP_BRAKE;

        let (setpoints, maneuver_telem) = if hold_maneuvers {
            self.maneuver_manager.reset();
            self.control_context.reset_trajectory();
            (ManeuverSetpoints::zero(), ManeuverExtendedTelemetry::Off)
        } else {
            self.maneuver_manager
                .tick(last_command, &mut self.control_context)?
        };

        // Trajectory-divergence recovery: a large unexpected tracking error (e.g.
        // a collision) trips into a braking recovery; the controller resets only
        // after braking finishes, then tracking replans from the fresh estimate.
        self.control_context
            .update_tracking_divergence_recovery(wheel_vel_meas);

        self.body_vel_out = setpoints.body_vel;
        let rate_fb_w = setpoints.rate_fb_w;
        self.body_accel_out = setpoints.body_accel;

        // SSL stop state: clamp linear speed after control policy output so feedback
        // loops cannot overshoot to recover trajectory error.
        if last_command.game_state_in_stop() != 0 {
            let linear_speed = self.body_vel_out.xy().norm();
            if linear_speed > STOP_STATE_LINEAR_SPEED_LIMIT {
                let scale = STOP_STATE_LINEAR_SPEED_LIMIT / linear_speed;
                self.body_vel_out.x *= scale;
                self.body_vel_out.y *= scale;
            }
        }

        // Clamp body-level velocity before converting to wheel velocity setpoints.
        let vel_clamped_x = self
            .body_vel_out
            .x
            .clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR);
        let vel_clamped_y = self
            .body_vel_out
            .y
            .clamp(-BODY_VEL_CLAMP_LINEAR, BODY_VEL_CLAMP_LINEAR);
        let vel_clamped_z = self
            .body_vel_out
            .z
            .clamp(-BODY_VEL_CLAMP_ANGULAR, BODY_VEL_CLAMP_ANGULAR);
        let vel_clamped = vel_clamped_x != self.body_vel_out.x
            || vel_clamped_y != self.body_vel_out.y
            || vel_clamped_z != self.body_vel_out.z;
        self.body_vel_out = Vector3f::new(vel_clamped_x, vel_clamped_y, vel_clamped_z);

        // Feed-forward output stage, in the local frame (heading advanced by
        // half a period).
        let wheel = self.output_stage.update(
            &self.control_context.robot_model,
            self.control_context.output_heading(),
            self.body_vel_out,
            self.body_accel_out,
            rate_fb_w,
            &self.control_context.wheel_ff_current_limits,
            self.control_context.params.wheel_slip_comp,
        );
        self.wheel_vel_out = wheel.vel;
        self.wheel_current_out = wheel.current;
        self.wheel_torque_out = wheel.torque;
        let accel_local = wheel.accel_local;
        let accel_u_local = wheel.accel_u_local;
        let accel_clamped = wheel.accel_limited;

        let t_after_effort = Instant::now();

        // Report vision in telemetry when the buffered EKF applies the
        // measurement. A measurement present at the horizon but too old to use
        // is reported via `vision_old` instead of `vision_update`.
        let applied_vision = self.control_context.applied_vision_measurement();
        let vision_update = matches!(applied_vision, Some((_, _, true)));
        let vision_old = matches!(applied_vision, Some((_, _, false)));
        let vision_insert_age_us = applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0);
        let vision_pos = applied_vision
            .map(|(meas, _, _)| meas)
            .unwrap_or(vision_pos_meas);

        let traj_sample = self.control_context.trajectory.as_ref().map(|t| t.sample());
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
            imu_gyro_w: self.control_context.imu_input.z,
            imu_accel_xy: [self.control_context.imu_input.x, self.control_context.imu_input.y],
            vision_pos: vision_pos.into(),
            pos_ekf: state_prediction.fixed_rows::<3>(0).into(),
            vel_ekf: state_prediction.fixed_rows::<3>(3).into(),
            pos_est: self
                .control_context
                .state_estimate
                .fixed_rows::<3>(0)
                .into(),
            vel_est: self.control_context.state_estimate_vel_local.into(),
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
            traj_accel: accel_local.into(),
            vel_u: self.body_vel_out.into(),
            accel_u: accel_u_local.into(),
            ..self.debug_telemetry
        };
        self.debug_telemetry.set_maneuver_telemetry(maneuver_telem);

        let t_after_telem = Instant::now();
        if trace {
            defmt::trace!(
                "CONTROL UPDATE TRACE - state estimate: {} us, effort compute: {} us, control outputs: {} us",
                (t_after_state_est - t_start).as_micros(),
                (t_after_effort - t_after_state_est).as_micros(),
                (t_after_telem - t_after_effort).as_micros(),
            );
        }

        Ok((vel_clamped, accel_clamped))
    }

    pub fn get_wheel_velocities(&self) -> Vector4f {
        self.wheel_vel_out
    }

    pub fn get_wheel_torques(&self) -> Vector4f {
        self.wheel_torque_out
    }

    pub fn get_wheel_currents(&self) -> Vector4f {
        self.wheel_current_out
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
        ControlContext::expected_format(param_name).is_some()
    }

    fn apply_command(
        &mut self,
        param_cmd: &ParameterCommand,
    ) -> Result<ParameterCommand, ParameterCommand> {
        let mut reply = *param_cmd;

        if param_cmd.command_code != PCC_READ && param_cmd.command_code != PCC_WRITE {
            defmt::warn!("asked to apply a command without an actionable command code");
            return Err(reply);
        }

        let fmt = match ControlContext::expected_format(param_cmd.parameter_name) {
            Some(f) => f,
            None => {
                defmt::warn!(
                    "unexpected parameter name {}, cannot apply command",
                    param_cmd.parameter_name
                );
                reply.command_code = PCC_NACK_INVALID_NAME;
                return Err(reply);
            }
        };

        if param_cmd.command_code == PCC_READ {
            defmt::info!("Reading parameter {}", param_cmd.parameter_name);
            reply.data_format = fmt;
            self.control_context
                .read_param(param_cmd.parameter_name, &mut reply);
        } else {
            defmt::info!("Writing parameter {}", param_cmd.parameter_name);
            if param_cmd.data_format != fmt {
                reply.command_code = PCC_NACK_INVALID_TYPE_FOR_NAME;
                return Err(reply);
            }
            self.control_context.write_param(param_cmd);
            self.reset();
        }

        reply.command_code = PCC_ACK;
        Ok(reply)
    }
}
