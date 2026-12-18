use crate::control_context::{
    stage_bypass, ControlContext, ManeuverSetpoints, TrackingDebug, TrackingDivergenceState,
};
use crate::encoder_model::EncoderModel;
use crate::maneuvers::{requires_vision, ManeuverManager};
use crate::parameter_interface::ParameterInterface;
use ateam_common_packets::bindings::BodyControlMode::{BCM_ESTOP_BRAKE, BCM_OFF};
use ateam_common_packets::bindings::{
    BasicControl, BodyControlExtendedTelemetry, BodyControlTelemetry, ParameterCommand,
    ParameterCommandCode::*, ParameterName,
};
use ateam_common_packets::radio::ManeuverExtendedTelemetry;
use ateam_controls::trajectory::Trajectory;
use ateam_controls::{z_rotation_mat, ControlsError, Vector2f, Vector3f, Vector4f};
use libm::hypotf;

// ---------------------------------------------------------------------------
// BodyController
// ---------------------------------------------------------------------------

/// Per-tick values of the output stages (robot frame) for test instrumentation
/// (HF capture, stage tests). Written every tick, never read by the controller.
#[derive(Copy, Clone, Default)]
pub struct OutputDebug {
    /// Tracking output velocity before rotation compensation and clamping.
    pub vel_track: Vector3f,
    /// Acceleration feed-forward part, divided by the output efficiency.
    pub ff_accel: Vector3f,
    /// Friction feed-forward part, divided by the output efficiency.
    pub ff_friction: Vector3f,
    /// Wheel speeds from the commanded velocity, before the encoder model (rad/s).
    pub wheel_vel_kinematic: Vector4f,
    /// Wheel feed-forward current before the slope limit (A).
    pub wheel_current_target: Vector4f,
}

pub struct BodyController {
    pub control_context: ControlContext,
    pub maneuver_manager: ManeuverManager,
    pub body_vel_out: Vector3f,
    pub body_accel_out: Vector3f,
    pub wheel_vel_out: Vector4f,
    pub wheel_torque_out: Vector4f,
    /// Slope-limited wheel current output (A); the slope limiter's state.
    pub wheel_current_out: Vector4f,
    /// Encoder model the local XY velocity command is pre-compensated with.
    enc_model: EncoderModel,
    /// Output stage values of the current tick (test instrumentation).
    pub output_debug: OutputDebug,
    pub telemetry: BodyControlTelemetry,
    pub debug_telemetry: BodyControlExtendedTelemetry,
    /// Commanded maneuver requires vision and vision is inactive: maneuvers are
    /// held and the control task active-brakes.
    pub vision_hold: bool,
    /// Microsecond clock for the per-stage execution time trace (optional).
    trace_clock: Option<fn() -> u64>,
}

impl BodyController {
    pub fn new(dt: f32) -> BodyController {
        let control_context = ControlContext::new(dt);
        let enc_model = EncoderModel::new(
            dt,
            control_context.params.enc_model_k,
            control_context.params.enc_model_t,
        );
        BodyController {
            control_context,
            maneuver_manager: ManeuverManager::new(),
            vision_hold: false,
            body_vel_out: Vector3f::default(),
            body_accel_out: Vector3f::default(),
            wheel_vel_out: Vector4f::default(),
            wheel_torque_out: Vector4f::default(),
            wheel_current_out: Vector4f::default(),
            enc_model,
            output_debug: OutputDebug::default(),
            telemetry: Default::default(),
            debug_telemetry: Default::default(),
            trace_clock: None,
        }
    }

    /// Set the microsecond clock `control_update` times its stages with when
    /// `trace` is set. Without one the trace is not logged.
    pub fn set_trace_clock(&mut self, clock: fn() -> u64) {
        self.trace_clock = Some(clock);
    }

    pub fn reset(&mut self) {
        self.control_context.reset();
        self.maneuver_manager.reset();
        self.body_vel_out = Vector3f::default();
        self.body_accel_out = Vector3f::default();
        self.wheel_vel_out = Vector4f::default();
        self.wheel_torque_out = Vector4f::default();
        self.wheel_current_out = Vector4f::default();
        self.enc_model.reset();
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

    /// Run one control tick. `t_us` is the robot clock (microseconds), the time
    /// base vision capture timestamps are related to.
    // The stage timing trace is only logged with the `defmt` feature.
    #[cfg_attr(not(feature = "defmt"), allow(unused_variables))]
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
        let clock = self.trace_clock.filter(|_| trace);
        let now_us = || clock.map_or(0, |f| f());
        let t_start = now_us();

        let state_prediction = self.control_context.update_state_estimate(
            t_us,
            vision_pos_meas,
            vision_t_capture_host_us,
            vision_update,
            wheel_vel_meas,
            imu_gyro_theta_meas,
            imu_accel_x_meas,
            imu_accel_y_meas,
        )?;

        let t_after_state_est = now_us();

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

        self.control_context.tracking_debug = TrackingDebug::default();
        // SSL stop state: plan within the speed limit, not just clamp the output to it. A
        // reference planned faster than the clamp runs ahead of the robot, trips the trajectory
        // restart again and again and saturates the drive (heading wanders on long sideways moves).
        self.control_context.linear_speed_cap = if last_command.game_state_in_stop() != 0 {
            Some(self.control_context.params.stop_state_linear_speed_limit)
        } else {
            None
        };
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

        let params = self.control_context.params;

        // Setpoints are in the local frame at the estimated heading.
        let mut vel = setpoints.body_vel;
        let mut accel = setpoints.body_accel;
        let mut vel_ref = setpoints.body_vel_ref;
        self.output_debug.vel_track = vel;

        // SSL stop state: limit the linear speed of the output (feedback included).
        if last_command.game_state_in_stop() != 0 {
            let linear_speed = hypotf(vel.x, vel.y);
            if linear_speed > params.stop_state_linear_speed_limit {
                let scale = params.stop_state_linear_speed_limit / linear_speed;
                vel.x *= scale;
                vel.y *= scale;
            }
            let ref_speed = hypotf(vel_ref.x, vel_ref.y);
            if ref_speed > params.stop_state_linear_speed_limit {
                let scale = params.stop_state_linear_speed_limit / ref_speed;
                vel_ref.x *= scale;
                vel_ref.y *= scale;
            }
        }

        // Rotation compensation: turn the XY outputs back by half the rotation
        // during the control period.
        let dt = self.control_context.dt;
        if !self.control_context.bypassed(stage_bypass::ROT_COMP) {
            let rot_comp = z_rotation_mat(-self.control_context.state_estimate[5] * dt * 0.5);
            vel = rot_comp * vel;
            accel = rot_comp * accel;
            vel_ref = rot_comp * vel_ref;
        }

        // Clamp body-level velocity before converting to wheel velocity setpoints.
        let vel_clamped_out = Vector3f::new(
            vel.x
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel.y
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel.z.clamp(
                -params.body_vel_clamp_angular,
                params.body_vel_clamp_angular,
            ),
        );
        let vel_clamped = vel_clamped_out != vel;
        let vel = vel_clamped_out;
        self.body_vel_out = vel;
        self.body_accel_out = accel;

        // Feed-forward: friction compensation (body_vel_ref) plus the
        // commanded acceleration, divided by the output efficiency, to wheel current.
        // (acc + F/m) / efficiency is linear, so it is formed as the sum of its
        // acceleration and friction parts.
        let ctx = &self.control_context;
        let robot_model = &ctx.robot_model;
        let ff_accel_part = if ctx.bypassed(stage_bypass::ACCEL_FF) {
            Vector3f::zeros()
        } else {
            robot_model.feedforward_local_accel(Vector3f::zeros(), accel)
        };
        // Friction direction from the output velocity without the angular rate
        // feedback (see ManeuverSetpoints::body_vel_ref), stop-limited, rotation-
        // compensated and clamped like vel_u.
        let vel_ref = Vector3f::new(
            vel_ref
                .x
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel_ref
                .y
                .clamp(-params.body_vel_clamp_linear, params.body_vel_clamp_linear),
            vel_ref.z.clamp(
                -params.body_vel_clamp_angular,
                params.body_vel_clamp_angular,
            ),
        );
        let ff_friction_part = if ctx.bypassed(stage_bypass::FRICTION_FF) {
            Vector3f::zeros()
        } else {
            robot_model.feedforward_local_accel(vel_ref, Vector3f::zeros())
        };
        let ff_accel = ff_accel_part + ff_friction_part;
        let target_currents =
            robot_model.torques_to_currents(robot_model.transform_accel2wheel_local() * ff_accel);

        // Encoder model: pre-compensate the XY velocity command, then step the model
        // with the compensated command.
        let vel_comp = if ctx.bypassed(stage_bypass::ENC_MODEL) {
            vel
        } else {
            let vel_comp_xy = self.enc_model.invert(&Vector2f::new(vel.x, vel.y));
            self.enc_model.step(&vel_comp_xy);
            Vector3f::new(vel_comp_xy.x, vel_comp_xy.y, vel.z)
        };

        self.output_debug.ff_accel = ff_accel_part;
        self.output_debug.ff_friction = ff_friction_part;
        self.output_debug.wheel_vel_kinematic = robot_model.transform_vel2wheel_local() * vel;
        self.output_debug.wheel_current_target = target_currents;

        // Wheel current slope limit.
        let max_step = if ctx.bypassed(stage_bypass::SLOPE_LIMIT) {
            f32::INFINITY
        } else {
            params.wheel_current_slope_limit_a_per_s * dt
        };
        for i in 0..4 {
            let step = (target_currents[i] - self.wheel_current_out[i]).clamp(-max_step, max_step);
            self.wheel_current_out[i] += step;
        }
        self.wheel_torque_out =
            self.wheel_current_out * robot_model.get_params().motor_torque_constant_nmpa;
        // Local-frame (motor-side) body acceleration the slope-limited wheel
        // torques produce, reported as accel_u.
        let accel_u_local: Vector3f =
            robot_model.transform_wheel2accel_local() * self.wheel_torque_out;

        self.wheel_vel_out = robot_model.transform_vel2wheel_local() * vel_comp;

        let t_after_effort = now_us();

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
            imu_accel_xy: [
                self.control_context.imu_input.x,
                self.control_context.imu_input.y,
            ],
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
            traj_accel: self.body_accel_out.into(),
            // Global frame (the local output turned at the estimated heading).
            vel_u: (z_rotation_mat(self.control_context.state_estimate.z) * self.body_vel_out)
                .into(),
            accel_u: accel_u_local.into(),
            ..self.debug_telemetry
        };
        self.debug_telemetry.set_maneuver_telemetry(maneuver_telem);

        let t_after_telem = now_us();
        if clock.is_some() {
            log_trace!(
                "CONTROL UPDATE TRACE - state estimate: {} us, effort compute: {} us, control outputs: {} us",
                t_after_state_est - t_start,
                t_after_effort - t_after_state_est,
                t_after_telem - t_after_effort,
            );
        }

        Ok(vel_clamped)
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
            log_warn!("asked to apply a command without an actionable command code");
            return Err(reply);
        }

        let fmt = match ControlContext::expected_format(param_cmd.parameter_name) {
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
            self.control_context
                .read_param(param_cmd.parameter_name, &mut reply);
        } else {
            log_info!("Writing parameter {}", param_cmd.parameter_name);
            if param_cmd.data_format != fmt {
                reply.command_code = PCC_NACK_INVALID_TYPE_FOR_NAME;
                return Err(reply);
            }
            self.control_context.write_param(param_cmd);
            let params = self.control_context.params;
            self.enc_model = EncoderModel::new(
                self.control_context.dt,
                params.enc_model_k,
                params.enc_model_t,
            );
            self.reset();
            // reply with the values in effect (an invalid write leaves them unchanged)
            reply.data_format = fmt;
            self.control_context
                .read_param(param_cmd.parameter_name, &mut reply);
        }

        reply.command_code = PCC_ACK;
        Ok(reply)
    }
}
