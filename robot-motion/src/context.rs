//! The body controller's control context: owns every piece of controller state
//! and sequences the `ateam_controls::body_control` calculations each tick.

use ateam_controls::accel_trajectory::AccelFrame;
use ateam_controls::body_control::active_brake::ActiveBrakeController;
use ateam_controls::body_control::command::{BodyCommand, ManeuverCommand, VelocityCommand};
use ateam_controls::body_control::maneuvers::{
    filtered_position_command, plan_acceleration, plan_heading_line, plan_heading_pivot,
    plan_point_line, plan_point_pivot, plan_position, position_traj_params, requires_vision,
    velocity_limits, OrientTargetLag,
};
use ateam_controls::body_control::output_stage::{OutputInput, OutputStage, WheelSetpoints};
use ateam_controls::body_control::params::{
    ControllerParams, DEFAULT_WHEEL_FF_CURRENT_LIMIT_A, TRACKING_DIVERGENCE_RECOVERY_REST_TICKS,
    YAW_RATE_FB_LPF_HZ,
};
use ateam_controls::body_control::thermal::WheelThermalBudget;
use ateam_controls::body_control::tracking::{
    add_rate_feedback, advance_open_loop, advance_tracked, limit_velocity_target, lowpass,
    lowpass_alpha, output_heading, plan_velocity_ramp, tracking_diverged, tracking_setpoints,
    wheels_at_rest, xy_reset_needed,
};
use ateam_controls::body_control::{
    self as bc, clamp_body_vel, stop_state_limit, update_estimate, wheel_mode, BodyStateEstimator,
    ControllerTelemetry, Estimate, ManeuverSetpoints, SensorInput, WheelMode, WheelOutput,
};
use ateam_controls::robot_model::{RobotModel, RobotPhysicalParams};
use ateam_controls::trajectory::{TrackedTrajectory, Trajectory};
use ateam_controls::velocity_ramp::VelocityFrame;
use ateam_controls::{ControlsError, Vector3f, Vector4f, Vector6f};
use core::mem::{discriminant, Discriminant};

/// Trajectory-divergence recovery state. A large unexpected tracking error
/// (e.g. a collision knocks the robot off course) trips the controller into
/// `Recovering`, where it commands an active brake until the wheels stop; only
/// then is the trajectory reset and normal tracking resumed.
#[derive(PartialEq, Eq, Clone, Copy, Debug, Default)]
pub enum DivergenceState {
    #[default]
    Normal,
    /// Braking; counts consecutive ticks the wheels have been near rest.
    Recovering { rest_ticks: u32 },
}

/// The body controller state, and its per-tick sequence.
pub struct ControlContext {
    dt: f32,
    // Parameters.
    params: ControllerParams,
    robot_model: RobotModel,
    // Estimation.
    estimator: BodyStateEstimator,
    state_estimate: Vector6f,
    state_estimate_vel_local: Vector3f,
    imu_input: Vector3f,
    last_vision_active: bool,
    last_vision_meas: Vector3f,
    /// Low-passed yaw rate for the angular rate feedback.
    yaw_rate_fb: f32,
    yaw_rate_fb_alpha: f32,
    // Maneuver.
    maneuver_kind: Discriminant<ManeuverCommand>,
    orient_lag: Option<OrientTargetLag>,
    vision_hold: bool,
    // Trajectory and its replan bookkeeping.
    trajectory: Option<TrackedTrajectory>,
    /// The trajectory is driven open loop: its state is not corrected toward the
    /// estimate, so it is excluded from divergence detection and not used to
    /// seed closed-loop tracking.
    trajectory_open_loop: bool,
    /// Command the trajectory was planned for; a different command replans.
    prev_cmd: Option<ManeuverCommand>,
    divergence: DivergenceState,
    // Output.
    thermal: WheelThermalBudget,
    ff_current_limits: Vector4f,
    output_stage: OutputStage,
    brake: ActiveBrakeController,
    body_vel_out: Vector3f,
    body_accel_out: Vector3f,
    wheel_vel_out: Vector4f,
    wheel_current_out: Vector4f,
    wheel_torque_out: Vector4f,
    telemetry: ControllerTelemetry,
}

impl ControlContext {
    /// Controller for a tick period of `dt` seconds. The estimator runs at
    /// `ateam_controls::defaults::DEFAULT_CONTROL_DT_US`, which `dt` must match.
    pub fn new(dt: f32) -> Self {
        Self {
            dt,
            params: ControllerParams::default(),
            robot_model: RobotModel::new(RobotPhysicalParams::default())
                .expect("default robot parameters are valid"),
            estimator: BodyStateEstimator::default(),
            state_estimate: Vector6f::zeros(),
            state_estimate_vel_local: Vector3f::zeros(),
            imu_input: Vector3f::zeros(),
            last_vision_active: false,
            last_vision_meas: Vector3f::zeros(),
            yaw_rate_fb: 0.0,
            yaw_rate_fb_alpha: lowpass_alpha(YAW_RATE_FB_LPF_HZ, dt),
            maneuver_kind: discriminant(&ManeuverCommand::Off),
            orient_lag: None,
            vision_hold: false,
            trajectory: None,
            trajectory_open_loop: false,
            prev_cmd: None,
            divergence: DivergenceState::Normal,
            thermal: WheelThermalBudget::new(),
            ff_current_limits: Vector4f::repeat(DEFAULT_WHEEL_FF_CURRENT_LIMIT_A),
            output_stage: OutputStage::new(dt),
            brake: ActiveBrakeController::new(),
            body_vel_out: Vector3f::zeros(),
            body_accel_out: Vector3f::zeros(),
            wheel_vel_out: Vector4f::zeros(),
            wheel_current_out: Vector4f::zeros(),
            wheel_torque_out: Vector4f::zeros(),
            telemetry: ControllerTelemetry::default(),
        }
    }

    /// Reset the estimator, maneuver, trajectory and output state. The thermal
    /// budget is kept: the motors stay warm.
    pub fn reset(&mut self) {
        self.reset_estimation_and_tracking();
        self.reset_maneuver();
        self.output_stage.reset();
        self.body_vel_out = Vector3f::zeros();
        self.body_accel_out = Vector3f::zeros();
        self.wheel_vel_out = Vector4f::zeros();
        self.wheel_torque_out = Vector4f::zeros();
        self.wheel_current_out = Vector4f::zeros();
        self.telemetry = ControllerTelemetry::default();
    }

    fn reset_estimation_and_tracking(&mut self) {
        self.estimator.init(Vector3f::zeros(), Vector3f::zeros());
        self.reset_trajectory();
        self.divergence = DivergenceState::Normal;
    }

    fn reset_maneuver(&mut self) {
        self.maneuver_kind = discriminant(&ManeuverCommand::Off);
        self.orient_lag = None;
    }

    /// Clear the trajectory and command history so the next tracking maneuver
    /// replans from the current state estimate.
    fn reset_trajectory(&mut self) {
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
    }

    /// Run one control tick.
    pub fn tick(&mut self, cmd: &BodyCommand, sensors: &SensorInput) -> WheelOutput {
        let dt = self.dt;

        // 1. Thermal derating of the feed-forward current limits from the
        //    currents the motors actually applied (feed-forward + velocity loop).
        self.thermal.update(&sensors.wheel_current_applied, dt);
        let current_limits = self.thermal.ff_limits(self.params.wheel_ff_current_limit);
        self.ff_current_limits = current_limits;

        // 2. State estimate. When vision comes online the estimate jumps to it,
        //    so restart the trajectory from the new estimate instead of tracking
        //    the jump.
        if let Some(v) = &sensors.vision {
            self.last_vision_meas = v.meas;
        }
        let est = match update_estimate(&mut self.estimator, &self.robot_model, sensors) {
            Ok(est) => est,
            Err(e) => return self.wheel_output(cmd, sensors, Err(e)),
        };
        self.state_estimate = est.state;
        self.state_estimate_vel_local = est.vel_local;
        self.imu_input = est.imu_input;
        self.yaw_rate_fb = lowpass(self.yaw_rate_fb, est.state[5], self.yaw_rate_fb_alpha);
        if est.vision_active && !self.last_vision_active {
            self.reset_trajectory();
        }
        self.last_vision_active = est.vision_active;

        // 3. Hold the maneuver while halted (SSL HALT), recovering from a
        //    trajectory divergence (e.g. a collision), off or e-stop braking, or
        //    commanded into a maneuver that requires vision while vision is
        //    inactive. The wheels are braked or off instead. Progressing the
        //    maneuver anyway would keep advancing its trajectory clock and publish
        //    telemetry implying motion the robot is not performing. When the hold
        //    clears, the maneuver re-enters and replans from the estimate. The
        //    divergence state is the previous tick's decision.
        self.vision_hold = requires_vision(&cmd.maneuver) && !est.vision_active;
        let hold = self.vision_hold
            || cmd.halt
            || self.tracking_divergence_recovery_active()
            || matches!(cmd.maneuver, ManeuverCommand::Off | ManeuverCommand::EStopBrake);

        // 4. Maneuver: plan or continue the trajectory, then tracking feedback.
        let setpoints = if hold {
            self.reset_maneuver();
            self.reset_trajectory();
            ManeuverSetpoints::zero()
        } else {
            match self.run_maneuver(cmd.maneuver) {
                Ok(sp) => sp,
                Err(e) => return self.wheel_output(cmd, sensors, Err(e)),
            }
        };

        // 5. Divergence supervision: a large unexpected tracking error trips into
        //    a braking recovery; once the wheels stop, tracking replans from the
        //    estimate.
        self.update_divergence(&sensors.wheel_vel);

        // 6. Body velocity limits: SSL STOP speed limit (after the feedback, so it
        //    cannot overshoot to recover tracking error), then the body clamp.
        let (body_vel, vel_clamped) =
            clamp_body_vel(stop_state_limit(setpoints.body_vel, cmd.stop));
        self.body_vel_out = body_vel;
        self.body_accel_out = setpoints.body_accel;

        // 7. Feed-forward output stage.
        let wheel = self.output_stage.update(
            &self.robot_model,
            &OutputInput {
                output_heading: output_heading(&self.state_estimate, dt),
                body_vel,
                body_accel: setpoints.body_accel,
                rate_fb_w: setpoints.rate_fb_w,
                current_limits,
                slip_comp: self.params.wheel_slip_comp,
            },
        );
        self.wheel_vel_out = wheel.vel;
        self.wheel_current_out = wheel.current;
        self.wheel_torque_out = wheel.torque;
        self.telemetry = self.snapshot_telemetry(&est, &wheel, !hold);

        // 8. Wheel mode: off, active brake or drive.
        self.wheel_output(cmd, sensors, Ok((vel_clamped, wheel.accel_limited)))
    }

    // -----------------------------------------------------------------------
    // Maneuvers
    // -----------------------------------------------------------------------

    /// Run the maneuver for `cmd`, (re)starting it when the command's variant
    /// changes. The trajectory is kept across maneuver changes: the new command
    /// differs from the stored one, so tracking replans seeded from the current
    /// trajectory state (continuous handoff).
    fn run_maneuver(&mut self, cmd: ManeuverCommand) -> Result<ManeuverSetpoints, ControlsError> {
        let kind = discriminant(&cmd);
        if kind != self.maneuver_kind {
            self.maneuver_kind = kind;
            self.orient_lag = None;
        }
        use ManeuverCommand as M;
        match cmd {
            M::Off | M::EStopBrake => Ok(ManeuverSetpoints::zero()),
            M::GlobalPosition(c) => {
                let dt = self.dt;
                let theta = match self.orient_lag.as_mut() {
                    Some(lag) => lag.process(c.theta, dt),
                    None => {
                        self.orient_lag = Some(OrientTargetLag::new(c.theta));
                        c.theta
                    }
                };
                let c_filt = filtered_position_command(&c, theta);
                let params = position_traj_params(
                    &c_filt,
                    &self.robot_model,
                    &self.ff_current_limits,
                    &self.state_estimate,
                );
                // Replan whenever the filtered target moves, not just the raw one.
                self.track(M::GlobalPosition(c_filt), |seed| plan_position(seed, &c_filt, params))
            }
            M::GlobalVelocity(c) => self.vel_track(cmd, &c, VelocityFrame::Global),
            M::LocalVelocity(c) => self.vel_track(cmd, &c, VelocityFrame::Local),
            M::GlobalAcceleration(c) => {
                self.track(cmd, |seed| Ok(plan_acceleration(seed, &c, AccelFrame::Global)))
            }
            M::LocalAcceleration(c) => {
                self.track(cmd, |seed| Ok(plan_acceleration(seed, &c, AccelFrame::Local)))
            }
            M::GlobalAccelerationOpenLoop(c) => {
                self.open_loop(cmd, |seed| Ok(plan_acceleration(seed, &c, AccelFrame::Global)))
            }
            // Rotated by the estimated heading each tick (AccelFrame::Body), so it
            // stays in the robot's frame even if the robot yaws off the trajectory.
            M::LocalAccelerationOpenLoop(c) => {
                self.open_loop(cmd, |seed| Ok(plan_acceleration(seed, &c, AccelFrame::Body)))
            }
            M::HeadingPivot(c) => self.track(cmd, |seed| plan_heading_pivot(seed, &c)),
            M::PointPivot(c) => self.track(cmd, |seed| plan_point_pivot(seed, &c)),
            M::HeadingLine(c) => self.track(cmd, |seed| plan_heading_line(seed, &c)),
            M::PointLine(c) => self.track(cmd, |seed| plan_point_line(seed, &c)),
        }
    }

    /// Plan or continue a trajectory, advance it and track it with position
    /// feedback + feed-forward.
    ///
    /// Seed: an existing closed-loop trajectory seeds from its current state
    /// (continuous handoff), even with a large tracking error: snapping to the
    /// estimate would hide a collision from divergence detection. Without one,
    /// or after open-loop driving, seed from the estimate. The trajectory
    /// restarts from the estimate when the XY error grows past
    /// `TRAJ_RESET_ERROR_XY`, rather than chasing a trajectory the robot cannot
    /// follow.
    fn track<F>(&mut self, cmd: ManeuverCommand, make_traj: F) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        if !self.trajectory_open_loop
            && self
                .trajectory
                .as_ref()
                .is_some_and(|t| xy_reset_needed(t, &self.state_estimate))
        {
            self.trajectory = None;
        }
        let seed_from_traj = !self.trajectory_open_loop;
        self.plan_if_needed(cmd, seed_from_traj, make_traj)?;
        self.trajectory_open_loop = false;

        let traj = self.trajectory.as_mut().ok_or(ControlsError::InvalidInput)?;
        let (traj_state, traj_accel) = advance_tracked(traj, self.dt);
        Ok(tracking_setpoints(
            &self.params,
            &traj_state,
            &traj_accel,
            &self.state_estimate,
            self.yaw_rate_fb,
        ))
    }

    /// Plan or continue a trajectory and drive it open loop. Seeds from the
    /// current trajectory (open or closed loop) if one exists, else the estimate.
    fn open_loop<F>(&mut self, cmd: ManeuverCommand, make_traj: F) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        self.plan_if_needed(cmd, true, make_traj)?;
        self.trajectory_open_loop = true;
        let heading = self.state_estimate.z;
        let traj = self.trajectory.as_mut().ok_or(ControlsError::InvalidInput)?;
        Ok(advance_open_loop(traj, heading, self.dt))
    }

    /// Velocity maneuvers: ramp toward the target and output the ramp's
    /// velocity and acceleration, plus angular rate feedback. No capability cap
    /// (unlike position tracking): without position feedback nothing chases a
    /// ramp the robot can't follow, and the output stage keeps the acceleration
    /// direction when it saturates.
    fn vel_track(
        &mut self,
        cmd: ManeuverCommand,
        c: &VelocityCommand,
        frame: VelocityFrame,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        let [max_vel_linear, max_vel_angular, max_accel_linear, max_accel_angular] =
            velocity_limits(c);
        let target = limit_velocity_target(c.vel(), max_vel_linear, max_vel_angular);
        let heading = self.state_estimate.z;
        let dt = self.dt;
        let setpoints = self.open_loop(cmd, |seed| {
            Ok(plan_velocity_ramp(seed, heading, frame, target, max_accel_linear, max_accel_angular, dt))
        })?;
        Ok(add_rate_feedback(setpoints, self.params.pos_fb_angular.k_vel, self.yaw_rate_fb))
    }

    /// Replan when there is no trajectory or `cmd` changed. The seed is the
    /// current trajectory state when `seed_from_traj` and a trajectory exists,
    /// otherwise the state estimate.
    fn plan_if_needed<F>(
        &mut self,
        cmd: ManeuverCommand,
        seed_from_traj: bool,
        make_traj: F,
    ) -> Result<(), ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        let changed = self.prev_cmd.as_ref() != Some(&cmd);
        if self.trajectory.is_none() || changed {
            let seed = match self.trajectory.as_ref() {
                Some(traj) if seed_from_traj => traj.sample().0,
                _ => self.state_estimate,
            };
            match make_traj(seed) {
                Ok(new_traj) => self.trajectory = Some(new_traj),
                Err(e) => {
                    self.trajectory = None;
                    self.prev_cmd = None;
                    return Err(e);
                }
            }
        }
        self.prev_cmd = Some(cmd);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Supervision and outputs
    // -----------------------------------------------------------------------

    /// Divergence-recovery state machine, once per tick after the maneuver.
    /// Only the trajectory is reset on recovery: reinitializing the estimator
    /// would drop the vision lock, and the jump when vision reseeds could trip
    /// another divergence.
    fn update_divergence(&mut self, wheel_vel: &Vector4f) {
        match self.divergence {
            DivergenceState::Normal => {
                let diverged = !self.trajectory_open_loop
                    && self.trajectory.as_ref().is_some_and(|t| {
                        tracking_diverged(&t.sample().0, &self.state_estimate, &self.params.divergence)
                    });
                if diverged {
                    self.divergence = DivergenceState::Recovering { rest_ticks: 0 };
                    crate::log_warn!("tracking diverged (possible collision), braking");
                }
            }
            DivergenceState::Recovering { rest_ticks } => {
                let rest_ticks = if wheels_at_rest(wheel_vel) { rest_ticks + 1 } else { 0 };
                if rest_ticks >= TRACKING_DIVERGENCE_RECOVERY_REST_TICKS {
                    self.divergence = DivergenceState::Normal;
                    self.reset_trajectory();
                    crate::log_warn!("recovery complete, trajectory reset");
                } else {
                    self.divergence = DivergenceState::Recovering { rest_ticks };
                }
            }
        }
    }

    /// Select the wheel mode and setpoints. On an error the drive setpoints are
    /// the previous tick's.
    fn wheel_output(
        &mut self,
        cmd: &BodyCommand,
        sensors: &SensorInput,
        result: Result<(bool, bool), ControlsError>,
    ) -> WheelOutput {
        let (mode, current, vel) = match wheel_mode(cmd, self.active_brake_requested()) {
            WheelMode::Off => {
                self.brake.reset();
                (WheelMode::Off, Vector4f::zeros(), Vector4f::zeros())
            }
            WheelMode::Brake => {
                let current = self.brake.compute(sensors.wheel_vel, self.dt);
                (WheelMode::Brake, current, Vector4f::zeros())
            }
            WheelMode::Drive => {
                self.brake.reset();
                (WheelMode::Drive, self.wheel_current_out, self.wheel_vel_out)
            }
        };
        let (vel_clamped, accel_clamped, error) = match result {
            Ok((v, a)) => (v, a, None),
            Err(e) => (false, false, Some(e)),
        };
        WheelOutput { mode, vel, current, vel_clamped, accel_clamped, error }
    }

    /// Telemetry for this tick. Vision is reported when the buffered EKF applies
    /// the measurement; one present at the horizon but too old to use is
    /// reported via `vision_old` instead.
    fn snapshot_telemetry(
        &self,
        est: &Estimate,
        wheel: &WheelSetpoints,
        maneuver_active: bool,
    ) -> ControllerTelemetry {
        let applied_vision = self.estimator.applied_vision();
        let traj_sample = self.trajectory.as_ref().map(|t| t.sample().0);
        ControllerTelemetry {
            vision_update: matches!(applied_vision, Some((_, _, true))),
            vision_old: matches!(applied_vision, Some((_, _, false))),
            vision_insert_age_us: applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0),
            vision_pos: applied_vision.map(|(meas, _, _)| meas).unwrap_or(self.last_vision_meas),
            imu_input: est.imu_input,
            pos_ekf: est.pos_ekf,
            vel_ekf_local: est.vel_ekf_local,
            pos_est: self.state_estimate.fixed_rows::<3>(0).into(),
            vel_est_local: self.state_estimate_vel_local,
            traj_pos: traj_sample.map(|s| s.fixed_rows::<3>(0).into()).unwrap_or_default(),
            traj_vel: traj_sample.map(|s| s.fixed_rows::<3>(3).into()).unwrap_or_default(),
            traj_accel_local: wheel.accel_local,
            vel_u: self.body_vel_out,
            accel_u_local: wheel.accel_u_local,
            maneuver_active,
        }
    }

    // -----------------------------------------------------------------------
    // State access
    // -----------------------------------------------------------------------

    pub fn vision_active(&self) -> bool {
        self.estimator.vision_active()
    }

    /// True while recovering from a trajectory divergence (e.g. a collision);
    /// the wheels are active-braked until they stop.
    pub fn tracking_divergence_recovery_active(&self) -> bool {
        matches!(self.divergence, DivergenceState::Recovering { .. })
    }

    /// True when the wheels are braked instead of running the maneuver:
    /// divergence recovery, or a vision-required maneuver is commanded while
    /// vision is inactive.
    pub fn active_brake_requested(&self) -> bool {
        self.tracking_divergence_recovery_active() || self.vision_hold
    }

    /// Telemetry from the last successful tick.
    pub fn telemetry(&self) -> &ControllerTelemetry {
        &self.telemetry
    }

    /// Present-time state estimate: global [x, y, theta, vx, vy, w].
    pub fn state_estimate(&self) -> Vector6f {
        self.state_estimate
    }

    /// Present-time velocity estimate in the robot frame [vx, vy, w].
    pub fn state_estimate_vel_local(&self) -> Vector3f {
        self.state_estimate_vel_local
    }

    /// Commanded (clamped) global body velocity of the last tick.
    pub fn body_vel_out(&self) -> Vector3f {
        self.body_vel_out
    }

    /// Wheel torques (N*m) of the maneuver's current feed-forward.
    pub fn wheel_torques(&self) -> Vector4f {
        self.wheel_torque_out
    }

    /// Fraction of each wheel's thermal budget in use.
    pub fn thermal_used_fraction(&self) -> Vector4f {
        self.thermal.used_fraction()
    }

    pub fn robot_model(&self) -> &RobotModel {
        &self.robot_model
    }

    // -----------------------------------------------------------------------
    // Parameters. Setters validate and leave everything unchanged on bad
    // values. Call `reset()` after changing parameters.
    // -----------------------------------------------------------------------

    pub fn params(&self) -> ControllerParams {
        self.params
    }

    pub fn set_params(&mut self, params: ControllerParams) -> Result<(), ControlsError> {
        params.validate()?;
        self.params = params;
        Ok(())
    }

    pub fn physical_params(&self) -> RobotPhysicalParams {
        self.robot_model.get_params()
    }

    pub fn set_physical_params(&mut self, params: RobotPhysicalParams) -> Result<(), ControlsError> {
        self.robot_model.update_params(params)
    }

    /// EKF process noise std [pos_linear (m), pos_angular (rad), vel_linear (m/s)].
    pub fn ekf_process_std(&self) -> [f32; 3] {
        bc::ekf_process_std(&self.estimator)
    }

    /// Set the EKF process noise std; restarts the estimator.
    pub fn set_ekf_process_std(&mut self, std: [f32; 3]) -> Result<(), ControlsError> {
        bc::set_ekf_process_std(&mut self.estimator, std)?;
        self.reset_estimation_and_tracking();
        Ok(())
    }

    /// EKF vision measurement std [linear (m), angular (rad)].
    pub fn ekf_measurement_std(&self) -> [f32; 2] {
        bc::ekf_measurement_std(&self.estimator)
    }

    /// Set the EKF vision measurement std; restarts the estimator.
    pub fn set_ekf_measurement_std(&mut self, std: [f32; 2]) -> Result<(), ControlsError> {
        bc::set_ekf_measurement_std(&mut self.estimator, std)?;
        self.reset_estimation_and_tracking();
        Ok(())
    }

    pub fn vision_seed_samples(&self) -> usize {
        bc::vision_seed_samples(&self.estimator)
    }

    /// Takes effect on the next vision reseed.
    pub fn set_vision_seed_samples(&mut self, samples: usize) {
        bc::set_vision_seed_samples(&mut self.estimator, samples);
    }

    /// Minimum capture-to-robot vision latency (us) the estimator assumes when
    /// placing vision in its buffer (`DEFAULT_VISION_MIN_LATENCY_US` on the real
    /// camera pipeline). Restarts the vision filter.
    pub fn set_vision_min_latency_us(&mut self, latency_us: u64) {
        let mut params = self.estimator.vision_filter.get_params();
        params.min_latency_us = latency_us;
        self.estimator.set_vision_filter_params(params);
    }
}
