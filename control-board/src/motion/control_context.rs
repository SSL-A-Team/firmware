use crate::motion::params::controller_params::{
    FF_ACCEL_LOOKAHEAD_S, TRAJ_RESET_ERROR_XY,
    TRACKING_DIVERGENCE_RECOVERY_REST_TICKS,
    TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL,
};
use ateam_controls::body_control::output_stage;
use ateam_controls::body_control::params::ControllerParams;
use ateam_controls::velocity_ramp::{VelocityFrame, VelocityRamp};
use ateam_common_packets::bindings::{ParameterCommand, ParameterDataFormat, ParameterName};
use ateam_common_packets::radio::ManeuverCommand;
use ateam_controls::defaults::{DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN, EKF_INPUT_LEN, EKF_MEAS_LEN, EKF_STATE_LEN};
use ateam_controls::state_estimation::{BufferedEKF, Odometer, StateEstimator, VisionFilter, VisionSample};
use ateam_controls::robot_model::{RobotModel, RobotPhysicalParams};
use ateam_controls::trajectory::{TrackedTrajectory, Trajectory};
use ateam_controls::{
    sqrtf, ControlsError, Vector3f, Vector4f, Vector6f, Vector8f,
};
use core::f32::consts::PI;
use embassy_time::Instant;
use libm::{fabsf, hypotf, remainderf};
use nalgebra::{SMatrix, SVector};

pub(crate) const VISION_ACTIVE_TIMEOUT_S: f32 = 0.5;


/// Body-frame setpoints produced by a maneuver each tick.
/// `body_controller` applies friction compensation and wheel transforms.
#[derive(Copy, Clone, Default)]
pub struct ManeuverSetpoints {
    pub body_vel: Vector3f,
    pub body_accel: Vector3f,
    /// Part of `body_vel.z` that is yaw-rate (gyro) feedback. Kept out of the
    /// friction compensation input, where it turned gyro noise into accel jitter.
    pub rate_fb_w: f32,
}

impl ManeuverSetpoints {
    pub fn zero() -> Self {
        Self {
            body_vel: Vector3f::zeros(),
            body_accel: Vector3f::zeros(),
            rate_fb_w: 0.0,
        }
    }
}

/// Trajectory-divergence recovery state. A large unexpected tracking error
/// (e.g. a collision knocks the robot off course) trips the controller into
/// `Recovering`, where it commands an active brake until the wheels stop; only
/// then is the controller reset and normal tracking resumed.
#[derive(PartialEq, Eq, Clone, Copy, Default)]
pub enum TrackingDivergenceState {
    /// Normal operation; monitoring trajectory tracking for divergence.
    #[default]
    Normal,
    /// Diverged: commanding active brake, waiting for the wheels to stop before
    /// resetting the controller.
    Recovering,
}

/// Controller infrastructure passed into each maneuver on every tick.
///
/// Owns the KF/robot-model and trajectory state.
/// Maneuvers borrow this via `&mut ControlContext` to call planning and
/// tracking helpers.
pub struct ControlContext {
    pub robot_model: RobotModel,
    pub state_estimator: StateEstimator<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>,
    /// Runtime-tunable controller parameters.
    pub params: ControllerParams,
    /// Effective per-wheel feed-forward current limits (A) after thermal derating;
    /// set by the control task each tick from `WheelThermalBudget`.
    pub wheel_ff_current_limits: Vector4f,
    /// Active trajectory. t=0 is always "now" (updated via tick each control tick).
    pub trajectory: Option<TrackedTrajectory>,
    /// Last command stored by `run_traj_track`, used to detect command changes.
    pub prev_cmd: Option<ManeuverCommand>,
    /// True while the trajectory is driven open loop (`run_traj_open_loop`). Its
    /// state is not corrected toward the estimate, so it is excluded from
    /// divergence detection and not used to seed closed-loop tracking.
    pub trajectory_open_loop: bool,
    pub dt: f32,
    /// Cached KF state estimate (global frame) — updated each tick before maneuver dispatch.
    pub state_estimate: Vector6f,
    /// State-estimate velocity in the robot's local frame [vx, vy, w], for telemetry.
    pub state_estimate_vel_local: Vector3f,
    /// IMU input used by the state estimator on the last update, with the learned
    /// accelerometer bias removed: [accel_x, accel_y, gyro_w], for telemetry.
    pub imu_input: Vector3f,
    /// Divergence-recovery state machine. `Recovering` engages active braking and
    /// holds it until the wheels stop, then resets the trajectory.
    pub tracking_divergence_state: TrackingDivergenceState,
    /// Consecutive ticks the wheels have been near rest while recovering.
    pub tracking_recovery_at_rest_ticks: u32,
    /// Vision state on the previous tick, to reset the trajectory when vision
    /// comes (back) online and the estimate jumps to it.
    last_vision_active: bool,
    /// Low-passed yaw rate (rad/s) for the angular rate feedback (YAW_RATE_FB_LPF_HZ).
    yaw_rate_fb: f32,
    yaw_rate_fb_alpha: f32,
}

impl ControlContext {
    pub fn new(dt: f32) -> Self {
        use crate::motion::params::controller_params;

        Self {
            robot_model: RobotModel::new(RobotPhysicalParams::default())
                .expect("Failed to create RobotModel, check that parameters are valid"),
            state_estimator: StateEstimator::<DEFAULT_EKF_BUFF_LEN, DEFAULT_VISION_BUFF_LEN>::default(),
            params: ControllerParams::default(),
            wheel_ff_current_limits: Vector4f::repeat(controller_params::DEFAULT_WHEEL_FF_CURRENT_LIMIT_A),
            trajectory: None,
            prev_cmd: None,
            trajectory_open_loop: false,
            dt,
            state_estimate: Vector6f::zeros(),
            state_estimate_vel_local: Vector3f::zeros(),
            imu_input: Vector3f::zeros(),
            tracking_divergence_state: TrackingDivergenceState::Normal,
            tracking_recovery_at_rest_ticks: 0,
            last_vision_active: false,
            yaw_rate_fb: 0.0,
            yaw_rate_fb_alpha: {
                let tau = 1.0 / (2.0 * PI * controller_params::YAW_RATE_FB_LPF_HZ);
                dt / (tau + dt)
            },
        }
    }

    pub fn vision_active(&self) -> bool {
        self.state_estimator.vision_active()
    }

    pub fn applied_vision_measurement(&self) -> Option<(Vector3f, u32, bool)> {
        self.state_estimator.applied_vision()
    }

    pub fn reset(&mut self) {
        self.state_estimator.init(
            SVector::<f32, 3>::zeros(),
            SVector::<f32, 3>::zeros(),
        );
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
        self.tracking_divergence_state = TrackingDivergenceState::Normal;
        self.tracking_recovery_at_rest_ticks = 0;
    }

    /// Clear trajectory and command history without touching the PID or KF,
    /// so the next tracking maneuver replans from the current state estimate.
    pub fn reset_trajectory(&mut self) {
        self.trajectory = None;
        self.prev_cmd = None;
        self.trajectory_open_loop = false;
    }

    /// Run KF vision handling, measurement construction, and state update.
    /// Returns the EKF buffer-horizon state for telemetry: global position, then
    /// velocity in the robot's local frame.
    pub fn update_state_estimate(
        &mut self,
        vision_pos_meas: Vector3f,
        vision_t_capture_host_us: u64,
        vision_update: bool,
        wheel_vel_meas: Vector4f,
        imu_gyro_theta_meas: f32,
        imu_accel_x_meas: f32,
        imu_accel_y_meas: f32,
    ) -> Result<Vector6f, ControlsError> {

        let imu = SVector::<f32, 3>::new(
            imu_accel_x_meas,
            imu_accel_y_meas,
            imu_gyro_theta_meas,
        );

        let sample;
        let vision = if vision_update {
            sample = VisionSample {
                meas: vision_pos_meas,
                t_capture_host_us: vision_t_capture_host_us,
            };
            Some(&sample)
        } else {
            None
        };

        let encoder_vel = self.robot_model.wheel_to_local_vel(&wheel_vel_meas);

        self.state_estimator.tick(
            Instant::now().as_micros(),
            &imu,
            &encoder_vel,
            vision,
        ).map_err(|_| ControlsError::SingularMatrix)?;

        let mut state_prediction = SVector::<f32, 6>::zeros();
        state_prediction.fixed_rows_mut::<3>(0).copy_from(&self.state_estimator.get_pos_buff());
        state_prediction.fixed_rows_mut::<3>(3).copy_from(&self.state_estimator.get_vel_buff_local());

        let mut state_est = SVector::<f32, 6>::zeros();
        state_est.fixed_rows_mut::<3>(0).copy_from(&self.state_estimator.get_pos());
        state_est.fixed_rows_mut::<3>(3).copy_from(&self.state_estimator.get_vel());
        self.state_estimate = state_est;
        self.state_estimate_vel_local = self.state_estimator.get_vel_local();
        self.imu_input = self.state_estimator.get_imu_input();

        // When vision comes online the estimate jumps
        // to it, so restart the trajectory from the new estimate instead of tracking
        // the jump.
        self.yaw_rate_fb += (self.state_estimate[5] - self.yaw_rate_fb) * self.yaw_rate_fb_alpha;

        let vision_active = self.state_estimator.vision_active();
        if vision_active && !self.last_vision_active {
            self.reset_trajectory();
        }
        self.last_vision_active = vision_active;

        Ok(state_prediction)
    }

    /// Heading used to rotate the global commanded velocity/accel into the local
    /// frame for the wheel outputs: the estimate advanced by half a control
    /// period, compensating the rotation during the period.
    pub fn output_heading(&self) -> f32 {
        self.state_estimate.z + self.state_estimate[5] * self.dt * 0.5
    }

    // -----------------------------------------------------------------------
    // Trajectory management and tracking
    // -----------------------------------------------------------------------

    /// Trajectory-divergence recovery state machine, run once per control tick
    /// after the maneuver dispatch. Returns `true` while the controller is
    /// recovering, signalling the control task to command the active brake.
    ///
    /// - Normal: a large unexpected tracking error (an active trajectory whose
    ///   error exceeds `TRACKING_DIVERGENCE_THRESHOLD`, e.g. a collision knocking the
    ///   robot off course) trips into `Recovering`.
    /// - Recovering: active braking is commanded until all wheels stay below
    ///   `RECOVERY_AT_REST_WHEEL_SPEED` for `RECOVERY_AT_REST_TICKS`, then the
    ///   trajectory is reset (replanning from the current state estimate) and
    ///   normal operation resumes. Uses raw encoder wheel speeds, not the KF
    ///   estimate, since divergence implies the estimate is unreliable.
    pub fn update_tracking_divergence_recovery(&mut self, wheel_vel_meas: Vector4f) -> bool {
        match self.tracking_divergence_state {
            TrackingDivergenceState::Normal => {
                if self.trajectory.is_some()
                    && !self.trajectory_open_loop
                    && self.tracking_error_exceeded()
                {
                    self.tracking_divergence_state = TrackingDivergenceState::Recovering;
                    self.tracking_recovery_at_rest_ticks = 0;
                    defmt::warn!("tracking diverged (possible collision), braking");
                    true
                } else {
                    false
                }
            }
            TrackingDivergenceState::Recovering => {
                let at_rest = wheel_vel_meas
                    .iter()
                    .all(|w| fabsf(*w) < TRACKING_DIVERGENCE_RECOVERY_REST_WHEEL_VEL);
                if at_rest {
                    self.tracking_recovery_at_rest_ticks += 1;
                } else {
                    self.tracking_recovery_at_rest_ticks = 0;
                }
                if self.tracking_recovery_at_rest_ticks >= TRACKING_DIVERGENCE_RECOVERY_REST_TICKS {
                    // Only the trajectory: reinitializing the state estimator here
                    // would drop the vision lock, and the position jump when vision
                    // reseeds could trip another divergence.
                    self.reset_trajectory();
                    self.tracking_divergence_state = TrackingDivergenceState::Normal;
                    self.tracking_recovery_at_rest_ticks = 0;
                    defmt::warn!("recovery complete, trajectory reset");
                    false
                } else {
                    true
                }
            }
        }
    }

    /// Returns `true` when the stored command differs from `cmd`.
    ///
    /// Always returns `true` when no previous command has been stored, ensuring
    /// a replan on the first tick.
    pub fn command_changed(&self, cmd: &ManeuverCommand) -> bool {
        match &self.prev_cmd {
            None => true,
            Some(prev) => prev != cmd,
        }
    }

    /// Plan or continue a trajectory, run PID+FF tracking, advance the
    /// trajectory by `dt`, and return body-frame setpoints.
    ///
    /// # Replan decision
    /// A new trajectory is produced by calling `make_traj(seed)` when:
    /// - there is no existing trajectory, OR
    /// - `cmd` differs from the last stored command.
    ///
    /// Tracking error does **not** trigger a replan: a large unexpected error
    /// (e.g. a collision) is handled by the divergence-recovery state machine,
    /// which brakes and then resets (clearing the trajectory).
    ///
    /// # Seed selection
    /// - An existing closed-loop trajectory → seed from its current `sample()`
    ///   state (continuous handoff). Snapping to `state_estimate` would mask
    ///   divergence from the recovery state machine.
    /// - No trajectory, or an open-loop one → seed from `state_estimate`
    ///   (snap to reality; open-loop state was never corrected).
    pub fn run_traj_track<F>(
        &mut self,
        cmd: ManeuverCommand,
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        // Existing closed-loop trajectory → continuous seed from its current state
        // (before this tick's advance), even if the tracking error is high. Never
        // snap to the estimate here: doing so would zero the tracking error and
        // prevent the divergence-recovery state machine from ever detecting a
        // collision.
        // Restart the trajectory from the estimate when the XY tracking error gets
        // large, rather than chasing a trajectory the
        // robot cannot follow. See TRAJ_RESET_ERROR_XY.
        if !self.trajectory_open_loop && self.xy_feedback_saturated() {
            self.trajectory = None;
        }
        let seed_from_traj = !self.trajectory_open_loop;
        self.plan_if_needed(cmd, seed_from_traj, make_traj)?;
        self.trajectory_open_loop = false;

        let traj = self
            .trajectory
            .as_ref()
            .ok_or(ControlsError::InvalidInput)?;
        let (traj_state, mut traj_accel) = traj.sample();

        // Advance the trajectory's internal clock by dt.
        // After this, traj.sample() returns the state at the start of the next tick.
        let dt = self.dt;
        if let Some(traj) = &mut self.trajectory {
            traj.tick(dt);
            if let TrackedTrajectory::BangBang(t) = traj {
                // Feed-forward acceleration as the mean over a short lookahead of the
                // current trajectory. Replanning every tick toward a slowly moving
                // target makes a time-optimal profile brake and re-accelerate at full
                // acceleration on alternate ticks; its instantaneous acceleration then
                // chatters at +/- the limit while the mean is the small acceleration
                // actually needed. Generalizes the one-step mean used for orientation.
                // XY only: averaging the angular profile this long blurred real
                // rotations (heading tracking 0.8 -> 2.7 deg on 90 deg moves); small
                // heading-target changes are already low-passed (OrientTargetLag).
                let mut lookahead = *t;
                lookahead.tick(FF_ACCEL_LOOKAHEAD_S - dt);
                let v_end = lookahead.sample().0;
                traj_accel.x = (v_end[3] - traj_state[3]) / FF_ACCEL_LOOKAHEAD_S;
                traj_accel.y = (v_end[4] - traj_state[4]) / FF_ACCEL_LOOKAHEAD_S;
                traj_accel.z = (t.sample().0[5] - traj_state[5]) / dt;
            } else {
                // Angular acceleration as the mean over
                // the step, so segment switches don't produce full-scale spikes.
                traj_accel.z = (traj.sample().0[5] - traj_state[5]) / dt;
            }
        }

        self.calc_tracking_setpoints(traj_state, traj_accel)
    }

    /// Plan or continue a trajectory and drive it open loop: the setpoints are
    /// the trajectory's own velocity and acceleration, with no position feedback.
    ///
    /// Replans under the same rule as `run_traj_track`, seeded from the current
    /// trajectory state if one exists (open or closed loop), else the estimate.
    /// Accel trajectories get the state-estimate heading each tick, so
    /// `AccelFrame::Body` commands follow the robot's estimated frame.
    pub fn run_traj_open_loop<F>(
        &mut self,
        cmd: ManeuverCommand,
        make_traj: F,
    ) -> Result<ManeuverSetpoints, ControlsError>
    where
        F: FnOnce(Vector6f) -> Result<TrackedTrajectory, ControlsError>,
    {
        self.plan_if_needed(cmd, true, make_traj)?;
        self.trajectory_open_loop = true;

        let heading = self.state_estimate.z;
        let traj = self
            .trajectory
            .as_mut()
            .ok_or(ControlsError::InvalidInput)?;
        match traj {
            TrackedTrajectory::Accel(t) => t.set_body_heading(heading),
            TrackedTrajectory::VelocityRamp(t) => t.set_body_heading(heading),
            _ => {}
        }
        let (traj_state, traj_accel) = traj.sample();
        traj.tick(self.dt);

        Ok(ManeuverSetpoints {
            body_vel: traj_state.fixed_rows::<3>(3).into(),
            body_accel: traj_accel,
            rate_fb_w: 0.0,
        })
    }

    /// Velocity maneuvers: ramp toward `target` (in `frame`) at
    /// `max_accel_linear` / `max_accel_angular` and
    /// output the ramp's velocity and acceleration. No position feedback: only P
    /// on the angular rate error (`POS_FB_W` VEL_K).
    pub fn run_vel_track(
        &mut self,
        cmd: ManeuverCommand,
        frame: VelocityFrame,
        target: Vector3f,
        max_vel_linear: f32,
        max_vel_angular: f32,
        max_accel_linear: f32,
        max_accel_angular: f32,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        let mut target = target;
        let v = hypotf(target.x, target.y);
        if v > max_vel_linear {
            target.x *= max_vel_linear / v;
            target.y *= max_vel_linear / v;
        }
        target.z = target.z.clamp(-max_vel_angular, max_vel_angular);

        // No capability cap here (unlike position tracking): without position
        // feedback nothing chases a ramp the robot can't follow, and the output
        // stage's friction-first saturation keeps the acceleration direction, so the
        // robot simply accelerates as hard as the wheels allow.
        let heading = self.state_estimate.z;
        let dt = self.dt;
        let accel_linear = max_accel_linear;
        let make = |seed: Vector6f| {
            Ok(TrackedTrajectory::VelocityRamp(VelocityRamp::new(
                seed,
                heading,
                frame,
                target,
                accel_linear,
                max_accel_angular,
                dt,
            )))
        };
        let mut setpoints = self.run_traj_open_loop(cmd, make)?;
        let k_vel_w = self.params.pos_fb_angular.k_vel;
        let rate_fb_w = (setpoints.body_vel.z - self.yaw_rate_fb) * k_vel_w;
        setpoints.body_vel.z += rate_fb_w;
        setpoints.rate_fb_w = rate_fb_w;
        Ok(setpoints)
    }

    fn xy_feedback_saturated(&self) -> bool {
        let Some(traj) = self.trajectory.as_ref() else {
            return false;
        };
        let traj_pos = traj.sample().0;
        hypotf(traj_pos.x - self.state_estimate.x, traj_pos.y - self.state_estimate.y)
            > TRAJ_RESET_ERROR_XY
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
        if self.trajectory.is_none() || self.command_changed(&cmd) {
            let seed = match self.trajectory.as_ref() {
                Some(traj) if seed_from_traj => traj.sample().0,
                _ => self.state_estimate,
            };
            match make_traj(seed) {
                Ok(new_traj) => {
                    self.trajectory = Some(new_traj);
                }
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
    // Private helpers
    // -----------------------------------------------------------------------

    /// Feasible linear acceleration for a straight move by `delta_xy` (global) while
    /// the heading turns from `heading_from` to `heading_to`, within the current
    /// per-wheel feed-forward current limits (see `output_stage`).
    pub fn feasible_linear_accel_for_move(
        &self,
        delta_xy: SVector<f32, 2>,
        heading_from: f32,
        heading_to: f32,
    ) -> f32 {
        output_stage::feasible_linear_accel_for_move(
            &self.robot_model,
            &self.wheel_ff_current_limits,
            delta_xy,
            heading_from,
            heading_to,
        )
    }

    /// PID+FF trajectory tracking: compute body-frame setpoints from the
    /// trajectory's current position/velocity/acceleration sample.
    fn calc_tracking_setpoints(
        &mut self,
        traj_state: Vector6f,
        traj_accel: Vector3f,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        // Trajectory tracking in the global frame. Position
        // error feeds the velocity setpoint; the acceleration output is the
        // trajectory feed-forward only. Both fade to zero inside the
        // anti-jitter thresholds so the outputs are exactly zero at rest.
        let state_estimate = self.state_estimate;
        let pos_estimate: Vector3f = state_estimate.fixed_rows::<3>(0).into();
        let traj_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
        let traj_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();

        // XY: P on position, clamped in magnitude, then anti-jitter scaled.
        let fb_lin = self.params.pos_fb_linear;
        let [k_xy, max_xy, aj_xy] = [fb_lin.k, fb_lin.max, fb_lin.anti_jitter];
        let err_x = traj_pos.x - pos_estimate.x;
        let err_y = traj_pos.y - pos_estimate.y;
        let err_xy = hypotf(err_x, err_y);
        let mut fb_x = err_x * k_xy;
        let mut fb_y = err_y * k_xy;
        let fb_xy = hypotf(fb_x, fb_y);
        if fb_xy > max_xy && fb_xy > 0.0 {
            fb_x *= max_xy / fb_xy;
            fb_y *= max_xy / fb_xy;
        }
        let scale_xy = anti_jitter_scale(err_xy, aj_xy);

        // W: P on orientation (clamped) plus P on angular velocity, anti-jitter
        // scaled by the orientation error.
        let fb_ang = self.params.pos_fb_angular;
        let [k_w, max_w, aj_w, k_vel_w] = [fb_ang.k, fb_ang.max, fb_ang.anti_jitter, fb_ang.k_vel];
        let err_w = remainderf(traj_pos.z - pos_estimate.z, 2.0 * PI);
        let pos_fb_w = (err_w * k_w).clamp(-max_w, max_w);
        let vel_fb_w = (traj_vel.z - self.yaw_rate_fb) * k_vel_w;
        let scale_w = anti_jitter_scale(fabsf(err_w), aj_w);

        let vel_out = Vector3f::new(
            traj_vel.x + fb_x * scale_xy,
            traj_vel.y + fb_y * scale_xy,
            traj_vel.z + (pos_fb_w + vel_fb_w) * scale_w,
        );
        let accel_out = Vector3f::new(
            traj_accel.x * scale_xy,
            traj_accel.y * scale_xy,
            traj_accel.z * scale_w,
        );

        Ok(ManeuverSetpoints {
            body_vel: vel_out,
            body_accel: accel_out,
            rate_fb_w: vel_fb_w * scale_w,
        })
    }

    fn tracking_error_exceeded(&self) -> bool {
        let traj_state = match self.trajectory.as_ref() {
            Some(t) => t.sample().0,
            None => return false,
        };
        let traj_state_pos: Vector3f = traj_state.fixed_rows::<3>(0).into();
        let traj_state_vel: Vector3f = traj_state.fixed_rows::<3>(3).into();
        let pos_estimate: Vector3f = self.state_estimate.fixed_rows::<3>(0).into();
        let vel_estimate: Vector3f = self.state_estimate.fixed_rows::<3>(3).into();
        let linear_pos_error = hypotf(
            traj_state_pos.x - pos_estimate.x,
            traj_state_pos.y - pos_estimate.y,
        );
        let angular_pos_error = fabsf(remainderf(traj_state_pos.z - pos_estimate.z, 2.0 * PI));
        let linear_vel_error = hypotf(
            traj_state_vel.x - vel_estimate.x,
            traj_state_vel.y - vel_estimate.y,
        );
        let angular_vel_error = fabsf(traj_state_vel.z - vel_estimate.z);
        let thresh = self.params.divergence;
        linear_pos_error > thresh.pos_linear
            || angular_pos_error > thresh.pos_angular
            || linear_vel_error > thresh.vel_linear
            || angular_vel_error > thresh.vel_angular
    }

    // -----------------------------------------------------------------------
    // Parameter read/write (data operations only — reset is caller's concern)
    // -----------------------------------------------------------------------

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

    pub fn read_param(&self, name: ParameterName::Type, reply: &mut ParameterCommand) {
        let phys = self.robot_model.get_params();
        match name {
            ParameterName::EKF_PROCESS_STD => {
                // EKF process covariance Q -> std (sqrt of diagonal variances).
                // Q diag = [pos_lin, pos_lin, pos_ang, vel_lin, vel_lin].
                let q = self.state_estimator.ekf.get_params().q;
                reply.data.vec3_f32 = [
                    sqrtf(q[(0, 0)]),
                    sqrtf(q[(2, 2)]),
                    sqrtf(q[(3, 3)]),
                ];
            }
            ParameterName::EKF_MEASUREMENT_STD => {
                // EKF measurement covariance R -> std (sqrt of diagonal
                // variances). R diag = [vision_lin, vision_lin, vision_ang].
                let r = self.state_estimator.ekf.get_params().r;
                reply.data.vec2_f32 = [
                    sqrtf(r[(0, 0)]),
                    sqrtf(r[(2, 2)]),
                ];
            }
            ParameterName::PHYS_WHEEL => {
                reply.data.vec4_f32 = [phys.alpha_rad, phys.beta_rad, phys.l_m, phys.r_m];
            }
            ParameterName::PHYS_INERTIA => {
                reply.data.vec2_f32 = [phys.mass_kg, phys.iz_kgm2];
            }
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
                let d = self.params.divergence;
                reply.data.vec4_f32 = [d.pos_linear, d.pos_angular, d.vel_linear, d.vel_angular];
            }
            ParameterName::VISION_SEED_SAMPLES => {
                reply.data.f32_ = self.state_estimator.vision_filter.get_params().seed_samples as f32;
            }
            ParameterName::FB_POS_LINEAR => {
                let p = self.params.pos_fb_linear;
                reply.data.vec3_f32 = [p.k, p.max, p.anti_jitter];
            }
            ParameterName::FB_POS_ANGULAR => {
                let p = self.params.pos_fb_angular;
                reply.data.vec4_f32 = [p.k, p.max, p.anti_jitter, p.k_vel];
            }
            ParameterName::FB_WHEEL_VEL => {
                let p = self.params.wheel_vel_loop;
                reply.data.vec4_f32 = [p.kp, p.ki, p.anti_jitter, p.max_current];
            }
            ParameterName::FF_WHEEL_CURRENT_LIMIT => {
                reply.data.f32_ = self.params.wheel_ff_current_limit;
            }
            ParameterName::FF_WHEEL_SLIP_COMP => {
                reply.data.f32_ = self.params.wheel_slip_comp;
            }
            _ => unreachable!(),
        }
    }

    pub fn write_param(&mut self, cmd: &ParameterCommand) {
        match cmd.parameter_name {
            ParameterName::EKF_PROCESS_STD => {
                // std -> variance (square); build EKF process covariance Q.
                // Q diag = [pos_lin, pos_lin, pos_ang, vel_lin, vel_lin].
                let v = unsafe { cmd.data.vec3_f32 };
                let pos_lin_var = v[0] * v[0];
                let pos_ang_var = v[1] * v[1];
                let vel_lin_var = v[2] * v[2];

                let vision_filter_params = self.state_estimator.vision_filter.get_params();
                let mut ekf_params = self.state_estimator.ekf.get_params();
                let odometer_params = self.state_estimator.odometer.get_params();
                ekf_params.q = SMatrix::<f32, EKF_STATE_LEN, EKF_STATE_LEN>::from_diagonal(
                    &SVector::<f32, EKF_STATE_LEN>::from([
                        pos_lin_var,
                        pos_lin_var,
                        pos_ang_var,
                        vel_lin_var,
                        vel_lin_var,
                    ])
                );
                let ekf = BufferedEKF::new(
                    ekf_params,
                    SVector::<f32, 3>::zeros(),
                    SVector::<f32, 3>::zeros(),
                );
                let vision_filter = VisionFilter::new(vision_filter_params);
                let odometer = Odometer::new(odometer_params);
                self.state_estimator = StateEstimator::new(
                    ekf,
                    vision_filter,
                    odometer,
                );
                self.reset();
            }
            ParameterName::EKF_MEASUREMENT_STD => {
                // std -> variance (square); build EKF measurement covariance R.
                // R diag = [vision_lin, vision_lin, vision_ang].
                let v = unsafe { cmd.data.vec2_f32 };
                let vision_lin_var = v[0] * v[0];
                let vision_ang_var = v[1] * v[1];

                let vision_filter_params = self.state_estimator.vision_filter.get_params();
                let mut ekf_params = self.state_estimator.ekf.get_params();
                let odometer_params = self.state_estimator.odometer.get_params();
                ekf_params.r = SMatrix::<f32, EKF_MEAS_LEN, EKF_MEAS_LEN>::from_diagonal(
                    &SVector::<f32, EKF_MEAS_LEN>::from([
                        vision_lin_var,
                        vision_lin_var,
                        vision_ang_var,
                    ]),
                );
                let ekf = BufferedEKF::new(
                    ekf_params,
                    SVector::<f32, 3>::zeros(),
                    SVector::<f32, 3>::zeros(),
                );
                let vision_filter = VisionFilter::new(vision_filter_params);
                let odometer = Odometer::new(odometer_params);
                self.state_estimator = StateEstimator::new(
                    ekf,
                    vision_filter,
                    odometer,
                );
                self.reset();
            }
            ParameterName::PHYS_WHEEL => {
                let v = unsafe { cmd.data.vec4_f32 };
                let mut p = self.robot_model.get_params();
                p.alpha_rad = v[0];
                p.beta_rad = v[1];
                p.l_m = v[2];
                p.r_m = v[3];
                let _ = self.robot_model.update_params(p);
            }
            ParameterName::PHYS_INERTIA => {
                let v = unsafe { cmd.data.vec2_f32 };
                let mut p = self.robot_model.get_params();
                p.mass_kg = v[0];
                p.iz_kgm2 = v[1];
                let _ = self.robot_model.update_params(p);
            }
            ParameterName::PHYS_MOTOR_TORQUE_CONSTANT => {
                let v = unsafe { cmd.data.f32_ };
                let mut p = self.robot_model.get_params();
                p.motor_torque_constant_nmpa = v;
                let _ = self.robot_model.update_params(p);
            }
            ParameterName::PHYS_FRICTION_MODEL => {
                let v = unsafe { cmd.data.vec6_f32 };
                let mut p = self.robot_model.get_params();
                p.coulomb_xy_n = v[0];
                p.viscous_xy_nspm = v[1];
                p.coulomb_w_nm = v[2];
                p.viscous_w_nmsprad = v[3];
                p.efficiency_xy = v[4];
                p.efficiency_w = v[5];
                let _ = self.robot_model.update_params(p);
            }
            ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD => {
                let v = unsafe { cmd.data.vec4_f32 };
                self.params.divergence = ateam_controls::body_control::params::DivergenceThresholds {
                    pos_linear: v[0],
                    pos_angular: v[1],
                    vel_linear: v[2],
                    vel_angular: v[3],
                };
            }
            ParameterName::VISION_SEED_SAMPLES => {
                let v = unsafe { cmd.data.f32_ };
                let mut params = self.state_estimator.vision_filter.get_params();
                params.seed_samples = if v.is_finite() {
                    (libm::roundf(v) as usize).clamp(1, DEFAULT_VISION_BUFF_LEN)
                } else {
                    params.seed_samples
                };
                // Takes effect on the next vision reseed (apply_command resets afterwards).
                self.state_estimator.vision_filter = VisionFilter::new(params);
            }
            ParameterName::FB_POS_LINEAR => {
                let v = unsafe { cmd.data.vec3_f32 };
                if v.iter().all(|x| x.is_finite() && *x >= 0.0) {
                    self.params.pos_fb_linear = ateam_controls::body_control::params::LinearPositionFeedback {
                        k: v[0],
                        max: v[1],
                        anti_jitter: v[2],
                    };
                }
            }
            ParameterName::FB_POS_ANGULAR => {
                let v = unsafe { cmd.data.vec4_f32 };
                if v.iter().all(|x| x.is_finite() && *x >= 0.0) {
                    self.params.pos_fb_angular = ateam_controls::body_control::params::AngularPositionFeedback {
                        k: v[0],
                        max: v[1],
                        anti_jitter: v[2],
                        k_vel: v[3],
                    };
                }
            }
            ParameterName::FB_WHEEL_VEL => {
                let v = unsafe { cmd.data.vec4_f32 };
                if v.iter().all(|x| x.is_finite() && *x >= 0.0) {
                    self.params.wheel_vel_loop = ateam_controls::body_control::params::WheelVelocityLoop {
                        kp: v[0],
                        ki: v[1],
                        anti_jitter: v[2],
                        max_current: v[3].min(6.3),
                    };
                }
            }
            ParameterName::FF_WHEEL_CURRENT_LIMIT => {
                let v = unsafe { cmd.data.f32_ };
                if v.is_finite() && v >= 0.0 {
                    self.params.wheel_ff_current_limit = v;
                }
            }
            ParameterName::FF_WHEEL_SLIP_COMP => {
                let v = unsafe { cmd.data.f32_ };
                if v.is_finite() && (0.0..=3.0).contains(&v) {
                    self.params.wheel_slip_comp = v;
                }
            }
            _ => unreachable!(),
        }
    }
}

/// Linear 0..1 ramp over
/// [0, thresh], 1 above it (and always 1 when the threshold is disabled).
fn anti_jitter_scale(err_abs: f32, thresh: f32) -> f32 {
    if thresh <= 0.0 {
        1.0
    } else {
        (err_abs / thresh).clamp(0.0, 1.0)
    }
}
