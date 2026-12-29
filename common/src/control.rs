//! The control task's body controller: one control tick on the last radio command.

use crate::maneuvers::command as maneuver_command;
use crate::telemetry;
use ateam_common_packets::bindings::BodyControlMode::BCM_ESTOP_BRAKE;
use ateam_common_packets::bindings::{
    BasicControl, BodyControlExtendedTelemetry, CcmMotionControlType,
};
use ateam_controls::controller::context::ControlContext;
use ateam_controls::controller::{control_update, ImuSample, MotorMode, WheelSetpoints};
use ateam_controls::maneuvers::{ActiveManeuver, Request};
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::{ControlsError, Vector3f, Vector4f};

/// This tick's maneuver request from the last radio command (`None`: none received yet,
/// or timed out). `BCM_OFF` (or any mode without a maneuver) turns the motors off;
/// `BCM_ESTOP_BRAKE`, and the emergency stop flag or SSL halt state with a maneuver
/// commanded, brake.
pub fn request(command: Option<&BasicControl>, external_stop: bool) -> Request {
    let Some(c) = command else {
        return if external_stop {
            Request::Off
        } else {
            Request::NoCommand
        };
    };
    if external_stop {
        return Request::Off;
    }
    if c.body_control_mode == BCM_ESTOP_BRAKE {
        return Request::Brake;
    }
    match maneuver_command(&c.get_maneuver_command()) {
        None => Request::Off,
        Some(_) if c.emergency_stop() != 0 || c.game_state_in_halt() != 0 => Request::Brake,
        Some(cmd) => Request::Run(cmd),
    }
}

/// Run one control tick on the last radio command and return the wheel setpoints.
///
/// - `command`: the last command, `None` when none was received yet or it timed out
///   (`command_timeout`); the robot then brakes to rest and turns its motors off.
/// - `external_stop`: motors off regardless of the command (e.g. a hardware stop).
/// - `t_us`, `vision`, `wheel_vel`, `imu`: see `controller::control_update`.
///
/// See `request` for the stop states; the SSL stop state limits the linear speed. A
/// maneuver or state estimate error is returned along with the setpoints; the robot then
/// brakes to rest.
#[allow(clippy::too_many_arguments)]
pub fn control_tick(
    ctx: &mut ControlContext,
    active: &mut ActiveManeuver,
    command: Option<&BasicControl>,
    external_stop: bool,
    t_us: u64,
    vision: Option<VisionSample>,
    wheel_vel: Vector4f,
    imu: ImuSample,
) -> (WheelSetpoints, Option<ControlsError>) {
    let request = request(command, external_stop);
    ctx.hard_limits.linear_speed = command
        .filter(|c| c.game_state_in_stop() != 0)
        .map(|_| ctx.params.tracking.stop_state_linear_speed_limit);

    let mut error = None;
    let result = control_update(ctx, t_us, vision, wheel_vel, imu, |ctx| {
        active.select(ctx, &request);
        active.update(ctx).or_else(|e| {
            error = Some(e);
            Ok(brake_to_rest(ctx, active))
        })
    });
    let mut setpoints = match result {
        Ok(out) => out,
        Err(e) => {
            error = Some(e);
            let out = brake_to_rest(ctx, active);
            ctx.output.setpoints = out;
            out
        }
    };
    // The radio's wheel velocity loop bit: without it the wheels run on current only.
    if setpoints.mode == MotorMode::VelocityCurrent
        && command.is_some_and(|c| c.wheel_vel_control_enabled() == 0)
    {
        setpoints.mode = MotorMode::Current;
        ctx.output.setpoints.mode = MotorMode::Current;
    }
    (setpoints, error)
}

fn brake_to_rest(ctx: &mut ControlContext, active: &mut ActiveManeuver) -> WheelSetpoints {
    active.enter_brake_to_rest(ctx);
    active.update(ctx).unwrap_or(WheelSetpoints::OFF)
}

/// The control task's body controller: the controller, the active maneuver and the last
/// radio command with its age. The control board and the simulator each feed it
/// commands, sensors and parameters, and apply its setpoints to their motors.
pub struct BodyController {
    pub ctx: ControlContext,
    pub maneuver: ActiveManeuver,
    last_command: Option<BasicControl>,
    ticks_since_command: u32,
    commanded: bool,
}

impl BodyController {
    pub fn new(dt_s: f32) -> Self {
        Self {
            ctx: ControlContext::new(dt_s),
            maneuver: ActiveManeuver::Off,
            last_command: None,
            ticks_since_command: 0,
            commanded: false,
        }
    }

    /// A control packet arrived this tick.
    pub fn receive(&mut self, command: BasicControl) {
        self.last_command = Some(command);
        self.ticks_since_command = 0;
    }

    /// Control ticks since the last command arrived (`None` before the first).
    pub fn ticks_since_command(&self) -> Option<u32> {
        self.last_command.map(|_| self.ticks_since_command)
    }

    /// The last tick ran on a command (one was received and had not timed out).
    pub fn commanded(&self) -> bool {
        self.commanded
    }

    /// The last command received (all zero before the first).
    pub fn last_command(&self) -> BasicControl {
        self.last_command.unwrap_or_default()
    }

    /// Run one control tick (see `control_tick`). The last command's controller reset
    /// bit resets the controller (motors off), and a command older than the
    /// `command_timeout` parameter counts as none.
    pub fn tick(
        &mut self,
        external_stop: bool,
        t_us: u64,
        vision: Option<VisionSample>,
        wheel_vel: Vector4f,
        imu: ImuSample,
    ) -> (WheelSetpoints, Option<ControlsError>) {
        if self.last_command.is_some_and(|c| c.reset_controller() != 0) {
            self.ctx.reset();
            self.maneuver = ActiveManeuver::Off;
        }
        let timeout_ticks = (self.ctx.params.maneuver.command_timeout_s / self.ctx.dt) as u32;
        let command = self
            .last_command
            .as_ref()
            .filter(|_| self.ticks_since_command < timeout_ticks);
        self.commanded = command.is_some();
        let out = control_tick(
            &mut self.ctx,
            &mut self.maneuver,
            command,
            external_stop,
            t_us,
            vision,
            wheel_vel,
            imu,
        );
        self.ticks_since_command = self.ticks_since_command.saturating_add(1);
        out
    }

    /// The body control telemetry after a tick; `vision_meas` is the vision position
    /// reported with it.
    pub fn body_telemetry(&self, vision_meas: Vector3f) -> BodyControlExtendedTelemetry {
        telemetry::body_control(
            &self.ctx,
            &self.maneuver,
            &self.last_command().get_maneuver_command(),
            vision_meas,
        )
    }
}

/// The vision measurement carried by a control packet, if it has one.
pub fn vision_sample(command: &BasicControl) -> Option<VisionSample> {
    (command.vision_update() != 0).then(|| VisionSample {
        meas: command.vision_position_update.into(),
        t_capture_host_us: (command.vision_capture_us_hi as u64) << 32
            | command.vision_capture_us_lo as u64,
    })
}

/// The motor board motion control type for a motor mode.
pub fn motion_type(mode: MotorMode) -> CcmMotionControlType::Type {
    match mode {
        MotorMode::Off => CcmMotionControlType::CCM_MCT_MOTOR_OFF,
        MotorMode::Velocity => CcmMotionControlType::CCM_MCT_VELOCITY,
        MotorMode::Current => CcmMotionControlType::CCM_MCT_CURRENT,
        MotorMode::VelocityCurrent => CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT,
    }
}
