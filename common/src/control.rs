//! One control tick on the last radio command.

use crate::maneuvers::command as maneuver_command;
use ateam_common_packets::bindings::BasicControl;
use ateam_common_packets::bindings::BodyControlMode::BCM_ESTOP_BRAKE;
use ateam_controls::controller::context::ControlContext;
use ateam_controls::controller::{control_update, ImuSample, MotorMode, WheelSetpoints};
use ateam_controls::maneuvers::{ActiveManeuver, Request};
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::{ControlsError, Vector4f};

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
