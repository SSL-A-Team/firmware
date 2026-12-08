use crate::motion::accel_trajectory::{AccelFrame, AccelTrajectory};
use crate::motion::control_context::{ControlContext, ManeuverSetpoints, TrackedTrajectory};
use crate::motion::maneuvers::MotionManeuver;
use ateam_common_packets::bindings::ExtendedLocalAccelerationTelemetry;
use ateam_common_packets::radio::{ManeuverCommand, ManeuverExtendedTelemetry};
use ateam_controls::ControlsError;

/// Integrates the commanded robot-frame acceleration into the trajectory and commands
/// its velocity and acceleration directly, with no position feedback. The command is
/// rotated by the state-estimate heading each tick (`AccelFrame::Body`), so it
/// stays in the robot's frame even if the robot yaws away from the trajectory.
pub struct LocalAccelerationOpenLoopManeuver;

impl LocalAccelerationOpenLoopManeuver {
    pub fn new() -> Self {
        Self
    }
}

impl Default for LocalAccelerationOpenLoopManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionManeuver for LocalAccelerationOpenLoopManeuver {
    fn entry(&mut self, _cmd: ManeuverCommand, _ctx: &mut ControlContext) {}

    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<(ManeuverSetpoints, ManeuverExtendedTelemetry), ControlsError> {
        let ManeuverCommand::LocalAccelerationOpenLoop(c) = cmd else {
            return Ok((ManeuverSetpoints::zero(), ManeuverExtendedTelemetry::Off));
        };

        let accel = c.as_vec3f();
        let setpoints = ctx.run_traj_open_loop(cmd, |seed| {
            Ok(TrackedTrajectory::Accel(AccelTrajectory::new(
                seed,
                accel,
                AccelFrame::Body,
            )))
        })?;

        let telem = ManeuverExtendedTelemetry::LocalAccelerationOpenLoop(
            ExtendedLocalAccelerationTelemetry { cmd_echo: c },
        );
        Ok((setpoints, telem))
    }

    fn reset(&mut self) {}
}
