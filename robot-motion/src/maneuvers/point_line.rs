use crate::control_context::{ControlContext, ManeuverSetpoints, TrackedTrajectory};
use crate::maneuvers::build_linear_params;
use crate::maneuvers::MotionManeuver;
use ateam_common_packets::bindings::ExtendedPointLineTelemetry;
use ateam_common_packets::radio::{ManeuverCommand, ManeuverExtendedTelemetry};
use ateam_controls::linear_trajectory::LinearTrajectory;
use ateam_controls::{ControlsError, Vector2f};

pub struct PointLineManeuver;

impl PointLineManeuver {
    pub fn new() -> Self {
        Self
    }
}

impl Default for PointLineManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionManeuver for PointLineManeuver {
    const REQUIRES_VISION: bool = true;

    fn entry(&mut self, _cmd: ManeuverCommand, _ctx: &mut ControlContext) {}

    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<(ManeuverSetpoints, ManeuverExtendedTelemetry), ControlsError> {
        let ManeuverCommand::PointLine(c) = cmd else {
            return Ok((ManeuverSetpoints::zero(), ManeuverExtendedTelemetry::Off));
        };

        let mut params = build_linear_params(
            c.max_vel_colinear,
            c.max_vel_perp,
            c.max_vel_angular,
            c.max_accel_colinear,
            c.max_accel_perp,
            c.max_accel_angular,
            c.colinear_start_thresh,
        );
        params.max_vel_colinear = ctx.cap_linear_speed(params.max_vel_colinear);
        params.max_vel_perp = ctx.cap_linear_speed(params.max_vel_perp);
        let line_velocity = ctx.cap_linear_speed(c.line_velocity);
        let start_point = Vector2f::new(c.start_x, c.start_y);
        let line_dir = Vector2f::new(c.dir_x, c.dir_y);

        let setpoints = ctx.run_traj_track(cmd, params.max_accel_angular, |seed| {
            let traj = LinearTrajectory::from_point(
                seed,
                c.target_x,
                c.target_y,
                start_point,
                line_dir,
                line_velocity,
                params,
            )?;
            Ok(TrackedTrajectory::Linear(traj))
        })?;

        let telem =
            ManeuverExtendedTelemetry::PointLine(ExtendedPointLineTelemetry { cmd_echo: c });
        Ok((setpoints, telem))
    }

    fn reset(&mut self) {}
}
