//! Runs the radio's maneuver command on the matching `ateam_controls` maneuver.

use ateam_common_packets::bindings::{
    BodyControlMode, ExtendedGlobalAccelerationTelemetry, ExtendedGlobalPositionTelemetry,
    ExtendedGlobalVelocityTelemetry, ExtendedHeadingLineTelemetry, ExtendedHeadingPivotTelemetry,
    ExtendedLocalAccelerationTelemetry, ExtendedLocalVelocityTelemetry, ExtendedPointLineTelemetry,
    ExtendedPointPivotTelemetry, PivotDirection,
};
use ateam_common_packets::radio::{ManeuverCommand, ManeuverExtendedTelemetry};
use ateam_controls::controller::context::{ControlContext, ManeuverSetpoints};
use ateam_controls::maneuvers::global_acceleration::GlobalAccelerationManeuver;
use ateam_controls::maneuvers::global_acceleration_open_loop::GlobalAccelerationOpenLoopManeuver;
use ateam_controls::maneuvers::global_position::GlobalPositionManeuver;
use ateam_controls::maneuvers::global_velocity::GlobalVelocityManeuver;
use ateam_controls::maneuvers::heading_line::HeadingLineManeuver;
use ateam_controls::maneuvers::heading_pivot::HeadingPivotManeuver;
use ateam_controls::maneuvers::local_acceleration::LocalAccelerationManeuver;
use ateam_controls::maneuvers::local_acceleration_open_loop::LocalAccelerationOpenLoopManeuver;
use ateam_controls::maneuvers::local_velocity::LocalVelocityManeuver;
use ateam_controls::maneuvers::point_line::PointLineManeuver;
use ateam_controls::maneuvers::point_pivot::PointPivotManeuver;
use ateam_controls::maneuvers::Maneuver;
use ateam_controls::trajectory::pivot::PivotDirection as TrajPivotDirection;
use ateam_controls::{ControlsError, Vector2f};

/// Whether the maneuver for `cmd` requires active vision (`Maneuver::REQUIRES_VISION`).
/// Decided from the command so it holds even before the maneuver is constructed.
pub fn requires_vision(cmd: &ManeuverCommand) -> bool {
    match cmd {
        ManeuverCommand::Off => false,
        ManeuverCommand::GlobalPosition(_) => GlobalPositionManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalVelocity(_) => GlobalVelocityManeuver::REQUIRES_VISION,
        ManeuverCommand::LocalVelocity(_) => LocalVelocityManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalAcceleration(_) => GlobalAccelerationManeuver::REQUIRES_VISION,
        ManeuverCommand::LocalAcceleration(_) => LocalAccelerationManeuver::REQUIRES_VISION,
        ManeuverCommand::GlobalAccelerationOpenLoop(_) => {
            GlobalAccelerationOpenLoopManeuver::REQUIRES_VISION
        }
        ManeuverCommand::LocalAccelerationOpenLoop(_) => {
            LocalAccelerationOpenLoopManeuver::REQUIRES_VISION
        }
        ManeuverCommand::HeadingPivot(_) => HeadingPivotManeuver::REQUIRES_VISION,
        ManeuverCommand::PointPivot(_) => PointPivotManeuver::REQUIRES_VISION,
        ManeuverCommand::HeadingLine(_) => HeadingLineManeuver::REQUIRES_VISION,
        ManeuverCommand::PointLine(_) => PointLineManeuver::REQUIRES_VISION,
    }
}

/// The extended telemetry of a maneuver: the command it runs.
pub fn maneuver_telemetry(cmd: &ManeuverCommand) -> ManeuverExtendedTelemetry {
    use ManeuverExtendedTelemetry as T;
    match *cmd {
        ManeuverCommand::Off => T::Off,
        ManeuverCommand::GlobalPosition(c) => {
            T::GlobalPosition(ExtendedGlobalPositionTelemetry { cmd_echo: c })
        }
        ManeuverCommand::GlobalVelocity(c) => {
            T::GlobalVelocity(ExtendedGlobalVelocityTelemetry { cmd_echo: c })
        }
        ManeuverCommand::LocalVelocity(c) => {
            T::LocalVelocity(ExtendedLocalVelocityTelemetry { cmd_echo: c })
        }
        ManeuverCommand::GlobalAcceleration(c) => {
            T::GlobalAcceleration(ExtendedGlobalAccelerationTelemetry { cmd_echo: c })
        }
        ManeuverCommand::LocalAcceleration(c) => {
            T::LocalAcceleration(ExtendedLocalAccelerationTelemetry { cmd_echo: c })
        }
        ManeuverCommand::GlobalAccelerationOpenLoop(c) => {
            T::GlobalAccelerationOpenLoop(ExtendedGlobalAccelerationTelemetry { cmd_echo: c })
        }
        ManeuverCommand::LocalAccelerationOpenLoop(c) => {
            T::LocalAccelerationOpenLoop(ExtendedLocalAccelerationTelemetry { cmd_echo: c })
        }
        ManeuverCommand::HeadingPivot(c) => {
            T::HeadingPivot(ExtendedHeadingPivotTelemetry { cmd_echo: c })
        }
        ManeuverCommand::PointPivot(c) => {
            T::PointPivot(ExtendedPointPivotTelemetry { cmd_echo: c })
        }
        ManeuverCommand::HeadingLine(c) => {
            T::HeadingLine(ExtendedHeadingLineTelemetry { cmd_echo: c })
        }
        ManeuverCommand::PointLine(c) => T::PointLine(ExtendedPointLineTelemetry { cmd_echo: c }),
    }
}

fn pivot_direction(direction: PivotDirection::Type) -> TrajPivotDirection {
    if direction == PivotDirection::PIVOT_DIRECTION_BACKWARD {
        TrajPivotDirection::Backward
    } else {
        TrajPivotDirection::Forward
    }
}

enum ActiveManeuver {
    Off,
    GlobalPosition(GlobalPositionManeuver),
    GlobalVelocity(GlobalVelocityManeuver),
    LocalVelocity(LocalVelocityManeuver),
    GlobalAcceleration(GlobalAccelerationManeuver),
    LocalAcceleration(LocalAccelerationManeuver),
    GlobalAccelerationOpenLoop(GlobalAccelerationOpenLoopManeuver),
    LocalAccelerationOpenLoop(LocalAccelerationOpenLoopManeuver),
    HeadingPivot(HeadingPivotManeuver),
    PointPivot(PointPivotManeuver),
    HeadingLine(HeadingLineManeuver),
    PointLine(PointLineManeuver),
}

impl ActiveManeuver {
    fn from_maneuver_command(cmd: &ManeuverCommand) -> Self {
        match cmd {
            ManeuverCommand::Off => Self::Off,
            ManeuverCommand::GlobalPosition(_) => {
                Self::GlobalPosition(GlobalPositionManeuver::new())
            }
            ManeuverCommand::GlobalVelocity(_) => {
                Self::GlobalVelocity(GlobalVelocityManeuver::new())
            }
            ManeuverCommand::LocalVelocity(_) => Self::LocalVelocity(LocalVelocityManeuver::new()),
            ManeuverCommand::GlobalAcceleration(_) => {
                Self::GlobalAcceleration(GlobalAccelerationManeuver::new())
            }
            ManeuverCommand::LocalAcceleration(_) => {
                Self::LocalAcceleration(LocalAccelerationManeuver::new())
            }
            ManeuverCommand::GlobalAccelerationOpenLoop(_) => {
                Self::GlobalAccelerationOpenLoop(GlobalAccelerationOpenLoopManeuver::new())
            }
            ManeuverCommand::LocalAccelerationOpenLoop(_) => {
                Self::LocalAccelerationOpenLoop(LocalAccelerationOpenLoopManeuver::new())
            }
            ManeuverCommand::HeadingPivot(_) => Self::HeadingPivot(HeadingPivotManeuver::new()),
            ManeuverCommand::PointPivot(_) => Self::PointPivot(PointPivotManeuver::new()),
            ManeuverCommand::HeadingLine(_) => Self::HeadingLine(HeadingLineManeuver::new()),
            ManeuverCommand::PointLine(_) => Self::PointLine(PointLineManeuver::new()),
        }
    }

    fn reset(&mut self) {
        match self {
            Self::Off => {}
            Self::GlobalPosition(m) => m.reset(),
            Self::GlobalVelocity(m) => m.reset(),
            Self::LocalVelocity(m) => m.reset(),
            Self::GlobalAcceleration(m) => m.reset(),
            Self::LocalAcceleration(m) => m.reset(),
            Self::GlobalAccelerationOpenLoop(m) => m.reset(),
            Self::LocalAccelerationOpenLoop(m) => m.reset(),
            Self::HeadingPivot(m) => m.reset(),
            Self::PointPivot(m) => m.reset(),
            Self::HeadingLine(m) => m.reset(),
            Self::PointLine(m) => m.reset(),
        }
    }

    /// Run the maneuver on `cmd`. A command for another maneuver gives zero setpoints.
    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        match (self, cmd) {
            (Self::GlobalPosition(m), ManeuverCommand::GlobalPosition(c)) => m.update(
                ctx,
                c.as_vec3f(),
                c.max_linear_vel,
                c.max_angular_vel,
                c.max_linear_acc,
                c.max_angular_acc,
            ),
            (Self::GlobalVelocity(m), ManeuverCommand::GlobalVelocity(c)) => {
                m.update(ctx, c.as_vec3f(), c.max_linear_acc, c.max_angular_acc)
            }
            (Self::LocalVelocity(m), ManeuverCommand::LocalVelocity(c)) => {
                m.update(ctx, c.as_vec3f(), c.max_linear_acc, c.max_angular_acc)
            }
            (Self::GlobalAcceleration(m), ManeuverCommand::GlobalAcceleration(c)) => {
                m.update(ctx, c.as_vec3f())
            }
            (Self::LocalAcceleration(m), ManeuverCommand::LocalAcceleration(c)) => {
                m.update(ctx, c.as_vec3f())
            }
            (
                Self::GlobalAccelerationOpenLoop(m),
                ManeuverCommand::GlobalAccelerationOpenLoop(c),
            ) => m.update(ctx, c.as_vec3f()),
            (Self::LocalAccelerationOpenLoop(m), ManeuverCommand::LocalAccelerationOpenLoop(c)) => {
                m.update(ctx, c.as_vec3f())
            }
            (Self::HeadingPivot(m), ManeuverCommand::HeadingPivot(c)) => m.update(
                ctx,
                c.global_theta,
                c.max_angular_vel,
                c.max_angular_acc,
                c.orbit_radius,
                c.inset_angle,
                pivot_direction(c.direction),
            ),
            (Self::PointPivot(m), ManeuverCommand::PointPivot(c)) => m.update(
                ctx,
                c.target_x,
                c.target_y,
                c.max_angular_vel,
                c.max_angular_acc,
                c.orbit_radius,
                c.inset_angle,
                pivot_direction(c.direction),
            ),
            (Self::HeadingLine(m), ManeuverCommand::HeadingLine(c)) => m.update(
                ctx,
                Vector2f::new(c.start_x, c.start_y),
                Vector2f::new(c.dir_x, c.dir_y),
                c.line_velocity,
                c.global_theta,
                c.max_vel_colinear,
                c.max_vel_perp,
                c.max_vel_angular,
                c.max_accel_colinear,
                c.max_accel_perp,
                c.max_accel_angular,
                c.colinear_start_thresh,
            ),
            (Self::PointLine(m), ManeuverCommand::PointLine(c)) => m.update(
                ctx,
                Vector2f::new(c.start_x, c.start_y),
                Vector2f::new(c.dir_x, c.dir_y),
                c.line_velocity,
                c.target_x,
                c.target_y,
                c.max_vel_colinear,
                c.max_vel_perp,
                c.max_vel_angular,
                c.max_accel_colinear,
                c.max_accel_perp,
                c.max_accel_angular,
                c.colinear_start_thresh,
            ),
            _ => Ok(ManeuverSetpoints::zero()),
        }
    }
}

/// The maneuver for the commanded body control mode, switched when the mode changes.
pub struct ManeuverManager {
    active: ActiveManeuver,
    prev_mode: BodyControlMode::Type,
}

impl ManeuverManager {
    pub fn new() -> Self {
        Self {
            active: ActiveManeuver::Off,
            prev_mode: BodyControlMode::BCM_OFF,
        }
    }

    pub fn reset(&mut self) {
        self.active.reset();
        self.active = ActiveManeuver::Off;
        self.prev_mode = BodyControlMode::BCM_OFF;
    }

    /// Run the maneuver for `cmd` (body control mode `mode`).
    pub fn tick(
        &mut self,
        mode: BodyControlMode::Type,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<ManeuverSetpoints, ControlsError> {
        if mode != self.prev_mode {
            // The trajectory is kept across maneuver changes: the new maneuver's
            // command differs from the stored one, so run_traj_track replans
            // seeded from the current trajectory state (continuous handoff).
            self.prev_mode = mode;
            self.active.reset();
            self.active = ActiveManeuver::from_maneuver_command(&cmd);
        }
        self.active.update(cmd, ctx)
    }
}

impl Default for ManeuverManager {
    fn default() -> Self {
        Self::new()
    }
}
