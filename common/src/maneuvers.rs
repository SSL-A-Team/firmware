//! Radio maneuver commands to `ateam_controls` maneuver commands (`command`), resolving
//! the radio's "0 = default" limits, and the maneuver telemetry.

use ateam_common_packets::bindings::{
    ExtendedGlobalAccelerationTelemetry, ExtendedGlobalPositionTelemetry,
    ExtendedGlobalVelocityTelemetry, ExtendedHeadingLineTelemetry, ExtendedHeadingPivotTelemetry,
    ExtendedLocalAccelerationTelemetry, ExtendedLocalVelocityTelemetry, ExtendedPointLineTelemetry,
    ExtendedPointPivotTelemetry, PivotDirection,
};
use ateam_common_packets::radio::{ManeuverCommand, ManeuverExtendedTelemetry};
use ateam_controls::maneuvers::{Command, HeadingTarget};
use ateam_controls::trajectory::acceleration::AccelFrame;
use ateam_controls::trajectory::line::LinearParams;
use ateam_controls::trajectory::pivot::{PivotDirection as TrajPivotDirection, PivotParams};
use ateam_controls::trajectory::position::TrajectoryParams;
use ateam_controls::trajectory::velocity::VelocityFrame;
use ateam_controls::Vector2f;

/// The maneuver command of a radio command, `None` for `ManeuverCommand::Off`. Limits of
/// 0 take the maneuver's defaults.
pub fn command(cmd: &ManeuverCommand) -> Option<Command> {
    let traj = TrajectoryParams::default();
    Some(match *cmd {
        ManeuverCommand::Off => return None,
        ManeuverCommand::GlobalPosition(c) => Command::Position {
            target: c.as_vec3f(),
            limits: TrajectoryParams {
                max_vel_linear: or_default(c.max_linear_vel, traj.max_vel_linear),
                max_vel_angular: or_default(c.max_angular_vel, traj.max_vel_angular),
                max_accel_linear: or_default(c.max_linear_acc, traj.max_accel_linear),
                max_accel_angular: or_default(c.max_angular_acc, traj.max_accel_angular),
                ..traj
            },
        },
        ManeuverCommand::GlobalVelocity(c) => Command::Velocity {
            frame: VelocityFrame::Global,
            velocity: c.as_vec3f(),
            max_accel_linear: or_default(c.max_linear_acc, traj.max_accel_linear),
            max_accel_angular: or_default(c.max_angular_acc, traj.max_accel_angular),
        },
        ManeuverCommand::LocalVelocity(c) => Command::Velocity {
            frame: VelocityFrame::Local,
            velocity: c.as_vec3f(),
            max_accel_linear: or_default(c.max_linear_acc, traj.max_accel_linear),
            max_accel_angular: or_default(c.max_angular_acc, traj.max_accel_angular),
        },
        ManeuverCommand::GlobalAcceleration(c) => Command::Acceleration {
            frame: AccelFrame::Global,
            closed_loop: true,
            accel: c.as_vec3f(),
        },
        ManeuverCommand::LocalAcceleration(c) => Command::Acceleration {
            frame: AccelFrame::Local,
            closed_loop: true,
            accel: c.as_vec3f(),
        },
        ManeuverCommand::GlobalAccelerationOpenLoop(c) => Command::Acceleration {
            frame: AccelFrame::Global,
            closed_loop: false,
            accel: c.as_vec3f(),
        },
        // Open loop, the robot-frame command follows the estimated heading.
        ManeuverCommand::LocalAccelerationOpenLoop(c) => Command::Acceleration {
            frame: AccelFrame::Body,
            closed_loop: false,
            accel: c.as_vec3f(),
        },
        ManeuverCommand::HeadingPivot(c) => Command::Pivot {
            heading: HeadingTarget::Heading(c.global_theta),
            params: pivot_params(
                c.max_angular_vel,
                c.max_angular_acc,
                c.orbit_radius,
                c.inset_angle,
                c.direction,
            ),
        },
        ManeuverCommand::PointPivot(c) => Command::Pivot {
            heading: HeadingTarget::FacePoint(Vector2f::new(c.target_x, c.target_y)),
            params: pivot_params(
                c.max_angular_vel,
                c.max_angular_acc,
                c.orbit_radius,
                c.inset_angle,
                c.direction,
            ),
        },
        ManeuverCommand::HeadingLine(c) => Command::Line {
            start: Vector2f::new(c.start_x, c.start_y),
            dir: Vector2f::new(c.dir_x, c.dir_y),
            line_velocity: c.line_velocity,
            heading: HeadingTarget::Heading(c.global_theta),
            limits: linear_params(
                c.max_vel_colinear,
                c.max_vel_perp,
                c.max_vel_angular,
                c.max_accel_colinear,
                c.max_accel_perp,
                c.max_accel_angular,
                c.colinear_start_thresh,
            ),
        },
        ManeuverCommand::PointLine(c) => Command::Line {
            start: Vector2f::new(c.start_x, c.start_y),
            dir: Vector2f::new(c.dir_x, c.dir_y),
            line_velocity: c.line_velocity,
            heading: HeadingTarget::FacePoint(Vector2f::new(c.target_x, c.target_y)),
            limits: linear_params(
                c.max_vel_colinear,
                c.max_vel_perp,
                c.max_vel_angular,
                c.max_accel_colinear,
                c.max_accel_perp,
                c.max_accel_angular,
                c.colinear_start_thresh,
            ),
        },
    })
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

/// `value`, or `default` when it is 0.
fn or_default(value: f32, default: f32) -> f32 {
    if value != 0.0 {
        value
    } else {
        default
    }
}

/// Pivot parameters with 0 limits and radius at their defaults. The inset angle is used
/// as given (0 points the robot along the orbit tangent).
fn pivot_params(
    max_angular_vel: f32,
    max_angular_acc: f32,
    orbit_radius: f32,
    inset_angle: f32,
    direction: PivotDirection::Type,
) -> PivotParams {
    let d = PivotParams::default();
    PivotParams {
        max_vel_angular: or_default(max_angular_vel, d.max_vel_angular),
        max_accel_angular: or_default(max_angular_acc, d.max_accel_angular),
        orbit_radius: or_default(orbit_radius, d.orbit_radius),
        inset_angle,
        direction: if direction == PivotDirection::PIVOT_DIRECTION_BACKWARD {
            TrajPivotDirection::Backward
        } else {
            TrajPivotDirection::Forward
        },
    }
}

/// Line parameters with 0 limits at their defaults.
fn linear_params(
    max_vel_colinear: f32,
    max_vel_perp: f32,
    max_vel_angular: f32,
    max_accel_colinear: f32,
    max_accel_perp: f32,
    max_accel_angular: f32,
    colinear_start_thresh: f32,
) -> LinearParams {
    let d = LinearParams::default();
    LinearParams {
        max_vel_colinear: or_default(max_vel_colinear, d.max_vel_colinear),
        max_vel_perp: or_default(max_vel_perp, d.max_vel_perp),
        max_vel_angular: or_default(max_vel_angular, d.max_vel_angular),
        max_accel_colinear: or_default(max_accel_colinear, d.max_accel_colinear),
        max_accel_perp: or_default(max_accel_perp, d.max_accel_perp),
        max_accel_angular: or_default(max_accel_angular, d.max_accel_angular),
        colinear_start_thresh_linear: or_default(
            colinear_start_thresh,
            d.colinear_start_thresh_linear,
        ),
    }
}
