//! Plumbing between the radio packets and the `ateam_controls` body controller:
//! command conversion, extended telemetry and radio parameters.

mod parameters;

use ateam_common_packets::bindings::{
    BasicControl, BodyControlExtendedTelemetry, BodyControlMode, GlobalAccelerationCommand,
    LocalAccelerationCommand, PivotDirection as RadioPivotDirection,
};
use ateam_common_packets::radio::{ManeuverCommand as RadioCommand, ManeuverExtendedTelemetry};
use ateam_controls::body_control::command::{
    AccelerationCommand, BodyCommand, HeadingLineCommand, HeadingPivotCommand, LineSpec,
    ManeuverCommand, PivotLimits, PointLineCommand, PointPivotCommand, PositionCommand,
    VelocityCommand,
};
use ateam_controls::body_control::{BodyController, SensorInput, WheelOutput};
use ateam_controls::pivot_trajectory::PivotDirection;

/// The body controller plus the radio-facing state the control task needs.
pub struct RobotMotion {
    pub controller: BodyController,
    debug_telemetry: BodyControlExtendedTelemetry,
}

impl RobotMotion {
    pub fn new(dt: f32) -> Self {
        Self {
            controller: BodyController::new(dt),
            debug_telemetry: Default::default(),
        }
    }

    pub fn reset(&mut self) {
        self.controller.reset();
        self.debug_telemetry = Default::default();
    }

    /// Run one control tick for the radio command `cmd`.
    pub fn tick(&mut self, cmd: &BasicControl, sensors: &SensorInput) -> WheelOutput {
        let out = self.controller.tick(&body_command(cmd), sensors);
        if out.error.is_none() {
            self.update_debug_telemetry(cmd);
        }
        out
    }

    pub fn debug_telemetry(&self) -> BodyControlExtendedTelemetry {
        self.debug_telemetry
    }

    fn update_debug_telemetry(&mut self, cmd: &BasicControl) {
        let t = self.controller.telemetry();
        self.debug_telemetry = BodyControlExtendedTelemetry {
            _bitfield_align_1: Default::default(),
            _bitfield_1: BodyControlExtendedTelemetry::new_bitfield_1(
                t.vision_update as u8,
                t.vision_old as u8,
                Default::default(),
            ),
            _reserved2: Default::default(),
            vision_insert_age_us: t.vision_insert_age_us,
            imu_gyro_w: t.imu_input.z,
            imu_accel_xy: [t.imu_input.x, t.imu_input.y],
            vision_pos: t.vision_pos.into(),
            pos_ekf: t.pos_ekf.into(),
            vel_ekf: t.vel_ekf_local.into(),
            pos_est: t.pos_est.into(),
            vel_est: t.vel_est_local.into(),
            traj_pos: t.traj_pos.into(),
            traj_vel: t.traj_vel.into(),
            traj_accel: t.traj_accel_local.into(),
            vel_u: t.vel_u.into(),
            accel_u: t.accel_u_local.into(),
            ..self.debug_telemetry
        };
        let maneuver_telem = if t.maneuver_active {
            maneuver_telemetry(cmd.get_maneuver_command())
        } else {
            ManeuverExtendedTelemetry::Off
        };
        self.debug_telemetry.set_maneuver_telemetry(maneuver_telem);
    }
}

/// Echo of the radio maneuver command for the extended telemetry.
fn maneuver_telemetry(cmd: RadioCommand) -> ManeuverExtendedTelemetry {
    use ateam_common_packets::bindings::*;
    use ManeuverExtendedTelemetry as T;
    match cmd {
        RadioCommand::Off => T::Off,
        RadioCommand::GlobalPosition(c) => {
            T::GlobalPosition(ExtendedGlobalPositionTelemetry { cmd_echo: c })
        }
        RadioCommand::GlobalVelocity(c) => {
            T::GlobalVelocity(ExtendedGlobalVelocityTelemetry { cmd_echo: c })
        }
        RadioCommand::LocalVelocity(c) => {
            T::LocalVelocity(ExtendedLocalVelocityTelemetry { cmd_echo: c })
        }
        RadioCommand::GlobalAcceleration(c) => {
            T::GlobalAcceleration(ExtendedGlobalAccelerationTelemetry { cmd_echo: c })
        }
        RadioCommand::LocalAcceleration(c) => {
            T::LocalAcceleration(ExtendedLocalAccelerationTelemetry { cmd_echo: c })
        }
        RadioCommand::GlobalAccelerationOpenLoop(c) => {
            T::GlobalAccelerationOpenLoop(ExtendedGlobalAccelerationTelemetry { cmd_echo: c })
        }
        RadioCommand::LocalAccelerationOpenLoop(c) => {
            T::LocalAccelerationOpenLoop(ExtendedLocalAccelerationTelemetry { cmd_echo: c })
        }
        RadioCommand::HeadingPivot(c) => {
            T::HeadingPivot(ExtendedHeadingPivotTelemetry { cmd_echo: c })
        }
        RadioCommand::PointPivot(c) => T::PointPivot(ExtendedPointPivotTelemetry { cmd_echo: c }),
        RadioCommand::HeadingLine(c) => {
            T::HeadingLine(ExtendedHeadingLineTelemetry { cmd_echo: c })
        }
        RadioCommand::PointLine(c) => T::PointLine(ExtendedPointLineTelemetry { cmd_echo: c }),
    }
}

fn pivot_limits(
    max_vel_angular: f32,
    max_accel_angular: f32,
    orbit_radius: f32,
    inset_angle: f32,
    direction: RadioPivotDirection::Type,
    compute_inset_angle: u8,
) -> PivotLimits {
    PivotLimits {
        max_vel_angular,
        max_accel_angular,
        orbit_radius,
        inset_angle,
        direction: if direction == RadioPivotDirection::PIVOT_DIRECTION_BACKWARD {
            PivotDirection::Backward
        } else {
            PivotDirection::Forward
        },
        compute_inset_angle: compute_inset_angle != 0,
    }
}

/// Line fields shared by the radio line commands.
macro_rules! line_spec {
    ($l:expr) => {
        LineSpec {
            start_x: $l.start_x,
            start_y: $l.start_y,
            dir_x: $l.dir_x,
            dir_y: $l.dir_y,
            line_velocity: $l.line_velocity,
            max_vel_colinear: $l.max_vel_colinear,
            max_vel_perp: $l.max_vel_perp,
            max_vel_angular: $l.max_vel_angular,
            max_accel_colinear: $l.max_accel_colinear,
            max_accel_perp: $l.max_accel_perp,
            max_accel_angular: $l.max_accel_angular,
            colinear_start_thresh: $l.colinear_start_thresh,
        }
    };
}

fn global_accel(a: &GlobalAccelerationCommand) -> AccelerationCommand {
    AccelerationCommand { x: a.global_xdd, y: a.global_ydd, w: a.global_alpha }
}

fn local_accel(a: &LocalAccelerationCommand) -> AccelerationCommand {
    AccelerationCommand { x: a.local_xdd, y: a.local_ydd, w: a.local_alpha }
}

/// Convert a radio command to a body controller command. Unknown body control
/// modes map to `Off`.
pub fn body_command(c: &BasicControl) -> BodyCommand {
    let maneuver = if c.body_control_mode == BodyControlMode::BCM_ESTOP_BRAKE {
        ManeuverCommand::EStopBrake
    } else {
        match c.get_maneuver_command() {
            RadioCommand::Off => ManeuverCommand::Off,
            RadioCommand::GlobalPosition(p) => ManeuverCommand::GlobalPosition(PositionCommand {
                x: p.global_x,
                y: p.global_y,
                theta: p.global_theta,
                max_vel_linear: p.max_linear_vel,
                max_vel_angular: p.max_angular_vel,
                max_accel_linear: p.max_linear_acc,
                max_accel_angular: p.max_angular_acc,
            }),
            RadioCommand::GlobalVelocity(v) => ManeuverCommand::GlobalVelocity(VelocityCommand {
                x: v.global_xd,
                y: v.global_yd,
                w: v.global_omega,
                max_accel_linear: v.max_linear_acc,
                max_accel_angular: v.max_angular_acc,
            }),
            RadioCommand::LocalVelocity(v) => ManeuverCommand::LocalVelocity(VelocityCommand {
                x: v.local_xd,
                y: v.local_yd,
                w: v.local_omega,
                max_accel_linear: v.max_linear_acc,
                max_accel_angular: v.max_angular_acc,
            }),
            RadioCommand::GlobalAcceleration(a) => {
                ManeuverCommand::GlobalAcceleration(global_accel(&a))
            }
            RadioCommand::LocalAcceleration(a) => {
                ManeuverCommand::LocalAcceleration(local_accel(&a))
            }
            RadioCommand::GlobalAccelerationOpenLoop(a) => {
                ManeuverCommand::GlobalAccelerationOpenLoop(global_accel(&a))
            }
            RadioCommand::LocalAccelerationOpenLoop(a) => {
                ManeuverCommand::LocalAccelerationOpenLoop(local_accel(&a))
            }
            RadioCommand::HeadingPivot(p) => ManeuverCommand::HeadingPivot(HeadingPivotCommand {
                theta: p.global_theta,
                limits: pivot_limits(
                    p.max_angular_vel,
                    p.max_angular_acc,
                    p.orbit_radius,
                    p.inset_angle,
                    p.direction,
                    p.compute_inset_angle,
                ),
            }),
            RadioCommand::PointPivot(p) => ManeuverCommand::PointPivot(PointPivotCommand {
                target_x: p.target_x,
                target_y: p.target_y,
                limits: pivot_limits(
                    p.max_angular_vel,
                    p.max_angular_acc,
                    p.orbit_radius,
                    p.inset_angle,
                    p.direction,
                    p.compute_inset_angle,
                ),
            }),
            RadioCommand::HeadingLine(l) => ManeuverCommand::HeadingLine(HeadingLineCommand {
                line: line_spec!(l),
                theta: l.global_theta,
            }),
            RadioCommand::PointLine(l) => ManeuverCommand::PointLine(PointLineCommand {
                line: line_spec!(l),
                target_x: l.target_x,
                target_y: l.target_y,
            }),
        }
    };
    BodyCommand {
        maneuver,
        halt: c.game_state_in_halt() != 0,
        stop: c.game_state_in_stop() != 0,
        emergency_stop: c.emergency_stop() != 0,
    }
}
