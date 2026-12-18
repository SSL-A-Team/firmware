use crate::control_context::{ControlContext, ManeuverSetpoints, TrackedTrajectory};
use crate::maneuvers::MotionManeuver;
use ateam_common_packets::bindings::ExtendedGlobalPositionTelemetry;
use ateam_common_packets::radio::{ManeuverCommand, ManeuverExtendedTelemetry};
use ateam_controls::bangbang_trajectory::{BangBangTraj3D, TrajectoryParams};
use ateam_controls::ControlsError;
use core::f32::consts::PI;
use libm::{fabsf, hypotf, remainderf};

/// Orientation-target PT1 (K = 1, time constant `tau_s`, Tustin). The target is taken
/// as the multi-turn angle nearest the estimated heading. When it moves by more than
/// `jump_rad` from the previous tick's target the filter is set to it, otherwise the
/// change is low-passed.
struct OrientTargetLag {
    out: f32,
    last_in: f32,
    last_target: f32,
    /// Continuous (multi-turn) estimated heading.
    heading: f32,
}

impl OrientTargetLag {
    fn new(target: f32, heading: f32) -> Self {
        let target = heading + remainderf(target - heading, 2.0 * PI);
        Self {
            out: target,
            last_in: target,
            last_target: target,
            heading,
        }
    }

    /// Filter `target` (any angle) given the estimated `heading`; the output is
    /// multi-turn.
    fn process(&mut self, target: f32, heading: f32, dt: f32, tau_s: f32, jump_rad: f32) -> f32 {
        self.heading += remainderf(heading - self.heading, 2.0 * PI);
        let target = self.heading + remainderf(target - self.heading, 2.0 * PI);
        if fabsf(target - self.last_target) > jump_rad {
            self.out = target;
            self.last_in = target;
        } else {
            let a = (2.0 * tau_s - dt) / (2.0 * tau_s + dt);
            let b = dt / (2.0 * tau_s + dt);
            self.out = b * (target + self.last_in) + a * self.out;
            self.last_in = target;
        }
        self.last_target = target;
        self.out
    }
}

/// Angular velocity limit for a linear speed `v_xy`: centripetal acceleration
/// v_xy * w stays within `max_centripetal_acc`.
fn angular_vel_limit(v_xy: f32, max_vel_angular: f32, max_centripetal_acc: f32) -> f32 {
    (max_centripetal_acc / v_xy).min(max_vel_angular)
}

pub struct GlobalPositionManeuver {
    orient_lag: Option<OrientTargetLag>,
}

impl GlobalPositionManeuver {
    pub fn new() -> Self {
        Self { orient_lag: None }
    }
}

impl Default for GlobalPositionManeuver {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionManeuver for GlobalPositionManeuver {
    const REQUIRES_VISION: bool = true;

    fn entry(&mut self, _cmd: ManeuverCommand, _ctx: &mut ControlContext) {}

    fn update(
        &mut self,
        cmd: ManeuverCommand,
        ctx: &mut ControlContext,
    ) -> Result<(ManeuverSetpoints, ManeuverExtendedTelemetry), ControlsError> {
        let ManeuverCommand::GlobalPosition(c) = cmd else {
            return Ok((ManeuverSetpoints::zero(), ManeuverExtendedTelemetry::Off));
        };

        let default_params = TrajectoryParams::default();
        let traj_params = TrajectoryParams {
            max_vel_linear: ctx.cap_linear_speed(if c.max_linear_vel != 0.0 {
                c.max_linear_vel
            } else {
                default_params.max_vel_linear
            }),
            max_vel_angular: if c.max_angular_vel != 0.0 {
                c.max_angular_vel
            } else {
                default_params.max_vel_angular
            },
            max_accel_linear: if c.max_linear_acc != 0.0 {
                c.max_linear_acc
            } else {
                default_params.max_accel_linear
            },
            max_accel_angular: if c.max_angular_acc != 0.0 {
                c.max_angular_acc
            } else {
                default_params.max_accel_angular
            },
            xy_sync_angle_precision: ctx.params.traj_xy_sync_angle_precision,
        };
        let max_centripetal_acc = ctx.params.max_centripetal_acc;
        let dt = ctx.dt;
        let heading = ctx.state_estimate.z;
        let theta = match self.orient_lag.as_mut() {
            Some(lag) => lag.process(
                c.global_theta,
                heading,
                dt,
                ctx.params.heading_target_tau_s,
                ctx.params.heading_target_jump_rad,
            ),
            None => {
                let lag = OrientTargetLag::new(c.global_theta, heading);
                let theta = lag.out;
                self.orient_lag = Some(lag);
                theta
            }
        };
        let mut target_pos = c.as_vec3f();
        target_pos.z = theta;

        // Trajectory replanned every tick from its own state toward the (filtered)
        // target, with the angular velocity limit lowered for the centripetal
        // acceleration at the current linear trajectory velocity.
        if !ctx.trajectory_open_loop {
            if let Some(TrackedTrajectory::BangBang(t)) = ctx.trajectory.as_mut() {
                let mut params = traj_params;
                params.max_vel_angular = angular_vel_limit(
                    hypotf(t.state[3], t.state[4]),
                    traj_params.max_vel_angular,
                    max_centripetal_acc,
                );
                *t = BangBangTraj3D::from_target_pos(t.state, target_pos, params)?;
            }
        }

        let setpoints = ctx.run_traj_track(cmd, traj_params.max_accel_angular, |seed| {
            let mut params = traj_params;
            params.max_vel_angular = angular_vel_limit(
                hypotf(seed[3], seed[4]),
                traj_params.max_vel_angular,
                max_centripetal_acc,
            );
            let traj = BangBangTraj3D::from_target_pos(seed, target_pos, params)?;
            Ok(TrackedTrajectory::BangBang(traj))
        })?;

        let telem = ManeuverExtendedTelemetry::GlobalPosition(ExtendedGlobalPositionTelemetry {
            cmd_echo: c,
        });
        Ok((setpoints, telem))
    }

    fn reset(&mut self) {
        self.orient_lag = None;
    }
}
