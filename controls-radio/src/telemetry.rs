//! Body control telemetry from the controller state.

use crate::maneuvers::maneuver_telemetry;
use ateam_common_packets::bindings::{BasicControl, BodyControlExtendedTelemetry};
use ateam_common_packets::radio::ManeuverExtendedTelemetry;
use ateam_controls::controller::context::ControlContext;
use ateam_controls::controller::BodyController;
use ateam_controls::maneuver::ActiveManeuver;
use ateam_controls::trajectory::Trajectory;
use ateam_controls::{z_rotation_mat, Vector3f};

/// The body control telemetry of the last tick. `packet` is the last control packet the
/// controller received. `vision_pos_meas` is reported when the estimator applied no vision
/// measurement.
pub fn body_control(
    controller: &BodyController,
    packet: &BasicControl,
    vision_pos_meas: Vector3f,
) -> BodyControlExtendedTelemetry {
    let ctx = &controller.ctx;
    let applied_vision = ctx.state_estimator.applied_vision();
    let vision_update = matches!(applied_vision, Some((_, _, true)));
    let vision_old = matches!(applied_vision, Some((_, _, false)));
    let vision_insert_age_us = applied_vision.map(|(_, age_us, _)| age_us).unwrap_or(0);
    let vision_pos = applied_vision
        .map(|(meas, _, _)| meas)
        .unwrap_or(vision_pos_meas);

    let est = &ctx.estimate;
    let out = &ctx.output;
    let traj_sample = ctx.tracking.trajectory.as_ref().map(|t| t.sample());
    let mut telemetry = BodyControlExtendedTelemetry {
        _bitfield_1: BodyControlExtendedTelemetry::new_bitfield_1(
            vision_update as u8,
            vision_old as u8,
            Default::default(),
        ),
        vision_insert_age_us,
        imu_gyro_w: est.imu_input.z,
        imu_accel_xy: [est.imu_input.x, est.imu_input.y],
        vision_pos: vision_pos.into(),
        pos_ekf: est.buffered.fixed_rows::<3>(0).into(),
        vel_ekf: est.buffered.fixed_rows::<3>(3).into(),
        pos_est: est.state.fixed_rows::<3>(0).into(),
        vel_est: est.vel_local.into(),
        traj_pos: traj_sample
            .map(|(state, _)| state.fixed_rows::<3>(0).into())
            .unwrap_or_default(),
        traj_vel: traj_sample
            .map(|(state, _)| state.fixed_rows::<3>(3).into())
            .unwrap_or_default(),
        traj_accel: out.body_accel.into(),
        // global frame
        vel_u: (z_rotation_mat(est.state.z) * out.body_vel).into(),
        accel_u: out.accel_u_local.into(),
        ..Default::default()
    };
    telemetry.set_maneuver_telemetry(match controller.maneuver {
        ActiveManeuver::Commanded { .. } => maneuver_telemetry(&packet.get_maneuver_command()),
        _ => ManeuverExtendedTelemetry::Off,
    });
    telemetry
}

/// Field pose (mm, mrad) and robot-frame velocity (mm/s, mrad/s).
pub fn basic_estimate(ctx: &ControlContext) -> ([i16; 3], [i16; 3]) {
    let q = |v: f32| (v * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16;
    let (pos, vel) = (ctx.estimate.state, ctx.estimate.vel_local);
    (
        [q(pos.x), q(pos.y), q(pos.z)],
        [q(vel.x), q(vel.y), q(vel.z)],
    )
}

/// Whether vision was applied or rejected this tick. Single-tick events, which the regular
/// extended telemetry interval would miss.
pub fn vision_event(body: &BodyControlExtendedTelemetry) -> bool {
    body.vision_update() != 0 || body.vision_old() != 0
}
