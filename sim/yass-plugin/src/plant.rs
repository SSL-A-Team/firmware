//! Drive plant: wheel motor currents to the body acceleration on the floor.
//!
//! yass robots slide without friction, so the plugin applies the wheel drive and
//! the floor friction itself and commands yass with the resulting local
//! acceleration (yass integrates it and resolves collisions). The model is the
//! host controller simulation's: motor torque through the drive efficiency,
//! Coulomb friction scaled by the omni-wheel roller direction factor, stiction
//! at rest, and wheel slip proportional to the linear drive current.

use ateam_controls::robot_model::{RobotModel, RobotPhysicalParams};
use ateam_controls::{Vector2f, Vector3f, Vector4f};
use serde::Deserialize;

/// Physical drive and floor parameters of the simulated robot. These are the
/// plant, separate from the controller's model so the controller can be run
/// against a mismatched robot. The default is the controller's own model
/// (`ateam_controls` defaults) with no stiction margin and no slip.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(default)]
pub struct PlantParams {
    pub mass_kg: f32,
    pub iz_kgm2: f32,
    pub motor_torque_constant_nmpa: f32,
    /// Linear Coulomb friction (N) for sideways motion (scaled by the roller
    /// direction factor in other directions).
    pub coulomb_xy_n: f32,
    /// Angular Coulomb friction (N*m).
    pub coulomb_w_nm: f32,
    /// Drive efficiency, linear and angular.
    pub efficiency_xy: f32,
    pub efficiency_w: f32,
    /// Static friction at rest, as a multiple of the Coulomb friction.
    pub static_friction_mult: f32,
    /// Wheel slip: measured wheel speed offset per amp of linear drive current
    /// ((rad/s)/A), faded in over the first 5 cm/s of body speed.
    pub wheel_slip_rads_per_a: f32,
}

impl Default for PlantParams {
    fn default() -> Self {
        let p = RobotPhysicalParams::default();
        Self {
            mass_kg: p.mass_kg,
            iz_kgm2: p.iz_kgm2,
            motor_torque_constant_nmpa: p.motor_torque_constant_nmpa,
            coulomb_xy_n: p.coulomb_xy_n,
            coulomb_w_nm: p.coulomb_w_nm,
            efficiency_xy: p.efficiency_xy,
            efficiency_w: p.efficiency_w,
            static_friction_mult: 1.0,
            wheel_slip_rads_per_a: 0.0,
        }
    }
}

impl PlantParams {
    /// The plant of the host controller simulation (`ctrl_sim` Plant2): more
    /// friction than the controller models, 1.5x stiction and wheel slip.
    pub fn host_sim() -> Self {
        Self {
            coulomb_xy_n: 4.5,
            coulomb_w_nm: 0.1,
            efficiency_xy: 0.75,
            efficiency_w: 0.8,
            static_friction_mult: 1.5,
            wheel_slip_rads_per_a: 1.0,
            ..Self::default()
        }
    }
}

pub struct DrivePlant {
    params: PlantParams,
    model: RobotModel,
}

impl DrivePlant {
    pub fn new(params: PlantParams) -> Result<Self, String> {
        let mut phys = RobotPhysicalParams::default();
        phys.mass_kg = params.mass_kg;
        phys.iz_kgm2 = params.iz_kgm2;
        phys.motor_torque_constant_nmpa = params.motor_torque_constant_nmpa;
        let model = RobotModel::new(phys).map_err(|e| format!("plant robot model: {e:?}"))?;
        Ok(Self { params, model })
    }

    /// Wheel speeds (rad/s) at the local body velocity `vel_local`, including
    /// slip from the wheel currents.
    pub fn wheel_speeds(&self, vel_local: &Vector3f, wheel_current_a: &Vector4f) -> Vector4f {
        let m = &self.model;
        let kt = self.params.motor_torque_constant_nmpa;
        let a = m.transform_wheel2accel_local() * (wheel_current_a * kt);
        let linear_current =
            m.torques_to_currents(m.transform_accel2wheel_local() * Vector3f::new(a.x, a.y, 0.0));
        let slide = (libm::hypotf(vel_local.x, vel_local.y) / 0.05).min(1.0);
        m.transform_vel2wheel_local() * vel_local
            + linear_current * (self.params.wheel_slip_rads_per_a * slide)
    }

    /// Local body acceleration over a step of `dt` from the wheel currents at
    /// local velocity `vel_local`. Friction never reverses the motion within the
    /// step (it stops the body instead).
    pub fn accel_local(&self, vel_local: &Vector3f, wheel_current_a: &Vector4f, dt: f32) -> Vector3f {
        let p = &self.params;
        let m = &self.model;
        let a = m.transform_wheel2accel_local() * (wheel_current_a * p.motor_torque_constant_nmpa);
        let f_drive = Vector2f::new(a.x, a.y) * (p.efficiency_xy * p.mass_kg);
        let t_drive = a.z * p.efficiency_w * p.iz_kgm2;

        let v_xy = Vector2f::new(vel_local.x, vel_local.y);
        let speed = v_xy.norm();
        let acc_xy = if speed < 1e-4 {
            let f = f_drive.norm();
            let k = if f > 0.0 { m.friction_direction_factor(f_drive / f) } else { 1.0 };
            let stiction = p.coulomb_xy_n * k * p.static_friction_mult;
            if f <= stiction {
                -v_xy / dt
            } else {
                f_drive * ((f - stiction) / f) / p.mass_kg
            }
        } else {
            let dir = v_xy / speed;
            let acc = (f_drive - dir * (p.coulomb_xy_n * m.friction_direction_factor(dir))) / p.mass_kg;
            if (v_xy + acc * dt).dot(&v_xy) < 0.0 {
                -v_xy / dt
            } else {
                acc
            }
        };

        let w = vel_local.z;
        let acc_w = if libm::fabsf(w) < 1e-4 {
            if libm::fabsf(t_drive) <= p.coulomb_w_nm * p.static_friction_mult {
                -w / dt
            } else {
                (t_drive - libm::copysignf(p.coulomb_w_nm, t_drive)) / p.iz_kgm2
            }
        } else {
            let acc = (t_drive - libm::copysignf(p.coulomb_w_nm, w)) / p.iz_kgm2;
            if (w + acc * dt) * w < 0.0 {
                -w / dt
            } else {
                acc
            }
        };
        Vector3f::new(acc_xy.x, acc_xy.y, acc_w)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frictionless() -> PlantParams {
        PlantParams {
            coulomb_xy_n: 0.0,
            coulomb_w_nm: 0.0,
            efficiency_xy: 1.0,
            efficiency_w: 1.0,
            wheel_slip_rads_per_a: 0.0,
            ..Default::default()
        }
    }

    #[test]
    fn frictionless_drive_matches_the_robot_model() {
        let plant = DrivePlant::new(frictionless()).unwrap();
        let model = RobotModel::new(RobotPhysicalParams::default()).unwrap();
        let accel = Vector3f::new(1.0, -0.5, 3.0);
        let currents = model.torques_to_currents(model.transform_accel2wheel_local() * accel);
        let got = plant.accel_local(&Vector3f::new(0.5, 0.0, 1.0), &currents, 1e-3);
        assert!((got - accel).norm() < 1e-3, "{got:?}");
    }

    #[test]
    fn friction_stops_a_coasting_robot_without_reversing() {
        let plant = DrivePlant::new(PlantParams::host_sim()).unwrap();
        let mut v = Vector3f::new(0.2, -0.1, 2.0);
        for _ in 0..1000 {
            v += plant.accel_local(&v, &Vector4f::zeros(), 1e-3) * 1e-3;
        }
        assert!(v.norm() < 1e-6, "{v:?}");
    }

    #[test]
    fn stiction_holds_against_a_small_drive() {
        let plant = DrivePlant::new(PlantParams::host_sim()).unwrap();
        let a = plant.accel_local(&Vector3f::zeros(), &Vector4f::new(0.1, 0.1, -0.1, -0.1), 1e-3);
        assert_eq!(a, Vector3f::zeros());
    }
}
