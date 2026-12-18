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
    /// Viscous drag per local axis (N per m/s, [x, y]) and angular (N*m per rad/s).
    pub viscous_xy_nspm: [f32; 2],
    pub viscous_w_nmsprad: f32,
    /// Drive efficiency, linear and angular.
    pub efficiency_xy: f32,
    pub efficiency_w: f32,
    /// Sideways drive efficiency relative to forward: the linear efficiency
    /// is `efficiency_xy` for forward force and `efficiency_xy *
    /// efficiency_y_ratio` for sideways force (interpolated by the squared
    /// direction cosines in between).
    pub efficiency_y_ratio: f32,
    /// Per-wheel drive torque scale (motor and wheel differences; front-left,
    /// back-left, back-right, front-right).
    pub wheel_torque_scale: [f32; 4],
    /// Static friction at rest, as a multiple of the Coulomb friction.
    pub static_friction_mult: f32,
    /// Wheel slip: measured wheel speed offset per amp of the wheel's own
    /// current ((rad/s)/A), faded in over the first 5 cm/s of body speed.
    pub wheel_slip_rads_per_a: f32,
    /// Speed slip: the wheels turn faster than the body by this fraction of
    /// their kinematic speed, for forward (x) and sideways (y) body motion
    /// (interpolated by the squared direction cosines in between).
    pub slip_speed_x: f32,
    pub slip_speed_y: f32,
    /// Per-wheel speed slip added to the directional one (front-left,
    /// back-left, back-right, front-right).
    pub slip_speed_wheel: [f32; 4],
    /// Wheel (encoder) speed lag behind the body, per local axis [x, y]: a
    /// first-order response with gain `enc_lag_k` and time constant
    /// `enc_lag_t_s_per_mps * |v| + 1 ms` (the form of the controller's
    /// ENC_MODEL; the omni-wheel rollers let the body lead the wheels).
    pub enc_lag_k: [f32; 2],
    pub enc_lag_t_s_per_mps: [f32; 2],
    /// Center of mass relative to the robot origin, robot frame (m). The wheel
    /// forces act about the origin, so a lateral offset turns the robot when
    /// it accelerates.
    pub com_offset_m: [f32; 2],
    /// Drive vibration while the motors are driven: narrow-band force (N, per
    /// axis) and torque (N*m) disturbances around `vibration_hz` (standard
    /// deviations), with band quality factor `vibration_q`.
    pub vibration_force_n: f32,
    pub vibration_torque_nm: f32,
    pub vibration_hz: f32,
    pub vibration_q: f32,
    /// Wheel traction: a wheel grips while its ground force stays below
    /// `traction_mu` times its normal load, then breaks loose and transmits
    /// only `traction_mu * traction_kinetic_ratio` times the load against its
    /// spin (which the encoder sees) until the spin stops. 0 disables it
    /// (unlimited grip).
    pub traction_mu: f32,
    pub traction_kinetic_ratio: f32,
    /// Soft traction: instead of stick-slip, each wheel's ground force
    /// saturates smoothly, `F_max * tanh(F / F_max)` with `F_max = mu * load`,
    /// and the torque that does not reach the floor spins the wheel up
    /// (`traction_spin_rads_per_nm` rad/s per N*m, seen by the encoder).
    pub traction_soft: bool,
    /// Per-wheel grip relative to `traction_mu` (worn or uneven rollers).
    pub traction_mu_wheel: [f32; 4],
    pub traction_spin_rads_per_nm: f32,
    /// Center of mass height (m): load transfer between the wheels under
    /// acceleration.
    pub com_height_m: f32,
    /// Wheel and motor rotor inertia at the wheel (kg*m^2): how fast a loose
    /// wheel spins up.
    pub wheel_inertia_kgm2: f32,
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
            viscous_xy_nspm: [p.viscous_xy_nspm; 2],
            viscous_w_nmsprad: p.viscous_w_nmsprad,
            efficiency_xy: p.efficiency_xy,
            efficiency_w: p.efficiency_w,
            efficiency_y_ratio: 1.0,
            wheel_torque_scale: [1.0; 4],
            static_friction_mult: 1.0,
            wheel_slip_rads_per_a: 0.0,
            slip_speed_x: 0.0,
            slip_speed_y: 0.0,
            slip_speed_wheel: [0.0; 4],
            enc_lag_k: [1.0, 1.0],
            enc_lag_t_s_per_mps: [0.0, 0.0],
            com_offset_m: [0.0, 0.0],
            vibration_force_n: 0.0,
            vibration_torque_nm: 0.0,
            vibration_hz: 22.0,
            vibration_q: 2.0,
            traction_mu: 0.0,
            traction_kinetic_ratio: 0.8,
            traction_soft: false,
            traction_mu_wheel: [1.0; 4],
            traction_spin_rads_per_nm: 0.0,
            com_height_m: 0.04,
            wheel_inertia_kgm2: 3e-5,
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
    /// Wheel contact positions, robot frame (m).
    wheel_pos: [Vector2f; 4],
    wheel_radius_m: f32,
    /// Wheels slipping on the floor, and their spin above the ground speed (rad/s).
    slipping: [bool; 4],
    spin_rads: [f32; 4],
    /// Last body acceleration (load transfer).
    last_accel: Vector2f,
    /// Body velocity the wheels follow (encoder lag state), local x and y.
    enc_vel: Vector2f,
}

impl DrivePlant {
    pub fn new(params: PlantParams) -> Result<Self, String> {
        let mut phys = RobotPhysicalParams::default();
        phys.mass_kg = params.mass_kg;
        phys.iz_kgm2 = params.iz_kgm2;
        phys.motor_torque_constant_nmpa = params.motor_torque_constant_nmpa;
        let model = RobotModel::new(phys).map_err(|e| format!("plant robot model: {e:?}"))?;
        // Positions from the wheel drive directions: the drive direction is the
        // position turned by +90 deg (wheel_mat in ateam_controls::robot_model).
        let (sa, ca) = libm::sincosf(phys.alpha_rad);
        let (sb, cb) = libm::sincosf(phys.beta_rad);
        let drive = [
            Vector2f::new(-ca, sa),
            Vector2f::new(-cb, -sb),
            Vector2f::new(cb, -sb),
            Vector2f::new(ca, sa),
        ];
        let wheel_pos = drive.map(|d| Vector2f::new(d.y, -d.x) * phys.l_m);
        Ok(Self {
            params,
            model,
            wheel_pos,
            wheel_radius_m: phys.r_m,
            slipping: [false; 4],
            spin_rads: [0.0; 4],
            last_accel: Vector2f::zeros(),
            enc_vel: Vector2f::zeros(),
        })
    }

    /// Wheels currently slipping on the floor.
    pub fn slipping(&self) -> [bool; 4] {
        self.slipping
    }

    /// Normal load per wheel (N) at body acceleration `a`, with load transfer
    /// from the center of mass height (least-norm distribution over the four
    /// contacts; never below 5 % of the static load).
    fn wheel_loads(&self, a: Vector2f) -> [f32; 4] {
        let p = &self.params;
        let sx: f32 = self.wheel_pos.iter().map(|q| q.x * q.x).sum();
        let sy: f32 = self.wheel_pos.iter().map(|q| q.y * q.y).sum();
        let n0 = p.mass_kg * 9.81 / 4.0;
        self.wheel_pos.map(|q| {
            (n0 - p.mass_kg * p.com_height_m * (a.x * q.x / sx + a.y * q.y / sy)).max(0.05 * n0)
        })
    }

    /// Wheel torques (N*m) that reach the floor from the motor torques, with
    /// the traction limit; steps the slip state over `dt`.
    fn traction(&mut self, motor_torque: Vector4f, dt: f32) -> Vector4f {
        let p = self.params;
        if p.traction_mu <= 0.0 {
            return motor_torque;
        }
        let loads = self.wheel_loads(self.last_accel);
        let r = self.wheel_radius_m;
        if p.traction_soft {
            return Vector4f::from_fn(|i, _| {
                let t_max = p.traction_mu * p.traction_mu_wheel[i] * loads[i] * r;
                let tau = motor_torque[i];
                let floor = t_max * libm::tanhf(tau / t_max);
                self.spin_rads[i] = (tau - floor) * p.traction_spin_rads_per_nm;
                self.slipping[i] = libm::fabsf(tau - floor) > 0.05 * libm::fabsf(tau);
                floor
            });
        }
        Vector4f::from_fn(|i, _| {
            let tau = motor_torque[i];
            let grip = p.traction_mu * p.traction_mu_wheel[i] * loads[i] * r;
            let kinetic = grip * p.traction_kinetic_ratio;
            if !self.slipping[i] {
                if libm::fabsf(tau) <= grip {
                    return tau;
                }
                self.slipping[i] = true;
                self.spin_rads[i] = 0.0;
            }
            let dir = if libm::fabsf(self.spin_rads[i]) > 1e-3 {
                libm::copysignf(1.0, self.spin_rads[i])
            } else {
                libm::copysignf(1.0, tau)
            };
            let floor = kinetic * dir;
            let spin = self.spin_rads[i] + (tau - floor) / p.wheel_inertia_kgm2 * dt;
            if spin * dir <= 0.0 && libm::fabsf(tau) <= kinetic {
                // spin stopped and the wheel can hold: grip again
                self.slipping[i] = false;
                self.spin_rads[i] = 0.0;
                return tau;
            }
            self.spin_rads[i] = spin;
            floor
        })
    }

    pub fn params(&self) -> &PlantParams {
        &self.params
    }

    /// Acceleration of a unit-variance drive vibration sample `v` (force x,
    /// force y, torque).
    pub fn vibration_accel(&self, v: [f32; 3]) -> Vector3f {
        let p = &self.params;
        Vector3f::new(
            v[0] * p.vibration_force_n / p.mass_kg,
            v[1] * p.vibration_force_n / p.mass_kg,
            v[2] * p.vibration_torque_nm / p.iz_kgm2,
        )
    }

    /// Wheel speeds (rad/s) at the local body velocity `vel_local`, including
    /// the speed slip and the slip from the wheel currents.
    pub fn wheel_speeds(&mut self, vel_local: &Vector3f, wheel_current_a: &Vector4f, dt: f32) -> Vector4f {
        let p = self.params;
        for i in 0..2 {
            let target = p.enc_lag_k[i] * vel_local[i];
            if p.enc_lag_t_s_per_mps[i] > 0.0 {
                let t_eff = p.enc_lag_t_s_per_mps[i] * libm::fabsf(vel_local[i]) + 1e-3;
                self.enc_vel[i] += (target - self.enc_vel[i]) * (dt / t_eff).min(1.0);
            } else {
                self.enc_vel[i] = target;
            }
        }
        let wheel_vel = Vector3f::new(self.enc_vel.x, self.enc_vel.y, vel_local.z);
        let p = &p;
        let speed = libm::hypotf(vel_local.x, vel_local.y);
        let slide = (speed / 0.05).min(1.0);
        let speed_slip = if speed > 1e-6 {
            let (c, s) = (vel_local.x / speed, vel_local.y / speed);
            p.slip_speed_x * c * c + p.slip_speed_y * s * s
        } else {
            0.0
        };
        let kinematic = self.model.transform_vel2wheel_local() * wheel_vel;
        Vector4f::from_fn(|i, _| {
            kinematic[i] * (1.0 + speed_slip + p.slip_speed_wheel[i])
                + wheel_current_a[i] * p.wheel_slip_rads_per_a * slide
                + self.spin_rads[i]
        })
    }

    /// Local body acceleration over a step of `dt` from the wheel currents at
    /// local velocity `vel_local`. Friction never reverses the motion within the
    /// step (it stops the body instead).
    pub fn accel_local(&mut self, vel_local: &Vector3f, wheel_current_a: &Vector4f, dt: f32) -> Vector3f {
        let p = &self.params;
        let torque =
            Vector4f::from_fn(|i, _| wheel_current_a[i] * p.motor_torque_constant_nmpa * p.wheel_torque_scale[i]);
        let torque = self.traction(torque, dt);
        let p = &self.params;
        let m = &self.model;
        let a = m.transform_wheel2accel_local() * torque;
        let a_xy = Vector2f::new(a.x, a.y);
        let a_n = a_xy.norm();
        let eff_xy = if a_n > 1e-9 {
            let s2 = (a.y / a_n) * (a.y / a_n);
            p.efficiency_xy * (1.0 + (p.efficiency_y_ratio - 1.0) * s2)
        } else {
            p.efficiency_xy
        };
        let f_drive = a_xy * (eff_xy * p.mass_kg);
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
            let viscous = Vector2f::new(p.viscous_xy_nspm[0] * v_xy.x, p.viscous_xy_nspm[1] * v_xy.y);
            let acc =
                (f_drive - dir * (p.coulomb_xy_n * m.friction_direction_factor(dir)) - viscous) / p.mass_kg;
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
            let acc = (t_drive - libm::copysignf(p.coulomb_w_nm, w) - p.viscous_w_nmsprad * w) / p.iz_kgm2;
            if (w + acc * dt) * w < 0.0 {
                -w / dt
            } else {
                acc
            }
        };
        self.last_accel = acc_xy;
        let p = &self.params;
        let [rx, ry] = p.com_offset_m;
        if rx == 0.0 && ry == 0.0 {
            return Vector3f::new(acc_xy.x, acc_xy.y, acc_w);
        }
        // The net force accelerates the center of mass and, acting at the
        // origin, turns the body about it; return the origin's acceleration.
        let f = acc_xy * p.mass_kg;
        let alpha = acc_w - (rx * f.y - ry * f.x) / p.iz_kgm2;
        let acc_o = acc_xy - Vector2f::new(-ry, rx) * alpha + Vector2f::new(rx, ry) * (w * w);
        Vector3f::new(acc_o.x, acc_o.y, alpha)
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
        let mut plant = DrivePlant::new(frictionless()).unwrap();
        let model = RobotModel::new(RobotPhysicalParams::default()).unwrap();
        let accel = Vector3f::new(1.0, -0.5, 3.0);
        let currents = model.torques_to_currents(model.transform_accel2wheel_local() * accel);
        let got = plant.accel_local(&Vector3f::new(0.5, 0.0, 1.0), &currents, 1e-3);
        assert!((got - accel).norm() < 1e-3, "{got:?}");
    }

    #[test]
    fn friction_stops_a_coasting_robot_without_reversing() {
        let mut plant = DrivePlant::new(PlantParams::host_sim()).unwrap();
        let mut v = Vector3f::new(0.2, -0.1, 2.0);
        for _ in 0..1000 {
            v += plant.accel_local(&v, &Vector4f::zeros(), 1e-3) * 1e-3;
        }
        assert!(v.norm() < 1e-6, "{v:?}");
    }

    #[test]
    fn traction_limit_breaks_grip_and_spins_the_wheel() {
        let mut p = frictionless();
        p.traction_mu = 0.5;
        let mut plant = DrivePlant::new(p).unwrap();
        // within grip: unchanged
        let small = plant.accel_local(&Vector3f::zeros(), &Vector4f::new(-0.5, -0.5, 0.5, 0.5), 1e-3);
        assert!(plant.slipping().iter().all(|s| !s));
        // a sideways command far past grip: the wheels break loose, the drive
        // force is capped and the encoders see the spin
        let big_i = Vector4f::new(-6.0, -6.0, 6.0, 6.0);
        let mut a = Vector3f::zeros();
        for _ in 0..20 {
            a = plant.accel_local(&Vector3f::zeros(), &big_i, 1e-3);
        }
        assert!(plant.slipping().iter().any(|s| *s));
        let ideal = DrivePlant::new(frictionless()).unwrap().model.transform_wheel2accel_local()
            * (big_i * p.motor_torque_constant_nmpa);
        assert!(a.xy().norm() < 0.6 * ideal.xy().norm(), "{a:?} vs {ideal:?}");
        assert!(small.xy().norm() > 0.0);
        let spin = plant.wheel_speeds(&Vector3f::zeros(), &Vector4f::zeros(), 1e-3);
        assert!(spin.iter().any(|w| w.abs() > 1.0), "{spin:?}");
    }

    #[test]
    fn stiction_holds_against_a_small_drive() {
        let mut plant = DrivePlant::new(PlantParams::host_sim()).unwrap();
        let a = plant.accel_local(&Vector3f::zeros(), &Vector4f::new(0.1, 0.1, -0.1, -0.1), 1e-3);
        assert_eq!(a, Vector3f::zeros());
    }
}
