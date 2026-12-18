//! Wheel motor board emulation (`motor-controller/bin/wheel-torque`), the
//! stages after the control board (S12-S13): encoder speed estimate, the wheel
//! velocity P loop plus the feed-forward current, the current clamp and an
//! ideal current loop limited by the bus voltage. One instance per wheel, stepped once per 1 ms motor loop.

use ateam_common_packets::bindings::{CcmMotionControlType, CcmTelemetry};
use core::f32::consts::PI;
use serde::Deserialize;

/// Constants compiled into the wheel firmware (`wheel-torque/main.h`,
/// `motor_config.h`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(default)]
pub struct MotorBoardParams {
    /// Encoder counts per wheel revolution.
    pub encoder_counts: f32,
    /// Encoder speed low-pass cutoff (Hz).
    pub encoder_lpf_hz: f32,
    /// Velocity loop gain (A per rad/s).
    pub vel_kp_a_per_rads: f32,
    /// Velocity loop anti-jitter threshold (rad/s): the correction is scaled
    /// linearly to zero inside it.
    pub vel_anti_jitter_rads: f32,
    /// Total current command clamp (A).
    pub current_limit_a: f32,
    /// Bus (battery) voltage (V).
    pub bus_voltage_v: f32,
    /// Drive loop resistance (ohm).
    pub resistance_ohm: f32,
    /// Back-EMF constant (V per rad/s).
    pub ke_v_per_rads: f32,
}

impl Default for MotorBoardParams {
    fn default() -> Self {
        Self {
            encoder_counts: 4000.0,
            encoder_lpf_hz: 100.0,
            // WHEEL_VEL_KP_MA_PER_RADS: 1.100 A/(rad/s) scaled by (m r^2 / Km) ours / reference.
            // WHEEL_VEL_KP_MA_PER_RADS (wheel-torque main.h)
            vel_kp_a_per_rads: 0.300,
            // WHEEL_VEL_ANTI_JITTER_RADS
            vel_anti_jitter_rads: 1.57,
            // MAX_CURR_WHEEL_TURNING (= MAX_CURR_WHEEL_BOOST): 95 % of the 7 A peak.
            current_limit_a: 6.65,
            bus_voltage_v: 24.0,
            // MOTOR_R_LOOP_MOHM.
            resistance_ohm: 0.864,
            // MOTOR_KE_MV_PER_DRAD_Q8 (858 / 256 mV per 0.1 rad/s).
            ke_v_per_rads: 858.0 / 256.0 * 1e-2,
        }
    }
}

/// One wheel's motor board.
#[derive(Debug, Clone)]
pub struct WheelMotorBoard {
    params: MotorBoardParams,
    /// Velocity loop plus FF current, or FF current only.
    pub motion_type: CcmMotionControlType::Type,
    /// Wheel angle travelled since the last encoder read, below one count (rad).
    encoder_residual_rad: f32,
    encoder_alpha: f32,
    /// Filtered encoder speed (rad/s), reported to the control board.
    wheel_vel_rads: f32,
    vel_setpoint_rads: f32,
    /// Total current command after the limits (mA, as the firmware's int16).
    current_setpoint_ma: i16,
    /// Current flowing in the motor (A): the command, limited by the bus voltage.
    current_a: f32,
    /// The last command hit the current clamp.
    current_limited: bool,
}

impl WheelMotorBoard {
    pub fn new(params: MotorBoardParams) -> Self {
        Self {
            params,
            motion_type: CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT,
            encoder_residual_rad: 0.0,
            // iir_filter_alpha_from_cutoff_hz: exp(-2 pi f_c Ts), Ts = 1 ms.
            encoder_alpha: libm::expf(-2.0 * PI * params.encoder_lpf_hz * 1e-3),
            wheel_vel_rads: 0.0,
            vel_setpoint_rads: 0.0,
            current_setpoint_ma: 0,
            current_a: 0.0,
            current_limited: false,
        }
    }

    /// Filtered encoder wheel speed (rad/s), as reported to the control board.
    pub fn wheel_vel_rads(&self) -> f32 {
        self.wheel_vel_rads
    }

    /// Motor current (A).
    pub fn current_a(&self) -> f32 {
        self.current_a
    }

    /// Total current command after the limits (mA).
    pub fn current_setpoint_ma(&self) -> i16 {
        self.current_setpoint_ma
    }

    /// The last current command hit the clamp.
    pub fn torque_limited(&self) -> bool {
        self.current_limited
    }

    /// One 1 ms motor loop. `wheel_angle_delta_rad` is the wheel rotation since
    /// the previous loop, `wheel_vel_true_rads` the wheel speed now (back-EMF).
    /// `vel_setpoint_rads` and `ff_current_ma` are the control board command.
    pub fn step(
        &mut self,
        wheel_angle_delta_rad: f32,
        wheel_vel_true_rads: f32,
        vel_setpoint_rads: f32,
        ff_current_ma: i16,
    ) {
        let p = &self.params;
        const DT: f32 = 1e-3;

        // update_wheel_vel_est: whole encoder counts over the loop, low-passed.
        let rad_per_count = 2.0 * PI / p.encoder_counts;
        let travelled = self.encoder_residual_rad + wheel_angle_delta_rad;
        let counts = libm::truncf(travelled / rad_per_count);
        self.encoder_residual_rad = travelled - counts * rad_per_count;
        let enc_vel = counts * rad_per_count / DT;
        self.wheel_vel_rads =
            self.encoder_alpha * self.wheel_vel_rads + (1.0 - self.encoder_alpha) * enc_vel;

        self.vel_setpoint_rads = vel_setpoint_rads;
        let command_ma = match self.motion_type {
            CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT => {
                // P-only pid_calculate_err_resp_only with anti-jitter.
                let err = vel_setpoint_rads - self.wheel_vel_rads;
                let mut correction = p.vel_kp_a_per_rads * 1000.0 * err;
                let abs_err = libm::fabsf(err);
                if abs_err < p.vel_anti_jitter_rads {
                    correction *= abs_err / p.vel_anti_jitter_rads;
                }
                ff_current_ma as f32 + correction
            }
            CcmMotionControlType::CCM_MCT_CURRENT => ff_current_ma as f32,
            _ => 0.0,
        };
        let limit_ma = p.current_limit_a * 1000.0;
        // clamp_motion_current (int16 truncation), then apply_current_limits
        // (the stall boost and turning limits are equal).
        let applied_ma = command_ma.clamp(-limit_ma, limit_ma) as i16;
        self.current_limited = command_ma.abs() > limit_ma;
        self.current_setpoint_ma = applied_ma;
        let i_a = applied_ma as f32 * 1e-3;

        // Current loop: ideal tracking within the bus voltage.
        let bemf_v = p.ke_v_per_rads * wheel_vel_true_rads;
        let i_max = (p.bus_voltage_v - bemf_v) / p.resistance_ohm;
        let i_min = (-p.bus_voltage_v - bemf_v) / p.resistance_ohm;
        self.current_a = i_a.clamp(i_min, i_max);
    }

    /// Motor board telemetry as the control board receives it.
    pub fn telemetry(&self) -> CcmTelemetry {
        let mut t = CcmTelemetry {
            motion_control_type: self.motion_type,
            ..Default::default()
        };
        t.set_torque_limited(self.torque_limited() as u16);
        t.velocity_telemetry.vel_setpoint_rads = self.vel_setpoint_rads;
        t.velocity_telemetry.wheel_vel_rads = self.wheel_vel_rads;
        t.current_telemetry.current_setpoint_ma = self.current_setpoint_ma;
        t.current_telemetry.bus_voltage_mv = (self.params.bus_voltage_v * 1000.0) as u16;
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_loop_scales_inside_anti_jitter_band() {
        let p = MotorBoardParams::default();
        let mut m = WheelMotorBoard::new(p);
        // At rest, setpoint half the anti-jitter threshold: correction scaled by 1/2.
        let sp = 0.5 * p.vel_anti_jitter_rads;
        m.step(0.0, 0.0, sp, 100);
        let expected = 100.0 + p.vel_kp_a_per_rads * 1000.0 * sp * 0.5;
        assert!((m.current_setpoint_ma() as f32 - expected).abs() <= 1.0);
    }

    #[test]
    fn current_only_mode_ignores_speed_setpoint_and_clamps() {
        let mut m = WheelMotorBoard::new(MotorBoardParams::default());
        m.motion_type = CcmMotionControlType::CCM_MCT_CURRENT;
        m.step(0.0, 0.0, 50.0, 9000);
        assert_eq!(m.current_setpoint_ma(), 6650);
    }

    #[test]
    fn encoder_quantizes_and_filters() {
        let mut m = WheelMotorBoard::new(MotorBoardParams::default());
        // 10 rad/s for 200 ms: the filtered speed settles to 10 rad/s within one count/ms.
        for _ in 0..200 {
            m.step(10.0 * 1e-3, 10.0, 0.0, 0);
        }
        let count_rads = 2.0 * PI / 4000.0 / 1e-3;
        assert!((m.wheel_vel_rads() - 10.0).abs() < count_rads);
    }
}
