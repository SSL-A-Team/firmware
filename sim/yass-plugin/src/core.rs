//! One simulated robot's control board and drive, independent of the radio
//! transport and of yass: the firmware's body controller (`ateam_common`'s
//! `BodyController`, as the control task runs it), the wheel motor boards, the drive
//! plant, and the sensor and link imperfections of [`crate::sensors`]. The yass plugin ([`crate::robot`]) and the bag replay
//! (`examples/replay.rs`) both drive it.

use crate::motor::{MotorBoardParams, WheelMotorBoard};
use crate::plant::{DrivePlant, PlantParams};
use crate::sensors::{Resonator, Rng, SensorParams};
use ateam_common::control::{self, BodyController};
use ateam_common::{parameters, telemetry};
use ateam_common_packets::bindings::{
    BasicControl, BasicTelemetry, BodyControlExtendedTelemetry, CcmMotionControlType,
    ExtendedTelemetry, ParameterCommand, PowerTelemetry,
};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::controller::{ImuSample, MotorMode, WheelSetpoints};
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::{Vector2f, Vector3f, Vector4f};
use std::collections::VecDeque;

/// Control period (us).
pub const CONTROL_DT_US: u64 = 1000;
pub const DT: f32 = CONTROL_DT_US as f32 * 1e-6;
/// Telemetry period (ticks): 100 Hz, as on the control board.
pub const TELEMETRY_INTERVAL_TICKS: u32 = 10;

/// Simulated body state at the robot origin (the drive's rotation center).
#[derive(Clone, Copy, Debug, Default)]
pub struct BodyState {
    /// Field pose (m, m, rad).
    pub pose: Vector3f,
    /// Velocity in the robot frame (m/s, m/s, rad/s).
    pub vel_local: Vector3f,
    /// Acceleration in the robot frame, as the IMU measures it (m/s^2).
    pub accel_local: Vector3f,
}

/// Per-tick outputs.
#[derive(Clone, Copy, Debug)]
pub struct TickOutput {
    /// Motor mode sent to the motor boards.
    pub motor_mode: MotorMode,
    /// Wheel speed setpoints sent to the motor boards (rad/s).
    pub wheel_vel_cmd: Vector4f,
    /// Feed-forward currents sent to the motor boards (mA).
    pub wheel_ff_ma: Vector4f,
    /// Wheel speeds measured by the motor boards (rad/s).
    pub wheel_vel_meas: Vector4f,
    /// Motor currents (A).
    pub wheel_current: Vector4f,
    /// Acceleration of the robot origin, robot frame.
    pub accel_local: Vector3f,
}

/// A vision measurement waiting out its latency.
#[derive(Clone, Copy)]
struct DelayedVision {
    release_us: u64,
    sample: VisionSample,
}

pub struct RobotCore {
    controller: Box<BodyController>,
    body_telemetry: BodyControlExtendedTelemetry,
    motors: [WheelMotorBoard; 4],
    plant: DrivePlant,
    sensors: SensorParams,
    rng: Rng,
    /// Received packets with the time they reach the control task.
    rx_queue: VecDeque<(u64, DataPacket)>,
    /// Vision measurements waiting out their latency.
    vision_queue: VecDeque<DelayedVision>,
    /// The IMU task's accel X/Y low-pass filter outputs.
    accel_filtered: Vector2f,
    /// Drive vibration (force x, force y, torque).
    vibration: [Resonator; 3],
    /// The motors were driven last tick.
    motors_driven: bool,
    tick: u32,
}

impl RobotCore {
    pub fn new(
        plant: PlantParams,
        motor: MotorBoardParams,
        sensors: SensorParams,
        seed: u64,
    ) -> Result<Self, String> {
        let mut motors = core::array::from_fn(|_| WheelMotorBoard::new(motor));
        for m in &mut motors {
            m.motion_type = CcmMotionControlType::CCM_MCT_MOTOR_OFF;
        }
        Ok(Self {
            controller: Box::new(BodyController::new(DT)),
            body_telemetry: BodyControlExtendedTelemetry::default(),
            motors,
            plant: DrivePlant::new(plant)?,
            sensors,
            rng: Rng::new(sensors.seed.wrapping_add(seed)),
            rx_queue: VecDeque::new(),
            vision_queue: VecDeque::new(),
            accel_filtered: Vector2f::zeros(),
            vibration: [Resonator::new(plant.vibration_hz, plant.vibration_q, DT); 3],
            motors_driven: false,
            tick: 0,
        })
    }

    pub fn controller(&self) -> &BodyController {
        &self.controller
    }

    pub fn body_control_telemetry(&self) -> &BodyControlExtendedTelemetry {
        &self.body_telemetry
    }

    pub fn motors(&self) -> &[WheelMotorBoard; 4] {
        &self.motors
    }

    pub fn tick(&self) -> u32 {
        self.tick
    }

    /// A packet from the software arrived at robot time `t_us`.
    pub fn receive(&mut self, t_us: u64, packet: DataPacket) {
        let s = &self.sensors;
        let delay_ms = s.radio_latency_ms + self.rng.jitter(s.radio_jitter_ms);
        let at = t_us + (delay_ms.max(0.0) * 1000.0) as u64;
        // The radio keeps packet order.
        let at = self.rx_queue.back().map_or(at, |(last, _)| at.max(*last));
        self.rx_queue.push_back((at, packet));
    }

    /// Apply a parameter command now (bypassing the radio latency), as the
    /// control task does, returning the reply.
    pub fn apply_parameter(&mut self, param: &ParameterCommand) -> ParameterCommand {
        parameters::apply(&mut self.controller.ctx, param).unwrap_or_else(|nack| nack)
    }

    fn handle_control(&mut self, t_us: u64, cmd: BasicControl) {
        // The packet's vision measurement reaches the estimator with the sensor model's
        // drops, noise and latency instead of with the packet.
        let s = self.sensors;
        if let Some(mut sample) = control::vision_sample(&cmd)
            && self.rng.uniform() >= s.vision_drop_prob
        {
            sample.meas += Vector3f::new(
                self.rng.gauss(s.vision_noise_xy_m),
                self.rng.gauss(s.vision_noise_xy_m),
                self.rng.gauss(s.vision_noise_th_rad),
            );
            let delay_ms = s.vision_latency_ms + self.rng.jitter(s.vision_jitter_ms);
            let release_us = t_us + (delay_ms.max(0.0) * 1000.0) as u64;
            // Measurements arrive in capture order.
            let release_us =
                self.vision_queue.back().map_or(release_us, |v| release_us.max(v.release_us));
            self.vision_queue.push_back(DelayedVision { release_us, sample });
        }
        self.controller.receive(cmd);
    }

    /// The IMU accelerometer X/Y as the IMU task publishes it: sensor bias and noise,
    /// then (with `accel_lpf`) the IMU task's single-pole low-pass filter
    /// (`ateam_lib_crossarch::filter::IirFilter::from_cutoff`, which needs nightly), run
    /// at the control rate.
    fn imu_accel(&mut self, body: &BodyState) -> Vector2f {
        let s = self.sensors;
        let raw = Vector2f::new(
            body.accel_local.x + s.accel_bias_mps2[0] + self.rng.gauss(s.accel_noise_mps2),
            body.accel_local.y + s.accel_bias_mps2[1] + self.rng.gauss(s.accel_noise_mps2),
        );
        if !s.accel_lpf {
            return raw;
        }
        let a = core::f32::consts::TAU * self.controller.ctx.params.imu_accel_lpf_cutoff_hz * DT;
        let alpha = (a / (a + 1.0)).clamp(0.0, 1.0);
        self.accel_filtered += alpha * (raw - self.accel_filtered);
        self.accel_filtered
    }

    /// Run one control period at robot time `t_us` with the simulated body in
    /// `body`. Returns the tick outputs and the replies to parameter commands
    /// handled this tick.
    pub fn step(&mut self, t_us: u64, body: &BodyState) -> (TickOutput, Option<ParameterCommand>) {
        self.tick = self.tick.wrapping_add(1);

        // The control task handles one packet per tick.
        let mut param_reply = None;
        if self.rx_queue.front().is_some_and(|(at, _)| *at <= t_us) {
            match self.rx_queue.pop_front().unwrap().1 {
                DataPacket::BasicControl(cmd) => self.handle_control(t_us, cmd),
                DataPacket::ParameterCommand(p) => param_reply = Some(self.apply_parameter(&p)),
            }
        }
        // The newest vision measurement whose latency has passed.
        let mut vision = None;
        while self.vision_queue.front().is_some_and(|v| v.release_us <= t_us) {
            vision = self.vision_queue.pop_front().map(|v| v.sample);
        }

        // Sensors: motor board wheel speeds, IMU from the simulated body.
        let wheel_vel_meas = Vector4f::from_fn(|i, _| self.motors[i].wheel_vel_rads());
        let s = self.sensors;
        let gyro_w = body.vel_local.z + s.gyro_bias_radps + self.rng.gauss(s.gyro_noise_radps);
        let accel = self.imu_accel(body);

        // The simulated board has no hardware stop (`external_stop`).
        let (setpoints, error) =
            self.controller.tick(false, t_us, vision, wheel_vel_meas, ImuSample { accel, gyro_w });
        if let Some(e) = error {
            eprintln!("ateam_firmware: control update error: {}", e.as_str());
        }
        self.body_telemetry =
            self.controller.body_telemetry(vision.map_or(Vector3f::zeros(), |v| v.meas));
        let WheelSetpoints { mode: motor_mode, vel: wheel_vel_cmd, current } = setpoints;
        for m in &mut self.motors {
            m.motion_type = control::motion_type(motor_mode);
        }
        let wheel_ff_ma = current * 1000.0;
        self.motors_driven = motor_mode != MotorMode::Off;

        // Motor boards: encoders over the last period, then the new command.
        let prev_current = Vector4f::from_fn(|i, _| self.motors[i].current_a());
        let wheel_vel_true = self.plant.wheel_speeds(&body.vel_local, &prev_current, DT);
        for (i, m) in self.motors.iter_mut().enumerate() {
            m.step(wheel_vel_true[i] * DT, wheel_vel_true[i], wheel_vel_cmd[i], wheel_ff_ma[i] as i16);
        }
        let wheel_current = Vector4f::from_fn(|i, _| self.motors[i].current_a());
        let mut accel_local = self.plant.accel_local(&body.vel_local, &wheel_current, DT);
        if self.motors_driven {
            let v = [0, 1, 2].map(|i| self.vibration[i].next(&mut self.rng));
            accel_local += self.plant.vibration_accel(v);
        }

        (
            TickOutput {
                motor_mode,
                wheel_vel_cmd,
                wheel_ff_ma,
                wheel_vel_meas,
                wheel_current,
                accel_local,
            },
            param_reply,
        )
    }

    /// Periodic telemetry is due this tick (100 Hz).
    pub fn periodic_telemetry_due(&self) -> bool {
        self.tick % TELEMETRY_INTERVAL_TICKS == 0
    }

    /// Extended telemetry is due this tick: periodically, and on every tick a
    /// vision measurement was applied or rejected as too old.
    pub fn extended_telemetry_due(&self) -> bool {
        self.periodic_telemetry_due() || telemetry::vision_event(&self.body_telemetry)
    }

    pub fn basic_telemetry(&self, ball_sense: bool) -> BasicTelemetry {
        let cmd = self.controller.last_command();
        let (pos_est, vel_est) = telemetry::basic_estimate(&self.controller.ctx);
        let mut basic = BasicTelemetry {
            control_data_sequence_number: self.tick as u8,
            body_control_mode: cmd.body_control_mode,
            battery_percent: 100,
            kicker_charge_percent: 100,
            pos_est,
            vel_est,
            ..Default::default()
        };
        basic.set_breakbeam_ball_detected(ball_sense as u32);
        basic.set_kicker_available(1);
        basic.set_chipper_available(1);
        basic.set_controller_reset((cmd.reset_controller() != 0) as u32);
        basic
    }

    pub fn extended_telemetry(&self, t_us: u64) -> ExtendedTelemetry {
        let mut power_status = PowerTelemetry::default();
        power_status.set_power_ok(1);
        power_status.battery_info.set_battery_ok(1);
        power_status.battery_info.battery_pct = 100;
        ExtendedTelemetry {
            timestamp_us_lo: t_us as u32,
            timestamp_us_hi: (t_us >> 32) as u32,
            power_status,
            front_left_motor: self.motors[0].telemetry(),
            back_left_motor: self.motors[1].telemetry(),
            back_right_motor: self.motors[2].telemetry(),
            front_right_motor: self.motors[3].telemetry(),
            body_control_telemetry: self.body_telemetry,
            ..Default::default()
        }
    }
}
