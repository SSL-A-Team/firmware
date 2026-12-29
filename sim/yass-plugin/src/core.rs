//! One simulated robot's control board and drive, independent of the radio
//! transport and of yass: the control task's per-tick sequence around the body
//! controller (as in `control-board/src/tasks/control_task.rs`), the wheel motor
//! boards, the drive plant, and the sensor and link imperfections of
//! [`crate::sensors`]. The yass plugin ([`crate::robot`]) and the bag replay
//! (`examples/replay.rs`) both drive it.

use crate::motor::{MotorBoardParams, WheelMotorBoard};
use crate::plant::{DrivePlant, PlantParams};
use crate::sensors::{Resonator, Rng, SensorParams};
use ateam_common_packets::bindings::{
    BasicControl, BasicTelemetry, CcmMotionControlType, ExtendedTelemetry, ParameterCommand,
    PowerTelemetry,
};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::{Vector3f, Vector4f};
use ateam_controls::controller::active_brake::ActiveBrakeController;
use ateam_robot_motion::body_controller::BodyController;
use ateam_robot_motion::drive::{clamp_ff_current_ma, drive_mode, DriveMode};
use ateam_robot_motion::parameter_interface::ParameterInterface;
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
    pub drive: DriveMode,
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
    /// A controller reset was requested this tick.
    pub controller_reset: bool,
}

#[derive(Clone, Copy)]
struct VisionMeas {
    release_us: u64,
    pos: Vector3f,
    t_capture_us: u64,
}

pub struct RobotCore {
    controller: Box<BodyController>,
    active_brake: ActiveBrakeController,
    motors: [WheelMotorBoard; 4],
    plant: DrivePlant,
    sensors: SensorParams,
    rng: Rng,
    /// Received packets with the time they reach the control task.
    rx_queue: VecDeque<(u64, DataPacket)>,
    /// Vision measurements waiting out their latency.
    vision_queue: VecDeque<VisionMeas>,
    last_cmd: BasicControl,
    ticks_since_cmd: u32,
    accel_filtered: [f32; 2],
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
            // Motion is enabled by the first control packet.
            m.motion_type = CcmMotionControlType::CCM_MCT_MOTOR_OFF;
        }
        Ok(Self {
            controller: Box::new(BodyController::new(DT)),
            active_brake: ActiveBrakeController::default(),
            motors,
            plant: DrivePlant::new(plant)?,
            sensors,
            rng: Rng::new(sensors.seed.wrapping_add(seed)),
            rx_queue: VecDeque::new(),
            vision_queue: VecDeque::new(),
            last_cmd: BasicControl::default(),
            ticks_since_cmd: u32::MAX / 2,
            accel_filtered: [0.0; 2],
            vibration: [Resonator::new(plant.vibration_hz, plant.vibration_q, DT); 3],
            motors_driven: false,
            tick: 0,
        })
    }

    pub fn controller(&self) -> &BodyController {
        &self.controller
    }

    pub fn motors(&self) -> &[WheelMotorBoard; 4] {
        &self.motors
    }

    pub fn last_command(&self) -> &BasicControl {
        &self.last_cmd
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
        let reply = self.controller.apply_command(param);
        if reply.is_ok() {
            // parameters used outside the body controller
            let p = self.controller.controller.control_context.params;
            self.active_brake = ActiveBrakeController::new(
                p.brake_kp,
                p.brake_anti_jitter_rads,
                p.brake_max_current_a,
            );
        }
        reply.unwrap_or_else(|nack| nack)
    }

    fn set_motion_type(&mut self, t: CcmMotionControlType::Type) {
        for m in &mut self.motors {
            m.motion_type = t;
        }
    }

    fn handle_control(&mut self, t_us: u64, cmd: BasicControl) {
        if cmd.vision_update() != 0 {
            let s = self.sensors;
            if self.rng.uniform() >= s.vision_drop_prob {
                let v = cmd.vision_position_update;
                let pos = Vector3f::new(
                    v[0] + self.rng.gauss(s.vision_noise_xy_m),
                    v[1] + self.rng.gauss(s.vision_noise_xy_m),
                    v[2] + self.rng.gauss(s.vision_noise_th_rad),
                );
                let delay_ms = s.vision_latency_ms + self.rng.jitter(s.vision_jitter_ms);
                let release_us = t_us + (delay_ms.max(0.0) * 1000.0) as u64;
                // Measurements arrive in capture order.
                let release_us =
                    self.vision_queue.back().map_or(release_us, |v| release_us.max(v.release_us));
                self.vision_queue.push_back(VisionMeas {
                    release_us,
                    pos,
                    t_capture_us: (cmd.vision_capture_us_hi as u64) << 32
                        | cmd.vision_capture_us_lo as u64,
                });
            }
        }
        // Wheel current control is always on; the radio bit only selects
        // whether the wheel velocity loop runs too.
        self.set_motion_type(if cmd.wheel_vel_control_enabled() != 0 {
            CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT
        } else {
            CcmMotionControlType::CCM_MCT_CURRENT
        });
        self.last_cmd = cmd;
        self.ticks_since_cmd = 0;
    }

    /// Run one control period at robot time `t_us` with the simulated body in
    /// `body`. Returns the tick outputs and the replies to parameter commands
    /// handled this tick.
    pub fn step(&mut self, t_us: u64, body: &BodyState) -> (TickOutput, Option<ParameterCommand>) {
        self.tick = self.tick.wrapping_add(1);
        self.ticks_since_cmd = self.ticks_since_cmd.saturating_add(1);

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
            vision = self.vision_queue.pop_front();
        }

        // Sensors: motor board wheel speeds, IMU from the simulated body.
        let s = self.sensors;
        let wheel_vel_meas = Vector4f::from_fn(|i, _| self.motors[i].wheel_vel_rads());
        let gyro = body.vel_local.z + s.gyro_bias_radps + self.rng.gauss(s.gyro_noise_radps);
        let accel_raw = [
            body.accel_local.x + s.accel_bias_mps2[0] + self.rng.gauss(s.accel_noise_mps2),
            body.accel_local.y + s.accel_bias_mps2[1] + self.rng.gauss(s.accel_noise_mps2),
        ];
        if s.accel_lpf {
            let fc = self.controller.controller.control_context.params.imu_accel_lpf_cutoff_hz;
            let alpha = libm::expf(-core::f32::consts::TAU * fc * DT);
            for (f, a) in self.accel_filtered.iter_mut().zip(accel_raw) {
                *f = alpha * *f + (1.0 - alpha) * a;
            }
        } else {
            self.accel_filtered = accel_raw;
        }

        let controller_reset = self.last_cmd.reset_controller() != 0;
        if controller_reset {
            self.controller.reset();
        }
        if let Err(e) = self.controller.control_update(
            t_us,
            self.last_cmd,
            vision.map_or(Vector3f::zeros(), |v| v.pos),
            vision.map_or(0, |v| v.t_capture_us),
            vision.is_some(),
            wheel_vel_meas,
            gyro,
            self.accel_filtered[0],
            self.accel_filtered[1],
            false,
        ) {
            eprintln!("ateam_firmware: control update error: {}", e.as_str());
        }

        let timeout_ticks =
            (self.controller.controller.control_context.params.command_timeout_s / DT) as u32;
        let drive = drive_mode(
            &self.last_cmd,
            self.last_cmd.body_control_mode,
            self.ticks_since_cmd >= timeout_ticks,
            &self.controller,
        );
        let (wheel_current_cmd, wheel_vel_cmd) = match drive {
            DriveMode::Off => {
                self.active_brake.reset();
                (Vector4f::zeros(), Vector4f::zeros())
            }
            DriveMode::Brake => {
                self.set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                (self.active_brake.compute(wheel_vel_meas, DT), Vector4f::zeros())
            }
            DriveMode::Track => {
                self.active_brake.reset();
                (self.controller.get_wheel_currents(), self.controller.get_wheel_velocities())
            }
        };
        let (wheel_ff_ma, _) = clamp_ff_current_ma(wheel_current_cmd);
        self.motors_driven = drive != DriveMode::Off;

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
                drive,
                wheel_vel_cmd,
                wheel_ff_ma,
                wheel_vel_meas,
                wheel_current,
                accel_local,
                controller_reset,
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
        let debug = self.controller.get_control_debug_telem();
        self.periodic_telemetry_due() || debug.vision_update() != 0 || debug.vision_old() != 0
    }

    pub fn basic_telemetry(&self, ball_sense: bool, controller_reset: bool) -> BasicTelemetry {
        let ctx = &self.controller.controller.control_context;
        let state = ctx.state_estimate;
        let vel_local = ctx.state_estimate_vel_local;
        let q = |v: f32| (v * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16;
        let mut basic = BasicTelemetry {
            control_data_sequence_number: self.tick as u8,
            body_control_mode: self.last_cmd.body_control_mode,
            battery_percent: 100,
            kicker_charge_percent: 100,
            control_telem: self.controller.get_control_telem(),
            pos_est: [q(state[0]), q(state[1]), q(state[2])],
            vel_est: [q(vel_local.x), q(vel_local.y), q(vel_local.z)],
            ..Default::default()
        };
        basic.set_breakbeam_ball_detected(ball_sense as u32);
        basic.set_kicker_available(1);
        basic.set_chipper_available(1);
        basic.set_controller_reset(controller_reset as u32);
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
            body_control_telemetry: self.controller.get_control_debug_telem(),
            ..Default::default()
        }
    }
}
