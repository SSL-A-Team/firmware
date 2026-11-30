//! One simulated robot: its radio link, the control task's per-tick sequence
//! around the body controller (as in `control-board/src/tasks/control_task.rs`),
//! the wheel motor boards, and the drive plant that turns the motor currents
//! into the acceleration commanded to yass.

use crate::config::PluginConfig;
use crate::link::RadioLink;
use crate::log::RobotLog;
use crate::motor::WheelMotorBoard;
use crate::plant::DrivePlant;
use ateam_common_packets::bindings::{
    BasicControl, BasicTelemetry, CcmMotionControlType, DribblerCommand as RadioDribbler,
    ExtendedTelemetry, KickRequest, PowerTelemetry,
};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::{z_rotation_mat, Vector3f, Vector4f};
use ateam_robot_motion::active_brake::ActiveBrakeController;
use ateam_robot_motion::body_controller::BodyController;
use ateam_robot_motion::drive::{clamp_ff_current_ma, drive_mode, DriveMode, COMMAND_TIMEOUT_S};
use ateam_robot_motion::parameter_interface::ParameterInterface;
use std::collections::VecDeque;
use std::time::Instant;
use yass_corelib::{
    DribblerCommand, KickCommand, MotionCommand, MotionCommandFrame, Robot, RobotCommand,
};

/// Control period (us); yass frames must match it.
pub const CONTROL_DT_US: u64 = 1000;
const DT: f32 = CONTROL_DT_US as f32 * 1e-6;
/// Ticks without a control packet before the motors are locked out.
const COMMAND_TIMEOUT_TICKS: u32 = (COMMAND_TIMEOUT_S / DT) as u32;
/// Telemetry period (ticks): 100 Hz, as on the control board.
const TELEMETRY_INTERVAL_TICKS: u32 = 10;

/// Per-tick outputs, for logging and tests.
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
    /// Center of mass acceleration commanded to yass (local frame).
    pub accel_local: Vector3f,
}

pub struct SimRobot {
    id: u8,
    link: RadioLink,
    controller: Box<BodyController>,
    active_brake: ActiveBrakeController,
    motors: [WheelMotorBoard; 4],
    plant: DrivePlant,
    /// Received packets; the control task handles one per tick.
    rx_queue: VecDeque<DataPacket>,
    last_cmd: BasicControl,
    ticks_since_cmd: u32,
    last_vision_pos: Vector3f,
    last_vision_t_capture_us: u64,
    vision_update: bool,
    tick: u32,
    sticky_dribbler: bool,
    chip_angle_rad: f32,
    com_offset: Vector3f,
    log: Option<RobotLog>,
    last_output: Option<TickOutput>,
}

impl SimRobot {
    pub fn new(config: &PluginConfig, id: u8, blue: bool) -> Result<Self, String> {
        let mut controller = Box::new(BodyController::new(DT));
        controller
            .control_context
            .set_vision_min_latency_us((config.vision_min_latency_ms.max(0.0) * 1000.0) as u64);
        let mut motors = core::array::from_fn(|_| WheelMotorBoard::new(config.motor));
        for m in &mut motors {
            // Motion is enabled by the first control packet.
            m.motion_type = CcmMotionControlType::CCM_MCT_MOTOR_OFF;
        }
        let link = RadioLink::new(config, id, blue).map_err(|e| {
            format!("cannot open radio on {}:{}: {e}", config.robot_ip(id), config.discovery_port)
        })?;
        let log = match &config.log_dir {
            Some(dir) => Some(
                RobotLog::new(dir, id, blue).map_err(|e| format!("cannot open log in {dir:?}: {e}"))?,
            ),
            None => None,
        };
        Ok(Self {
            id,
            link,
            controller,
            active_brake: ActiveBrakeController::new(),
            motors,
            plant: DrivePlant::new(config.plant)?,
            rx_queue: VecDeque::new(),
            last_cmd: BasicControl::default(),
            ticks_since_cmd: COMMAND_TIMEOUT_TICKS,
            last_vision_pos: Vector3f::zeros(),
            last_vision_t_capture_us: 0,
            vision_update: false,
            tick: 0,
            sticky_dribbler: config.sticky_dribbler,
            chip_angle_rad: config.chip_angle_deg.to_radians(),
            com_offset: Vector3f::new(config.com_offset_m[0], config.com_offset_m[1], 0.0),
            log,
            last_output: None,
        })
    }

    pub fn link(&self) -> &RadioLink {
        &self.link
    }

    pub fn controller(&self) -> &BodyController {
        &self.controller
    }

    pub fn last_output(&self) -> Option<&TickOutput> {
        self.last_output.as_ref()
    }

    fn set_motion_type(&mut self, t: CcmMotionControlType::Type) {
        for m in &mut self.motors {
            m.motion_type = t;
        }
    }

    fn handle_packet(&mut self, packet: DataPacket) {
        match packet {
            DataPacket::BasicControl(cmd) => {
                self.last_vision_pos = Vector3f::from(cmd.vision_position_update);
                self.last_vision_t_capture_us =
                    (cmd.vision_capture_us_hi as u64) << 32 | cmd.vision_capture_us_lo as u64;
                self.vision_update = cmd.vision_update() != 0;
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
            DataPacket::ParameterCommand(param) => {
                let reply = self.controller.apply_command(&param).unwrap_or_else(|nack| nack);
                self.link.send_parameter_response(&reply);
            }
        }
    }

    /// Run one control period for this robot. `t_us` is the robot clock.
    pub fn frame(&mut self, bot: &Robot, t_us: u64, now: Instant) -> RobotCommand {
        self.tick = self.tick.wrapping_add(1);
        self.ticks_since_cmd = self.ticks_since_cmd.saturating_add(1);

        self.rx_queue.extend(self.link.poll(now));
        if let Some(packet) = self.rx_queue.pop_front() {
            self.handle_packet(packet);
        }

        // Sensors: motor board wheel speeds, IMU from the simulated body.
        let wheel_vel_meas = Vector4f::from_fn(|i, _| self.motors[i].wheel_vel_rads());
        // yass reports the center of mass velocity; the drive moves the origin.
        let to_local = z_rotation_mat(-bot.pose.theta);
        let w = bot.velocity.theta;
        let r = self.com_offset;
        let vel_local = to_local * Vector3f::new(bot.velocity.x, bot.velocity.y, w)
            - Vector3f::new(-w * r.y, w * r.x, 0.0);
        let accel_local =
            to_local * Vector3f::new(bot.acceleration.x, bot.acceleration.y, bot.acceleration.theta);

        let reset = self.last_cmd.reset_controller() != 0;
        if reset {
            self.controller.reset();
        }
        if let Err(e) = self.controller.control_update(
            t_us,
            self.last_cmd,
            self.last_vision_pos,
            self.last_vision_t_capture_us,
            self.vision_update,
            wheel_vel_meas,
            bot.velocity.theta,
            accel_local.x,
            accel_local.y,
            false,
        ) {
            eprintln!("ateam_firmware: robot {}: control update error: {}", self.id, e.as_str());
        }
        self.vision_update = false;

        let drive = drive_mode(
            &self.last_cmd,
            self.ticks_since_cmd >= COMMAND_TIMEOUT_TICKS,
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

        // Motor boards: encoders over the last period, then the new command.
        let prev_current = Vector4f::from_fn(|i, _| self.motors[i].current_a());
        let wheel_vel_true = self.plant.wheel_speeds(&vel_local, &prev_current);
        for (i, m) in self.motors.iter_mut().enumerate() {
            m.step(wheel_vel_true[i] * DT, wheel_vel_true[i], wheel_vel_cmd[i], wheel_ff_ma[i] as i16);
        }
        let wheel_current = Vector4f::from_fn(|i, _| self.motors[i].current_a());
        let accel_cmd = self.plant.accel_local(&vel_local, &wheel_current, DT);
        // Center of mass acceleration for that origin acceleration.
        let alpha = accel_cmd.z;
        let accel_com = accel_cmd
            + Vector3f::new(-alpha * r.y - w * w * r.x, alpha * r.x - w * w * r.y, 0.0);

        let output = TickOutput {
            drive,
            wheel_vel_cmd,
            wheel_ff_ma,
            wheel_vel_meas,
            wheel_current,
            accel_local: accel_com,
        };
        if let Some(log) = self.log.as_mut() {
            log.record(t_us, self.tick, bot, &self.last_cmd, &self.controller, &output, &self.motors);
        }
        self.last_output = Some(output);

        self.send_telemetry(t_us, bot.ball_sense, reset);

        let mut command = RobotCommand { id: self.id, active: true, ..Default::default() };
        command.motion_command =
            MotionCommand::Acceleration { x: accel_com.x, y: accel_com.y, theta: accel_com.z };
        command.motion_command_frame = MotionCommandFrame::Local;
        if drive != DriveMode::Off {
            command.kick_command = self.kick_command(bot.ball_sense);
            command.dribbler_command = self.dribbler_command();
        }
        command
    }

    fn kick_command(&self, ball_sense: bool) -> KickCommand {
        let c = &self.last_cmd;
        let angle = match c.kick_request {
            KickRequest::KR_KICK_NOW => 0.0,
            KickRequest::KR_KICK_TOUCH | KickRequest::KR_KICK_CAPTURED if ball_sense => 0.0,
            KickRequest::KR_CHIP_NOW => self.chip_angle_rad,
            KickRequest::KR_CHIP_TOUCH | KickRequest::KR_CHIP_CAPTURED if ball_sense => {
                self.chip_angle_rad
            }
            _ => return KickCommand::default(),
        };
        KickCommand { speed: c.kick_vel.max(0.0), angle }
    }

    fn dribbler_command(&self) -> DribblerCommand {
        let c = &self.last_cmd;
        if c.dribbler_mode == RadioDribbler::DC_DISABLE || c.dribbler_setpoint == 0.0 {
            DribblerCommand::Off
        } else if self.sticky_dribbler {
            DribblerCommand::Sticky
        } else {
            DribblerCommand::Rotation { speed: c.dribbler_setpoint }
        }
    }

    fn send_telemetry(&self, t_us: u64, ball_sense: bool, controller_reset: bool) {
        let debug = self.controller.get_control_debug_telem();
        let vision_event = debug.vision_update() != 0 || debug.vision_old() != 0;
        let periodic = self.tick % TELEMETRY_INTERVAL_TICKS == 0;
        if periodic {
            let ctx = &self.controller.control_context;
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
            self.link.send_basic_telemetry(&basic);
        }
        if periodic || vision_event {
            let mut power_status = PowerTelemetry::default();
            power_status.set_power_ok(1);
            power_status.battery_info.set_battery_ok(1);
            power_status.battery_info.battery_pct = 100;
            let extended = ExtendedTelemetry {
                timestamp_us_lo: t_us as u32,
                timestamp_us_hi: (t_us >> 32) as u32,
                power_status,
                front_left_motor: self.motors[0].telemetry(),
                back_left_motor: self.motors[1].telemetry(),
                back_right_motor: self.motors[2].telemetry(),
                front_right_motor: self.motors[3].telemetry(),
                body_control_telemetry: debug,
                ..Default::default()
            };
            self.link.send_extended_telemetry(&extended);
        }
    }
}
