//! One simulated robot: its radio link, the firmware's body motion, sensor
//! emulation from the simulator state, and actuation back to the simulator.

use crate::config::PluginConfig;
use crate::link::RadioLink;
use ateam_common_packets::bindings::{
    BasicControl, BasicTelemetry, DribblerCommand as RadioDribbler,
    ExtendedTelemetry, KickRequest,
};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::body_control::{SensorInput, WheelMode};
use ateam_controls::robot_model::RobotModel;
use ateam_controls::state_estimation::VisionSample;
use ateam_controls::{z_rotation_mat, Vector3f, Vector4f};
use ateam_robot_motion::RobotMotion;
use std::time::Instant;
use yass_corelib::{
    DribblerCommand, KickCommand, MotionCommand, MotionCommandFrame, Robot, RobotCommand,
};

/// Control period (us); yass frames must match it.
pub const CONTROL_DT_US: u64 = 1000;
/// Ticks without a control packet before the motors are locked out (the
/// control board's TICKS_WITHOUT_PACKET_STOP).
const COMMAND_TIMEOUT_TICKS: u32 = 500;
/// Telemetry period (ticks): 100 Hz, as on the control board.
const TELEMETRY_INTERVAL_TICKS: u32 = 10;

pub struct SimRobot {
    id: u8,
    link: RadioLink,
    motion: Box<RobotMotion>,
    model: RobotModel,
    last_cmd: BasicControl,
    ticks_since_cmd: u32,
    pending_vision: Option<VisionSample>,
    prev_vel_local: Vector3f,
    tick: u32,
    sticky_dribbler: bool,
    chip_angle_rad: f32,
}

impl SimRobot {
    pub fn new(config: &PluginConfig, id: u8, blue: bool) -> std::io::Result<Self> {
        let mut motion = Box::new(RobotMotion::new(CONTROL_DT_US as f32 * 1e-6));
        motion
            .context
            .set_vision_min_latency_us((config.vision_min_latency_ms.max(0.0) * 1000.0) as u64);
        let mut params = motion.context.params();
        params.wheel_slip_comp = config.wheel_slip_comp;
        if motion.context.set_params(params).is_err() {
            eprintln!("ateam_firmware: robot {id}: invalid wheel_slip_comp, keeping the default");
        }
        let model = *motion.context.robot_model();
        Ok(Self {
            id,
            link: RadioLink::new(config, id, blue)?,
            motion,
            model,
            last_cmd: BasicControl::default(),
            ticks_since_cmd: COMMAND_TIMEOUT_TICKS,
            pending_vision: None,
            prev_vel_local: Vector3f::zeros(),
            tick: 0,
            sticky_dribbler: config.sticky_dribbler,
            chip_angle_rad: config.chip_angle_deg.to_radians(),
        })
    }

    pub fn link(&self) -> &RadioLink {
        &self.link
    }

    pub fn motion(&self) -> &RobotMotion {
        &self.motion
    }

    /// Run one control period for this robot. `t_us` is the robot clock.
    pub fn frame(&mut self, bot: &Robot, t_us: u64, now: Instant) -> RobotCommand {
        self.tick = self.tick.wrapping_add(1);
        self.ticks_since_cmd = self.ticks_since_cmd.saturating_add(1);

        for packet in self.link.poll(now) {
            match packet {
                DataPacket::BasicControl(cmd) => {
                    if cmd.vision_update() != 0 {
                        self.pending_vision = Some(VisionSample {
                            meas: Vector3f::from(cmd.vision_position_update),
                            t_capture_host_us: (cmd.vision_capture_us_hi as u64) << 32
                                | cmd.vision_capture_us_lo as u64,
                        });
                    }
                    self.last_cmd = cmd;
                    self.ticks_since_cmd = 0;
                }
                DataPacket::ParameterCommand(param) => {
                    let reply = self.motion.apply_parameter(&param).unwrap_or_else(|nack| nack);
                    self.link.send_parameter_response(&reply);
                }
            }
        }

        let reset = self.last_cmd.reset_controller() != 0;
        if reset {
            self.motion.reset();
        }

        // Sensors from the simulated body: ideal encoders and IMU.
        let to_local = z_rotation_mat(-bot.pose.theta);
        let vel_local = to_local * Vector3f::new(bot.velocity.x, bot.velocity.y, bot.velocity.theta);
        let accel_local = (vel_local - self.prev_vel_local) / (CONTROL_DT_US as f32 * 1e-6);
        self.prev_vel_local = vel_local;
        let sensors = SensorInput {
            t_us,
            vision: self.pending_vision.take(),
            wheel_vel: self.model.transform_vel2wheel_local() * vel_local,
            wheel_current_applied: Vector4f::zeros(),
            imu_gyro_w: bot.velocity.theta,
            imu_accel_x: accel_local.x,
            imu_accel_y: accel_local.y,
        };

        let mut out = self.motion.tick(&self.last_cmd, &sensors);
        if let Some(e) = out.error {
            eprintln!("ateam_firmware: robot {}: control update error: {}", self.id, e);
        }
        let hard_stop = reset || self.ticks_since_cmd >= COMMAND_TIMEOUT_TICKS;
        if hard_stop {
            out.mode = WheelMode::Off;
        }

        self.send_telemetry(t_us, bot.ball_sense, reset);

        let mut command = RobotCommand { id: self.id, active: true, ..Default::default() };
        // Ideal drive: the body follows the commanded wheel speeds. The brake and
        // a motors-off robot both stop (the simulated body has no wheel friction).
        let local_vel = match out.mode {
            WheelMode::Drive => self.model.wheel_to_local_vel(&out.vel),
            WheelMode::Brake | WheelMode::Off => Vector3f::zeros(),
        };
        command.motion_command =
            MotionCommand::Velocity { x: local_vel.x, y: local_vel.y, theta: local_vel.z };
        command.motion_command_frame = MotionCommandFrame::Local;
        if !hard_stop {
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
        let debug = self.motion.debug_telemetry();
        let vision_event = debug.vision_update() != 0 || debug.vision_old() != 0;
        if self.tick % TELEMETRY_INTERVAL_TICKS == 0 {
            let ctx = &self.motion.context;
            let state = ctx.state_estimate();
            let vel_local = ctx.state_estimate_vel_local();
            let q = |v: f32| (v * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16;
            let mut basic = BasicTelemetry {
                control_data_sequence_number: self.tick as u8,
                body_control_mode: self.last_cmd.body_control_mode,
                battery_percent: 100,
                kicker_charge_percent: 100,
                pos_est: [q(state.x), q(state.y), q(state.z)],
                vel_est: [q(vel_local.x), q(vel_local.y), q(vel_local.z)],
                ..Default::default()
            };
            basic.set_breakbeam_ball_detected(ball_sense as u32);
            basic.set_kicker_available(1);
            basic.set_chipper_available(1);
            basic.set_controller_reset(controller_reset as u32);
            self.link.send_basic_telemetry(&basic);
        }
        if vision_event || self.tick % TELEMETRY_INTERVAL_TICKS == 0 {
            let mut power_status = ateam_common_packets::bindings::PowerTelemetry::default();
            power_status.set_power_ok(1);
            power_status.battery_info.set_battery_ok(1);
            power_status.battery_info.battery_pct = 100;
            let extended = ExtendedTelemetry {
                timestamp_us_lo: t_us as u32,
                timestamp_us_hi: (t_us >> 32) as u32,
                power_status,
                body_control_telemetry: debug,
                ..Default::default()
            };
            self.link.send_extended_telemetry(&extended);
        }
    }
}
