//! One simulated robot in yass: its radio link to the software, the control
//! board and drive ([`RobotCore`]), and the conversion between yass's body
//! (moving about its center of mass) and the drive (moving about the robot
//! origin).

use crate::clock::SimClock;
use crate::config::PluginConfig;
use crate::core::{BodyState, RobotCore, TickOutput};
use crate::link::RadioLink;
use crate::log::RobotLog;
use ateam_common_packets::bindings::{DribblerCommand as RadioDribbler, KickRequest};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::{z_rotation_mat, Vector3f};
use std::time::Instant;
use yass_corelib::{
    DribblerCommand, KickCommand, MotionCommand, MotionCommandFrame, Robot, RobotCommand,
};

/// The kicker task disarms after 500 ms without a command (control ticks).
const KICKER_COMMAND_TIMEOUT_TICKS: u32 = (500_000 / crate::core::CONTROL_DT_US) as u32;

pub use crate::core::CONTROL_DT_US;

pub struct SimRobot {
    id: u8,
    link: RadioLink,
    core: RobotCore,
    sticky_dribbler: bool,
    chip_angle_rad: f32,
    com_offset: Vector3f,
    log: Option<RobotLog>,
    last_output: Option<TickOutput>,
}

impl SimRobot {
    pub fn new(config: &PluginConfig, id: u8, blue: bool) -> Result<Self, String> {
        let seed = id as u64 + if blue { 0 } else { 16 };
        let mut core = RobotCore::new(config.plant, config.motor, config.sensors, seed)?;
        for p in config.controller_parameters()? {
            core.apply_parameter(&p);
        }
        let mut link = RadioLink::new(config, id, blue).map_err(|e| {
            format!("cannot open radio on {}:{}: {e}", config.robot_ip(id), config.discovery_port)
        })?;
        link.set_uplink_delay(
            config.sensors.telemetry_latency_ms,
            config.sensors.telemetry_jitter_scale,
            config.sensors.seed.wrapping_add(seed),
        );
        let log = match &config.log_dir {
            Some(dir) => Some(
                RobotLog::new(dir, id, blue).map_err(|e| format!("cannot open log in {dir:?}: {e}"))?,
            ),
            None => None,
        };
        Ok(Self {
            id,
            link,
            core,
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

    pub fn core(&self) -> &RobotCore {
        &self.core
    }

    pub fn last_output(&self) -> Option<&TickOutput> {
        self.last_output.as_ref()
    }

    /// Run one control period for this robot on the simulated clock `clock`;
    /// `now` is the wall clock for the radio link.
    pub fn frame(&mut self, bot: &Robot, clock: &SimClock, now: Instant) -> RobotCommand {
        let t_us = clock.now_us();
        for mut packet in self.link.poll(now) {
            // Vision capture timestamps arrive on the wall clock; move them to
            // the simulated host clock the robot clock is related to.
            if let DataPacket::BasicControl(c) = &mut packet {
                if c.vision_update() != 0 {
                    let wall = (c.vision_capture_us_hi as u64) << 32 | c.vision_capture_us_lo as u64;
                    let host = clock.wall_to_host_us(wall);
                    c.vision_capture_us_lo = host as u32;
                    c.vision_capture_us_hi = (host >> 32) as u32;
                }
            }
            self.core.receive(t_us, packet);
        }

        // yass reports the center of mass motion; the drive moves the origin.
        let to_local = z_rotation_mat(-bot.pose.theta);
        let w = bot.velocity.theta;
        let r = self.com_offset;
        let vel_local = to_local * Vector3f::new(bot.velocity.x, bot.velocity.y, w)
            - Vector3f::new(-w * r.y, w * r.x, 0.0);
        let accel_local =
            to_local * Vector3f::new(bot.acceleration.x, bot.acceleration.y, bot.acceleration.theta);
        let body = BodyState {
            pose: Vector3f::new(bot.pose.x, bot.pose.y, bot.pose.theta),
            vel_local,
            accel_local,
        };

        let (output, param_reply) = self.core.step(t_us, &body);
        if let Some(reply) = param_reply {
            self.link.send_parameter_response(&reply, now);
        }
        // Center of mass acceleration for the origin acceleration.
        let a = output.accel_local;
        let alpha = a.z;
        let accel_com =
            a + Vector3f::new(-alpha * r.y - w * w * r.x, alpha * r.x - w * w * r.y, 0.0);

        if let Some(log) = self.log.as_mut() {
            log.record(t_us, &body, &self.core, &output);
        }
        self.last_output = Some(output);

        if self.core.periodic_telemetry_due() {
            self.link
                .send_basic_telemetry(&self.core.basic_telemetry(bot.ball_sense), now);
        }
        if self.core.extended_telemetry_due() {
            self.link.send_extended_telemetry(&self.core.extended_telemetry(t_us), now);
        }

        self.link.flush(now);

        let mut command = RobotCommand { id: self.id, active: true, ..Default::default() };
        command.motion_command =
            MotionCommand::Acceleration { x: accel_com.x, y: accel_com.y, theta: accel_com.z };
        command.motion_command_frame = MotionCommandFrame::Local;
        // The kicker task applies each command's kick and dribbler requests, and disarms
        // when commands stop (`control-board/src/tasks/kicker_task.rs`).
        let commanded = self
            .core
            .controller()
            .ticks_since_command()
            .is_some_and(|t| t <= KICKER_COMMAND_TIMEOUT_TICKS);
        if commanded {
            command.kick_command = self.kick_command(bot.ball_sense);
            command.dribbler_command = self.dribbler_command();
        }
        command
    }

    fn kick_command(&self, ball_sense: bool) -> KickCommand {
        let c = self.core.controller().last_command();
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
        let c = self.core.controller().last_command();
        if c.dribbler_mode == RadioDribbler::DC_DISABLE || c.dribbler_setpoint == 0.0 {
            DribblerCommand::Off
        } else if self.sticky_dribbler {
            DribblerCommand::Sticky
        } else {
            DribblerCommand::Rotation { speed: c.dribbler_setpoint }
        }
    }
}
