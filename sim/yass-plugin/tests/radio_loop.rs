//! End-to-end without yass: a fake radio bridge speaks the robot radio
//! protocol to the plugin over loopback (multicast hello, unicast control and
//! telemetry) while the plugin's acceleration commands are integrated like
//! yass does, in real time.

use ateam_common_packets::bindings::{
    BasicControl, BodyControlMode, CommandCode, GlobalPositionCommand, HelloRequest,
    HelloResponse, ParameterCommand, ParameterCommandCode, ParameterName, RadioHeader,
};
use ateam_yass_plugin::AteamFirmware;
use ateam_yass_plugin::config::PluginConfig;
use ateam_yass_plugin::link::encode;
use socket2::{Domain, Protocol, Socket, Type};
use std::mem::size_of;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use yass_corelib::{MotionCommand, MotionCommandFrame, RobotCommand, SimulationState, TeamColor};

const PORT: u16 = 42269;
const GROUP: Ipv4Addr = Ipv4Addr::new(224, 4, 20, 69);
const ROBOT_ID: u8 = 3;
const ROBOT_IP: Ipv4Addr = Ipv4Addr::new(127, 0, 0, 23);
const HEADER_LEN: usize = size_of::<RadioHeader>();

struct FakeBridge {
    discovery: UdpSocket,
    data: UdpSocket,
    robot: Option<SocketAddrV4>,
    basic_telemetry: usize,
    extended_telemetry: usize,
    param_reply: Option<ParameterCommand>,
}

impl FakeBridge {
    fn new() -> Self {
        let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        s.set_reuse_address(true).unwrap();
        s.bind(&SocketAddrV4::new(GROUP, PORT).into()).unwrap();
        s.join_multicast_v4(&GROUP, &Ipv4Addr::LOCALHOST).unwrap();
        s.set_nonblocking(true).unwrap();
        let data = UdpSocket::bind("127.0.0.1:0").unwrap();
        data.set_nonblocking(true).unwrap();
        Self {
            discovery: s.into(),
            data,
            robot: None,
            basic_telemetry: 0,
            extended_telemetry: 0,
            param_reply: None,
        }
    }

    fn poll(&mut self) {
        let mut buf = [0u8; 1024];
        while let Ok((len, src)) = self.discovery.recv_from(&mut buf) {
            if len == HEADER_LEN + size_of::<HelloRequest>() && buf[4] == CommandCode::CC_HELLO_REQ {
                // SAFETY: length checked; plain C struct.
                let hello: HelloRequest =
                    unsafe { std::ptr::read_unaligned(buf[HEADER_LEN..].as_ptr() as *const _) };
                assert_eq!(hello.robot_id, ROBOT_ID);
                let std::net::SocketAddr::V4(src) = src else { panic!() };
                let robot = SocketAddrV4::new(*src.ip(), PORT);
                let resp = HelloResponse {
                    ipv4: Ipv4Addr::LOCALHOST.octets(),
                    port: self.data.local_addr().unwrap().port(),
                };
                self.data.send_to(&encode(CommandCode::CC_HELLO_RESP, &resp, true), robot).unwrap();
                self.robot = Some(robot);
            }
        }
        while let Ok((len, _)) = self.data.recv_from(&mut buf) {
            match buf[4] {
                CommandCode::CC_TELEMETRY => self.basic_telemetry += 1,
                CommandCode::CC_CONTROL_DEBUG_TELEMETRY => self.extended_telemetry += 1,
                CommandCode::CC_ROBOT_PARAMETER_COMMAND => {
                    assert_eq!(len, HEADER_LEN + size_of::<ParameterCommand>());
                    // SAFETY: length checked; plain C struct.
                    self.param_reply =
                        Some(unsafe { std::ptr::read_unaligned(buf[HEADER_LEN..].as_ptr() as *const _) });
                }
                _ => {}
            }
        }
    }

    fn send<T: Copy>(&self, command_code: CommandCode::Type, payload: &T) {
        if let Some(robot) = self.robot {
            self.data.send_to(&encode(command_code, payload, true), robot).unwrap();
        }
    }
}

#[test]
fn position_command_over_radio_drives_simulated_robot() {
    let config = PluginConfig {
        robot_ips: vec![Ipv4Addr::UNSPECIFIED; ROBOT_ID as usize]
            .into_iter()
            .chain([ROBOT_IP])
            .collect(),
        discovery_port: PORT,
        hello_period_ms: 50,
        // The test's vision is 5 ms old.
        controller_params: [("VISION_TIMING".to_string(), vec![0.005, 0.13])].into(),
        // A point mass: no center of mass offset.
        com_offset_m: [0.0, 0.0],
        ..Default::default()
    };
    let mut plugin = AteamFirmware::new(TeamColor::Blue, config);
    let mut bridge = FakeBridge::new();

    let mut state = SimulationState::default();
    let bot = &mut state.blue_robots[ROBOT_ID as usize];
    bot.id = ROBOT_ID;
    bot.present = true;
    bot.pose.x = 0.1;
    bot.pose.y = -0.2;
    bot.pose.theta = 0.3;

    let target = (0.5_f32, 0.1_f32, 1.0_f32);
    let mut history: Vec<(f32, f32, f32, u64)> = Vec::new();
    let start = Instant::now();
    let dt = 1e-3_f32;
    for k in 0..4500u32 {
        let frame_start = start + Duration::from_micros(k as u64 * 1000);
        while Instant::now() < frame_start {
            std::hint::spin_loop();
        }
        bridge.poll();

        // Bridge: control at ~60 Hz with vision 5 ms old; position target after 1 s.
        if k % 16 == 0 && bridge.robot.is_some() {
            let mut cmd = BasicControl::default();
            if let Some(&(x, y, th, t_capture)) = history.iter().rev().nth(5) {
                cmd.set_vision_update(1);
                cmd.vision_position_update = [x, y, th];
                cmd.vision_capture_us_lo = t_capture as u32;
                cmd.vision_capture_us_hi = (t_capture >> 32) as u32;
            }
            cmd.set_wheel_vel_control_enabled(1);
            if k >= 1000 {
                cmd.body_control_mode = BodyControlMode::BCM_GLOBAL_POSITION;
                cmd.cmd.global_pos = GlobalPositionCommand {
                    global_x: target.0,
                    global_y: target.1,
                    global_theta: target.2,
                    max_linear_vel: 0.0,
                    max_angular_vel: 0.0,
                    max_linear_acc: 0.0,
                    max_angular_acc: 0.0,
                };
            }
            bridge.send(CommandCode::CC_CONTROL, &cmd);
        }
        if k == 500 {
            let read = ParameterCommand {
                command_code: ParameterCommandCode::PCC_READ,
                parameter_name: ParameterName::VISION_TIMING,
                ..Default::default()
            };
            bridge.send(CommandCode::CC_ROBOT_PARAMETER_COMMAND, &read);
        }

        let mut commands = [RobotCommand::default(); 16];
        plugin.run(&state, 1000, &mut commands);

        // yass: integrate the local acceleration command.
        let bot = &mut state.blue_robots[ROBOT_ID as usize];
        let c = commands[ROBOT_ID as usize];
        assert!(c.active);
        let (MotionCommand::Acceleration { x, y, theta }, MotionCommandFrame::Local) =
            (c.motion_command, c.motion_command_frame)
        else {
            panic!("expected a local acceleration command");
        };
        let (s, co) = bot.pose.theta.sin_cos();
        bot.acceleration.x = co * x - s * y;
        bot.acceleration.y = s * x + co * y;
        bot.acceleration.theta = theta;
        bot.velocity.x += bot.acceleration.x * dt;
        bot.velocity.y += bot.acceleration.y * dt;
        bot.velocity.theta += bot.acceleration.theta * dt;
        bot.pose.x += bot.velocity.x * dt;
        bot.pose.y += bot.velocity.y * dt;
        bot.pose.theta += bot.velocity.theta * dt;
        let now_us = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_micros() as u64;
        history.push((bot.pose.x, bot.pose.y, bot.pose.theta, now_us));
    }

    let robot = plugin.robot(ROBOT_ID).expect("robot created");
    assert!(robot.link().connected(), "radio link connected");
    assert!(robot.core().controller().ctx.state_estimator.vision_active(), "vision active");
    assert!(bridge.basic_telemetry > 300, "basic telemetry: {}", bridge.basic_telemetry);
    assert!(bridge.extended_telemetry > 300, "extended telemetry: {}", bridge.extended_telemetry);
    let reply = bridge.param_reply.expect("parameter reply");
    assert_eq!(reply.command_code, ParameterCommandCode::PCC_ACK);
    // The startup controller_params were applied. SAFETY: VISION_TIMING replies carry a vec2.
    assert_eq!(unsafe { reply.data.vec2_f32 }, [0.005, 0.13]);

    let bot = &state.blue_robots[ROBOT_ID as usize];
    let err = ((bot.pose.x - target.0).powi(2) + (bot.pose.y - target.1).powi(2)).sqrt();
    assert!(err < 0.01, "position error {err} m (pose {:?})", (bot.pose.x, bot.pose.y, bot.pose.theta));
    assert!((bot.pose.theta - target.2).abs() < 0.02, "heading {}", bot.pose.theta);
}
