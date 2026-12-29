//! Replays a recorded command stream through the simulated robot
//! ([`RobotCore`]) without yass or the software stack, and writes the extended
//! telemetry the simulated robot would have sent, for comparison with the
//! real robot's (`tools/bag_to_replay.py` prepares the inputs,
//! `tools/compare.py` scores the result).
//!
//! The harness plays the radio bridge (a `BasicControl` every bridge tick with
//! the newest host command and the newest unsent camera frame) and the camera
//! (the true pose sampled at a fixed rate); the robot body is integrated from
//! the drive's acceleration on an open floor.
//!
//! ```text
//! cargo run --release --example replay -- --config robot.yaml \
//!     --commands star.cmd.csv --out star.sim.csv [--init X,Y,TH] [--t-end S]
//!     [--bridge-hz 60] [--camera-hz 30] [--seed N]
//! ```
//!
//! `--config` is a yass `firmware:` block (`plant`, `motor`, `sensors`,
//! `controller_params`; the radio keys are ignored). The command CSV has a
//! header and the columns `t,mode,x,y,th,vx,vy,vw,lim_vel_lin,lim_vel_ang,
//! lim_acc_lin,lim_acc_ang`: time (s, robot clock) the host published the
//! command, the body control mode (`BodyControlMode`), the pose target, the
//! velocity target and the planner limits.

use ateam_common_packets::bindings::{
    BasicControl, BodyControlCommand, BodyControlMode, GlobalPositionCommand,
    GlobalVelocityCommand,
};
use ateam_common_packets::radio::DataPacket;
use ateam_controls::{z_rotation_mat, Vector3f};
use ateam_controls::controller::tracking::WHEEL_FF_CURRENT_LIMIT_A;
use ateam_yass_plugin::config::PluginConfig;
use ateam_controls::maneuvers::ActiveManeuver;
use ateam_controls::controller::MotorMode;
use ateam_yass_plugin::core::{BodyState, RobotCore, CONTROL_DT_US, DT};
use std::fs;
use std::io::{BufWriter, Write};
use std::path::PathBuf;

/// Host clock (vision capture timestamps, Unix epoch like the real bridge's)
/// minus the robot clock (time since boot). The estimator requires the host
/// clock to be ahead.
const HOST_CLOCK_OFFSET_US: u64 = 1_765_000_000_000_000;

#[derive(Clone, Copy, Debug)]
struct HostCommand {
    t_us: u64,
    mode: u8,
    pose: [f32; 3],
    vel: [f32; 3],
    /// Linear and angular velocity, linear and angular acceleration limits.
    limits: [f32; 4],
}

struct Args {
    config: Option<PathBuf>,
    commands: PathBuf,
    out: PathBuf,
    init: Option<[f32; 3]>,
    t_end: Option<f64>,
    bridge_hz: f64,
    camera_hz: f64,
    seed: u64,
}

fn parse_args() -> Args {
    let mut a = Args {
        config: None,
        commands: PathBuf::new(),
        out: PathBuf::from("replay.csv"),
        init: None,
        t_end: None,
        bridge_hz: 60.0,
        camera_hz: 30.0,
        seed: 0,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| panic!("{k} needs a value"));
        match k.as_str() {
            "--config" => a.config = Some(val().into()),
            "--commands" => a.commands = val().into(),
            "--out" => a.out = val().into(),
            "--init" => {
                let v: Vec<f32> = val().split(',').map(|s| s.parse().expect("--init X,Y,TH")).collect();
                a.init = Some([v[0], v[1], v[2]]);
            }
            "--t-end" => a.t_end = Some(val().parse().expect("--t-end")),
            "--bridge-hz" => a.bridge_hz = val().parse().expect("--bridge-hz"),
            "--camera-hz" => a.camera_hz = val().parse().expect("--camera-hz"),
            "--seed" => a.seed = val().parse().expect("--seed"),
            _ => panic!("unknown argument {k}"),
        }
    }
    assert!(!a.commands.as_os_str().is_empty(), "--commands is required");
    a
}

fn read_commands(path: &PathBuf) -> Vec<HostCommand> {
    let text = fs::read_to_string(path).unwrap_or_else(|e| panic!("{path:?}: {e}"));
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().expect("header").split(',').collect();
    let col = |n: &str| header.iter().position(|h| *h == n).unwrap_or_else(|| panic!("no column {n}"));
    let idx = [
        "t", "mode", "x", "y", "th", "vx", "vy", "vw", "lim_vel_lin", "lim_vel_ang", "lim_acc_lin",
        "lim_acc_ang",
    ]
    .map(col);
    lines
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let f: Vec<f64> = l.split(',').map(|s| s.parse().expect("number")).collect();
            let g = |i: usize| f[idx[i]] as f32;
            HostCommand {
                t_us: (f[idx[0]] * 1e6).round() as u64,
                mode: f[idx[1]] as u8,
                pose: [g(2), g(3), g(4)],
                vel: [g(5), g(6), g(7)],
                limits: [g(8), g(9), g(10), g(11)],
            }
        })
        .collect()
}

fn basic_control(cmd: Option<&HostCommand>) -> BasicControl {
    let mut c = BasicControl::default();
    c.set_wheel_vel_control_enabled(1);
    let Some(h) = cmd else {
        c.body_control_mode = BodyControlMode::BCM_OFF;
        return c;
    };
    c.body_control_mode = h.mode;
    let [lvl, lva, lal, laa] = h.limits;
    match h.mode {
        BodyControlMode::BCM_GLOBAL_POSITION => {
            c.cmd = BodyControlCommand {
                global_pos: GlobalPositionCommand {
                    global_x: h.pose[0],
                    global_y: h.pose[1],
                    global_theta: h.pose[2],
                    max_linear_vel: lvl,
                    max_angular_vel: lva,
                    max_linear_acc: lal,
                    max_angular_acc: laa,
                },
            }
        }
        BodyControlMode::BCM_GLOBAL_VELOCITY => {
            c.cmd = BodyControlCommand {
                global_vel: GlobalVelocityCommand {
                    global_xd: h.vel[0],
                    global_yd: h.vel[1],
                    global_omega: h.vel[2],
                    max_linear_acc: lal,
                    max_angular_acc: laa,
                },
            }
        }
        BodyControlMode::BCM_OFF | BodyControlMode::BCM_ESTOP_BRAKE => {}
        m => panic!("body control mode {m} is not supported by the replay"),
    }
    c
}

const COLUMNS: &str = "t,body_control_mode,true_x,true_y,true_th,true_vx,true_vy,true_vw,\
pos_est_0,pos_est_1,pos_est_2,vel_est_0,vel_est_1,vel_est_2,\
traj_pos_0,traj_pos_1,traj_pos_2,traj_vel_0,traj_vel_1,traj_vel_2,\
traj_accel_0,traj_accel_1,traj_accel_2,vel_u_0,vel_u_1,vel_u_2,accel_u_0,accel_u_1,accel_u_2,\
wheel_ff_current_ma_0,wheel_ff_current_ma_1,wheel_ff_current_ma_2,wheel_ff_current_ma_3,\
current_setpoint_ma_0,current_setpoint_ma_1,current_setpoint_ma_2,current_setpoint_ma_3,\
wheel_vel_rads_0,wheel_vel_rads_1,wheel_vel_rads_2,wheel_vel_rads_3,\
imu_gyro_w,imu_accel_xy_0,imu_accel_xy_1,vision_update,vision_old,vision_insert_age_us,\
vision_pos_0,vision_pos_1,vision_pos_2,ff_current_clamped,active_brake,motors_off";

fn main() {
    let args = parse_args();
    let config: PluginConfig = match &args.config {
        Some(p) => serde_yaml::from_str(&fs::read_to_string(p).unwrap_or_else(|e| panic!("{p:?}: {e}")))
            .unwrap_or_else(|e| panic!("{p:?}: {e}")),
        None => PluginConfig::default(),
    };
    let commands = read_commands(&args.commands);
    assert!(!commands.is_empty(), "no commands");

    let mut core = RobotCore::new(config.plant, config.motor, config.sensors, args.seed)
        .unwrap_or_else(|e| panic!("{e}"));
    for p in config.controller_parameters().unwrap_or_else(|e| panic!("{e}")) {
        core.apply_parameter(&p);
    }

    let init = args.init.unwrap_or(commands[0].pose);
    let mut pose = Vector3f::new(init[0], init[1], init[2]);
    let mut vel = Vector3f::zeros(); // field frame
    let mut accel_field = Vector3f::zeros();

    let t0 = commands[0].t_us;
    let t_end = args
        .t_end
        .map_or(commands.last().unwrap().t_us + 1_000_000, |s| (s * 1e6) as u64);
    let bridge_period = (1e6 / args.bridge_hz) as u64;
    let camera_period = (1e6 / args.camera_hz) as u64;

    let mut out = BufWriter::new(fs::File::create(&args.out).expect("create output"));
    writeln!(out, "{COLUMNS}").unwrap();

    let mut next_cmd = 0;
    let mut current: Option<&HostCommand> = None;
    let mut camera_frame: Option<(Vector3f, u64)> = None;
    let mut camera_sent = true;
    let mut t = t0;
    while t < t_end {
        while next_cmd < commands.len() && commands[next_cmd].t_us <= t {
            current = Some(&commands[next_cmd]);
            next_cmd += 1;
        }
        if (t - t0) % camera_period < CONTROL_DT_US {
            camera_frame = Some((pose, t));
            camera_sent = false;
        }
        if (t - t0) % bridge_period < CONTROL_DT_US {
            let mut c = basic_control(current);
            if let (Some((p, t_cap)), false) = (camera_frame, camera_sent) {
                c.set_vision_update(1);
                c.vision_position_update = [p.x, p.y, p.z];
                let t_cap = t_cap + HOST_CLOCK_OFFSET_US;
                c.vision_capture_us_lo = t_cap as u32;
                c.vision_capture_us_hi = (t_cap >> 32) as u32;
                camera_sent = true;
            }
            core.receive(t, DataPacket::BasicControl(c));
        }

        let to_local = z_rotation_mat(-pose.z);
        let body = BodyState {
            pose,
            vel_local: to_local * vel,
            accel_local: to_local * accel_field,
        };
        let (output, _) = core.step(t, &body);

        if core.extended_telemetry_due() {
            let e = core.extended_telemetry(t);
            let b = e.body_control_telemetry;
            let motors = [e.front_left_motor, e.back_left_motor, e.back_right_motor, e.front_right_motor];
            let mode = core.controller().last_command().body_control_mode;
            let mut row: Vec<String> = vec![format!("{:.6}", t as f64 * 1e-6), mode.to_string()];
            let mut push = |v: &[f32]| row.extend(v.iter().map(|x| format!("{x:.6}")));
            push(&[pose.x, pose.y, pose.z]);
            push(body.vel_local.as_slice());
            push(&b.pos_est);
            push(&b.vel_est);
            push(&b.traj_pos);
            push(&b.traj_vel);
            push(&b.traj_accel);
            push(&b.vel_u);
            push(&b.accel_u);
            push(output.wheel_ff_ma.as_slice());
            push(&motors.map(|m| m.current_telemetry.current_setpoint_ma as f32));
            push(&motors.map(|m| m.velocity_telemetry.wheel_vel_rads));
            push(&[b.imu_gyro_w, b.imu_accel_xy[0], b.imu_accel_xy[1]]);
            push(&[b.vision_update() as f32, b.vision_old() as f32, b.vision_insert_age_us as f32]);
            push(&b.vision_pos);
            let ff_clamped = output.wheel_ff_ma.iter().any(|i| i.abs() >= WHEEL_FF_CURRENT_LIMIT_A * 1000.0);
            push(&[
                ff_clamped as u8 as f32,
                matches!(
                    core.controller().maneuver,
                    ActiveManeuver::HoldBrake(_) | ActiveManeuver::BrakeToRest(_)
                ) as u8 as f32,
                (output.motor_mode == MotorMode::Off) as u8 as f32,
            ]);
            writeln!(out, "{}", row.join(",")).unwrap();
        }

        // Integrate the body about its origin (open floor, no collisions).
        accel_field = z_rotation_mat(pose.z) * output.accel_local;
        vel += accel_field * DT;
        pose += vel * DT;
        t += CONTROL_DT_US;
    }
    out.flush().unwrap();
    eprintln!(
        "replayed {:.1} s, {} commands -> {}",
        (t - t0) as f64 * 1e-6,
        next_cmd,
        args.out.display()
    );
}
