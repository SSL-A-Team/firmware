//! Scenario runner: drives the plugin inside `yass_headless` over the robot
//! radio protocol and reports how well the body controller tracks.
//!
//! It writes a yass config that loads this plugin (one blue robot) and the
//! standard vision plugin, starts `yass_headless`, and acts as the software's
//! radio bridge: it answers the robot's discovery hello, forwards yass vision
//! with an emulated camera pipeline latency, and sends `GlobalPosition`
//! commands at 100 Hz. The scenarios match the host controller simulation's
//! stage runs (hold, 180 deg turn, 0.5 m forward, 0.5 m sideways, diagonal
//! with a 90 deg turn). Each scenario runs in a fresh yass process, so it
//! starts from rest with full wheel motor I2T budgets like the host
//! simulation's runs. The plugin's 1 kHz log is cut into the scenario window
//! and scored; the plugin also writes controller stage captures for
//! `controls/analysis/hf_stage_check.py`.
//!
//! ```shell
//! cargo build --release
//! cargo run --release --example scenarios -- --yass-dir ~/workspace/yass/target/release
//! ```
//!
//! Options: `--yass-dir DIR` (yass_headless and libyass_standard_plugins.so),
//! `--plugin PATH` (default: this crate's release build), `--out DIR`
//! (default `target/scenarios`), `--vision-latency-ms MS` (default 56),
//! `--plant nominal|host` (simulated drive and floor: the controller's own
//! model, or the host simulation's heavier plant; default nominal),
//! `--vision-noise MM MRAD` (Gaussian vision noise std, default 0 0),
//! `--compare DIR` (host simulation stage CSVs to score alongside).

use ateam_common_packets::bindings::{
    BasicControl, BodyControlMode, CommandCode, ExtendedTelemetry, GlobalPositionCommand,
    HelloRequest, HelloResponse, RadioHeader,
};
use ateam_yass_plugin::link::encode;
use ateam_yass_plugin::plant::PlantParams;
use prost::Message;
use socket2::{Domain, Protocol, Socket, Type};
use std::collections::VecDeque;
use std::f32::consts::PI;
use std::fs;
use std::mem::size_of;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};
use yass_league_protos::SslWrapperPacket;

const DISCOVERY_GROUP: Ipv4Addr = Ipv4Addr::new(224, 4, 20, 69);
const DISCOVERY_PORT: u16 = 42169;
const ROBOT_IP: Ipv4Addr = Ipv4Addr::new(127, 0, 0, 42);
const VISION_GROUP: Ipv4Addr = Ipv4Addr::new(224, 5, 23, 2);
const VISION_PORT: u16 = 10106;
const CONTROL_PORT: u16 = 10399;
const HEADER_LEN: usize = size_of::<RadioHeader>();
const COMMAND_PERIOD: Duration = Duration::from_millis(10);
/// Hold the start pose before the scenario (vision seeding, settling).
const WARMUP: Duration = Duration::from_secs(3);

struct Args {
    yass_dir: PathBuf,
    plugin: PathBuf,
    out: PathBuf,
    vision_latency_ms: f32,
    /// Vision noise std (m, rad).
    vision_noise: (f32, f32),
    plant: PlantParams,
    compare: Option<PathBuf>,
}

fn parse_args() -> Args {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut args = Args {
        yass_dir: std::env::var_os("HOME")
            .map(|h| PathBuf::from(h).join("workspace/yass/target/release"))
            .unwrap_or_default(),
        plugin: manifest.join("target/release/libateam_yass_plugin.so"),
        out: manifest.join("target/scenarios"),
        vision_latency_ms: 56.0,
        vision_noise: (0.0, 0.0),
        plant: PlantParams::default(),
        compare: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| panic!("{a} needs a value"));
        match a.as_str() {
            "--yass-dir" => args.yass_dir = val().into(),
            "--plugin" => args.plugin = val().into(),
            "--out" => args.out = val().into(),
            "--vision-latency-ms" => args.vision_latency_ms = val().parse().expect("latency"),
            "--vision-noise" => {
                let mm: f32 = val().parse().expect("noise mm");
                let mrad: f32 = it.next().expect("--vision-noise MM MRAD").parse().expect("noise mrad");
                args.vision_noise = (mm * 1e-3, mrad * 1e-3);
            }
            "--plant" => {
                args.plant = match val().as_str() {
                    "nominal" => PlantParams::default(),
                    "host" => PlantParams::host_sim(),
                    p => panic!("unknown plant {p} (nominal, host)"),
                }
            }
            "--compare" => args.compare = Some(val().into()),
            _ => panic!("unknown argument {a}"),
        }
    }
    args
}

fn write_config(args: &Args, log_dir: &Path) -> PathBuf {
    let p = &args.plant;
    let config = format!(
        r#"blue_team:
  robot_count: 1
  robot_props:
    mass: 2.7
  firmware:
    lib: {plugin}
    name: ateam_firmware
    discovery_port: {DISCOVERY_PORT}
    robot_ips: [{ROBOT_IP}]
    controller_params:
      VISION_TIMING: [{latency_s}, 0.13]
    log_dir: {log_dir}
    plant:
      mass_kg: {mass}
      iz_kgm2: {iz}
      motor_torque_constant_nmpa: {kt}
      coulomb_xy_n: {cxy}
      coulomb_w_nm: {cw}
      efficiency_xy: {exy}
      efficiency_w: {ew}
      static_friction_mult: {stat}
      wheel_slip_rads_per_a: {slip}
yellow_team:
  robot_count: 0
control:
  ip: 127.0.0.1
  port: {CONTROL_PORT}
vision_plugins:
- lib: {vision}
  name: league_proto_vision
  address: {VISION_GROUP}
  port: {VISION_PORT}
  detection_rate_hz: 60
"#,
        plugin = args.plugin.display(),
        latency_s = args.vision_latency_ms * 1e-3,
        log_dir = log_dir.display(),
        vision = args.yass_dir.join("libyass_standard_plugins.so").display(),
        mass = p.mass_kg,
        iz = p.iz_kgm2,
        kt = p.motor_torque_constant_nmpa,
        cxy = p.coulomb_xy_n,
        cw = p.coulomb_w_nm,
        exy = p.efficiency_xy,
        ew = p.efficiency_w,
        stat = p.static_friction_mult,
        slip = p.wheel_slip_rads_per_a,
    );
    let path = log_dir.join("yass.yaml");
    fs::write(&path, config).expect("write yass config");
    path
}

/// Pose sample from vision: (x, y, theta, capture time us since the epoch).
type VisionSample = (f32, f32, f32, u64);

/// The software side: radio bridge plus vision receiver.
struct Bridge {
    discovery: UdpSocket,
    data: UdpSocket,
    vision: UdpSocket,
    robot: Option<SocketAddrV4>,
    /// Vision samples waiting out the emulated pipeline latency.
    vision_queue: VecDeque<(Instant, VisionSample)>,
    vision_latency: Duration,
    /// Newest vision sample past the latency, and whether it was forwarded.
    latest_vision: Option<(VisionSample, bool)>,
    vision_noise: (f32, f32),
    rng: u64,
    /// Robot clock of the newest extended telemetry.
    robot_t_us: u64,
    extended_telemetry: usize,
    last_command: Option<Instant>,
}

impl Bridge {
    fn new(vision_latency_ms: f32, vision_noise: (f32, f32)) -> Self {
        let s = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        s.set_reuse_address(true).unwrap();
        s.bind(&SocketAddrV4::new(DISCOVERY_GROUP, DISCOVERY_PORT).into()).unwrap();
        s.join_multicast_v4(&DISCOVERY_GROUP, &Ipv4Addr::LOCALHOST).unwrap();
        s.set_nonblocking(true).unwrap();
        let data = UdpSocket::bind("127.0.0.1:0").unwrap();
        data.set_nonblocking(true).unwrap();
        // yass sends vision on the default multicast interface.
        let vision = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP)).unwrap();
        vision.set_reuse_address(true).unwrap();
        vision.bind(&SocketAddrV4::new(VISION_GROUP, VISION_PORT).into()).unwrap();
        vision.join_multicast_v4(&VISION_GROUP, &Ipv4Addr::UNSPECIFIED).unwrap();
        vision.set_nonblocking(true).unwrap();
        let vision: UdpSocket = vision.into();
        Self {
            discovery: s.into(),
            data,
            vision,
            robot: None,
            vision_queue: VecDeque::new(),
            vision_latency: Duration::from_secs_f32(vision_latency_ms.max(0.0) * 1e-3),
            latest_vision: None,
            vision_noise,
            rng: 0x9e37_79b9_7f4a_7c15,
            robot_t_us: 0,
            extended_telemetry: 0,
            last_command: None,
        }
    }

    /// Standard normal sample (Box-Muller on a xorshift generator).
    fn gauss(&mut self) -> f32 {
        let mut uniform = || {
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 7;
            self.rng ^= self.rng << 17;
            ((self.rng >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (u1, u2) = (uniform(), uniform());
        ((-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()) as f32
    }

    fn poll(&mut self) {
        let mut buf = [0u8; 4096];
        while let Ok((len, src)) = self.discovery.recv_from(&mut buf) {
            if len == HEADER_LEN + size_of::<HelloRequest>() && buf[4] == CommandCode::CC_HELLO_REQ {
                let std::net::SocketAddr::V4(src) = src else { continue };
                let robot = SocketAddrV4::new(*src.ip(), DISCOVERY_PORT);
                let resp = HelloResponse {
                    ipv4: Ipv4Addr::LOCALHOST.octets(),
                    port: self.data.local_addr().unwrap().port(),
                };
                let _ = self.data.send_to(&encode(CommandCode::CC_HELLO_RESP, &resp, true), robot);
                if self.robot.is_none() {
                    println!("robot connected from {robot}");
                }
                self.robot = Some(robot);
            }
        }
        while let Ok((len, _)) = self.data.recv_from(&mut buf) {
            if buf[4] == CommandCode::CC_CONTROL_DEBUG_TELEMETRY
                && len == HEADER_LEN + size_of::<ExtendedTelemetry>()
            {
                // SAFETY: length checked; plain C struct.
                let t: ExtendedTelemetry =
                    unsafe { std::ptr::read_unaligned(buf[HEADER_LEN..].as_ptr() as *const _) };
                self.robot_t_us = (t.timestamp_us_hi as u64) << 32 | t.timestamp_us_lo as u64;
                self.extended_telemetry += 1;
            }
        }
        let now = Instant::now();
        while let Ok(len) = self.vision.recv(&mut buf) {
            let Ok(packet) = SslWrapperPacket::decode(&buf[..len]) else { continue };
            let Some(det) = packet.detection else { continue };
            if let Some(r) = det.robots_blue.iter().find(|r| r.robot_id == Some(0)).cloned() {
                let (n_pos, n_th) = self.vision_noise;
                let sample = (
                    r.x * 1e-3 + n_pos * self.gauss(),
                    r.y * 1e-3 + n_pos * self.gauss(),
                    wrap(r.orientation.unwrap_or(0.0) + n_th * self.gauss()),
                    (det.t_capture * 1e6) as u64,
                );
                self.vision_queue.push_back((now, sample));
            }
        }
        while let Some(&(rx, sample)) = self.vision_queue.front() {
            if now.duration_since(rx) < self.vision_latency {
                break;
            }
            self.vision_queue.pop_front();
            self.latest_vision = Some((sample, false));
        }
    }

    /// Send a position command (at most every COMMAND_PERIOD) with the newest
    /// unsent vision sample.
    fn command(&mut self, target: [f32; 3]) {
        let now = Instant::now();
        if self.last_command.is_some_and(|t| now.duration_since(t) < COMMAND_PERIOD) {
            return;
        }
        let Some(robot) = self.robot else { return };
        self.last_command = Some(now);
        let mut cmd = BasicControl::default();
        cmd.set_wheel_vel_control_enabled(1);
        if let Some((sample, sent)) = self.latest_vision.as_mut() {
            if !*sent {
                *sent = true;
                cmd.set_vision_update(1);
                cmd.vision_position_update = [sample.0, sample.1, sample.2];
                cmd.vision_capture_us_lo = sample.3 as u32;
                cmd.vision_capture_us_hi = (sample.3 >> 32) as u32;
            }
        }
        cmd.body_control_mode = BodyControlMode::BCM_GLOBAL_POSITION;
        cmd.cmd.global_pos = GlobalPositionCommand {
            global_x: target[0],
            global_y: target[1],
            global_theta: target[2],
            max_linear_vel: 0.0,
            max_angular_vel: 0.0,
            max_linear_acc: 0.0,
            max_angular_acc: 0.0,
        };
        let _ = self.data.send_to(&encode(CommandCode::CC_CONTROL, &cmd, true), robot);
    }

    fn run_for(&mut self, dur: Duration, target: Option<[f32; 3]>) {
        let end = Instant::now() + dur;
        while Instant::now() < end {
            self.poll();
            if let Some(t) = target {
                self.command(t);
            }
            std::thread::sleep(Duration::from_micros(500));
        }
    }
}

struct Scenario {
    name: &'static str,
    /// Target relative to the start pose (start-pose frame).
    offset: [f32; 3],
    dur_s: f32,
}

const SCENARIOS: [Scenario; 5] = [
    Scenario { name: "steady_state", offset: [0.0, 0.0, 0.0], dur_s: 2.0 },
    Scenario { name: "theta_180", offset: [0.0, 0.0, PI], dur_s: 2.0 },
    Scenario { name: "x_forward", offset: [0.5, 0.0, 0.0], dur_s: 2.0 },
    Scenario { name: "y_sideways", offset: [0.0, 0.5, 0.0], dur_s: 2.0 },
    Scenario { name: "xy_rotation", offset: [0.4, 0.4, PI / 2.0], dur_s: 2.5 },
];

fn wrap(a: f32) -> f32 {
    libm::remainderf(a, 2.0 * PI)
}

/// One scenario's samples: t (s from the command), target, reference and true
/// pose, motor currents.
#[derive(Default)]
struct Trace {
    t: Vec<f32>,
    tgt: Vec<[f32; 3]>,
    reference: Vec<[f32; 3]>,
    pose: Vec<[f32; 3]>,
    current: Vec<[f32; 4]>,
    torque_limited: Vec<bool>,
}

struct Metrics {
    settle_s: f32,
    final_err_mm: f32,
    final_err_deg: f32,
    max_lag_mm: f32,
    track_rms_mm: f32,
    head_rms_deg: f32,
    path_dev_mm: f32,
    i_max: f32,
    /// Fraction of the run any wheel motor was torque (I2T) limited.
    torque_limited: f32,
}

/// The host controller simulation's metrics: settled once within 10 mm and
/// 2 deg of the target for the rest of the run; tracking error is reference vs
/// true pose; path deviation from the start-target line.
fn score(tr: &Trace) -> Metrics {
    let n = tr.t.len();
    let (mut settle, mut se_xy, mut se_w, mut max_lag, mut path_dev, mut i_max) =
        (None, 0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
    let start = tr.pose[0];
    let goal = tr.tgt[n - 1];
    let line = [goal[0] - start[0], goal[1] - start[1]];
    let line_len = line[0].hypot(line[1]);
    for k in 0..n {
        let (p, r, g) = (tr.pose[k], tr.reference[k], tr.tgt[k]);
        let lag = (r[0] - p[0]).hypot(r[1] - p[1]);
        max_lag = max_lag.max(lag);
        se_xy += lag * lag;
        se_w += wrap(r[2] - p[2]).powi(2);
        i_max = tr.current[k].iter().fold(i_max, |m, c| m.max(c.abs()));
        if line_len > 1e-3 {
            let (dx, dy) = (p[0] - start[0], p[1] - start[1]);
            path_dev = path_dev.max((dx * line[1] - dy * line[0]).abs() / line_len);
        }
        let e = (g[0] - p[0]).hypot(g[1] - p[1]);
        if e < 0.01 && wrap(g[2] - p[2]).abs() < 2f32.to_radians() {
            settle.get_or_insert(tr.t[k]);
        } else {
            settle = None;
        }
    }
    let (p, g) = (tr.pose[n - 1], tr.tgt[n - 1]);
    Metrics {
        settle_s: settle.unwrap_or(f32::NAN),
        final_err_mm: 1e3 * (g[0] - p[0]).hypot(g[1] - p[1]),
        final_err_deg: wrap(g[2] - p[2]).to_degrees(),
        max_lag_mm: 1e3 * max_lag,
        track_rms_mm: 1e3 * (se_xy / n as f32).sqrt(),
        head_rms_deg: (se_w / n as f32).sqrt().to_degrees(),
        path_dev_mm: 1e3 * path_dev,
        i_max,
        torque_limited: tr.torque_limited.iter().filter(|&&l| l).count() as f32 / n as f32,
    }
}

fn read_csv(path: &Path) -> (Vec<String>, Vec<Vec<f64>>) {
    let text = fs::read_to_string(path).unwrap_or_else(|e| panic!("read {path:?}: {e}"));
    let mut lines = text.lines();
    let header = lines.next().unwrap().split(',').map(str::to_string).collect();
    let rows = lines
        .filter(|l| !l.is_empty())
        .map(|l| l.split(',').map(|v| v.parse().unwrap_or(f64::NAN)).collect())
        .collect();
    (header, rows)
}

fn col(header: &[String], name: &str) -> usize {
    header.iter().position(|h| h == name).unwrap_or_else(|| panic!("no column {name}"))
}

/// Cut a scenario window [t0, t1) (robot clock, us) from the plugin log.
fn plugin_trace(header: &[String], rows: &[Vec<f64>], t0: u64, t1: u64, tgt: [f32; 3]) -> Trace {
    let c = |n: &str| col(header, n);
    let (ct, cx, cy, cth) = (c("t_us"), c("x"), c("y"), c("th"));
    let (rx, ry, rth) = (c("ref_x"), c("ref_y"), c("ref_th"));
    let ci = [c("iapp0"), c("iapp1"), c("iapp2"), c("iapp3")];
    let ctl = c("torque_limited");
    let mut tr = Trace::default();
    for r in rows.iter().filter(|r| r[ct] >= t0 as f64 && r[ct] < t1 as f64) {
        tr.t.push(((r[ct] - t0 as f64) * 1e-6) as f32);
        tr.tgt.push(tgt);
        tr.reference.push([r[rx] as f32, r[ry] as f32, r[rth] as f32]);
        tr.pose.push([r[cx] as f32, r[cy] as f32, r[cth] as f32]);
        tr.current.push(ci.map(|i| r[i] as f32));
        tr.torque_limited.push(r[ctl] != 0.0);
    }
    tr
}

/// A host controller simulation stage CSV (ctrl_sim `stages`).
fn host_sim_trace(path: &Path) -> Option<Trace> {
    if !path.exists() {
        return None;
    }
    let (h, rows) = read_csv(path);
    let c = |n: &str| col(&h, n);
    let ci = [c("iapp0"), c("iapp1"), c("iapp2"), c("iapp3")];
    let mut tr = Trace::default();
    for r in &rows {
        let f = |i: usize| r[i] as f32;
        tr.t.push(f(c("t")));
        tr.tgt.push([f(c("tgt_x")), f(c("tgt_y")), f(c("tgt_w"))]);
        tr.reference.push([f(c("ref_x")), f(c("ref_y")), f(c("ref_w"))]);
        tr.pose.push([f(c("x")), f(c("y")), f(c("w"))]);
        tr.current.push(ci.map(|i| r[i] as f32));
        tr.torque_limited.push(false);
    }
    Some(tr)
}

fn print_metrics(name: &str, source: &str, m: &Metrics) {
    println!(
        "{name:<13} {source:<5} {:>6.3} {:>8.2} {:>8.2} {:>8.1} {:>8.2} {:>8.2} {:>8.1} {:>6.2} {:>6.1}",
        m.settle_s, m.final_err_mm, m.final_err_deg, m.max_lag_mm, m.track_rms_mm, m.head_rms_deg,
        m.path_dev_mm, m.i_max, 100.0 * m.torque_limited
    );
}

struct Yass(Child);

impl Drop for Yass {
    fn drop(&mut self) {
        // SIGINT: yass shuts down and unloads the plugin, which flushes its logs.
        let _ = Command::new("kill").args(["-INT", &self.0.id().to_string()]).status();
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            if let Ok(Some(_)) = self.0.try_wait() {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// Run one scenario in a fresh yass process. Returns the scenario window
/// (robot clock, us) and the target pose.
fn run_scenario(args: &Args, s: &Scenario, log_dir: &Path) -> (u64, u64, [f32; 3]) {
    let _ = fs::remove_dir_all(log_dir);
    fs::create_dir_all(log_dir).expect("create log dir");
    let config = write_config(args, log_dir);
    let mut bridge = Bridge::new(args.vision_latency_ms, args.vision_noise);
    let yass_log = fs::File::create(log_dir.join("yass.log")).expect("yass log");
    let yass = Yass(
        Command::new(args.yass_dir.join("yass_headless"))
            .arg("-c")
            .arg(&config)
            .stdout(Stdio::from(yass_log.try_clone().unwrap()))
            .stderr(Stdio::from(yass_log))
            .spawn()
            .unwrap_or_else(|e| panic!("start {:?}: {e}", args.yass_dir.join("yass_headless"))),
    );

    // Connect, get the start pose from vision, then hold it while vision seeds.
    let t0 = Instant::now();
    while (bridge.robot.is_none() || bridge.latest_vision.is_none())
        && t0.elapsed() < Duration::from_secs(10)
    {
        bridge.run_for(Duration::from_millis(10), None);
    }
    let Some(((x0, y0, th0, _), _)) = bridge.latest_vision else {
        panic!("no robot connection or vision after 10 s (see {:?})", log_dir.join("yass.log"));
    };
    bridge.run_for(WARMUP, Some([x0, y0, th0]));

    let (sn, cs) = th0.sin_cos();
    let target = [
        x0 + cs * s.offset[0] - sn * s.offset[1],
        y0 + sn * s.offset[0] + cs * s.offset[1],
        wrap(th0 + s.offset[2]),
    ];
    let w0 = bridge.robot_t_us;
    bridge.run_for(Duration::from_secs_f32(s.dur_s), Some(target));
    let w1 = bridge.robot_t_us;
    println!(
        "ran {:<13} start ({x0:.3}, {y0:.3}, {th0:.3}), {} extended telemetry packets",
        s.name, bridge.extended_telemetry
    );
    drop(yass);
    drop(bridge);
    // yass's control port is released asynchronously.
    std::thread::sleep(Duration::from_secs(1));
    (w0, w1, target)
}

fn main() {
    let args = parse_args();
    assert!(args.plugin.exists(), "plugin {:?} not built (cargo build --release)", args.plugin);
    let runs: Vec<_> = SCENARIOS
        .iter()
        .map(|s| {
            let log_dir = args.out.join(s.name);
            let window = run_scenario(&args, s, &log_dir);
            (s, log_dir, window)
        })
        .collect();

    println!(
        "\n{:<13} {:<5} {:>6} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>6} {:>6}",
        "scenario", "", "settle", "fin mm", "fin deg", "lag mm", "rms mm", "rms deg", "path mm", "I max", "I2T %"
    );
    for (s, log_dir, (w0, w1, target)) in &runs {
        let (header, rows) = read_csv(&log_dir.join("blue0.csv"));
        let tr = plugin_trace(&header, &rows, *w0, *w1, *target);
        if tr.t.is_empty() {
            println!("{:<13} no samples", s.name);
            continue;
        }
        print_metrics(s.name, "yass", &score(&tr));
        if let Some(dir) = &args.compare {
            if let Some(tr) = host_sim_trace(&dir.join(format!("{}.csv", s.name))) {
                print_metrics("", "host", &score(&tr));
            }
        }
    }
    println!(
        "\nlogs: {}/<scenario>/ (controller stage captures: *_hfcap_stages_*.log)",
        args.out.display()
    );
}
