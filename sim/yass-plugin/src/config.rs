//! Plugin configuration, from the `firmware:` block of the yass config.

use crate::motor::MotorBoardParams;
use crate::plant::PlantParams;
use serde::Deserialize;
use std::net::Ipv4Addr;
use std::path::PathBuf;

#[derive(Debug, Clone, Deserialize)]
#[serde(default)]
pub struct PluginConfig {
    /// Local address each simulated robot's radio binds, indexed by robot id.
    /// Robots without an entry use 127.0.0.(2 + id). The software connects back
    /// to each robot on its own address, so they must be distinct.
    pub robot_ips: Vec<Ipv4Addr>,
    /// Discovery multicast group and port (the radio bridge's
    /// `discovery_address` / `discovery_port`); robots also listen on this port.
    pub discovery_address: Ipv4Addr,
    pub discovery_port: u16,
    /// Interface address hellos are multicast on.
    pub multicast_interface: Ipv4Addr,
    /// software-communication hash (8 hex digits) sent in the hello, if it must
    /// differ from the one this plugin was built with.
    pub coms_hash: Option<String>,
    /// Minimum capture-to-robot vision latency (ms) the estimator assumes.
    /// The real camera pipeline's 56 ms does not apply to simulated vision.
    pub vision_min_latency_ms: f32,
    /// Drive and floor model of the simulated robot.
    pub plant: PlantParams,
    /// Wheel motor board constants.
    pub motor: MotorBoardParams,
    /// Position of the yass robot body's center of mass relative to its pose
    /// origin, robot frame (m). yass rotates the body about its center of
    /// mass, which the mouth cut moves behind the center; the plugin moves
    /// the body as the robot's drive does, about the pose origin. The default
    /// is measured for yass's default robot shape (radius 0.09 m, mouth 0.08 m).
    pub com_offset_m: [f32; 2],
    /// Directory for per-robot logs: a 1 kHz CSV of the controller and the
    /// simulated robot, and a controller stage capture in the control board's
    /// HFCAP format (for `controls/analysis/hf_stage_check.py`). Off if unset.
    pub log_dir: Option<PathBuf>,
    /// Dribbler holds the ball (`Sticky`) instead of spinning it.
    pub sticky_dribbler: bool,
    /// Chip angle above the ground (deg).
    pub chip_angle_deg: f32,
    /// Hello resend period while unconnected (ms).
    pub hello_period_ms: u64,
    /// Software silence after which the robot drops the session and resends
    /// hellos (ms).
    pub software_timeout_ms: u64,
}

impl Default for PluginConfig {
    fn default() -> Self {
        Self {
            robot_ips: Vec::new(),
            discovery_address: Ipv4Addr::new(224, 4, 20, 69),
            discovery_port: 42069,
            multicast_interface: Ipv4Addr::LOCALHOST,
            coms_hash: None,
            vision_min_latency_ms: 10.0,
            plant: PlantParams::default(),
            motor: MotorBoardParams::default(),
            com_offset_m: [-0.0017, 0.0],
            log_dir: None,
            sticky_dribbler: true,
            chip_angle_deg: 45.0,
            hello_period_ms: 300,
            software_timeout_ms: 1000,
        }
    }
}

impl PluginConfig {
    pub fn robot_ip(&self, id: u8) -> Ipv4Addr {
        self.robot_ips
            .get(id as usize)
            .copied()
            .unwrap_or(Ipv4Addr::new(127, 0, 0, 2 + id))
    }
}
