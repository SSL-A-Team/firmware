//! Plugin configuration, from the `firmware:` block of the yass config.

use crate::motor::MotorBoardParams;
use crate::plant::PlantParams;
use crate::sensors::SensorParams;
use ateam_common_packets::bindings::{
    ParameterCommand, ParameterCommandCode, ParameterDataFormat, ParameterName,
};
use ateam_robot_motion::control_context::ControlContext;
use serde::Deserialize;
use std::collections::BTreeMap;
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
    /// Controller radio parameters applied at startup, by name (as in
    /// `ParameterName`, e.g. `VISION_TIMING: [0.056, 0.13]`). The software's
    /// parameter server can still change them.
    pub controller_params: BTreeMap<String, Vec<f32>>,
    /// Drive and floor model of the simulated robot.
    pub plant: PlantParams,
    /// Wheel motor board constants.
    pub motor: MotorBoardParams,
    /// Sensor and radio imperfections (noise, latency, dropped vision).
    pub sensors: SensorParams,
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
            controller_params: BTreeMap::new(),
            plant: PlantParams::default(),
            motor: MotorBoardParams::default(),
            sensors: SensorParams::default(),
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

/// Radio parameter ids by name.
const PARAMETER_NAMES: &[(&str, ParameterName::Type)] = &[
    ("PHYS_WHEEL", ParameterName::PHYS_WHEEL),
    ("PHYS_INERTIA", ParameterName::PHYS_INERTIA),
    ("PHYS_MOTOR_TORQUE_CONSTANT", ParameterName::PHYS_MOTOR_TORQUE_CONSTANT),
    ("FRICTION_MODEL", ParameterName::FRICTION_MODEL),
    ("EFFICIENCY", ParameterName::EFFICIENCY),
    ("EKF_PROCESS_STD", ParameterName::EKF_PROCESS_STD),
    ("EKF_MEASUREMENT_STD", ParameterName::EKF_MEASUREMENT_STD),
    ("EKF_DELAY", ParameterName::EKF_DELAY),
    ("IMU_ACCEL", ParameterName::IMU_ACCEL),
    ("VISION_TIMING", ParameterName::VISION_TIMING),
    ("VISION_GATE", ParameterName::VISION_GATE),
    ("ENC_STANDSTILL", ParameterName::ENC_STANDSTILL),
    ("ENC_MODEL", ParameterName::ENC_MODEL),
    ("FB_POS", ParameterName::FB_POS),
    ("FF_WHEEL_CURRENT_SLOPE_LIMIT", ParameterName::FF_WHEEL_CURRENT_SLOPE_LIMIT),
    ("MAX_CENTRIPETAL_ACC", ParameterName::MAX_CENTRIPETAL_ACC),
    ("TRAJ_XY_SYNC", ParameterName::TRAJ_XY_SYNC),
    ("HEADING_TARGET_FILTER", ParameterName::HEADING_TARGET_FILTER),
    ("BODY_VEL_LIMIT", ParameterName::BODY_VEL_LIMIT),
    ("ACTIVE_BRAKE", ParameterName::ACTIVE_BRAKE),
    ("ERROR_TRACKING_DIVERGENCE_THRESHOLD", ParameterName::ERROR_TRACKING_DIVERGENCE_THRESHOLD),
    ("TRACKING_DIVERGENCE_RECOVERY", ParameterName::TRACKING_DIVERGENCE_RECOVERY),
    ("COMMAND_TIMEOUT", ParameterName::COMMAND_TIMEOUT),
];

/// A radio parameter write of `values` to the parameter `name`.
pub fn parameter_write(name: &str, values: &[f32]) -> Result<ParameterCommand, String> {
    let id = PARAMETER_NAMES
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, id)| *id)
        .ok_or_else(|| format!("unknown controller parameter {name}"))?;
    let format = ControlContext::expected_format(id)
        .ok_or_else(|| format!("controller parameter {name} is not settable"))?;
    let len = match format {
        ParameterDataFormat::F32 => 1,
        ParameterDataFormat::VEC2_F32 => 2,
        ParameterDataFormat::VEC3_F32 => 3,
        ParameterDataFormat::VEC4_F32 => 4,
        ParameterDataFormat::VEC5_F32 => 5,
        ParameterDataFormat::VEC6_F32 => 6,
        _ => 7,
    };
    if values.len() != len {
        return Err(format!("controller parameter {name} takes {len} values, got {}", values.len()));
    }
    let mut cmd = ParameterCommand {
        command_code: ParameterCommandCode::PCC_WRITE,
        data_format: format,
        parameter_name: id,
        ..Default::default()
    };
    let mut data = [0.0f32; 7];
    data[..len].copy_from_slice(values);
    // Every union member is a plain f32 array no longer than 7.
    cmd.data.vec7_f32 = data;
    Ok(cmd)
}

impl PluginConfig {
    /// `controller_params` as radio parameter writes.
    pub fn controller_parameters(&self) -> Result<Vec<ParameterCommand>, String> {
        self.controller_params.iter().map(|(n, v)| parameter_write(n, v)).collect()
    }
}
