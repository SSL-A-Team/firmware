//! yass firmware plugin running the A-Team robot body controller.
//!
//! Each simulated robot speaks the robot radio protocol to the software's
//! radio bridge (discovery hello, `BasicControl` / `ParameterCommand` in,
//! telemetry out) on its own loopback address, and runs the firmware's
//! `RobotMotion` (control context + `ateam_controls` calculations) every 1 ms
//! yass frame. Sensors come from the simulator state; the wheel output drives
//! the simulated body as a local velocity.
//!
//! yass config:
//! ```yaml
//! blue_team:
//!   firmware:
//!     lib: /path/to/libateam_yass_plugin.so
//!     name: ateam_firmware
//! ```
//! Further keys are [`config::PluginConfig`] fields.

pub mod config;
pub mod link;
pub mod robot;

use config::PluginConfig;
use robot::{SimRobot, CONTROL_DT_US};
use std::ffi::{c_char, c_void, CStr};
use std::time::Instant;
use yass_corelib::{RobotCommand, SimulationState, TeamColor};

/// Firmware plugin state for one team.
pub struct AteamFirmware {
    config: PluginConfig,
    blue: bool,
    robots: Vec<Option<SimRobot>>,
    /// Robots whose radio could not be opened, reported once.
    failed: [bool; 16],
    start: Instant,
    warned_dt: bool,
}

impl AteamFirmware {
    pub fn new(color: TeamColor, config: PluginConfig) -> Self {
        Self {
            config,
            blue: color == TeamColor::Blue,
            robots: (0..16).map(|_| None).collect(),
            failed: [false; 16],
            start: Instant::now(),
            warned_dt: false,
        }
    }

    pub fn robot(&self, id: u8) -> Option<&SimRobot> {
        self.robots.get(id as usize).and_then(|r| r.as_ref())
    }

    /// Run one simulator frame for every robot of this team present in `state`.
    pub fn run(&mut self, state: &SimulationState, delta_t_us: u64, commands_out: &mut [RobotCommand; 16]) {
        if delta_t_us != CONTROL_DT_US && !self.warned_dt {
            eprintln!(
                "ateam_firmware: frame period is {delta_t_us} us; the controller assumes {CONTROL_DT_US} us"
            );
            self.warned_dt = true;
        }
        // The robot clock is wall time, like the vision capture timestamps.
        let now = Instant::now();
        let t_us = now.duration_since(self.start).as_micros() as u64;
        let bots = if self.blue { &state.blue_robots } else { &state.yellow_robots };
        for (i, bot) in bots.iter().enumerate() {
            if !bot.present {
                self.robots[i] = None;
                continue;
            }
            if self.robots[i].is_none() && !self.failed[i] {
                match SimRobot::new(&self.config, i as u8, self.blue) {
                    Ok(r) => self.robots[i] = Some(r),
                    Err(e) => {
                        eprintln!(
                            "ateam_firmware: robot {i}: cannot open radio on {}:{}: {e}",
                            self.config.robot_ip(i as u8),
                            self.config.discovery_port
                        );
                        self.failed[i] = true;
                    }
                }
            }
            if let Some(robot) = self.robots[i].as_mut() {
                commands_out[i] = robot.frame(bot, t_us, now);
            }
        }
    }
}

fn parse_config(config: *const c_char) -> Result<PluginConfig, String> {
    if config.is_null() {
        return Ok(PluginConfig::default());
    }
    // SAFETY: yass passes a valid NUL-terminated string.
    let text = unsafe { CStr::from_ptr(config) }.to_str().map_err(|e| e.to_string())?;
    if text.trim().is_empty() {
        return Ok(PluginConfig::default());
    }
    serde_yaml::from_str(text).map_err(|e| e.to_string())
}

/// # Safety
/// `config` is null or a valid NUL-terminated string (yass guarantees this).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn yass_load_ateam_firmware(color: TeamColor, config: *const c_char) -> *mut c_void {
    match parse_config(config) {
        Ok(config) => Box::into_raw(Box::new(AteamFirmware::new(color, config))) as *mut c_void,
        Err(e) => {
            eprintln!("ateam_firmware: invalid config: {e}");
            std::ptr::null_mut()
        }
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn yass_run_ateam_firmware(
    state: SimulationState,
    delta_t_us: u64,
    user_data: *mut c_void,
    commands_out: &mut [RobotCommand; 16],
) {
    if user_data.is_null() {
        return;
    }
    // SAFETY: user_data is the pointer returned by yass_load_ateam_firmware.
    let plugin = unsafe { &mut *(user_data as *mut AteamFirmware) };
    plugin.run(&state, delta_t_us, commands_out);
}

#[unsafe(no_mangle)]
pub extern "C" fn yass_unload_ateam_firmware(user_data: *mut c_void) {
    if !user_data.is_null() {
        // SAFETY: user_data is the pointer returned by yass_load_ateam_firmware.
        drop(unsafe { Box::from_raw(user_data as *mut AteamFirmware) });
    }
}
