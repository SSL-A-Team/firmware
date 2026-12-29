//! yass firmware plugin running the A-Team robot body controller.
//!
//! Each simulated robot speaks the robot radio protocol to the software's
//! radio bridge (discovery hello, `BasicControl` / `ParameterCommand` in,
//! telemetry out) on its own loopback address, and runs the control board's
//! controller (`ateam_common::control::control_tick` on the `ateam-controls` body
//! controller) every 1 ms yass frame. Its motor mode, wheel speed setpoints and
//! feed-forward currents go to emulated wheel motor boards;
//! the motor currents drive the simulated body through a drive and floor model,
//! commanded to yass as a local acceleration.
//!
//! yass config:
//! ```yaml
//! blue_team:
//!   firmware:
//!     lib: /path/to/libateam_yass_plugin.so
//!     name: ateam_firmware
//! ```
//! Further keys are [`config::PluginConfig`] fields.

pub mod clock;
pub mod config;
pub mod core;
pub mod link;
pub mod log;
pub mod motor;
pub mod plant;
pub mod robot;
pub mod sensors;

use config::PluginConfig;
use clock::SimClock;
use robot::{SimRobot, CONTROL_DT_US};
use std::ffi::{c_char, c_void, CStr};
use std::time::Instant;
use yass_corelib::{RobotCommand, SimulationState, TeamColor};

/// Firmware plugin state for one team.
pub struct AteamFirmware {
    config: PluginConfig,
    blue: bool,
    robots: Vec<Option<SimRobot>>,
    /// Robots that could not be created, reported once.
    failed: [bool; 16],
    clock: SimClock,
    warned_dt: bool,
}

impl AteamFirmware {
    pub fn new(color: TeamColor, config: PluginConfig) -> Self {
        Self {
            config,
            blue: color == TeamColor::Blue,
            robots: (0..16).map(|_| None).collect(),
            failed: [false; 16],
            clock: SimClock::new(),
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
        // The robot clock is simulated time; the radio link's session timing
        // stays on the wall clock.
        self.clock.advance(delta_t_us);
        let now = Instant::now();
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
                        eprintln!("ateam_firmware: robot {i}: {e}");
                        self.failed[i] = true;
                    }
                }
            }
            if let Some(robot) = self.robots[i].as_mut() {
                commands_out[i] = robot.frame(bot, &self.clock, now);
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
