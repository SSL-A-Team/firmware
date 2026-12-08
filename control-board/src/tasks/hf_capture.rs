//! High-rate (control loop, 1 kHz) signal capture for frequency analysis.
//!
//! Enabled with the `hf-capture` cargo feature. Each time the motors are enabled
//! the capture arms; after `START_DELAY_TICKS` it records `CAPTURE_LEN` samples
//! into AXI SRAM, then streams them out over defmt (one row every
//! `DUMP_EVERY_TICKS` ticks so RTT keeps up). Rows are logged as
//! `HFCAP <idx> <signals...>`; decode with `analysis/hf_capture_decode.py`.
//!
//! Two signal sets (compile time): the actuator set (`hf-capture`) and the
//! controller stage set (`hf-capture-stages`); see `SIGNAL_SET` and the signal
//! lists below. The dump starts with a `HFCAP_SET <name>` line.

use core::cell::SyncUnsafeCell;

/// Actuator set, signals per sample, stored as i16 with fixed scales:
/// 0 tick (wraps), 1 gyro z [mrad/s], 2-4 KF position x,y [0.1 mm], theta [0.1 mrad],
/// 5-8 wheel speed meas [0.01 rad/s], 9-12 wheel speed setpoint sent [0.01 rad/s],
/// 13-16 FF current sent [mA], 17-20 motor total current setpoint [mA],
/// 21-23 body velocity output u (robot frame) [mm/s, mm/s, mrad/s]
#[cfg(not(feature = "hf-capture-stages"))]
mod set {
    pub const NAME: &str = "actuator";
    pub const NUM_SIGNALS: usize = 24;
    pub const CAPTURE_LEN: usize = 2500;
}

/// Controller stage set (stage numbers as checked by controls/analysis/hf_stage_check.py), i16 with fixed
/// scales; positions/headings are split into a coarse absolute value and a fine
/// tracking error so both fit:
///  0 tick (wraps)
///  1-3   S2 reference x, y [mm], theta [mrad] (global)
///  4-6   S4 error reference - estimate x, y [0.01 mm], theta [0.01 mrad]
///  7-9   S2 reference velocity x, y [mm/s], w [mrad/s] (global)
/// 10-12  S3 reference acceleration x, y [mm/s^2], w [0.01 rad/s^2] (global)
/// 13     estimate angular velocity [mrad/s]
/// 14-15  S4 anti-jitter scale xy, w [1e-4]
/// 16-19  S5 XY position P x, y (robot frame) [mm/s], theta position P, rate feedback [mrad/s]
/// 20-22  S6 tracking output velocity (robot frame) [mm/s, mm/s, mrad/s]
/// 23-25  S7 vel_u after rotation compensation and clamp [mm/s, mm/s, mrad/s]
/// 26-28  S7 accel_u [mm/s^2, mm/s^2, 0.01 rad/s^2]
/// 29-31  S8 acceleration feed-forward / efficiency [mm/s^2, mm/s^2, 0.01 rad/s^2]
/// 32-34  S8 friction feed-forward / efficiency [mm/s^2, mm/s^2, 0.01 rad/s^2]
/// 35-38  S9 wheel speed from vel_u (kinematic) [0.01 rad/s]
/// 39-42  S11 wheel speed setpoint sent (after the encoder model) [0.01 rad/s]
/// 43-46  S9 wheel FF current target [mA]
/// 47-50  S10 wheel FF current sent (after the slope limit) [mA]
/// 51-54  S12 wheel speed measured [0.01 rad/s]
/// 55-58  S13 motor total current setpoint (read back) [mA]
#[cfg(feature = "hf-capture-stages")]
mod set {
    pub const NAME: &str = "stages";
    pub const NUM_SIGNALS: usize = 59;
    pub const CAPTURE_LEN: usize = 1600;
}

pub use set::{CAPTURE_LEN, NUM_SIGNALS};
const START_DELAY_TICKS: u32 = 3800;
const DUMP_EVERY_TICKS: u32 = 10;

pub type Sample = [i16; NUM_SIGNALS];

#[link_section = ".axisram.buffers"]
static BUFFER: SyncUnsafeCell<[Sample; CAPTURE_LEN]> =
    SyncUnsafeCell::new([[0; NUM_SIGNALS]; CAPTURE_LEN]);

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Idle,
    Waiting(u32),
    Recording(usize),
    Dumping(usize, u32),
    Done,
}

pub struct HfCapture {
    state: State,
}

pub fn q(v: f32, scale: f32) -> i16 {
    (v * scale).clamp(i16::MIN as f32, i16::MAX as f32) as i16
}

impl HfCapture {
    pub const fn new() -> Self {
        Self { state: State::Idle }
    }

    /// Arm on motor enable (not while a capture/dump is in progress).
    pub fn on_motors_enabled(&mut self) {
        if matches!(self.state, State::Idle | State::Done) {
            self.state = State::Waiting(0);
            defmt::info!(
                "HFCAP armed: start in {} ticks, {} samples",
                START_DELAY_TICKS,
                CAPTURE_LEN
            );
        }
    }

    pub fn recording(&self) -> bool {
        matches!(self.state, State::Recording(_))
    }

    /// Call once per control tick. `sample` is only invoked while recording.
    pub fn tick(&mut self, sample: impl FnOnce() -> Sample) {
        // SAFETY: only the control task touches the buffer.
        let buf = unsafe { &mut *BUFFER.get() };
        self.state = match self.state {
            State::Waiting(n) if n + 1 >= START_DELAY_TICKS => State::Recording(0),
            State::Waiting(n) => State::Waiting(n + 1),
            State::Recording(i) => {
                buf[i] = sample();
                if i + 1 >= CAPTURE_LEN {
                    defmt::info!("HFCAP recorded, dumping");
                    defmt::info!("HFCAP_SET {=str}", set::NAME);
                    State::Dumping(0, 0)
                } else {
                    State::Recording(i + 1)
                }
            }
            State::Dumping(i, n) if n + 1 >= DUMP_EVERY_TICKS => {
                let r = &buf[i];
                defmt::info!("HFCAP {} {}", i, *r);
                if i + 1 >= CAPTURE_LEN {
                    defmt::info!("HFCAP done");
                    State::Done
                } else {
                    State::Dumping(i + 1, 0)
                }
            }
            State::Dumping(i, n) => State::Dumping(i, n + 1),
            s => s,
        };
    }
}
