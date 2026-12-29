//! Firmware shared by the control board and the simulator: runs the `ateam_controls`
//! body controller on the robot radio protocol.
//!
//! - `control`: one control tick on the last radio command (`control_tick`).
//! - `maneuvers`: radio maneuver commands to the `ateam_controls` maneuvers.
//! - `parameters`: the controller's radio parameters.
//! - `telemetry`: the body control telemetry.
//!
//! `no_std` with no hardware dependencies. The `defmt` feature routes the log messages
//! to defmt.

#![no_std]

// Log macros: defmt with the `defmt` feature, otherwise discarded.
macro_rules! log_info {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($($t)*);
    }};
}
macro_rules! log_warn {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($($t)*);
    }};
}

pub mod control;
pub mod maneuvers;
pub mod parameters;
pub mod telemetry;
