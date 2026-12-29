//! The robot body controller (`ateam_controls`) on the radio protocol: runs the
//! commanded maneuver, maps the controller's radio parameters and fills the body
//! control telemetry, and selects the wheel drive output.
//!
//! `no_std` with no hardware dependencies, so the same code runs on the control
//! board and on a desktop (simulation, tests). Time is passed in by the caller.
//! The `defmt` feature routes the log messages to defmt.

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

pub mod body_controller;
pub mod drive;
pub mod maneuvers;
pub mod parameter_interface;
pub mod parameters;
