//! Adapts the robot radio protocol to `ateam_controls`: control packets, parameters and
//! telemetry. `no_std`, with no hardware dependencies.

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

pub use ateam_controls;

pub mod control;
pub mod maneuvers;
pub mod parameters;
pub mod telemetry;
