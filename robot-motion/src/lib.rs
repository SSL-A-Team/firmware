//! Robot body motion control: the body controller, its control context
//! (state estimation, trajectory tracking) and the per-mode maneuvers.
//!
//! `no_std` with no hardware dependencies, so the same code runs on the control
//! board and on a desktop (simulation, tests). Time is passed in by the caller.
//! The `defmt` feature routes the controller's log messages to defmt.

#![no_std]

// Log macros: defmt with the `defmt` feature, otherwise discarded.
macro_rules! log_trace {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::trace!($($t)*);
    }};
}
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
macro_rules! log_error {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::error!($($t)*);
    }};
}

pub mod accel_trajectory;
pub mod active_brake;
pub mod body_controller;
pub mod constant_gain_kalman_filter;
pub mod control_context;
pub mod drive;
pub mod encoder_model;
pub mod maneuvers;
pub mod parameter_interface;
pub mod pid;
pub mod robot_model;
pub mod velocity_ramp;

pub mod params;
