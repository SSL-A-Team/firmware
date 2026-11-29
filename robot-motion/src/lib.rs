//! Robot body motion for the A-Team robots: the control context that owns the
//! body controller state and runs its tick, plus the conversion between radio
//! packets and the controller.
//!
//! The calculations come from `ateam_controls::body_control`; this crate holds
//! the state and the per-tick sequence. It is `no_std` with no hardware
//! dependencies, so the same code runs on the control board and on a desktop
//! (simulation, tests). Time is passed in.

#![no_std]

mod context;
mod parameters;
mod radio;

pub use context::{ControlContext, DivergenceState};
pub use parameters::expected_format;
pub use radio::{body_command, RobotMotion};

#[doc(hidden)]
#[macro_export]
macro_rules! log_warn {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::warn!($($t)*);
    }};
}

#[doc(hidden)]
#[macro_export]
macro_rules! log_info {
    ($($t:tt)*) => {{
        #[cfg(feature = "defmt")]
        defmt::info!($($t)*);
    }};
}
