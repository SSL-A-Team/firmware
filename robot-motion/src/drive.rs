//! Wheel drive output selection: what the control task sends the wheel motor
//! boards each tick (motors off, active brake, or the body controller outputs),
//! and the per-wheel feed-forward current clamp. Shared by the control board and
//! the simulation so both drive the wheels the same way.

use crate::body_controller::BodyController;
use crate::params::controller_params::WHEEL_FF_CURRENT_LIMIT_A;
use ateam_common_packets::bindings::BasicControl;
use ateam_common_packets::bindings::BodyControlMode::{BCM_ESTOP_BRAKE, BCM_OFF};
use ateam_controls::Vector4f;

/// Time without a control packet (s) after which motor commands are locked out.
pub const COMMAND_TIMEOUT_S: f32 = 0.5;

/// Wheel drive state for one control tick.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum DriveMode {
    /// Motor commands locked out: zero wheel speed setpoint and current.
    Off,
    /// Active brake: per-wheel braking current, current-only motor mode.
    Brake,
    /// Body controller wheel speed setpoints and feed-forward currents.
    Track,
}

/// Select the drive state from the last radio command and the controller state.
/// `external_stop` covers stop conditions outside motion control (hardware
/// stop requests, command timeout).
pub fn drive_mode(
    last_command: &BasicControl,
    external_stop: bool,
    controller: &BodyController,
) -> DriveMode {
    let mode = last_command.body_control_mode;
    if external_stop || mode == BCM_OFF {
        DriveMode::Off
    } else if last_command.game_state_in_halt() != 0
        || last_command.emergency_stop() != 0
        || mode == BCM_ESTOP_BRAKE
        || controller.active_brake_requested()
    {
        DriveMode::Brake
    } else {
        DriveMode::Track
    }
}

/// Per-wheel clamp of the feed-forward current (A) to `WHEEL_FF_CURRENT_LIMIT_A`
/// (the wheel firmware clamps the total current again, independently). Returns
/// the clamped currents in mA, as sent to the motor boards, and whether any
/// wheel was clamped.
pub fn clamp_ff_current_ma(current_a: Vector4f) -> (Vector4f, bool) {
    let limit_ma = WHEEL_FF_CURRENT_LIMIT_A * 1000.0;
    let unclamped_ma = current_a * 1000.0;
    let clamped_ma = unclamped_ma.map(|c| c.clamp(-limit_ma, limit_ma));
    (clamped_ma, clamped_ma != unclamped_ma)
}
