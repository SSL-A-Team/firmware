//! Telemetry packet builders shared by the control image and the test images,
//! so the wheel and power parts of the packets are filled the same way in both.

use ateam_common_packets::bindings::{ExtendedTelemetry, PowerTelemetry};

use crate::motor::CurrentControlledMotor;

/// An `ExtendedTelemetry` with the timestamp, power status, and the four
/// wheels' state and current-sense estimates filled in. Wheels are ordered FL,
/// BL, BR, FR. Body control and kicker telemetry are left zeroed for the caller.
pub fn extended_telemetry_from_wheels<
    const LEN_RX: usize,
    const LEN_TX: usize,
    const DEPTH_RX: usize,
    const DEPTH_TX: usize,
    const DEBUG_MOTOR_UART_QUEUES: bool,
>(
    timestamp_us: u64,
    power_status: PowerTelemetry,
    wheels: [&CurrentControlledMotor<'_, LEN_RX, LEN_TX, DEPTH_RX, DEPTH_TX, DEBUG_MOTOR_UART_QUEUES>;
        4],
) -> ExtendedTelemetry {
    ExtendedTelemetry {
        timestamp_us_lo: (timestamp_us & 0xFFFF_FFFF) as u32,
        timestamp_us_hi: (timestamp_us >> 32) as u32,
        power_status,
        front_left_motor: wheels[0].get_latest_state(),
        back_left_motor: wheels[1].get_latest_state(),
        back_right_motor: wheels[2].get_latest_state(),
        front_right_motor: wheels[3].get_latest_state(),
        wheel_current_sense: wheels.map(|w| w.get_latest_current_sense_state()),
        ..Default::default()
    }
}
