//! Converts radio control packets to body controller inputs, and its motor modes to the
//! motor boards'.

use crate::maneuvers;
use ateam_common_packets::bindings::BodyControlMode::BCM_ESTOP_BRAKE;
use ateam_common_packets::bindings::{BasicControl, CcmMotionControlType};
use ateam_controls::controller::{ControlCommand, MotorMode};
use ateam_controls::maneuver::Request;
use ateam_controls::state_estimation::VisionSample;

/// The controller command of a control packet.
pub fn control_command(packet: &BasicControl) -> ControlCommand {
    ControlCommand {
        request: request(packet),
        reset: packet.reset_controller() != 0,
        stop_state: packet.game_state_in_stop() != 0,
        wheel_vel_enabled: packet.wheel_vel_control_enabled() != 0,
    }
}

/// Emergency stop and SSL halt brake only while a maneuver is commanded.
fn request(packet: &BasicControl) -> Request {
    if packet.body_control_mode == BCM_ESTOP_BRAKE {
        return Request::Brake;
    }
    match maneuvers::command(&packet.get_maneuver_command()) {
        None => Request::Off,
        Some(_) if packet.emergency_stop() != 0 || packet.game_state_in_halt() != 0 => {
            Request::Brake
        }
        Some(cmd) => Request::Run(cmd),
    }
}

/// The vision measurement carried by a control packet, if it has one.
pub fn vision_sample(packet: &BasicControl) -> Option<VisionSample> {
    (packet.vision_update() != 0).then(|| VisionSample {
        meas: packet.vision_position_update.into(),
        t_capture_host_us: (packet.vision_capture_us_hi as u64) << 32
            | packet.vision_capture_us_lo as u64,
    })
}

/// The motor board motion control type for a motor mode.
pub fn motion_type(mode: MotorMode) -> CcmMotionControlType::Type {
    match mode {
        MotorMode::Off => CcmMotionControlType::CCM_MCT_MOTOR_OFF,
        MotorMode::Velocity => CcmMotionControlType::CCM_MCT_VELOCITY,
        MotorMode::Current => CcmMotionControlType::CCM_MCT_CURRENT,
        MotorMode::VelocityCurrent => CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use ateam_common_packets::bindings::BodyControlMode::{BCM_LOCAL_VELOCITY, BCM_OFF};

    fn packet(mode: ateam_common_packets::bindings::BodyControlMode::Type) -> BasicControl {
        BasicControl {
            body_control_mode: mode,
            ..Default::default()
        }
    }

    #[test]
    fn stop_bits_brake_only_a_commanded_maneuver() {
        let request = |p: &BasicControl| control_command(p).request;
        assert_eq!(request(&packet(BCM_ESTOP_BRAKE)), Request::Brake);
        assert_eq!(request(&packet(BCM_OFF)), Request::Off);
        assert!(matches!(
            request(&packet(BCM_LOCAL_VELOCITY)),
            Request::Run(_)
        ));
        for set in [
            BasicControl::set_emergency_stop,
            BasicControl::set_game_state_in_halt,
        ] {
            for (mode, expected) in [
                (BCM_OFF, Request::Off),
                (BCM_LOCAL_VELOCITY, Request::Brake),
            ] {
                let mut p = packet(mode);
                set(&mut p, 1);
                assert_eq!(request(&p), expected);
            }
        }
    }

    #[test]
    fn flags_map_to_their_own_fields() {
        let flags = |set: fn(&mut BasicControl, _)| {
            let mut p = packet(BCM_OFF);
            set(&mut p, 1);
            let c = control_command(&p);
            (c.reset, c.stop_state, c.wheel_vel_enabled)
        };
        assert_eq!(
            flags(BasicControl::set_reset_controller),
            (true, false, false)
        );
        assert_eq!(
            flags(BasicControl::set_game_state_in_stop),
            (false, true, false)
        );
        assert_eq!(
            flags(BasicControl::set_wheel_vel_control_enabled),
            (false, false, true)
        );
    }

    #[test]
    fn vision_capture_time_joins_both_words() {
        let mut p = packet(BCM_OFF);
        p.vision_capture_us_hi = 1;
        p.vision_capture_us_lo = 2;
        assert!(vision_sample(&p).is_none());
        p.set_vision_update(1);
        assert_eq!(
            vision_sample(&p).unwrap().t_capture_host_us,
            (1u64 << 32) + 2
        );
    }
}
