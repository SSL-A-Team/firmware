#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(sync_unsafe_cell)]

//! Wheel torque bench, driven over USB.
//!
//! Merges hwtest-torque and profile-wheel-torque. Streams the packets the
//! control image sends over radio, through `usb_link`, so the radio bridge
//! publishes them on the normal telemetry topics:
//!
//!   ExtendedTelemetry  1 kHz: all four wheels' CcmTelemetry (20 kHz current
//!                      samples) and current-sense estimates
//!   BenchTelemetry     1 kHz, same timestamp: test state and applied setpoints
//!   BasicTelemetry     100 Hz: motor error flags
//!   HelloRequest       on connect and every 1 s: robot id from the ID rotary
//!
//! The host drives the bench with parameter commands:
//!
//!   BENCH_WHEEL_TORQUE   wheel mask, mode, arm, and a setpoint per wheel
//!   BENCH_WHEEL_PROFILE  profile, period, cycles, armed timeout, and base
//!   MOTOR_CURRENT_PI     one motor's current PI constants, raw fixed point, and
//!                        its current filter length; only with the bench off and
//!                        disarmed. The response waits for the motor's read-back.
//!
//! Profiles run here at 1 kHz on top of each wheel's setpoint, which is the
//! profile amplitude A: HOLD (constant) or STEP_TRAIN (A / B each half
//! period). B is the profile base, a magnitude in the setpoint's unit with the
//! sign of each wheel's setpoint, at most |A|; 0 by default.
//!
//! Safety limits:
//!   - setpoints clamp to MAX_SETPOINT_MA (400 mA, for unloaded wheels) and
//!     MAX_SETPOINT_MV
//!   - armed time is capped at the profile timeout, at most ARMED_TIMEOUT_MAX_MS
//!   - any error on a wheel under test disarms
//!   - a host that armed the bench and then disconnects disarms it
//!   - a profile with a cycle count disarms when it completes
//!
//! The board buttons remain a fallback with no host attached:
//!   LEFT / RIGHT  select a single wheel (counter-clockwise / clockwise), disarms
//!   UP / DOWN     setpoint +/- one step on the selected wheels, hold to repeat
//!   CENTER        tap arms / disarms; hold BTN_LONG_PRESS to switch current and
//!                 voltage mode (and disarm)

use ateam_common_packets::bindings::{
    BasicTelemetry, BenchMode, BenchProfile, BenchTelemetry, CcmMotionControlType, CcmParameter,
    CommandCode, ParameterCommand, ParameterCommandCode, ParameterDataFormat, ParameterName,
    PowerTelemetry, BENCH_STATE_ARMED, BENCH_STATE_COMMUTATION_LOCK, BENCH_STATE_DISARMED_ON_ERROR,
    BENCH_STATE_PROFILE_RUNNING, BENCH_STATE_TIMED_OUT, CCM_COMMUTATION_LOCK_MAX_CURRENT_MA,
    CCM_CURRENT_FILTER_LEN_MAX, CCM_CURRENT_FILTER_LEN_MIN,
};
use ateam_lib_stm32::{
    drivers::{
        boot::stm32_interface,
        switches::{dip::DipSwitch, rotary_encoder::RotaryEncoder},
    },
    idle_buffered_uart_spawn_tasks, static_idle_buffered_uart,
};
use embassy_executor::InterruptExecutor;
use embassy_stm32::{
    bind_interrupts,
    gpio::{AnyPin, Input, Pull},
    interrupt,
    pac::Interrupt,
    peripherals,
    usart::Uart,
    Peri,
};

use defmt_rtt as _;

use ateam_control_board::{
    get_system_config, include_external_cpp_bin,
    motor::{CurrentControlledMotor, CURRENT_LOOP_PARAMS},
    telemetry::extended_telemetry_from_wheels,
    usb_link, SystemIrqs,
};

use embassy_time::{Duration, Instant, Ticker, Timer};
use panic_probe as _;

static UART_QUEUE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

include_external_cpp_bin! {CURRENT_CONTROLLED_WHEEL_IMAGE, "wheel-torque.bin"}

const MAX_TX_PACKET_SIZE: usize = 80;
const TX_BUF_DEPTH: usize = 5;
const MAX_RX_PACKET_SIZE: usize =
    core::mem::size_of::<ateam_common_packets::bindings::CcmResponse>();
const RX_BUF_DEPTH: usize = 5;

static_idle_buffered_uart!(FRONT_LEFT,  MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(FRONT_RIGHT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_RIGHT,  MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_LEFT,   MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);

bind_interrupts!(struct UsbIrqs {
    OTG_HS => embassy_stm32::usb::InterruptHandler<peripherals::USB_OTG_HS>;
});

#[allow(non_snake_case)]
#[interrupt]
unsafe fn CEC() {
    UART_QUEUE_EXECUTOR.on_interrupt();
}

////////////////////
//  bench config  //
////////////////////

/// Current ceiling. Unloaded wheels on the stand barely load the motor, so keep
/// free-spinning tests near 400 mA. A stalled-wheel test at higher current
/// needs a test build with this raised (the motor clamps stall current at
/// MAX_CURR_WHEEL_BOOST on its own).
const MAX_SETPOINT_MA: i16 = 400;
/// About 2 A at stall through the 0.88 ohm loop; free spinning it is roughly
/// 50 rad/s at Ke = 0.0335 V/(rad/s).
const MAX_SETPOINT_MV: i16 = 1800;
/// Test builds only: lower each motor's motion current limit
/// (CCM_PARAM_MOTION_CURRENT_LIMIT) to this at startup, so a setpoint above it
/// is clamped on the motor and reports torque_limited. None leaves the motor's
/// default (MAX_CURR_WHEEL_TURNING).
const TLIM_TEST_MOTION_CURRENT_LIMIT_MA: Option<f32> = None;
const CURRENT_STEP_MA: i16 = 50;
const VOLTAGE_STEP_MV: i16 = 50;

/// Armed time ceiling, whatever the host asks for.
const ARMED_TIMEOUT_MAX_MS: u32 = 60_000;
/// Armed time ceiling while a wheel under test has commutation locked: a locked
/// step heats two phases continuously.
const LOCKED_ARMED_TIMEOUT_MAX_MS: u32 = 10_000;
/// Current ceiling for a wheel with commutation locked. The rotor holds still,
/// so there is no free-spinning concern; the motor enforces the same cap.
const LOCKED_MAX_SETPOINT_MA: i16 = CCM_COMMUTATION_LOCK_MAX_CURRENT_MA as i16;
/// Highest hall code a commutation lock may hold (0 unlocks).
const LOCK_HALL_CODE_MAX: i32 = 6;
/// The write or read goes out once; this covers the reply.
const LOCK_REQUEST_TIMEOUT_MS: u64 = 100;
const PROFILE_PERIOD_MIN_MS: u32 = 2;
const PROFILE_PERIOD_MAX_MS: u32 = 60_000;

/// Current PI bounds, matching the motor's CURRENT_PI_* limits in 6step_current.h.
const PI_KP_MAX: i32 = 2048;
const PI_KI_MAX: i32 = 2048;
const PI_ILIM_MAX: i32 = 4095;
const PI_ANTI_JITTER_MAX: i32 = 455;
const FILTER_LEN_MIN: i32 = CCM_CURRENT_FILTER_LEN_MIN as i32;
const FILTER_LEN_MAX: i32 = CCM_CURRENT_FILTER_LEN_MAX as i32;
/// The bench must have held every motor off this long before a PI write, so the
/// motors have seen MOTOR_OFF and turned their output off.
const PI_WRITE_OFF_SETTLE_MS: u64 = 20;
/// The five reads or writes go out one per ms; this covers them and the replies.
const PI_REQUEST_TIMEOUT_MS: u64 = 100;
/// CcmParameter for each MOTOR_CURRENT_PI value after the motor index.
const PI_PARAMS: [CcmParameter::Type; 5] = CURRENT_LOOP_PARAMS;

const BASIC_TELEM_INTERVAL_MS: u32 = 10;
const LINK_STATS_INTERVAL_MS: u32 = 1000;
/// Full speed bulk moves at most 19 x 64 B packets per 1 ms frame.
const USB_FS_BULK_BYTES_PER_S: f32 = 19.0 * 64.0 * 1000.0;

// FL=0, BL=1, BR=2, FR=3; clockwise physical order FL -> FR -> BR -> BL
const WHEEL_NAMES: [&str; 4] = ["FL", "BL", "BR", "FR"];
const CW_NEXT: [usize; 4] = [3, 0, 1, 2];
const CCW_NEXT: [usize; 4] = [1, 2, 3, 0];

// 500 us loop tick; motor commands and telemetry go out every other tick (1 kHz)
const TICK_US: u64 = 500;
const BTN_COOLDOWN: u32 = 200;
const BTN_REPEAT_DELAY: u32 = 600;
const BTN_REPEAT_PERIOD: u32 = 100;
const BTN_LONG_PRESS: u32 = 2000;

type BenchMotor = CurrentControlledMotor<
    'static,
    MAX_RX_PACKET_SIZE,
    MAX_TX_PACKET_SIZE,
    RX_BUF_DEPTH,
    TX_BUF_DEPTH,
    false,
>;

/////////////////
//  bench state //
/////////////////

/// A MOTOR_CURRENT_PI read or write waiting on the motor.
struct PiRequest {
    cmd: ParameterCommand,
    motor: usize,
    /// values to write, or None for a read
    write: Option<[i32; PI_PARAMS.len()]>,
    /// next of the five parameters to send to the motor
    next_send: usize,
    deadline: Instant,
}

/// A BENCH_COMMUTATION_LOCK read or write waiting on the motor.
struct LockRequest {
    cmd: ParameterCommand,
    motor: usize,
    /// hall code to write, or None for a read
    write: Option<i32>,
    sent: bool,
    deadline: Instant,
}

struct Bench {
    mode: BenchMode::Type,
    wheel_mask: u8,
    /// per-wheel setpoint, mA or mV by mode; the profile amplitude
    setpoints: [i16; 4],

    profile: BenchProfile::Type,
    period_ms: u32,
    /// STEP_TRAIN low level, mA or mV by mode, >= 0; each wheel applies it
    /// with its setpoint's sign, capped at the setpoint's magnitude
    base: i16,
    cycles: u32,
    timeout_ms: u32,

    armed: bool,
    armed_by_host: bool,
    armed_at: Instant,
    timed_out: bool,
    disarmed_on_error: bool,

    /// when the bench last had a motor on (any mode but off, or armed)
    last_active: Instant,
    pi_request: Option<PiRequest>,
    lock_request: Option<LockRequest>,
    /// commutation lock as each motor last reported it
    locked: [bool; 4],
}

impl Bench {
    fn new() -> Self {
        Self {
            mode: BenchMode::BENCH_MODE_CURRENT,
            wheel_mask: 1,
            setpoints: [0; 4],
            profile: BenchProfile::BENCH_PROFILE_HOLD,
            period_ms: 1000,
            base: 0,
            cycles: 0,
            timeout_ms: ARMED_TIMEOUT_MAX_MS,
            armed: false,
            armed_by_host: false,
            armed_at: Instant::now(),
            timed_out: false,
            disarmed_on_error: false,
            last_active: Instant::now(),
            pi_request: None,
            lock_request: None,
            locked: [false; 4],
        }
    }

    /// Setpoint ceiling for wheel `i` in the current mode.
    fn ceiling(&self, i: usize) -> i16 {
        match self.mode {
            BenchMode::BENCH_MODE_VOLTAGE_OPEN_LOOP => MAX_SETPOINT_MV,
            _ if self.locked[i] => LOCKED_MAX_SETPOINT_MA,
            _ => MAX_SETPOINT_MA,
        }
    }

    /// True if a wheel under test has commutation locked.
    fn any_selected_locked(&self) -> bool {
        (0..4).any(|i| self.wheel_mask & (1 << i) != 0 && self.locked[i])
    }

    /// Armed time limit in effect.
    fn effective_timeout_ms(&self) -> u32 {
        if self.any_selected_locked() {
            self.timeout_ms.min(LOCKED_ARMED_TIMEOUT_MAX_MS)
        } else {
            self.timeout_ms
        }
    }

    /// Takes each motor's reported commutation lock. Called every pass, before
    /// the safety checks.
    fn update_lock_state(&mut self, motors: &[BenchMotor; 4]) {
        for (i, m) in motors.iter().enumerate() {
            let locked = m.read_commutation_locked();
            if locked != self.locked[i] {
                defmt::info!(
                    "bench: {} commutation lock {}",
                    WHEEL_NAMES[i],
                    if locked { "on" } else { "off" }
                );
            }
            self.locked[i] = locked;
        }
    }

    fn arm(&mut self, by_host: bool) {
        if self.mode == BenchMode::BENCH_MODE_OFF || self.wheel_mask == 0 {
            defmt::warn!("bench: not arming, mode off or no wheels selected");
            return;
        }
        if self.pi_request.is_some() || self.lock_request.is_some() {
            defmt::warn!("bench: not arming, a motor parameter request is in progress");
            return;
        }
        if !self.armed {
            self.armed_at = Instant::now();
        }
        self.armed = true;
        self.armed_by_host = by_host;
        self.timed_out = false;
        self.disarmed_on_error = false;
        defmt::info!(
            "bench: ARMED mode {} mask {:04b} setpoints {} profile {} period {}ms cycles {} timeout {}ms",
            self.mode,
            self.wheel_mask,
            self.setpoints,
            self.profile,
            self.period_ms,
            self.cycles,
            self.timeout_ms
        );
    }

    fn disarm(&mut self, why: &str) {
        if self.armed {
            defmt::info!("bench: DISARMED ({})", why);
        }
        self.armed = false;
        self.armed_by_host = false;
    }

    fn elapsed_ms(&self, now: Instant) -> u32 {
        // armed_at can be later than `now`: arm() stamps it mid-pass
        now.saturating_duration_since(self.armed_at).as_millis() as u32
    }

    fn profile_running(&self) -> bool {
        self.armed && self.profile != BenchProfile::BENCH_PROFILE_HOLD
    }

    /// Profile output at `t_ms` after arming for amplitude `amp`.
    fn profile_level(&self, t_ms: u32, amp: f32) -> f32 {
        let phase = (t_ms % self.period_ms) as f32 / self.period_ms as f32;
        match self.profile {
            BenchProfile::BENCH_PROFILE_STEP_TRAIN if phase >= 0.5 => {
                // never past the wheel's own setpoint, which the host writes
                // in the mode's unit each time it arms
                (self.base as f32).min(amp.abs()).copysign(amp)
            }
            _ => amp,
        }
    }

    /// Setpoint each wheel gets this tick.
    fn applied_setpoints(&self, now: Instant) -> [i16; 4] {
        let mut out = [0i16; 4];
        if !self.armed {
            return out;
        }
        let t_ms = self.elapsed_ms(now);
        for (i, sp) in out.iter_mut().enumerate() {
            if self.wheel_mask & (1 << i) != 0 {
                // clamped again here: a lock the motor drops takes the wheel
                // back to the unlocked ceiling at once
                let ceiling = self.ceiling(i);
                *sp = (self.profile_level(t_ms, self.setpoints[i] as f32) as i16)
                    .clamp(-ceiling, ceiling);
            }
        }
        out
    }

    fn safety_checks(&mut self, now: Instant, motors: &[BenchMotor; 4]) {
        if !self.armed {
            return;
        }

        for (i, m) in motors.iter().enumerate() {
            if self.wheel_mask & (1 << i) != 0 && m.read_is_error() {
                defmt::error!("bench: {} reported an error", WHEEL_NAMES[i]);
                self.disarm("motor error");
                self.disarmed_on_error = true;
                return;
            }
        }

        let t_ms = self.elapsed_ms(now);
        if t_ms >= self.effective_timeout_ms() {
            self.disarm("armed timeout");
            self.timed_out = true;
            return;
        }

        if self.profile_running()
            && self.cycles > 0
            && t_ms >= self.cycles.saturating_mul(self.period_ms)
        {
            self.disarm("profile complete");
            return;
        }

        if self.armed_by_host && !usb_link::is_connected() {
            self.disarm("host disconnected");
        }
    }

    fn state_bits(&self) -> u8 {
        let mut bits = 0u32;
        if self.armed {
            bits |= BENCH_STATE_ARMED;
        }
        if self.profile_running() {
            bits |= BENCH_STATE_PROFILE_RUNNING;
        }
        if self.timed_out {
            bits |= BENCH_STATE_TIMED_OUT;
        }
        if self.disarmed_on_error {
            bits |= BENCH_STATE_DISARMED_ON_ERROR;
        }
        if self.any_selected_locked() {
            bits |= BENCH_STATE_COMMUTATION_LOCK;
        }
        bits as u8
    }

    ////////////////////////////
    //  parameter interface   //
    ////////////////////////////

    /// Response for the host, or None when the response is deferred until the
    /// motor answers (MOTOR_CURRENT_PI; see `service_pi_request`).
    fn handle_parameter(
        &mut self,
        cmd: &ParameterCommand,
        now: Instant,
    ) -> Option<ParameterCommand> {
        if cmd.parameter_name == ParameterName::MOTOR_CURRENT_PI {
            return self.start_pi_request(cmd, now);
        }
        if cmd.parameter_name == ParameterName::BENCH_COMMUTATION_LOCK {
            return self.start_lock_request(cmd, now);
        }

        let mut resp = *cmd;
        let is_write = match cmd.command_code {
            ParameterCommandCode::PCC_WRITE => true,
            ParameterCommandCode::PCC_READ => false,
            _ => {
                resp.command_code = ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME;
                return Some(resp);
            }
        };

        let result = match cmd.parameter_name {
            ParameterName::BENCH_WHEEL_TORQUE => {
                if cmd.data_format != ParameterDataFormat::VEC7_F32 {
                    Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME)
                } else {
                    // SAFETY: format checked
                    let v = unsafe { cmd.data.vec7_f32 };
                    let res = if is_write {
                        self.write_torque(&v)
                    } else {
                        Ok(())
                    };
                    resp.data.vec7_f32 = self.read_torque();
                    res
                }
            }
            ParameterName::BENCH_WHEEL_PROFILE => {
                if cmd.data_format != ParameterDataFormat::VEC5_F32 {
                    Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME)
                } else {
                    // SAFETY: format checked
                    let v = unsafe { cmd.data.vec5_f32 };
                    let res = if is_write {
                        self.write_profile(&v)
                    } else {
                        Ok(())
                    };
                    resp.data.vec5_f32 = self.read_profile();
                    res
                }
            }
            _ => Err(ParameterCommandCode::PCC_NACK_INVALID_NAME),
        };

        resp.command_code = match result {
            Ok(()) => ParameterCommandCode::PCC_ACK,
            Err(code) => code,
        };
        Some(resp)
    }

    fn start_pi_request(
        &mut self,
        cmd: &ParameterCommand,
        now: Instant,
    ) -> Option<ParameterCommand> {
        let mut resp = *cmd;
        let mut nack = |code| {
            resp.command_code = code;
            Some(resp)
        };

        if cmd.data_format != ParameterDataFormat::VEC6_F32 {
            return nack(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }
        let is_write = match cmd.command_code {
            ParameterCommandCode::PCC_WRITE => true,
            ParameterCommandCode::PCC_READ => false,
            _ => return nack(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME),
        };
        if self.pi_request.is_some() || self.lock_request.is_some() {
            return nack(ParameterCommandCode::PCC_NACK_NOT_ALLOWED);
        }

        // SAFETY: format checked
        let v = unsafe { cmd.data.vec6_f32 };
        let Some(motor) = exact_int(v[0]).filter(|i| (0..4).contains(i)) else {
            return nack(ParameterCommandCode::PCC_NACK_INVALID_VALUE);
        };

        let write = if is_write {
            let bounds = [PI_KP_MAX, PI_KI_MAX, PI_ILIM_MAX, PI_ANTI_JITTER_MAX];
            let mut values = [0i32; PI_PARAMS.len()];
            for i in 0..bounds.len() {
                match exact_int(v[1 + i]) {
                    Some(x) if (0..=bounds[i]).contains(&x) => values[i] = x,
                    _ => return nack(ParameterCommandCode::PCC_NACK_INVALID_VALUE),
                }
            }
            match exact_int(v[5]) {
                Some(n)
                    if (FILTER_LEN_MIN..=FILTER_LEN_MAX).contains(&n)
                        && (n as u32).is_power_of_two() =>
                {
                    values[4] = n
                }
                _ => return nack(ParameterCommandCode::PCC_NACK_INVALID_VALUE),
            }
            // the motors must already be off, and have been for a moment
            if self.armed
                || self.mode != BenchMode::BENCH_MODE_OFF
                || now.saturating_duration_since(self.last_active).as_millis()
                    < PI_WRITE_OFF_SETTLE_MS
            {
                return nack(ParameterCommandCode::PCC_NACK_NOT_ALLOWED);
            }
            Some(values)
        } else {
            None
        };

        defmt::info!(
            "bench: current PI {} for {}: {}",
            if is_write { "write" } else { "read" },
            WHEEL_NAMES[motor as usize],
            write
        );
        self.pi_request = Some(PiRequest {
            cmd: *cmd,
            motor: motor as usize,
            write,
            next_send: 0,
            deadline: now + Duration::from_millis(PI_REQUEST_TIMEOUT_MS),
        });
        None
    }

    /// Called once per motor command tick (1 kHz): sends the next parameter to
    /// the motor, then answers the host once the motor has reported all four.
    fn service_pi_request(
        &mut self,
        now: Instant,
        motors: &mut [BenchMotor; 4],
    ) -> Option<ParameterCommand> {
        let req = self.pi_request.as_mut()?;
        let motor = &mut motors[req.motor];

        if req.next_send < PI_PARAMS.len() {
            if req.next_send == 0 {
                motor.clear_current_pi_readback();
            }
            let param = PI_PARAMS[req.next_send];
            match req.write {
                Some(values) => motor.send_param_write_i32(param, values[req.next_send]),
                None => motor.send_param_read(param),
            }
            req.next_send += 1;
            return None;
        }

        let readback = motor.read_current_pi_readback();
        let complete = readback.iter().all(|r| r.is_some());
        if !complete && now < req.deadline {
            return None;
        }

        let mut resp = req.cmd;
        let values = readback.map(|r| r.unwrap_or(-1));
        resp.data.vec6_f32 = [
            req.motor as f32,
            values[0] as f32,
            values[1] as f32,
            values[2] as f32,
            values[3] as f32,
            values[4] as f32,
        ];
        resp.command_code = if !complete {
            ParameterCommandCode::PCC_NACK_NO_RESPONSE
        } else if req.write.is_some_and(|w| w != values) {
            ParameterCommandCode::PCC_NACK_INVALID_VALUE
        } else {
            ParameterCommandCode::PCC_ACK
        };
        defmt::info!(
            "bench: current PI {} reports {} ({})",
            WHEEL_NAMES[req.motor],
            values,
            resp.command_code
        );
        self.pi_request = None;
        Some(resp)
    }

    fn start_lock_request(
        &mut self,
        cmd: &ParameterCommand,
        now: Instant,
    ) -> Option<ParameterCommand> {
        let mut resp = *cmd;
        let mut nack = |code| {
            resp.command_code = code;
            Some(resp)
        };

        if cmd.data_format != ParameterDataFormat::VEC2_F32 {
            return nack(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }
        let is_write = match cmd.command_code {
            ParameterCommandCode::PCC_WRITE => true,
            ParameterCommandCode::PCC_READ => false,
            _ => return nack(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME),
        };
        if self.pi_request.is_some() || self.lock_request.is_some() {
            return nack(ParameterCommandCode::PCC_NACK_NOT_ALLOWED);
        }

        // SAFETY: format checked
        let v = unsafe { cmd.data.vec2_f32 };
        let Some(motor) = exact_int(v[0]).filter(|i| (0..4).contains(i)) else {
            return nack(ParameterCommandCode::PCC_NACK_INVALID_VALUE);
        };

        let write = if is_write {
            let Some(code) = exact_int(v[1]).filter(|c| (0..=LOCK_HALL_CODE_MAX).contains(c))
            else {
                return nack(ParameterCommandCode::PCC_NACK_INVALID_VALUE);
            };
            // the motors must already be off, and have been for a moment
            if self.armed
                || self.mode != BenchMode::BENCH_MODE_OFF
                || now.saturating_duration_since(self.last_active).as_millis()
                    < PI_WRITE_OFF_SETTLE_MS
            {
                return nack(ParameterCommandCode::PCC_NACK_NOT_ALLOWED);
            }
            Some(code)
        } else {
            None
        };

        defmt::info!(
            "bench: commutation lock {} for {}: {}",
            if is_write { "write" } else { "read" },
            WHEEL_NAMES[motor as usize],
            write
        );
        self.lock_request = Some(LockRequest {
            cmd: *cmd,
            motor: motor as usize,
            write,
            sent: false,
            deadline: now + Duration::from_millis(LOCK_REQUEST_TIMEOUT_MS),
        });
        None
    }

    /// Called once per motor command tick (1 kHz): sends the lock read or write,
    /// then answers the host once the motor reports the value in effect.
    fn service_lock_request(
        &mut self,
        now: Instant,
        motors: &mut [BenchMotor; 4],
    ) -> Option<ParameterCommand> {
        let req = self.lock_request.as_mut()?;
        let motor = &mut motors[req.motor];

        if !req.sent {
            motor.clear_commutation_lock_readback();
            match req.write {
                Some(code) => {
                    motor.send_param_write_i32(CcmParameter::CCM_PARAM_COMMUTATION_LOCK, code)
                }
                None => motor.send_param_read(CcmParameter::CCM_PARAM_COMMUTATION_LOCK),
            }
            req.sent = true;
            return None;
        }

        let readback = motor.read_commutation_lock_readback();
        if readback.is_none() && now < req.deadline {
            return None;
        }

        let mut resp = req.cmd;
        let value = readback.unwrap_or(-1);
        resp.data.vec2_f32 = [req.motor as f32, value as f32];
        resp.command_code = if readback.is_none() {
            ParameterCommandCode::PCC_NACK_NO_RESPONSE
        } else if req.write.is_some_and(|w| w != value) {
            ParameterCommandCode::PCC_NACK_INVALID_VALUE
        } else {
            ParameterCommandCode::PCC_ACK
        };
        defmt::info!(
            "bench: commutation lock {} reports {} ({})",
            WHEEL_NAMES[req.motor],
            value,
            resp.command_code
        );
        self.lock_request = None;
        Some(resp)
    }

    fn read_torque(&self) -> [f32; 7] {
        [
            self.wheel_mask as f32,
            self.mode as f32,
            if self.armed { 1.0 } else { 0.0 },
            self.setpoints[0] as f32,
            self.setpoints[1] as f32,
            self.setpoints[2] as f32,
            self.setpoints[3] as f32,
        ]
    }

    fn write_torque(&mut self, v: &[f32; 7]) -> Result<(), ParameterCommandCode::Type> {
        if v.iter().any(|x| !x.is_finite()) {
            return Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }
        let mask = v[0] as i32;
        let mode = v[1] as i32;
        if !(0..=15).contains(&mask)
            || !(BenchMode::BENCH_MODE_OFF as i32..=BenchMode::BENCH_MODE_VOLTAGE_OPEN_LOOP as i32)
                .contains(&mode)
        {
            return Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }

        // a mode change disarms first, so a setpoint is never reinterpreted
        // in the other unit while live
        if mode as u8 != self.mode {
            self.disarm("mode change");
        }
        self.mode = mode as u8;
        self.wheel_mask = mask as u8;

        for i in 0..4 {
            let ceiling = self.ceiling(i) as f32;
            self.setpoints[i] = v[3 + i].clamp(-ceiling, ceiling) as i16;
        }

        if v[2] != 0.0 {
            self.arm(true);
        } else {
            self.disarm("host");
        }
        Ok(())
    }

    fn read_profile(&self) -> [f32; 5] {
        [
            self.profile as f32,
            self.period_ms as f32,
            self.cycles as f32,
            self.timeout_ms as f32,
            self.base as f32,
        ]
    }

    fn write_profile(&mut self, v: &[f32; 5]) -> Result<(), ParameterCommandCode::Type> {
        if v.iter().any(|x| !x.is_finite()) {
            return Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }
        let profile = v[0] as i32;
        if !(BenchProfile::BENCH_PROFILE_HOLD as i32
            ..=BenchProfile::BENCH_PROFILE_STEP_TRAIN as i32)
            .contains(&profile)
        {
            return Err(ParameterCommandCode::PCC_NACK_INVALID_TYPE_FOR_NAME);
        }

        self.profile = profile as u8;
        self.period_ms = (v[1] as u32).clamp(PROFILE_PERIOD_MIN_MS, PROFILE_PERIOD_MAX_MS);
        self.cycles = v[2].max(0.0) as u32;
        self.timeout_ms = (v[3] as u32).clamp(1, ARMED_TIMEOUT_MAX_MS);
        // the highest ceiling of any mode; applied_setpoints caps it per wheel
        self.base = v[4].clamp(0.0, MAX_SETPOINT_MV.max(LOCKED_MAX_SETPOINT_MA) as f32) as i16;
        // restart the profile (and the armed timer) from its start
        self.armed_at = Instant::now();
        Ok(())
    }
}

#[embassy_executor::main]
async fn main(main_spawner: embassy_executor::Spawner) {
    let sys_config = get_system_config();
    let p = embassy_stm32::init(sys_config);

    defmt::info!("embassy HAL configured.");

    interrupt::InterruptExt::set_priority(
        embassy_stm32::interrupt::CEC,
        embassy_stm32::interrupt::Priority::P7,
    );
    let uart_queue_spawner = UART_QUEUE_EXECUTOR.start(Interrupt::CEC);

    // Buttons: active low with internal pull-up
    let btn_enter = Input::new(p.PE11, Pull::Up);
    let btn_left = Input::new(p.PE12, Pull::Up);
    let btn_right = Input::new(p.PE13, Pull::Up);
    let btn_up = Input::new(p.PE14, Pull::Up);
    let btn_down = Input::new(p.PE15, Pull::Up);

    // Robot id and team switches, read as in the control image's user_io_task
    let robot_id_pins: [Peri<'static, AnyPin>; 4] =
        [p.PD0.into(), p.PD1.into(), p.PG10.into(), p.PG11.into()];
    let robot_id_rotary = RotaryEncoder::new_from_pins(robot_id_pins, Pull::None, None);
    let team_color_pins: [Peri<'static, AnyPin>; 2] = [p.PB11.into(), p.PB10.into()];
    let team_color_dip = DipSwitch::new_from_pins(team_color_pins, Pull::None, Some([false, true]));

    usb_link::start(
        main_spawner,
        p.USB_OTG_HS,
        UsbIrqs,
        p.PA12,
        p.PA11,
        robot_id_rotary,
        team_color_dip,
    );

    let initial_uart_config = stm32_interface::get_bootloader_uart_config();

    let fl_uart = Uart::new(
        p.UART7,
        p.PF6,
        p.PF7,
        p.DMA1_CH0,
        p.DMA1_CH1,
        SystemIrqs,
        initial_uart_config,
    )
    .unwrap();
    let fr_uart = Uart::new(
        p.USART3,
        p.PD9,
        p.PD8,
        p.DMA1_CH6,
        p.DMA1_CH7,
        SystemIrqs,
        initial_uart_config,
    )
    .unwrap();
    let br_uart = Uart::new(
        p.USART6,
        p.PC7,
        p.PC6,
        p.DMA1_CH4,
        p.DMA1_CH5,
        SystemIrqs,
        initial_uart_config,
    )
    .unwrap();
    let bl_uart = Uart::new(
        p.USART10,
        p.PE2,
        p.PE3,
        p.DMA1_CH2,
        p.DMA1_CH3,
        SystemIrqs,
        initial_uart_config,
    )
    .unwrap();

    FRONT_LEFT_IDLE_BUFFERED_UART.init();
    FRONT_RIGHT_IDLE_BUFFERED_UART.init();
    BACK_RIGHT_IDLE_BUFFERED_UART.init();
    BACK_LEFT_IDLE_BUFFERED_UART.init();

    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, FRONT_LEFT, fl_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, FRONT_RIGHT, fr_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, BACK_RIGHT, br_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, BACK_LEFT, bl_uart);

    // FL=0, BL=1, BR=2, FR=3
    let mut motors: [BenchMotor; 4] = [
        BenchMotor::new_from_pins(
            &FRONT_LEFT_IDLE_BUFFERED_UART,
            FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PF5.into(),
            p.PF4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        BenchMotor::new_from_pins(
            &BACK_LEFT_IDLE_BUFFERED_UART,
            BACK_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            BACK_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PE5.into(),
            p.PE4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        BenchMotor::new_from_pins(
            &BACK_RIGHT_IDLE_BUFFERED_UART,
            BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PG7.into(),
            p.PG8.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        BenchMotor::new_from_pins(
            &FRONT_RIGHT_IDLE_BUFFERED_UART,
            FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PB12.into(),
            p.PB13.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
    ];

    defmt::info!("Flashing motors...");
    for (i, motor) in motors.iter_mut().enumerate() {
        if motor.init_default_firmware_image(true).await.is_ok() {
            defmt::info!("motor {} ({}) flashed.", i, WHEEL_NAMES[i]);
        } else {
            defmt::error!("motor {} ({}) failed to flash!", i, WHEEL_NAMES[i]);
        }
    }

    for motor in motors.iter_mut() {
        motor.set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
        motor.set_current_setpoint(0);
        motor.set_setpoint(0.0);
        motor.set_telemetry_enabled(true);
        motor.set_motion_enabled(true);
    }
    for motor in motors.iter_mut() {
        motor.reset().await;
    }
    Timer::after_millis(100).await;

    if let Some(limit_ma) = TLIM_TEST_MOTION_CURRENT_LIMIT_MA {
        defmt::warn!(
            "TEST BUILD: motor motion current limit set to {} mA",
            limit_ma
        );
        for motor in motors.iter_mut() {
            motor.send_param_write_f32(CcmParameter::CCM_PARAM_MOTION_CURRENT_LIMIT, limit_ma);
            Timer::after_millis(2).await;
        }
    }

    let mut bench = Bench::new();
    let mut selected_wheel: usize = 0;

    let mut ctr: u32 = 0;
    let mut basic_seq: u8 = 0;
    let mut last_stats = usb_link::stats();

    // button state
    let mut prev_left = false;
    let mut prev_right = false;
    let mut cd_left: u32 = 0;
    let mut cd_right: u32 = 0;
    let mut held_enter: u32 = 0;
    let mut enter_consumed = false;
    let mut held_up: u32 = 0;
    let mut held_down: u32 = 0;

    defmt::info!("Wheel torque bench ready. Waiting for a host, or use the board buttons.");

    let mut ticker = Ticker::every(Duration::from_micros(TICK_US));
    // longest single loop pass since the last stats line, in us
    let mut loop_busy_max_us: u64 = 0;
    loop {
        let now = Instant::now();

        for motor in motors.iter_mut() {
            motor.process_packets();
        }

        //////////////////////////
        //  host parameters     //
        //////////////////////////

        while let Some(cmd) = usb_link::try_recv_parameter() {
            if let Some(resp) = bench.handle_parameter(&cmd, now) {
                usb_link::send_parameter_response(&resp);
            }
        }

        bench.update_lock_state(&motors);
        bench.safety_checks(now, &motors);
        if bench.armed || bench.mode != BenchMode::BENCH_MODE_OFF {
            bench.last_active = now;
        }

        //////////////////////////
        //  buttons (fallback)  //
        //////////////////////////

        cd_left = cd_left.saturating_sub(1);
        cd_right = cd_right.saturating_sub(1);

        let now_enter = btn_enter.is_low();
        let now_left = btn_left.is_low();
        let now_right = btn_right.is_low();

        if now_enter {
            held_enter += 1;
            if held_enter == BTN_LONG_PRESS && !enter_consumed {
                enter_consumed = true;
                bench.disarm("mode switch");
                bench.mode = if bench.mode == BenchMode::BENCH_MODE_CURRENT {
                    BenchMode::BENCH_MODE_VOLTAGE_OPEN_LOOP
                } else {
                    BenchMode::BENCH_MODE_CURRENT
                };
                bench.setpoints = [0; 4];
                defmt::info!("bench: mode {}, setpoints zeroed", bench.mode);
            }
        } else {
            if held_enter > 0 && !enter_consumed {
                if bench.armed {
                    bench.disarm("button");
                } else {
                    bench.arm(false);
                }
            }
            held_enter = 0;
            enter_consumed = false;
        }

        let mut new_wheel = None;
        if now_right && !prev_right && cd_right == 0 {
            cd_right = BTN_COOLDOWN;
            new_wheel = Some(CW_NEXT[selected_wheel]);
        }
        if now_left && !prev_left && cd_left == 0 {
            cd_left = BTN_COOLDOWN;
            new_wheel = Some(CCW_NEXT[selected_wheel]);
        }
        if let Some(w) = new_wheel {
            selected_wheel = w;
            bench.disarm("wheel change");
            bench.wheel_mask = 1 << w;
            bench.setpoints = [0; 4];
            defmt::info!("bench: wheel {}", WHEEL_NAMES[w]);
        }
        prev_left = now_left;
        prev_right = now_right;

        let step_up = button_step(btn_up.is_low(), &mut held_up);
        let step_down = button_step(btn_down.is_low(), &mut held_down);
        if step_up || step_down {
            let step = if bench.mode == BenchMode::BENCH_MODE_VOLTAGE_OPEN_LOOP {
                VOLTAGE_STEP_MV
            } else {
                CURRENT_STEP_MA
            };
            for i in 0..4 {
                if bench.wheel_mask & (1 << i) != 0 {
                    let ceiling = bench.ceiling(i);
                    let cur = bench.setpoints[i];
                    bench.setpoints[i] = if step_up {
                        cur.saturating_add(step)
                    } else {
                        cur.saturating_sub(step)
                    }
                    .clamp(-ceiling, ceiling);
                }
            }
            defmt::info!("bench: setpoints {}", bench.setpoints);
        }

        //////////////////////////
        //  motor commands      //
        //////////////////////////

        let applied = bench.applied_setpoints(now);
        for (i, motor) in motors.iter_mut().enumerate() {
            match bench.mode {
                BenchMode::BENCH_MODE_CURRENT => {
                    motor.set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                    motor.set_current_setpoint(applied[i]);
                    motor.set_setpoint(0.0);
                }
                BenchMode::BENCH_MODE_VOLTAGE_OPEN_LOOP => {
                    motor.set_motion_type(CcmMotionControlType::CCM_MCT_VOLTAGE_OPENLOOP);
                    motor.set_setpoint(applied[i] as f32);
                    motor.set_current_setpoint(0);
                }
                _ => {
                    motor.set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                    motor.set_setpoint(0.0);
                    motor.set_current_setpoint(0);
                }
            }
        }

        if ctr.is_multiple_of(2) {
            for motor in motors.iter_mut() {
                motor.send_motion_command();
            }
            if let Some(resp) = bench.service_pi_request(now, &mut motors) {
                usb_link::send_parameter_response(&resp);
            }
            if let Some(resp) = bench.service_lock_request(now, &mut motors) {
                usb_link::send_parameter_response(&resp);
            }

            //////////////////////
            //  telemetry       //
            //////////////////////

            let ms = ctr / 2;
            let timestamp_us = now.as_micros();
            let ext = extended_telemetry_from_wheels(
                timestamp_us,
                PowerTelemetry::default(),
                motors.each_ref(),
            );
            let bench_telem = BenchTelemetry {
                timestamp_us_lo: ext.timestamp_us_lo,
                timestamp_us_hi: ext.timestamp_us_hi,
                mode: bench.mode,
                state: bench.state_bits(),
                wheel_mask: bench.wheel_mask,
                profile: bench.profile,
                motor_seq: motors.each_ref().map(|m| m.get_latest_state_seqnum()),
                applied_setpoint: applied,
            };
            usb_link::send(CommandCode::CC_CONTROL_DEBUG_TELEMETRY, &ext);
            usb_link::send(CommandCode::CC_BENCH_TELEMETRY, &bench_telem);

            if ms.is_multiple_of(BASIC_TELEM_INTERVAL_MS) {
                usb_link::send(
                    CommandCode::CC_TELEMETRY,
                    &basic_telemetry(basic_seq, &motors),
                );
                basic_seq = basic_seq.wrapping_add(1);
            }

            if ms.is_multiple_of(LINK_STATS_INTERVAL_MS) {
                let s = usb_link::stats();
                let bytes_per_s = s.tx_bytes.wrapping_sub(last_stats.tx_bytes) as f32
                    * (1000.0 / LINK_STATS_INTERVAL_MS as f32);
                defmt::info!("bench: longest loop pass {} us", loop_busy_max_us);
                loop_busy_max_us = 0;
                defmt::info!(
                    "usb_link: {} B/s ({}% of full speed bulk), {} pkt/s, dropped {} (+{}), queue high water {}, rx {} crc_err {} framing_err {} unhandled {}",
                    bytes_per_s,
                    bytes_per_s / USB_FS_BULK_BYTES_PER_S * 100.0,
                    s.tx_packets.wrapping_sub(last_stats.tx_packets),
                    s.tx_dropped,
                    s.tx_dropped.wrapping_sub(last_stats.tx_dropped),
                    s.tx_queue_high_water,
                    s.rx_packets,
                    s.rx_crc_errors,
                    s.rx_framing_errors,
                    s.rx_unhandled
                );
                last_stats = s;
            }
        }

        ctr = ctr.wrapping_add(1);
        loop_busy_max_us = loop_busy_max_us.max((Instant::now() - now).as_micros());
        ticker.next().await;
    }
}

/// Motor error flags only; the bench runs no state estimate or power board.
fn basic_telemetry(seq: u8, motors: &[BenchMotor; 4]) -> BasicTelemetry {
    let mut t = BasicTelemetry {
        transmission_sequence_number: seq,
        ..Default::default()
    };
    t.set_motor_fl_general_error(motors[0].read_is_error() as u32);
    t.set_motor_fl_hall_error(motors[0].check_hall_error() as u32);
    t.set_motor_bl_general_error(motors[1].read_is_error() as u32);
    t.set_motor_bl_hall_error(motors[1].check_hall_error() as u32);
    t.set_motor_br_general_error(motors[2].read_is_error() as u32);
    t.set_motor_br_hall_error(motors[2].check_hall_error() as u32);
    t.set_motor_fr_general_error(motors[3].read_is_error() as u32);
    t.set_motor_fr_hall_error(motors[3].check_hall_error() as u32);
    t.set_motor_commutation_lock(motors.iter().any(|m| m.read_commutation_locked()) as u32);
    t
}

/// The integer a parameter value carries, if it is one.
fn exact_int(v: f32) -> Option<i32> {
    if v.is_finite() && v == (v as i32) as f32 {
        Some(v as i32)
    } else {
        None
    }
}

/// Edge-plus-hold-repeat for a single button.
fn button_step(pressed: bool, held_ticks: &mut u32) -> bool {
    if !pressed {
        *held_ticks = 0;
        return false;
    }
    let prev = *held_ticks;
    *held_ticks = prev + 1;
    if prev == 0 {
        return true;
    }
    if prev < BTN_REPEAT_DELAY {
        return false;
    }
    (prev - BTN_REPEAT_DELAY).is_multiple_of(BTN_REPEAT_PERIOD)
}
