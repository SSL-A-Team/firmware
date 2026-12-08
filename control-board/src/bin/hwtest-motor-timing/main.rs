//! Motor controller communication timing test.
//!
//! Measures, per wheel, how regularly the wheel motor controllers send their
//! telemetry responses, from two independent clocks:
//!
//! - `rx`: arrival interval on the control board, stamped with `Instant::now()`
//!   (1 MHz tick) as each idle-line frame is dequeued. Includes motor loop
//!   jitter, UART transfer, and control board queue latency.
//! - `mc`: send interval on the motor controller, from `CcmResponse::timestamp`,
//!   which carries the motor's 40 kHz PWM period count (25 us per count). This
//!   is the motor main loop pass time, on the motor's own (HSE crystal) clock.
//! - `d`:  `rx - mc` per packet. Its spread is the link + queue jitter; its mean
//!   is the clock rate difference (about 1 us per 1000 ppm of clock error).
//! - `ppm`: cumulative motor clock error vs the control board clock.
//!
//! Acceptance: every interval of every wheel within 1000 us +- 100 us, with no
//! lost packets. Each window reports PASS/FAIL for both `rx` and `mc`.
//!
//! Hall vs encoder: each telemetry frame carries two independent motor shaft
//! velocity estimates, `hall_vel_est_drads` (hall edge period) and
//! `wheel_vel_rads` (encoder, filtered). A `VEL` line per wheel per window
//! compares them, to catch a wheel running away on a bad estimate.
//!
//! Profiling: each telemetry frame also carries one multiplexed main loop
//! profiling value (CcmProfSlot). A `PRF` line per wheel per window gives the
//! worst stage times, interrupt cost and overrun ticks.
//!
//! Buttons:
//!   LEFT / RIGHT  cycle mode (OFF, CURRENT 0 mA, CURRENT spin, VEL_CURRENT spin)
//!   UP / DOWN     adjust the spin setpoint for the active spin mode
//!   CENTER        toggle command burst (two commands back-to-back per ms)
//!   BACK          reset the cumulative statistics
//!
//! The spin modes drive all four wheels: put the robot on a stand.

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(sync_unsafe_cell)]

use core::cell::RefCell;

use ateam_common_packets::bindings::{
    CcmCurrentSenseTelemetry, CcmCurrentTelemetry, CcmMotionControlType, CcmMotionTelemetry,
    CcmProfSlot, CcmResponse, CcmResponseType::CCM_RESP_TELEM, CcmTelemetry, CcmVelocityTelemetry,
    CCM_PROF_CYCLES_PER_US, CCM_RESP_TIMESTAMP_US_PER_COUNT,
};
use ateam_lib_stm32::{
    drivers::boot::stm32_interface, idle_buffered_uart_spawn_tasks, static_idle_buffered_uart,
    uart::queue::UartReadQueue,
};
use embassy_executor::InterruptExecutor;
use embassy_stm32::{
    gpio::{Input, Pull},
    interrupt,
    pac::Interrupt,
    usart::Uart,
};
use embassy_sync::blocking_mutex::{raw::CriticalSectionRawMutex, Mutex};

use defmt_rtt as _;

use ateam_control_board::{
    get_system_config, include_external_cpp_bin, motor::CurrentControlledMotor, SystemIrqs,
};

use embassy_time::{Duration, Instant, Ticker, Timer};
use panic_probe as _;

static UART_QUEUE_EXECUTOR: InterruptExecutor = InterruptExecutor::new();

include_external_cpp_bin! {CURRENT_CONTROLLED_WHEEL_IMAGE, "wheel-torque.bin"}

const MAX_TX_PACKET_SIZE: usize = 80;
const TX_BUF_DEPTH: usize = 5;
const MAX_RX_PACKET_SIZE: usize = core::mem::size_of::<CcmResponse>();
const RX_BUF_DEPTH: usize = 5;

static_idle_buffered_uart!(FRONT_LEFT,  MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(FRONT_RIGHT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_RIGHT,  MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_LEFT,   MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, false, #[link_section = ".axisram.buffers"]);

#[allow(non_snake_case)]
#[interrupt]
unsafe fn CEC() {
    UART_QUEUE_EXECUTOR.on_interrupt();
}

// Standard coordinate convention: FL=0, BL=1, BR=2, FR=3
const WHEEL_NAMES: [&str; 4] = ["FL", "BL", "BR", "FR"];

type LLMotor = CurrentControlledMotor<
    'static,
    MAX_RX_PACKET_SIZE,
    MAX_TX_PACKET_SIZE,
    RX_BUF_DEPTH,
    TX_BUF_DEPTH,
    false,
>;
type MotorReadQueue = UartReadQueue<MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, false>;

/////////////////////
//  configuration  //
/////////////////////

/// Motor command period, matching the control task (DEFAULT_CONTROL_DT_US).
const CMD_PERIOD_US: u64 = 1000;
/// Statistics window and report period.
const REPORT_PERIOD_MS: u32 = 1000;
/// Print the cumulative summary every this many windows.
const TOTAL_REPORT_EVERY: u32 = 5;

/// Run the AUTO_STEPS sequence instead of waiting for buttons. Each step lasts
/// AUTO_STEP_S seconds: one settle window, then totals printed every
/// TOTAL_REPORT_EVERY seconds. After the last step the motors are turned off.
const AUTO_SEQUENCE: bool = false;
// one settle window, three totals periods, then two more windows so the last
// VTOT and PTOT lines print before the step changes
const AUTO_STEP_S: u32 = 1 + 3 * TOTAL_REPORT_EVERY + 2;
/// (mode, burst). Spin steps use the default spin setpoints.
const AUTO_STEPS: [(Mode, bool); 5] = [
    (Mode::Off, false),
    (Mode::CurrentZero, false),
    (Mode::CurrentSpin, false),
    (Mode::VelCurrentSpin, false),
    (Mode::VelCurrentSpin, true),
];

/// Print per wheel WIN lines on non-totals windows. Off by default: with the
/// VEL lines every window that is too much for the RTT buffer.
const PRINT_WIN_LINES: bool = false;

/// Hall and encoder velocity disagree when they differ by more than this
/// floor plus a fraction of the encoder speed (motor shaft rad/s). The floor
/// covers hall quantization at low speed; the fraction covers the encoder IIR
/// lag against the unfiltered hall estimate while accelerating.
const VEL_MISMATCH_FLOOR_RADS: f32 = 5.0;
const VEL_MISMATCH_FRAC: f32 = 0.25;

/// Acceptance band for every interval, us.
const NOMINAL_US: u32 = 1000;
const TOLERANCE_US: u32 = 100;

/// Motor PWM period, us per `CcmResponse::timestamp` count (40 kHz).
const MOTOR_US_PER_COUNT: u32 = CCM_RESP_TIMESTAMP_US_PER_COUNT;

const SPIN_CURRENT_DEFAULT_MA: i16 = 300;
const SPIN_CURRENT_STEP_MA: i16 = 50;
const SPIN_CURRENT_MAX_MA: i16 = 1500;
const SPIN_VEL_DEFAULT_RADS: f32 = 20.0;
const SPIN_VEL_STEP_RADS: f32 = 5.0;
const SPIN_VEL_MAX_RADS: f32 = 80.0;

/// Interval histogram upper bounds (exclusive), us. Bin 1 is the acceptance band.
const BIN_EDGES_US: [u32; 4] = [
    NOMINAL_US - TOLERANCE_US,
    NOMINAL_US + TOLERANCE_US + 1,
    1500,
    2000,
];
const NUM_BINS: usize = BIN_EDGES_US.len() + 1;

//////////////////
//  statistics  //
//////////////////

#[derive(Clone, Copy)]
struct IntervalStats {
    n: u32,
    sum: u64,
    sumsq: u64,
    min: u32,
    max: u32,
    bins: [u32; NUM_BINS],
}

impl IntervalStats {
    const fn new() -> Self {
        Self {
            n: 0,
            sum: 0,
            sumsq: 0,
            min: u32::MAX,
            max: 0,
            bins: [0; NUM_BINS],
        }
    }

    fn add(&mut self, us: u32) {
        self.n += 1;
        self.sum += us as u64;
        self.sumsq += (us as u64) * (us as u64);
        self.min = self.min.min(us);
        self.max = self.max.max(us);
        let bin = BIN_EDGES_US
            .iter()
            .position(|&edge| us < edge)
            .unwrap_or(NUM_BINS - 1);
        self.bins[bin] += 1;
    }

    fn merge(&mut self, other: &Self) {
        self.n += other.n;
        self.sum += other.sum;
        self.sumsq += other.sumsq;
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
        for (a, b) in self.bins.iter_mut().zip(other.bins.iter()) {
            *a += *b;
        }
    }

    fn mean(&self) -> f32 {
        if self.n == 0 {
            return 0.0;
        }
        (self.sum as f64 / self.n as f64) as f32
    }

    fn std(&self) -> f32 {
        if self.n < 2 {
            return 0.0;
        }
        let n = self.n as f64;
        let mean = self.sum as f64 / n;
        let var = (self.sumsq as f64 / n) - mean * mean;
        if var > 0.0 {
            libm::sqrt(var) as f32
        } else {
            0.0
        }
    }

    fn min_or_zero(&self) -> u32 {
        if self.n == 0 {
            0
        } else {
            self.min
        }
    }

    /// Every interval inside the acceptance band.
    fn in_band(&self) -> bool {
        self.n > 0 && self.min >= NOMINAL_US - TOLERANCE_US && self.max <= NOMINAL_US + TOLERANCE_US
    }

    fn in_band_pct(&self) -> f32 {
        if self.n == 0 {
            return 0.0;
        }
        100.0 * self.bins[1] as f32 / self.n as f32
    }
}

#[derive(Clone, Copy)]
struct SignedStats {
    n: u32,
    sum: i64,
    min: i32,
    max: i32,
}

impl SignedStats {
    const fn new() -> Self {
        Self {
            n: 0,
            sum: 0,
            min: i32::MAX,
            max: i32::MIN,
        }
    }

    fn add(&mut self, v: i32) {
        self.n += 1;
        self.sum += v as i64;
        self.min = self.min.min(v);
        self.max = self.max.max(v);
    }

    fn merge(&mut self, other: &Self) {
        self.n += other.n;
        self.sum += other.sum;
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }

    fn mean(&self) -> f32 {
        if self.n == 0 {
            0.0
        } else {
            self.sum as f32 / self.n as f32
        }
    }

    fn min_or_zero(&self) -> i32 {
        if self.n == 0 {
            0
        } else {
            self.min
        }
    }

    fn max_or_zero(&self) -> i32 {
        if self.n == 0 {
            0
        } else {
            self.max
        }
    }
}

/// One telemetry frame's velocity and fault fields.
#[derive(Clone, Copy)]
struct VelSample {
    /// hall estimate, motor shaft rad/s
    hall: f32,
    /// encoder estimate, motor shaft rad/s
    enc: f32,
    /// CcmTelemetry error and reset bits, raw
    flags: u16,
}

fn vel_mismatch(err: f32, enc: f32) -> bool {
    libm::fabsf(err) > VEL_MISMATCH_FLOOR_RADS + VEL_MISMATCH_FRAC * libm::fabsf(enc)
}

/// Hall vs encoder agreement. The two estimates may use opposite sign
/// conventions, so both `enc - hall` and `enc + hall` are tracked and the
/// report uses whichever fits better.
#[derive(Clone, Copy)]
struct VelStats {
    n: u32,
    sum_enc: f32,
    sum_hall: f32,
    max_abs_enc: f32,
    max_abs_hall: f32,
    /// [same sign, opposite sign]
    sum_abs_err: [f32; 2],
    mismatches: [u32; 2],
    /// (err, hall, enc) of the largest |err|
    worst: [(f32, f32, f32); 2],
    /// hall reported 0 (no valid estimate) while the encoder said moving
    hall_dropouts: u32,
    flags_or: u16,
}

impl VelStats {
    const fn new() -> Self {
        Self {
            n: 0,
            sum_enc: 0.0,
            sum_hall: 0.0,
            max_abs_enc: 0.0,
            max_abs_hall: 0.0,
            sum_abs_err: [0.0; 2],
            mismatches: [0; 2],
            worst: [(0.0, 0.0, 0.0); 2],
            hall_dropouts: 0,
            flags_or: 0,
        }
    }

    fn add(&mut self, v: &VelSample) {
        self.n += 1;
        self.sum_enc += v.enc;
        self.sum_hall += v.hall;
        self.max_abs_enc = self.max_abs_enc.max(libm::fabsf(v.enc));
        self.max_abs_hall = self.max_abs_hall.max(libm::fabsf(v.hall));
        self.flags_or |= v.flags;
        if v.hall == 0.0 && libm::fabsf(v.enc) > VEL_MISMATCH_FLOOR_RADS {
            self.hall_dropouts += 1;
        }
        for (i, err) in [v.enc - v.hall, v.enc + v.hall].into_iter().enumerate() {
            self.sum_abs_err[i] += libm::fabsf(err);
            if vel_mismatch(err, v.enc) {
                self.mismatches[i] += 1;
            }
            if libm::fabsf(err) > libm::fabsf(self.worst[i].0) {
                self.worst[i] = (err, v.hall, v.enc);
            }
        }
    }

    fn merge(&mut self, o: &Self) {
        self.n += o.n;
        self.sum_enc += o.sum_enc;
        self.sum_hall += o.sum_hall;
        self.max_abs_enc = self.max_abs_enc.max(o.max_abs_enc);
        self.max_abs_hall = self.max_abs_hall.max(o.max_abs_hall);
        self.hall_dropouts += o.hall_dropouts;
        self.flags_or |= o.flags_or;
        for i in 0..2 {
            self.sum_abs_err[i] += o.sum_abs_err[i];
            self.mismatches[i] += o.mismatches[i];
            if libm::fabsf(o.worst[i].0) > libm::fabsf(self.worst[i].0) {
                self.worst[i] = o.worst[i];
            }
        }
    }

    /// 0 if the estimates share a sign convention, 1 if opposite.
    fn sign_idx(&self) -> usize {
        if self.sum_abs_err[1] < self.sum_abs_err[0] {
            1
        } else {
            0
        }
    }
}

/// Main loop profiling, worst case per CcmProfSlot (SysTick cycles) plus
/// overrun ticks accumulated from the cumulative counter.
#[derive(Clone, Copy)]
struct ProfStats {
    max_cyc: [u16; CcmProfSlot::CCM_PROF_NUM_SLOTS as usize],
    overrun_ticks: u32,
    frames: u32,
}

impl ProfStats {
    const fn new() -> Self {
        Self {
            max_cyc: [0; CcmProfSlot::CCM_PROF_NUM_SLOTS as usize],
            overrun_ticks: 0,
            frames: 0,
        }
    }

    fn merge(&mut self, o: &Self) {
        for (a, b) in self.max_cyc.iter_mut().zip(o.max_cyc.iter()) {
            *a = (*a).max(*b);
        }
        self.overrun_ticks += o.overrun_ticks;
        self.frames += o.frames;
    }

    fn us(&self, slot: CcmProfSlot::Type) -> f32 {
        self.max_cyc[slot as usize] as f32 / CCM_PROF_CYCLES_PER_US as f32
    }
}

#[derive(Clone, Copy)]
struct WindowStats {
    /// Telemetry packets received.
    packets: u32,
    /// Packets missing per sequence number gaps.
    lost: u32,
    /// Frames of the wrong length (merged or split idle-line frames).
    bad_len: u32,
    /// Well-formed frames that were not telemetry (params replies).
    other_type: u32,
    /// Motor timestamp jumps (motor reset), excluded from the clock ratio.
    resyncs: u32,
    rx: IntervalStats,
    mc: IntervalStats,
    d: SignedStats,
    /// Elapsed time over all received packets, including across gaps,
    /// for the clock ratio.
    host_us: u64,
    motor_us: u64,
    vel: VelStats,
    prof: ProfStats,
}

impl WindowStats {
    const fn new() -> Self {
        Self {
            packets: 0,
            lost: 0,
            bad_len: 0,
            other_type: 0,
            resyncs: 0,
            rx: IntervalStats::new(),
            mc: IntervalStats::new(),
            d: SignedStats::new(),
            host_us: 0,
            motor_us: 0,
            vel: VelStats::new(),
            prof: ProfStats::new(),
        }
    }

    fn merge(&mut self, other: &Self) {
        self.packets += other.packets;
        self.lost += other.lost;
        self.bad_len += other.bad_len;
        self.other_type += other.other_type;
        self.resyncs += other.resyncs;
        self.rx.merge(&other.rx);
        self.mc.merge(&other.mc);
        self.d.merge(&other.d);
        self.host_us += other.host_us;
        self.motor_us += other.motor_us;
        self.vel.merge(&other.vel);
        self.prof.merge(&other.prof);
    }

    /// Motor clock error relative to the control board clock, ppm.
    fn clock_ppm(&self) -> f32 {
        if self.host_us == 0 {
            return 0.0;
        }
        ((self.motor_us as f64 / self.host_us as f64 - 1.0) * 1e6) as f32
    }

    fn rx_pass(&self) -> bool {
        self.rx.in_band() && self.lost == 0 && self.bad_len == 0
    }

    fn mc_pass(&self) -> bool {
        self.mc.in_band() && self.lost == 0
    }
}

static WINDOW_STATS: [Mutex<CriticalSectionRawMutex, RefCell<WindowStats>>; 4] =
    [const { Mutex::new(RefCell::new(WindowStats::new())) }; 4];

fn take_window(wheel: usize) -> WindowStats {
    WINDOW_STATS[wheel].lock(|s| s.replace(WindowStats::new()))
}

///////////////////////
//  receive stamping //
///////////////////////

const OFFSET_TYPE: usize = core::mem::offset_of!(CcmResponse, type_);
const OFFSET_SEQ: usize = core::mem::offset_of!(CcmResponse, seq_num);
const OFFSET_TIMESTAMP: usize = core::mem::offset_of!(CcmResponse, timestamp);
// every union member starts at the union's offset
const OFFSET_TELEM: usize =
    core::mem::offset_of!(CcmResponse, data) + core::mem::offset_of!(CcmMotionTelemetry, telemetry);
// the error/reset bitfield is CcmTelemetry's first member
const OFFSET_FLAGS: usize = OFFSET_TELEM;
const OFFSET_HALL_DRADS: usize = OFFSET_TELEM
    + core::mem::offset_of!(CcmTelemetry, current_telemetry)
    + core::mem::offset_of!(CcmCurrentTelemetry, hall_vel_est_drads);
const OFFSET_ENC_RADS: usize = OFFSET_TELEM
    + core::mem::offset_of!(CcmTelemetry, velocity_telemetry)
    + core::mem::offset_of!(CcmVelocityTelemetry, wheel_vel_rads);

const OFFSET_CS: usize = core::mem::offset_of!(CcmResponse, data)
    + core::mem::offset_of!(CcmMotionTelemetry, current_sense);
const OFFSET_PROF_SLOT: usize =
    OFFSET_CS + core::mem::offset_of!(CcmCurrentSenseTelemetry, prof_slot);
const OFFSET_PROF_VALUE: usize =
    OFFSET_CS + core::mem::offset_of!(CcmCurrentSenseTelemetry, prof_value);

/// Names of the CcmTelemetry bitfield, LSB first.
const FLAG_NAMES: [&str; 15] = [
    "master",
    "hall_power",
    "hall_disconn",
    "bldc_transition",
    "bldc_comm_wdg",
    "enc_disconn",
    "overcurrent",
    "undervolt",
    "overvolt",
    "torque_limited",
    "loop_time",
    "rst_iwdg",
    "rst_wwdg",
    "rst_lowpower",
    "rst_sw",
];

/// Awaits each frame from one motor UART and stamps it on arrival. Runs on the
/// UART queue interrupt executor, next to the read task that fills the queue,
/// so the stamp follows the idle-line event closely.
#[embassy_executor::task(pool_size = 4)]
async fn rx_stamp_task(wheel: usize, queue: &'static MotorReadQueue) {
    // (rx time us, motor period count, seq)
    let mut prev: Option<(u64, u32, u8)> = None;
    // last cumulative overrun tick count; reset with the motor (resync)
    let mut prev_overrun: Option<u16> = None;

    loop {
        let frame = queue
            .dequeue(|buf| {
                let now_us = Instant::now().as_micros();
                if buf.len() != MAX_RX_PACKET_SIZE {
                    return Err(true);
                }
                if buf[OFFSET_TYPE] != CCM_RESP_TELEM {
                    return Err(false);
                }
                let seq = buf[OFFSET_SEQ];
                let rd4 = |o: usize| [buf[o], buf[o + 1], buf[o + 2], buf[o + 3]];
                let rd2 = |o: usize| [buf[o], buf[o + 1]];
                let vel = VelSample {
                    hall: i16::from_le_bytes(rd2(OFFSET_HALL_DRADS)) as f32 / 10.0,
                    enc: f32::from_le_bytes(rd4(OFFSET_ENC_RADS)),
                    flags: u16::from_le_bytes(rd2(OFFSET_FLAGS)),
                };
                let prof = (
                    buf[OFFSET_PROF_SLOT],
                    u16::from_le_bytes(rd2(OFFSET_PROF_VALUE)),
                );
                Ok((
                    now_us,
                    u32::from_le_bytes(rd4(OFFSET_TIMESTAMP)),
                    seq,
                    vel,
                    prof,
                ))
            })
            .await;

        WINDOW_STATS[wheel].lock(|s| {
            let mut s = s.borrow_mut();
            match frame {
                Err(true) => s.bad_len += 1,
                Err(false) => s.other_type += 1,
                Ok((now_us, count, seq, vel, (slot, value))) => {
                    s.packets += 1;
                    s.vel.add(&vel);
                    s.prof.frames += 1;
                    if slot == CcmProfSlot::CCM_PROF_OVERRUN_TICKS {
                        // a motor reset restarts the counter at 0
                        if let Some(p) = prev_overrun {
                            if value >= p {
                                s.prof.overrun_ticks += (value - p) as u32;
                            }
                        }
                        prev_overrun = Some(value);
                    } else if (slot as usize) < s.prof.max_cyc.len() {
                        let m = &mut s.prof.max_cyc[slot as usize];
                        *m = (*m).max(value);
                    }
                    if let Some((prev_us, prev_count, prev_seq)) = prev {
                        let rx_us = (now_us - prev_us) as u32;
                        let mc_us = count
                            .wrapping_sub(prev_count)
                            .saturating_mul(MOTOR_US_PER_COUNT);
                        let seq_delta = seq.wrapping_sub(prev_seq);

                        // a motor reset restarts its period count: keep such
                        // a jump out of the clock ratio
                        if mc_us < 100_000 && rx_us < 100_000 {
                            s.host_us += rx_us as u64;
                            s.motor_us += mc_us as u64;
                        } else {
                            s.resyncs += 1;
                        }

                        if seq_delta == 1 {
                            s.rx.add(rx_us);
                            s.mc.add(mc_us);
                            s.d.add(rx_us as i32 - mc_us as i32);
                        } else {
                            // a gap spans several passes: count the loss and
                            // keep it out of the interval statistics
                            s.lost += seq_delta.wrapping_sub(1) as u32;
                        }
                    }
                    prev = Some((now_us, count, seq));
                }
            }
        });
    }
}

/////////////
//  modes  //
/////////////

#[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
enum Mode {
    Off,
    CurrentZero,
    CurrentSpin,
    VelCurrentSpin,
}

const MODES: [Mode; 4] = [
    Mode::Off,
    Mode::CurrentZero,
    Mode::CurrentSpin,
    Mode::VelCurrentSpin,
];

fn apply_mode(motors: &mut [LLMotor; 4], mode: Mode, spin_ma: i16, spin_rads: f32) {
    for motor in motors.iter_mut() {
        match mode {
            Mode::Off => {
                motor.set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                motor.set_current_setpoint(0);
                motor.set_setpoint(0.0);
            }
            Mode::CurrentZero => {
                motor.set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                motor.set_current_setpoint(0);
                motor.set_setpoint(0.0);
            }
            Mode::CurrentSpin => {
                motor.set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                motor.set_current_setpoint(spin_ma);
                motor.set_setpoint(0.0);
            }
            Mode::VelCurrentSpin => {
                motor.set_motion_type(CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT);
                motor.set_current_setpoint(0);
                motor.set_setpoint(spin_rads);
            }
        }
    }
}

fn log_mode(mode: Mode, spin_ma: i16, spin_rads: f32, burst: bool) {
    match mode {
        Mode::CurrentSpin => defmt::info!("MODE {} {} mA, burst: {}", mode, spin_ma, burst),
        Mode::VelCurrentSpin => {
            defmt::info!("MODE {} {} rad/s, burst: {}", mode, spin_rads, burst)
        }
        _ => defmt::info!("MODE {}, burst: {}", mode, burst),
    }
}

/////////////////
//  reporting  //
/////////////////

fn report_line(tag: &str, wheel: usize, s: &WindowStats) {
    defmt::info!(
        "{} {} n={} lost={} badlen={} other={} resync={} | rx mean={} sd={} min={} max={} band={}% bins={} | mc mean={} sd={} min={} max={} band={}% bins={} | d mean={} min={} max={} | ppm={} | rx:{} mc:{}",
        tag,
        WHEEL_NAMES[wheel],
        s.packets,
        s.lost,
        s.bad_len,
        s.other_type,
        s.resyncs,
        s.rx.mean(),
        s.rx.std(),
        s.rx.min_or_zero(),
        s.rx.max,
        s.rx.in_band_pct(),
        s.rx.bins,
        s.mc.mean(),
        s.mc.std(),
        s.mc.min_or_zero(),
        s.mc.max,
        s.mc.in_band_pct(),
        s.mc.bins,
        s.d.mean(),
        s.d.min_or_zero(),
        s.d.max_or_zero(),
        s.clock_ppm(),
        if s.rx_pass() { "PASS" } else { "FAIL" },
        if s.mc_pass() { "PASS" } else { "FAIL" },
    );
}

fn vel_line(tag: &str, wheel: usize, s: &WindowStats) {
    let v = &s.vel;
    let n = v.n.max(1) as f32;
    let i = v.sign_idx();
    defmt::info!(
        "{} {} n={} | enc mean={} max|{}| | hall mean={} max|{}| | sign={} err mean|{}| mismatch={} worst={} (hall={} enc={}) hall_dropout={} | flags={=u16:#06x}",
        tag,
        WHEEL_NAMES[wheel],
        v.n,
        v.sum_enc / n,
        v.max_abs_enc,
        v.sum_hall / n,
        v.max_abs_hall,
        if i == 0 { "same" } else { "opposite" },
        v.sum_abs_err[i] / n,
        v.mismatches[i],
        v.worst[i].0,
        v.worst[i].1,
        v.worst[i].2,
        v.hall_dropouts,
        v.flags_or,
    );
    // fault bits only; the reset cause bits are expected after boot
    let faults = v.flags_or & 0x07ff;
    if faults != 0 {
        for (bit, name) in FLAG_NAMES.iter().enumerate().take(11) {
            if faults & (1 << bit) != 0 {
                defmt::warn!("{} {} fault seen: {}", tag, WHEEL_NAMES[wheel], name);
            }
        }
    }
}

fn prof_line(tag: &str, wheel: usize, s: &WindowStats) {
    use CcmProfSlot::*;
    let p = &s.prof;
    let irq_ms = p.us(CCM_PROF_IRQ_PER_MS);
    defmt::info!(
        "{} {} overrun_ticks={} | busy max={}us | read={} ctrl={} telem={} send={} us | irq max={}us per_ms={}us ({}%)",
        tag,
        WHEEL_NAMES[wheel],
        p.overrun_ticks,
        p.us(CCM_PROF_LOOP_BUSY),
        p.us(CCM_PROF_STAGE_READ),
        p.us(CCM_PROF_STAGE_CONTROL),
        p.us(CCM_PROF_STAGE_TELEM),
        p.us(CCM_PROF_STAGE_SEND),
        p.us(CCM_PROF_IRQ_MAX),
        irq_ms,
        irq_ms / 10.0,
    );
}

#[embassy_executor::main]
async fn main(_main_spawner: embassy_executor::Spawner) {
    let sys_config = get_system_config();
    let p = embassy_stm32::init(sys_config);

    defmt::info!("embassy HAL configured.");

    interrupt::InterruptExt::set_priority(
        embassy_stm32::interrupt::CEC,
        embassy_stm32::interrupt::Priority::P7,
    );
    let uart_queue_spawner = UART_QUEUE_EXECUTOR.start(Interrupt::CEC);

    // Buttons: active low with internal pull-up
    let btn_back = Input::new(p.PE10, Pull::Up);
    let btn_enter = Input::new(p.PE11, Pull::Up);
    let btn_left = Input::new(p.PE12, Pull::Up);
    let btn_right = Input::new(p.PE13, Pull::Up);
    let btn_up = Input::new(p.PE14, Pull::Up);
    let btn_down = Input::new(p.PE15, Pull::Up);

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

    // Indexed by coordinate convention: FL=0, BL=1, BR=2, FR=3
    let read_queues: [&'static MotorReadQueue; 4] = [
        FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        BACK_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
    ];

    let mut motors: [LLMotor; 4] = [
        LLMotor::new_from_pins(
            &FRONT_LEFT_IDLE_BUFFERED_UART,
            read_queues[0],
            FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PF5.into(),
            p.PF4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &BACK_LEFT_IDLE_BUFFERED_UART,
            read_queues[1],
            BACK_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PE5.into(),
            p.PE4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &BACK_RIGHT_IDLE_BUFFERED_UART,
            read_queues[2],
            BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PG7.into(),
            p.PG8.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &FRONT_RIGHT_IDLE_BUFFERED_UART,
            read_queues[3],
            FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PB12.into(),
            p.PB13.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
    ];

    // Flashing uses the read queues for the bootloader protocol, so it must
    // finish before the stamp tasks start consuming them.
    const FORCE_FLASH: bool = false;
    defmt::info!("Flashing motors...");
    for i in 0..4usize {
        let res = motors[i].init_default_firmware_image(FORCE_FLASH).await;
        if res.is_ok() {
            defmt::info!("motor {} ({}) flashed.", i, WHEEL_NAMES[i]);
        } else {
            defmt::error!("motor {} ({}) failed to flash!", i, WHEEL_NAMES[i]);
        }
    }

    let mut mode_idx: usize = 0;
    let mut spin_ma = SPIN_CURRENT_DEFAULT_MA;
    let mut spin_rads = SPIN_VEL_DEFAULT_RADS;
    let mut burst = false;

    for motor in motors.iter_mut() {
        motor.set_telemetry_enabled(true);
        motor.set_motion_enabled(true);
    }
    apply_mode(&mut motors, MODES[mode_idx], spin_ma, spin_rads);

    for motor in motors.iter_mut() {
        motor.reset().await;
    }
    // the motor calibrates current sense at boot before it starts its loop.
    // Keep commanding through the wait: in COMP_MODE a motor without commands
    // for 100 ms stops and resets by watchdog.
    for _ in 0..500 {
        for motor in motors.iter_mut() {
            motor.send_motion_command();
        }
        Timer::after_millis(1).await;
    }

    // drop anything queued during boot, then hand the queues to the stamp tasks
    // The queue keeps only the newest RX_BUF_DEPTH frames, so a live motor
    // shows RX_BUF_DEPTH here and a silent one shows 0.
    for (wheel, q) in read_queues.iter().enumerate() {
        let mut drained = 0u32;
        while q.try_dequeue().is_ok() {
            drained += 1;
        }
        if drained == 0 {
            defmt::warn!(
                "{}: no frames received during boot wait",
                WHEEL_NAMES[wheel]
            );
        } else {
            defmt::info!(
                "{}: {} frames queued during boot wait",
                WHEEL_NAMES[wheel],
                drained
            );
        }
    }
    for (wheel, q) in read_queues.iter().enumerate() {
        uart_queue_spawner.spawn(rx_stamp_task(wheel, q).expect("failed to create rx stamp task"));
    }

    defmt::warn!("Spin modes drive all four wheels. Robot must be on a stand.");
    defmt::info!(
        "Acceptance: every interval in {}..={} us, no lost packets. LEFT/RIGHT=mode, UP/DOWN=spin setpoint, CENTER=burst, BACK=reset totals.",
        NOMINAL_US - TOLERANCE_US,
        NOMINAL_US + TOLERANCE_US,
    );
    log_mode(MODES[mode_idx], spin_ma, spin_rads, burst);

    let mut totals = [WindowStats::new(); 4];
    // windows to discard after a mode or setpoint change (spin-up transient)
    let mut settle_windows: u32 = 1;
    // automatic sequence state: seconds elapsed, next step index
    let mut auto_s: u32 = 0;
    let mut auto_step: usize = 0;
    let mut windows_since_reset: u32 = 0;

    // Per-button edge detection and debounce (1 ms ticks)
    const BTN_COOLDOWN: u32 = 150;
    let buttons = [
        &btn_back, &btn_enter, &btn_left, &btn_right, &btn_up, &btn_down,
    ];
    let mut prev_pressed = [false; 6];
    let mut cooldown = [0u32; 6];

    let mut ms_ctr: u32 = 0;
    let mut ticker = Ticker::every(Duration::from_micros(CMD_PERIOD_US));
    loop {
        // commands first, so button handling and printing don't delay them
        for motor in motors.iter_mut() {
            motor.send_motion_command();
        }
        if burst {
            for motor in motors.iter_mut() {
                motor.send_motion_command();
            }
        }

        // buttons
        let mut pressed_edge = [false; 6];
        for (i, btn) in buttons.iter().enumerate() {
            cooldown[i] = cooldown[i].saturating_sub(1);
            let now = btn.is_low();
            if now && !prev_pressed[i] && cooldown[i] == 0 {
                cooldown[i] = BTN_COOLDOWN;
                pressed_edge[i] = true;
            }
            prev_pressed[i] = now;
        }
        let [back, enter, left, right, up, down] = pressed_edge;

        let mut changed = false;

        // automatic sequence: advance at step boundaries (whole report windows)
        if AUTO_SEQUENCE && ms_ctr == 0 && auto_step <= AUTO_STEPS.len() {
            if auto_s.is_multiple_of(AUTO_STEP_S) {
                if auto_step < AUTO_STEPS.len() {
                    let (mode, step_burst) = AUTO_STEPS[auto_step];
                    mode_idx = MODES.iter().position(|&m| m == mode).unwrap();
                    burst = step_burst;
                    defmt::info!("AUTO step {}/{}", auto_step + 1, AUTO_STEPS.len());
                } else {
                    mode_idx = 0;
                    burst = false;
                    defmt::info!("AUTO sequence done, motors off");
                }
                auto_step += 1;
                changed = true;
            }
            auto_s += 1;
        }

        if left {
            mode_idx = (mode_idx + MODES.len() - 1) % MODES.len();
            changed = true;
        }
        if right {
            mode_idx = (mode_idx + 1) % MODES.len();
            changed = true;
        }
        if up || down {
            match MODES[mode_idx] {
                Mode::CurrentSpin => {
                    let step = if up {
                        SPIN_CURRENT_STEP_MA
                    } else {
                        -SPIN_CURRENT_STEP_MA
                    };
                    spin_ma = (spin_ma + step).clamp(-SPIN_CURRENT_MAX_MA, SPIN_CURRENT_MAX_MA);
                }
                Mode::VelCurrentSpin => {
                    let step = if up {
                        SPIN_VEL_STEP_RADS
                    } else {
                        -SPIN_VEL_STEP_RADS
                    };
                    spin_rads = (spin_rads + step).clamp(-SPIN_VEL_MAX_RADS, SPIN_VEL_MAX_RADS);
                }
                _ => {}
            }
            changed = true;
        }
        if enter {
            burst = !burst;
            changed = true;
        }
        if changed {
            apply_mode(&mut motors, MODES[mode_idx], spin_ma, spin_rads);
            log_mode(MODES[mode_idx], spin_ma, spin_rads, burst);
            settle_windows = 1;
        }
        if back || changed {
            totals = [WindowStats::new(); 4];
            windows_since_reset = 0;
            if back {
                defmt::info!("totals reset.");
            }
        }

        // report
        ms_ctr += 1;
        if ms_ctr >= REPORT_PERIOD_MS {
            ms_ctr = 0;

            let windows: [WindowStats; 4] = core::array::from_fn(take_window);
            if settle_windows > 0 {
                settle_windows -= 1;
            } else {
                windows_since_reset += 1;
                // On totals windows print only the totals: eight long lines in
                // one burst overflow the RTT buffer and get dropped.
                // RTT drops output when too many long lines go out in one
                // window, so the cumulative report is spread over three
                // windows: TOT, then VTOT, then PTOT. Other windows print the
                // per-window profiling lines.
                let phase = windows_since_reset % TOTAL_REPORT_EVERY;
                let mut all_pass = true;
                for (wheel, w) in windows.iter().enumerate() {
                    totals[wheel].merge(w);
                    if phase > 2 {
                        if PRINT_WIN_LINES {
                            report_line("WIN", wheel, w);
                        }
                        prof_line("PRF", wheel, w);
                    }
                    all_pass &= w.rx_pass() && w.mc_pass();
                }
                defmt::info!(
                    "WIN {} {}",
                    MODES[mode_idx],
                    if all_pass { "ALL PASS" } else { "FAIL" }
                );

                match phase {
                    0 => {
                        let mut all_pass = true;
                        for (wheel, t) in totals.iter().enumerate() {
                            report_line("TOT", wheel, t);
                            all_pass &= t.rx_pass() && t.mc_pass();
                        }
                        defmt::info!(
                            "TOT {} over {} s: {}",
                            MODES[mode_idx],
                            windows_since_reset,
                            if all_pass { "ALL PASS" } else { "FAIL" }
                        );
                    }
                    1 => {
                        for (wheel, t) in totals.iter().enumerate() {
                            vel_line("VTOT", wheel, t);
                        }
                    }
                    2 => {
                        for (wheel, t) in totals.iter().enumerate() {
                            prof_line("PTOT", wheel, t);
                        }
                    }
                    _ => {}
                }
            }
        }

        ticker.next().await;
    }
}
