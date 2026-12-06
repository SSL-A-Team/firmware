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
//!   is the motor main loop pass time, on the motor's own (HSI) clock.
//! - `d`:  `rx - mc` per packet. Its spread is the link + queue jitter; its mean
//!   is the clock rate difference (about 1 us per 1000 ppm of HSI error).
//! - `ppm`: cumulative motor clock error vs the control board clock.
//!
//! Acceptance: every interval of every wheel within 1000 us +- 100 us, with no
//! lost packets. Each window reports PASS/FAIL for both `rx` and `mc`.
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
    CcmMotionControlType, CcmResponse, CcmResponseType::CCM_RESP_TELEM,
    CCM_RESP_TIMESTAMP_US_PER_COUNT,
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

/// Awaits each frame from one motor UART and stamps it on arrival. Runs on the
/// UART queue interrupt executor, next to the read task that fills the queue,
/// so the stamp follows the idle-line event closely.
#[embassy_executor::task(pool_size = 4)]
async fn rx_stamp_task(wheel: usize, queue: &'static MotorReadQueue) {
    // (rx time us, motor period count, seq)
    let mut prev: Option<(u64, u32, u8)> = None;

    loop {
        let frame = queue
            .dequeue(|buf| {
                let now_us = Instant::now().as_micros();
                if buf.len() != MAX_RX_PACKET_SIZE {
                    return Err(true);
                }
                if buf[OFFSET_TYPE] != CCM_RESP_TELEM as u8 {
                    return Err(false);
                }
                let seq = buf[OFFSET_SEQ];
                let mut ts = [0u8; 4];
                ts.copy_from_slice(&buf[OFFSET_TIMESTAMP..OFFSET_TIMESTAMP + 4]);
                Ok((now_us, u32::from_le_bytes(ts), seq))
            })
            .await;

        WINDOW_STATS[wheel].lock(|s| {
            let mut s = s.borrow_mut();
            match frame {
                Err(true) => s.bad_len += 1,
                Err(false) => s.other_type += 1,
                Ok((now_us, count, seq)) => {
                    s.packets += 1;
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
            defmt::warn!("{}: no frames received during boot wait", WHEEL_NAMES[wheel]);
        } else {
            defmt::info!("{}: {} frames queued during boot wait", WHEEL_NAMES[wheel], drained);
        }
    }
    for (wheel, q) in read_queues.iter().enumerate() {
        uart_queue_spawner
            .spawn(rx_stamp_task(wheel, q).expect("failed to create rx stamp task"));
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
    let mut windows_since_reset: u32 = 0;

    // Per-button edge detection and debounce (1 ms ticks)
    const BTN_COOLDOWN: u32 = 150;
    let buttons = [&btn_back, &btn_enter, &btn_left, &btn_right, &btn_up, &btn_down];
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
                    let step = if up { SPIN_CURRENT_STEP_MA } else { -SPIN_CURRENT_STEP_MA };
                    spin_ma = (spin_ma + step).clamp(-SPIN_CURRENT_MAX_MA, SPIN_CURRENT_MAX_MA);
                }
                Mode::VelCurrentSpin => {
                    let step = if up { SPIN_VEL_STEP_RADS } else { -SPIN_VEL_STEP_RADS };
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
                let print_totals = windows_since_reset % TOTAL_REPORT_EVERY == 0;
                let mut all_pass = true;
                for (wheel, w) in windows.iter().enumerate() {
                    totals[wheel].merge(w);
                    if !print_totals {
                        report_line("WIN", wheel, w);
                    }
                    all_pass &= w.rx_pass() && w.mc_pass();
                }
                defmt::info!(
                    "WIN {} {}",
                    MODES[mode_idx],
                    if all_pass { "ALL PASS" } else { "FAIL" }
                );

                if print_totals {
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
            }
        }

        ticker.next().await;
    }
}
