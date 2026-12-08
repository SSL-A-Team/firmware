//! Wheel motor flashing reliability test.
//!
//! Reproduces the condition that made non-forced flashing fail: the motor
//! application is running and streaming telemetry at 2 Mbaud when the control
//! board starts the bootloader handshake. Each round, per wheel:
//!
//!   1. hard reset the motor so its application boots and starts streaming
//!   2. wait APP_RUN_MS
//!   3. flash the wheel image (same call the control task makes)
//!   4. confirm the application booted, via the image hash check
//!
//! Then a second phase checks that a motor recovers when it boots while the
//! control board is already streaming commands (as after a watchdog reset
//! mid-match): with commands sent every 1 ms to all wheels, reset each wheel in
//! turn and require its telemetry to resume.
//!
//! Prints per-wheel pass counts and a summary at the end.

#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(sync_unsafe_cell)]

use ateam_common_packets::bindings::{CcmMotionControlType, CcmResponse};
use ateam_lib_stm32::{
    drivers::boot::stm32_interface, idle_buffered_uart_spawn_tasks, static_idle_buffered_uart,
};
use embassy_executor::InterruptExecutor;
use embassy_stm32::{interrupt, pac::Interrupt, usart::Uart};

use defmt_rtt as _;

use ateam_control_board::{
    get_system_config, include_external_cpp_bin, motor::CurrentControlledMotor, SystemIrqs,
};

use embassy_time::{Instant, Timer};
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

/// Flash rounds per wheel.
const ROUNDS: u32 = 5;
/// Time the application runs (and streams) between reset and flashing. The
/// motor stops sending COMMAND_PACKET_TIMEOUT_TICKS (100 ms) after boot without
/// commands, then resets by watchdog and starts again, so anything under
/// ~100 ms lands while it is streaming.
const APP_RUN_MS: u64 = 30;
/// Phase 2: telemetry must resume within this long after reset release...
const BOOT_SETTLE_MS: u32 = 100;
/// ...and then arrive at close to 1 kHz over this window.
const ALIVE_WINDOW_MS: u32 = 200;
const ALIVE_MIN_PACKETS: u32 = 150;

/// Send one command to every motor and parse their responses each millisecond,
/// for `ms` milliseconds. Returns the telemetry packets seen per motor.
async fn stream_commands(motors: &mut [LLMotor; 4], ms: u32) -> [u32; 4] {
    let mut seen = [0u32; 4];
    let mut last_seq: [u8; 4] = core::array::from_fn(|i| motors[i].get_latest_state_seqnum());
    for _ in 0..ms {
        for (i, motor) in motors.iter_mut().enumerate() {
            motor.process_packets();
            let seq = motor.get_latest_state_seqnum();
            if seq != last_seq[i] {
                seen[i] += seq.wrapping_sub(last_seq[i]) as u32;
                last_seq[i] = seq;
            }
            motor.send_motion_command();
        }
        Timer::after_millis(1).await;
    }
    seen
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

    let mut motors: [LLMotor; 4] = [
        LLMotor::new_from_pins(
            &FRONT_LEFT_IDLE_BUFFERED_UART,
            FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PF5.into(),
            p.PF4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &BACK_LEFT_IDLE_BUFFERED_UART,
            BACK_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            BACK_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PE5.into(),
            p.PE4.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &BACK_RIGHT_IDLE_BUFFERED_UART,
            BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PG7.into(),
            p.PG8.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
        LLMotor::new_from_pins(
            &FRONT_RIGHT_IDLE_BUFFERED_UART,
            FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
            FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
            p.PB12.into(),
            p.PB13.into(),
            CURRENT_CONTROLLED_WHEEL_IMAGE,
        ),
    ];

    // Get every motor onto the current image first, so the hash check after
    // each flash has a known answer. This is the normal (non-forced) path.
    defmt::info!("Initial flash (hash check, flash if stale)...");
    for (i, motor) in motors.iter_mut().enumerate() {
        match motor.init_default_firmware_image(false).await {
            Ok(()) => defmt::info!("{}: ready", WHEEL_NAMES[i]),
            Err(()) => defmt::error!("{}: initial flash failed", WHEEL_NAMES[i]),
        }
    }

    let mut flash_ok = [0u32; 4];
    let mut hash_ok = [0u32; 4];

    for round in 1..=ROUNDS {
        for (i, motor) in motors.iter_mut().enumerate() {
            // the application boots and streams at 2 Mbaud while the UART is
            // at whatever speed the last operation left it
            motor.reset().await;
            Timer::after_millis(APP_RUN_MS).await;

            let start = Instant::now();
            let flashed = motor
                .init_firmware_image(true, CURRENT_CONTROLLED_WHEEL_IMAGE)
                .await
                .is_ok();
            let flash_ms = start.elapsed().as_millis();

            // hash check resets the motor itself and switches to 2 Mbaud
            motor.reset().await;
            let hash_matches = matches!(
                motor.check_device_has_latest_default_image().await,
                Ok(true)
            );

            if flashed {
                flash_ok[i] += 1;
            }
            if hash_matches {
                hash_ok[i] += 1;
            }
            defmt::info!(
                "round {}/{} {}: flash {} in {} ms, app hash {}",
                round,
                ROUNDS,
                WHEEL_NAMES[i],
                if flashed { "OK" } else { "FAILED" },
                flash_ms,
                if hash_matches { "OK" } else { "FAILED" },
            );
        }
    }

    // Phase 2: boot under command traffic
    defmt::info!("Phase 2: reset each motor while commands stream at 1 kHz");
    for motor in motors.iter_mut() {
        motor.set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
        motor.set_telemetry_enabled(true);
        motor.set_motion_enabled(true);
        motor.reset().await;
    }
    // boot without traffic first, then start streaming
    Timer::after_millis(50).await;
    stream_commands(&mut motors, 200).await;

    let mut boot_ok = [0u32; 4];
    for round in 1..=ROUNDS {
        for i in 0..4 {
            // reset() blocks for 60 ms, below the 100 ms command timeout of the
            // other motors; this motor sees commands from the moment it boots
            motors[i].reset().await;
            stream_commands(&mut motors, BOOT_SETTLE_MS).await;
            let seen = stream_commands(&mut motors, ALIVE_WINDOW_MS).await;
            let alive = seen[i] >= ALIVE_MIN_PACKETS;
            if alive {
                boot_ok[i] += 1;
            }
            defmt::info!(
                "boot round {}/{} {}: {} telemetry packets in {} ms -> {}",
                round,
                ROUNDS,
                WHEEL_NAMES[i],
                seen[i],
                ALIVE_WINDOW_MS,
                if alive { "OK" } else { "SILENT" },
            );
        }
    }

    let mut all_ok = true;
    for i in 0..4 {
        all_ok &= flash_ok[i] == ROUNDS && hash_ok[i] == ROUNDS && boot_ok[i] == ROUNDS;
        defmt::info!(
            "SUMMARY {}: flash {}/{}, app hash {}/{}, boot under traffic {}/{}",
            WHEEL_NAMES[i],
            flash_ok[i],
            ROUNDS,
            hash_ok[i],
            ROUNDS,
            boot_ok[i],
            ROUNDS
        );
    }
    defmt::info!("SUMMARY: {}", if all_ok { "ALL PASS" } else { "FAIL" });

    loop {
        Timer::after_secs(1).await;
    }
}
