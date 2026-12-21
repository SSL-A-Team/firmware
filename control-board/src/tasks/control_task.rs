use ateam_common_packets::{
    bindings::{
        BasicControl, BasicTelemetry, BodyControlCommand, BodyControlMode, CcmMotionControlType,
        KickerTelemetry, PowerTelemetry,
    },
    radio::TelemetryPacket,
};
use ateam_controls::defaults::DEFAULT_CONTROL_DT_US;
use ateam_controls::{Vector3f, Vector4f};

use crate::create_error_telemetry_from_string;
use crate::motion::params::controller_params::WHEEL_FF_CURRENT_LIMIT_A;
use crate::telemetry::extended_telemetry_from_wheels;
use ateam_lib_stm32::{
    drivers::boot::stm32_interface, idle_buffered_uart_spawn_tasks, static_idle_buffered_uart,
    util::RateLimiter,
};
use embassy_executor::{SendSpawner, Spawner};
use embassy_stm32::{usart::Uart, Peri};
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::{
    include_external_cpp_bin,
    motion::{active_brake::ActiveBrakeController, body_controller::BodyController},
    motor::CurrentControlledMotor,
    parameter_interface::ParameterInterface,
    pins::*,
    robot_state::{RobotState, SharedRobotState},
    tasks::imu_task,
    SystemIrqs, DEBUG_MOTOR_UART_QUEUES,
};

include_external_cpp_bin! {WHEEL_FW_IMG, "wheel-torque.bin"}

/// Loop period beyond DEFAULT_CONTROL_DT_US (us) reported as a scheduling lag.
const LOOP_PERIOD_LAG_MARGIN_US: u64 = 200;
/// Period (control ticks) for re-sending wheel velocity loop parameters to the motors.

const MAX_TX_PACKET_SIZE: usize = 80;
const TX_BUF_DEPTH: usize = 3;
// Sized from the packet definition so it tracks CcmResponse, which grew to
// 84 bytes with the current sense estimator telemetry.
const MAX_RX_PACKET_SIZE: usize =
    core::mem::size_of::<ateam_common_packets::bindings::CcmResponse>();
const RX_BUF_DEPTH: usize = 20;

type ControlWheelMotor = CurrentControlledMotor<
    'static,
    MAX_RX_PACKET_SIZE,
    MAX_TX_PACKET_SIZE,
    RX_BUF_DEPTH,
    TX_BUF_DEPTH,
    DEBUG_MOTOR_UART_QUEUES,
>;
static_idle_buffered_uart!(FRONT_LEFT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, DEBUG_MOTOR_UART_QUEUES, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_LEFT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, DEBUG_MOTOR_UART_QUEUES, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(BACK_RIGHT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, DEBUG_MOTOR_UART_QUEUES, #[link_section = ".axisram.buffers"]);
static_idle_buffered_uart!(FRONT_RIGHT, MAX_RX_PACKET_SIZE, RX_BUF_DEPTH, MAX_TX_PACKET_SIZE, TX_BUF_DEPTH, DEBUG_MOTOR_UART_QUEUES, #[link_section = ".axisram.buffers"]);

const CONTROL_FREQ: f32 = 1.0 / (DEFAULT_CONTROL_DT_US as f32 * 1e-6); // Hz
const BASIC_TELEM_FREQ: f32 = 100.0; // Hz, send basic telemetry at this frequency
const EXTENDED_TELEM_FREQ: f32 = 100.0; // Hz, send extended telemetry at this frequency, or immediately when a vision update is received
const TRACE_PRINT_FREQ: f32 = 10.0; // Hz, print trace info at this frequency

// rate limit for error telemetry — prevents 1kHz error flood from starving radio
// value is a diagnostic choice: UART at 5.25 Mbaud has negligible bandwidth constraint
const ERROR_TELEM_RATE_LIMIT_MS: u64 = 50;
const BASIC_TELEM_INTERVAL_TICKS: usize = (1.0 / BASIC_TELEM_FREQ * CONTROL_FREQ) as usize; // number of control loop ticks between basic telemetry sends
const EXTENDED_TELEM_INTERVAL_TICKS: usize = (1.0 / EXTENDED_TELEM_FREQ * CONTROL_FREQ) as usize; // number of control loop ticks between extended telemetry sends
const TRACE_PRINT_INTERVAL_TICKS: usize = (1.0 / TRACE_PRINT_FREQ * CONTROL_FREQ) as usize; // number of control loop ticks between trace prints

#[macro_export]
macro_rules! create_control_task {
    ($main_spawner:ident, $uart_queue_spawner:ident, $robot_state:ident,
        $control_command_subscriber:ident, $control_telemetry_publisher:ident,
        $power_telemetry_subscriber:ident, $kicker_telemetry_subscriber:ident,
        $control_gyro_data_subscriber:ident, $control_accel_data_subscriber:ident,
        $p:ident
    ) => {
        ateam_control_board::tasks::control_task::start_control_task(
            $main_spawner,
            $uart_queue_spawner,
            $robot_state,
            $control_command_subscriber,
            $control_telemetry_publisher,
            $control_gyro_data_subscriber,
            $control_accel_data_subscriber,
            $power_telemetry_subscriber,
            $kicker_telemetry_subscriber,
            $p.UART7,
            $p.PF6,
            $p.PF7,
            $p.DMA1_CH1,
            $p.DMA1_CH0,
            $p.PF5,
            $p.PF4,
            $p.USART10,
            $p.PE2,
            $p.PE3,
            $p.DMA1_CH3,
            $p.DMA1_CH2,
            $p.PE5,
            $p.PE4,
            $p.USART6,
            $p.PC7,
            $p.PC6,
            $p.DMA1_CH5,
            $p.DMA1_CH4,
            $p.PG7,
            $p.PG8,
            $p.USART3,
            $p.PD9,
            $p.PD8,
            $p.DMA1_CH7,
            $p.DMA1_CH6,
            $p.PB12,
            $p.PB13,
        )
        .await;
    };
}

pub struct ControlTask<
    const MAX_RX_PACKET_SIZE: usize,
    const MAX_TX_PACKET_SIZE: usize,
    const RX_BUF_DEPTH: usize,
    const TX_BUF_DEPTH: usize,
> {
    shared_robot_state: &'static SharedRobotState,
    command_subscriber: CommandsSubscriber,
    telemetry_publisher: TelemetryPublisher,
    gyro_subscriber: GyroDataSubscriber,
    accel_subscriber: AccelDataSubscriber,
    power_telemetry_subscriber: PowerTelemetrySubscriber,
    kicker_telemetry_subscriber: KickerTelemetrySubscriber,

    last_imu_gyro_theta: f32,
    last_imu_accel_x: f32,
    last_imu_accel_y: f32,
    last_command: BasicControl,
    last_power_telemetry: PowerTelemetry,
    last_kicker_telemetry: KickerTelemetry,

    ticks_since_basic_telem: usize,
    /// a wheel reported commutation lock on the last pass, so it is logged once
    commutation_lock_seen: bool,
    ticks_since_extended_telem: usize,

    sched_lag_err_limiter: RateLimiter,
    control_update_err_limiter: RateLimiter,
    high_current_err_limiter: RateLimiter,
    loop_exec_err_limiter: RateLimiter,
    vision_gate_err_limiter: RateLimiter,
    tracking_diverged_err_limiter: RateLimiter,
    body_vel_clamp_err_limiter: RateLimiter,

    motor_fl: ControlWheelMotor,
    motor_bl: ControlWheelMotor,
    motor_br: ControlWheelMotor,
    motor_fr: ControlWheelMotor,

    active_brake_controller: ActiveBrakeController,
}

impl<
        const MAX_RX_PACKET_SIZE: usize,
        const MAX_TX_PACKET_SIZE: usize,
        const RX_BUF_DEPTH: usize,
        const TX_BUF_DEPTH: usize,
    > ControlTask<MAX_RX_PACKET_SIZE, MAX_TX_PACKET_SIZE, RX_BUF_DEPTH, TX_BUF_DEPTH>
{
    pub fn new(
        robot_state: &'static SharedRobotState,
        command_subscriber: CommandsSubscriber,
        telemetry_publisher: TelemetryPublisher,
        gyro_subscriber: GyroDataSubscriber,
        accel_subscriber: AccelDataSubscriber,
        power_telemetry_subscriber: PowerTelemetrySubscriber,
        kicker_telemetry_subscriber: KickerTelemetrySubscriber,
        motor_fl: ControlWheelMotor,
        motor_bl: ControlWheelMotor,
        motor_br: ControlWheelMotor,
        motor_fr: ControlWheelMotor,
    ) -> Self {
        ControlTask {
            shared_robot_state: robot_state,
            command_subscriber,
            telemetry_publisher,
            gyro_subscriber,
            accel_subscriber,
            power_telemetry_subscriber,
            kicker_telemetry_subscriber,
            last_imu_gyro_theta: 0.0,
            last_imu_accel_x: 0.0,
            last_imu_accel_y: 0.0,
            last_command: Default::default(),
            last_power_telemetry: Default::default(),
            last_kicker_telemetry: Default::default(),
            ticks_since_basic_telem: 0,
            commutation_lock_seen: false,
            ticks_since_extended_telem: 0,
            sched_lag_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            control_update_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            high_current_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            loop_exec_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            vision_gate_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            tracking_diverged_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            body_vel_clamp_err_limiter: RateLimiter::new(Duration::from_millis(
                ERROR_TELEM_RATE_LIMIT_MS,
            )),
            motor_fl,
            motor_bl,
            motor_br,
            motor_fr,
            active_brake_controller: ActiveBrakeController::default(),
        }
    }

    fn send_motor_commands_and_telemetry(
        &mut self,
        seq_number: u16,
        timestamp_us: u64,
        robot_controller: &mut BodyController,
        cur_state: RobotState,
    ) {
        self.motor_fl.send_motion_command();
        self.motor_bl.send_motion_command();
        self.motor_br.send_motion_command();
        self.motor_fr.send_motion_command();

        let front_left_motor_error = self.motor_fl.read_is_error() as u32;
        let back_left_motor_error = self.motor_bl.read_is_error() as u32;
        let back_right_motor_error = self.motor_br.read_is_error() as u32;
        let front_right_motor_error = self.motor_fr.read_is_error() as u32;
        let dribbler_motor_error = self.last_kicker_telemetry.dribbler_motor.master_error() as u32;

        let front_left_hall_error = self.motor_fl.check_hall_error() as u32;
        let back_left_hall_error = self.motor_bl.check_hall_error() as u32;
        let back_right_hall_error = self.motor_br.check_hall_error() as u32;
        let front_right_hall_error = self.motor_fr.check_hall_error() as u32;
        let dribbler_motor_hall_error = self
            .last_kicker_telemetry
            .dribbler_motor
            .hall_disconnected_error() as u32;

        // commutation lock is a profiling-only motor mode; any wheel reporting it
        // here is a bug, so it goes to the software stack in basic telemetry
        let motor_commutation_lock = self.motor_fl.read_commutation_locked()
            || self.motor_bl.read_commutation_locked()
            || self.motor_br.read_commutation_locked()
            || self.motor_fr.read_commutation_locked();
        if motor_commutation_lock && !self.commutation_lock_seen {
            defmt::error!("a wheel motor reports commutation lock, a profiling-only mode");
        }
        self.commutation_lock_seen = motor_commutation_lock;

        let state_est = robot_controller.control_context.state_estimate;
        let vel_local = robot_controller.control_context.state_estimate_vel_local;

        let basic_telem = TelemetryPacket::Basic(BasicTelemetry {
            transmission_sequence_number: 0,
            control_data_sequence_number: seq_number as u8,
            body_control_mode: self.last_command.body_control_mode,
            reserved1: Default::default(),
            _bitfield_align_1: Default::default(),
            _bitfield_1: BasicTelemetry::new_bitfield_1(
                (!self.last_power_telemetry.power_ok()), // power error
                cur_state.power_inop as u32,             // power board error
                !self.last_power_telemetry.battery_info.battery_ok() as u32, // battery error
                self.last_power_telemetry.battery_info.battery_low() as u32, // battery low
                self.last_power_telemetry.battery_info.battery_critical() as u32, // battery crit
                self.last_power_telemetry.shutdown_requested(), // shutdown pending
                cur_state.robot_tipped as u32,           // tipped error
                self.last_kicker_telemetry.error_detected() as u32, // breakbeam error
                self.last_kicker_telemetry.ball_detected() as u32, // ball detected
                cur_state.imu_inop as u32,               // accel 0 error
                false as u32,                            // accel 1 error, uninstalled
                cur_state.imu_inop as u32,               // gyro 0 error
                false as u32,                            // gyro 1 error, uninstalled
                front_left_motor_error,
                front_left_hall_error,
                back_left_motor_error,
                back_left_hall_error,
                back_right_motor_error,
                back_right_hall_error,
                front_right_motor_error,
                front_right_hall_error,
                dribbler_motor_error,
                dribbler_motor_hall_error,
                self.last_kicker_telemetry.error_detected() as u32,
                false as u32, // chipper available
                (!cur_state.kicker_inop && self.last_kicker_telemetry.error_detected() == 0) as u32,
                (self.last_command.reset_controller() != 0) as u32,
                motor_commutation_lock as u32,
                Default::default(),
            ),
            battery_percent: self.last_power_telemetry.battery_info.battery_pct as u16,
            kicker_charge_percent: self.last_kicker_telemetry.charge_pct,
            control_telem: robot_controller.get_control_telem(),
            pos_est: [
                (state_est.x * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
                (state_est.y * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
                (state_est.z * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
            ],
            vel_est: [
                (vel_local.x * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
                (vel_local.y * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
                (vel_local.z * 1000.0).clamp(i16::MIN as f32, i16::MAX as f32) as i16,
            ],
        });

        self.ticks_since_basic_telem += 1;
        if cur_state.radio_bridge_ok && self.ticks_since_basic_telem >= BASIC_TELEM_INTERVAL_TICKS {
            self.telemetry_publisher.publish_immediate(basic_telem);
            self.ticks_since_basic_telem = 0;
        }

        let mut debug_telem = extended_telemetry_from_wheels(
            timestamp_us,
            self.last_power_telemetry,
            [
                &self.motor_fl,
                &self.motor_bl,
                &self.motor_br,
                &self.motor_fr,
            ],
        );
        debug_telem.body_control_telemetry = robot_controller.get_control_debug_telem();
        debug_telem.kicker_status = self.last_kicker_telemetry;

        // Send extended telemetry when the buffered EKF saw a vision
        // measurement at its horizon this tick -- whether it was applied
        // (`vision_update`) or present but too old to fuse (`vision_old`) -- or
        // if the extended telemetry interval has elapsed. Both vision events are
        // single-tick (1 kHz) pulses, so without this force-send they would be
        // aliased away between the 100 Hz periodic frames.
        let vision_event = debug_telem.body_control_telemetry.vision_update() != 0
            || debug_telem.body_control_telemetry.vision_old() != 0;
        let debug_telem_packet = TelemetryPacket::Extended(debug_telem);
        self.ticks_since_extended_telem += 1;
        if cur_state.radio_bridge_ok
            && (self.ticks_since_extended_telem >= EXTENDED_TELEM_INTERVAL_TICKS || vision_event)
        {
            self.telemetry_publisher
                .publish_immediate(debug_telem_packet);
            self.ticks_since_extended_telem = 0;
        }
    }

    async fn control_task_entry(&mut self) {
        defmt::info!("control task init.");

        // wait for the switch state to be read
        while !self.shared_robot_state.hw_init_state_valid() {
            Timer::after_millis(10).await;
        }

        self.flash_motor_firmware(self.shared_robot_state.hw_in_debug_mode())
            .await;

        embassy_futures::join::join4(
            self.motor_fl.leave_reset(),
            self.motor_bl.leave_reset(),
            self.motor_br.leave_reset(),
            self.motor_fr.leave_reset(),
        )
        .await;

        self.motor_fl.set_telemetry_enabled(true);
        self.motor_bl.set_telemetry_enabled(true);
        self.motor_br.set_telemetry_enabled(true);
        self.motor_fr.set_telemetry_enabled(true);

        Timer::after_millis(10).await;

        let mut ctrl_seq_number = 0;
        let loop_period = Duration::from_micros(DEFAULT_CONTROL_DT_US as u64);
        let mut loop_rate_ticker = Ticker::every(loop_period);

        let mut robot_controller = BodyController::new(DEFAULT_CONTROL_DT_US as f32 * 1e-6);

        let mut _cmd_mode = BodyControlMode::BCM_OFF;
        let mut _cmd = BodyControlCommand::default();
        let mut last_vision_pos_meas = Vector3f::default();
        let mut last_vision_t_capture_host_us: u64 = 0;
        let mut vision_update = false;
        let mut ticks_since_control_packet = 0;

        let task_start_time = Instant::now();
        let mut last_loop_start_time: Option<Instant> = None;
        let mut ticks_since_trace_print = 0;
        let mut motors_locked_out = false;
        #[cfg(feature = "hf-capture")]
        let mut hf_capture = super::hf_capture::HfCapture::new();

        loop {
            let t_loop_start = Instant::now();
            // Start-to-start period. The ticker is fixed-rate, so on-time loops
            // see ~DEFAULT_CONTROL_DT_US regardless of their execution time; a
            // longer period means the task was woken late (another task on the
            // executor did not yield).
            let loop_period = last_loop_start_time.map(|t| t_loop_start - t);
            last_loop_start_time = Some(t_loop_start);
            if let Some(period) = loop_period.filter(|p| {
                p.as_micros() > DEFAULT_CONTROL_DT_US as u64 + LOOP_PERIOD_LAG_MARGIN_US
            }) {
                if self.sched_lag_err_limiter.is_allowed() {
                    defmt::warn!(
                        "control loop scheduling lagged. Expected {}us loop period, but got {}us",
                        DEFAULT_CONTROL_DT_US,
                        period.as_micros()
                    );
                    self.telemetry_publisher
                        .publish_immediate(TelemetryPacket::ErrorTelemetry(
                            create_error_telemetry_from_string("control loop scheduling lagged"),
                        ));
                }
            }

            self.motor_fl.process_packets();
            self.motor_bl.process_packets();
            self.motor_br.process_packets();
            self.motor_fr.process_packets();

            let t_after_motor = Instant::now();

            let cur_state = self.shared_robot_state.get_state();

            // self.motor_fl.log_reset("FL");
            // self.motor_bl.log_reset("BL");
            // self.motor_br.log_reset("BR");
            // self.motor_fr.log_reset("FR");

            ticks_since_control_packet += 1;
            if let Some(latest_packet) = self.command_subscriber.try_next_message_pure() {
                match latest_packet {
                    ateam_common_packets::radio::DataPacket::BasicControl(latest_control) => {
                        if latest_control.reboot_robot() != 0 {
                            cortex_m::peripheral::SCB::sys_reset();
                        }

                        if latest_control.request_shutdown() != 0 {
                            self.shared_robot_state.flag_shutdown_requested();
                        }

                        _cmd_mode = latest_control.body_control_mode;
                        _cmd = latest_control.cmd;
                        last_vision_pos_meas = latest_control.vision_position_update.into();
                        last_vision_t_capture_host_us =
                            (latest_control.vision_capture_us_hi as u64) << 32
                                | (latest_control.vision_capture_us_lo as u64);
                        vision_update = latest_control.vision_update() != 0;

                        // Wheel torque (current) control is always on; the radio bit
                        // only selects whether the wheel velocity loop runs too.
                        let wheel_motion_type = if latest_control.wheel_vel_control_enabled() != 0 {
                            CcmMotionControlType::CCM_MCT_VELOCITY_CURRENT
                        } else {
                            CcmMotionControlType::CCM_MCT_CURRENT
                        };

                        self.motor_fl.set_motion_type(wheel_motion_type);
                        self.motor_bl.set_motion_type(wheel_motion_type);
                        self.motor_br.set_motion_type(wheel_motion_type);
                        self.motor_fr.set_motion_type(wheel_motion_type);

                        self.motor_fl.set_motion_enabled(true);
                        self.motor_bl.set_motion_enabled(true);
                        self.motor_br.set_motion_enabled(true);
                        self.motor_fr.set_motion_enabled(true);

                        self.last_command = latest_control;
                        ticks_since_control_packet = 0;
                    }
                    ateam_common_packets::radio::DataPacket::ParameterCommand(latest_param_cmd) => {
                        let param_cmd_resp = robot_controller.apply_command(&latest_param_cmd);
                        if param_cmd_resp.is_ok() {
                            // parameters used outside the body controller
                            let params = robot_controller.control_context.params;
                            self.active_brake_controller = ActiveBrakeController::new(
                                params.brake_kp,
                                params.brake_anti_jitter_rads,
                                params.brake_max_current_a,
                            );
                            imu_task::set_accel_filter_cutoff_hz(params.imu_accel_lpf_cutoff_hz);
                        }

                        if let Ok(resp) = param_cmd_resp {
                            defmt::info!("sending successful parameter update command response");
                            let tp_resp = TelemetryPacket::ParameterCommandResponse(resp);
                            self.telemetry_publisher.publish_immediate(tp_resp);
                        } else if let Err(resp) = param_cmd_resp {
                            defmt::error!("parameter update command failed");
                            defmt::info!("sending failed parameter response");
                            let tp_resp = TelemetryPacket::ParameterCommandResponse(resp);
                            self.telemetry_publisher.publish_immediate(tp_resp);
                        }
                    }
                }
            }

            let t_after_cmd = Instant::now();

            let wheel_vel_meas = Vector4f::new(
                self.motor_fl.read_rads(),
                self.motor_bl.read_rads(),
                self.motor_br.read_rads(),
                self.motor_fr.read_rads(),
            );

            while let Some(gyro) = self.gyro_subscriber.try_next_message_pure() {
                self.last_imu_gyro_theta = gyro[2];
            }

            while let Some(accel) = self.accel_subscriber.try_next_message_pure() {
                self.last_imu_accel_x = accel[0];
                self.last_imu_accel_y = accel[1];
            }

            while let Some(kicker_telemetry) =
                self.kicker_telemetry_subscriber.try_next_message_pure()
            {
                self.last_kicker_telemetry = kicker_telemetry;
            }

            while let Some(power_telemetry) =
                self.power_telemetry_subscriber.try_next_message_pure()
            {
                self.last_power_telemetry = power_telemetry;
            }

            if self.last_command.reset_controller() != 0 {
                robot_controller.reset();
            }

            match robot_controller.control_update(
                self.last_command,
                last_vision_pos_meas,
                last_vision_t_capture_host_us,
                vision_update,
                wheel_vel_meas,
                self.last_imu_gyro_theta,
                self.last_imu_accel_x,
                self.last_imu_accel_y,
                ticks_since_trace_print >= TRACE_PRINT_INTERVAL_TICKS,
            ) {
                Ok(vel_clamped) => {
                    if vel_clamped && self.body_vel_clamp_err_limiter.is_allowed() {
                        defmt::warn!("body velocity clamped");
                        self.telemetry_publisher.publish_immediate(
                            TelemetryPacket::ErrorTelemetry(create_error_telemetry_from_string(
                                "body velocity clamped",
                            )),
                        );
                    }
                    if self.vision_gate_err_limiter.is_allowed() {
                        // let msg = match robot_controller.control_context.last_gate_event {
                        //     VisionGateEvent::SeedReset => {
                        //         Some("vision gate: seed unstable, restarting")
                        //     }
                        //     VisionGateEvent::FirstReject => Some("vision gate: outlier rejected"),
                        //     VisionGateEvent::AcceptJump => {
                        //         Some("vision gate: large jump accepted, controller reset")
                        //     }
                        //     VisionGateEvent::None => None,
                        // };
                        // if let Some(msg) = msg {
                        //     self.telemetry_publisher.publish_immediate(
                        //         TelemetryPacket::ErrorTelemetry(
                        //             create_error_telemetry_from_string(msg),
                        //         ),
                        //     );
                        // }
                    }
                    if robot_controller.tracking_divergence_recovery_active()
                        && self.tracking_diverged_err_limiter.is_allowed()
                    {
                        self.telemetry_publisher.publish_immediate(
                            TelemetryPacket::ErrorTelemetry(create_error_telemetry_from_string(
                                "tracking diverged (possible collision), braking before reset",
                            )),
                        );
                    }
                }
                Err(e) => {
                    self.shared_robot_state.set_controls_err(true);
                    if self.control_update_err_limiter.is_allowed() {
                        defmt::error!("control update error: {}", e);
                        let err_telem = create_error_telemetry_from_string(e.as_str());
                        self.telemetry_publisher
                            .publish_immediate(TelemetryPacket::ErrorTelemetry(err_telem));
                    }
                }
            }
            vision_update = false; // reset vision update flag after use

            let in_hard_stop = self.stop_wheels()
                || ticks_since_control_packet
                    >= (robot_controller.control_context.params.command_timeout_s * CONTROL_FREQ)
                        as usize
                || _cmd_mode == BodyControlMode::BCM_OFF;

            let in_active_brake = !in_hard_stop
                && (self.last_command.game_state_in_halt() != 0
                    || self.last_command.emergency_stop() != 0
                    || _cmd_mode == BodyControlMode::BCM_ESTOP_BRAKE
                    || robot_controller.active_brake_requested());

            // wheel_current_cmd in Amperes; converted to mA below.
            if in_hard_stop != motors_locked_out {
                if in_hard_stop {
                    defmt::info!("control task - motor commands locked out");
                } else {
                    {
                        _cmd_mode
                    };
                    #[cfg(feature = "hf-capture")]
                    hf_capture.on_motors_enabled();
                }
                motors_locked_out = in_hard_stop;
            }
            let (wheel_current_cmd, wheel_vel_cmd) = if in_hard_stop {
                self.active_brake_controller.reset();
                // Motors off (no drive, the wheel speed loop does not run). The next
                // command packet restores the motion type.
                self.motor_fl
                    .set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                self.motor_bl
                    .set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                self.motor_br
                    .set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                self.motor_fr
                    .set_motion_type(CcmMotionControlType::CCM_MCT_MOTOR_OFF);
                (Vector4f::default(), Vector4f::default())
            } else if in_active_brake {
                // Force current-only mode every tick while braking so the motion
                // type cannot lag behind game state changes between command packets.
                self.motor_fl
                    .set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                self.motor_bl
                    .set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                self.motor_br
                    .set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                self.motor_fr
                    .set_motion_type(CcmMotionControlType::CCM_MCT_CURRENT);
                self.motor_fl.set_motion_enabled(true);
                self.motor_bl.set_motion_enabled(true);
                self.motor_br.set_motion_enabled(true);
                self.motor_fr.set_motion_enabled(true);
                let brake_a = self
                    .active_brake_controller
                    .compute(wheel_vel_meas, DEFAULT_CONTROL_DT_US as f32 * 1e-6);
                (brake_a, Vector4f::default())
            } else {
                self.active_brake_controller.reset();
                (
                    robot_controller.get_wheel_currents(),
                    robot_controller.get_wheel_velocities(),
                )
            };

            ////////////////// TODO: Move this/delete this //////////////////////

            // Per-wheel clamp of the feed-forward current (the wheel firmware clamps
            // the total current again, independently).
            let ff_limit_ma = WHEEL_FF_CURRENT_LIMIT_A * 1000.0;
            let unclamped_ma = wheel_current_cmd * 1000.0;
            let wheel_ma = unclamped_ma.map(|c| c.clamp(-ff_limit_ma, ff_limit_ma));
            if wheel_ma != unclamped_ma && self.high_current_err_limiter.is_allowed() {
                defmt::warn!(
                    "wheel FF current clamped: {} {} {} {}",
                    unclamped_ma.x as i16,
                    unclamped_ma.y as i16,
                    unclamped_ma.z as i16,
                    unclamped_ma.w as i16
                );
                self.telemetry_publisher
                    .publish_immediate(TelemetryPacket::ErrorTelemetry(
                        create_error_telemetry_from_string("wheel FF current clamped"),
                    ));
            }

            if ticks_since_trace_print >= TRACE_PRINT_INTERVAL_TICKS {
                let state = robot_controller.control_context.state_estimate;
                let wheel_torques = robot_controller.get_wheel_torques();
                defmt::trace!(
                    "state position: {}, {}, {}",
                    state[(0, 0)],
                    state[(1, 0)],
                    state[(2, 0)]
                );
                defmt::trace!(
                    "state velocity: {}, {}, {}",
                    state[(3, 0)],
                    state[(4, 0)],
                    state[(5, 0)]
                );
                defmt::trace!(
                    "wheel torque cmd: {} {} {} {}",
                    wheel_torques.x,
                    wheel_torques.y,
                    wheel_torques.z,
                    wheel_torques.w
                );
                defmt::trace!(
                    "wheel vel cmd: {} {} {} {}",
                    wheel_vel_cmd.x,
                    wheel_vel_cmd.y,
                    wheel_vel_cmd.z,
                    wheel_vel_cmd.w,
                );
                defmt::trace!(
                    "wheel_ma cmd: {} {} {} {}",
                    wheel_ma.x as i16,
                    wheel_ma.y as i16,
                    wheel_ma.z as i16,
                    wheel_ma.w as i16,
                );
            }

            /////////////////////////////////////////////////////////???????????

            self.motor_fl.set_setpoint(wheel_vel_cmd.x);
            self.motor_bl.set_setpoint(wheel_vel_cmd.y);
            self.motor_br.set_setpoint(wheel_vel_cmd.z);
            self.motor_fr.set_setpoint(wheel_vel_cmd.w);

            self.motor_fl.set_current_setpoint(wheel_ma.x as i16);
            self.motor_bl.set_current_setpoint(wheel_ma.y as i16);
            self.motor_br.set_current_setpoint(wheel_ma.z as i16);
            self.motor_fr.set_current_setpoint(wheel_ma.w as i16);

            #[cfg(feature = "hf-capture-stages")]
            {
                use super::hf_capture::q;
                let tick = ctrl_seq_number as i16;
                let ctx = &robot_controller.control_context;
                let tr = ctx.tracking_debug;
                let od = robot_controller.output_debug;
                let est = ctx.state_estimate;
                let r = tr.ref_state;
                let ra = tr.ref_accel;
                let vu = robot_controller.body_vel_out;
                let au = robot_controller.body_accel_out;
                let ws = wheel_vel_cmd;
                let wm = wheel_vel_meas;
                let wk = od.wheel_vel_kinematic;
                let it = od.wheel_current_target;
                let iff = wheel_ma;
                let (fa, ff) = (od.ff_accel, od.ff_friction);
                let vt = od.vel_track;
                let (mfl, mbl, mbr, mfr) = (
                    &self.motor_fl,
                    &self.motor_bl,
                    &self.motor_br,
                    &self.motor_fr,
                );
                let ew = libm::remainderf(r[2] - est[(2, 0)], core::f32::consts::TAU);
                hf_capture.tick(|| {
                    [
                        tick,
                        q(r[0], 1e3),
                        q(r[1], 1e3),
                        q(r[2], 1e3),
                        q(r[0] - est[(0, 0)], 1e5),
                        q(r[1] - est[(1, 0)], 1e5),
                        q(ew, 1e5),
                        q(r[3], 1e3),
                        q(r[4], 1e3),
                        q(r[5], 1e3),
                        q(ra.x, 1e3),
                        q(ra.y, 1e3),
                        q(ra.z, 1e2),
                        q(est[(5, 0)], 1e3),
                        q(tr.scale_xy, 1e4),
                        q(tr.scale_w, 1e4),
                        q(tr.p_xy_local.x, 1e3),
                        q(tr.p_xy_local.y, 1e3),
                        q(tr.p_w, 1e3),
                        q(tr.rate_fb_w, 1e3),
                        q(vt.x, 1e3),
                        q(vt.y, 1e3),
                        q(vt.z, 1e3),
                        q(vu.x, 1e3),
                        q(vu.y, 1e3),
                        q(vu.z, 1e3),
                        q(au.x, 1e3),
                        q(au.y, 1e3),
                        q(au.z, 1e2),
                        q(fa.x, 1e3),
                        q(fa.y, 1e3),
                        q(fa.z, 1e2),
                        q(ff.x, 1e3),
                        q(ff.y, 1e3),
                        q(ff.z, 1e2),
                        q(wk.x, 100.0),
                        q(wk.y, 100.0),
                        q(wk.z, 100.0),
                        q(wk.w, 100.0),
                        q(ws.x, 100.0),
                        q(ws.y, 100.0),
                        q(ws.z, 100.0),
                        q(ws.w, 100.0),
                        q(it.x, 1e3),
                        q(it.y, 1e3),
                        q(it.z, 1e3),
                        q(it.w, 1e3),
                        iff.x as i16,
                        iff.y as i16,
                        iff.z as i16,
                        iff.w as i16,
                        q(wm.x, 100.0),
                        q(wm.y, 100.0),
                        q(wm.z, 100.0),
                        q(wm.w, 100.0),
                        mfl.read_current_setpoint_ma(),
                        mbl.read_current_setpoint_ma(),
                        mbr.read_current_setpoint_ma(),
                        mfr.read_current_setpoint_ma(),
                    ]
                });
            }

            #[cfg(all(feature = "hf-capture", not(feature = "hf-capture-stages")))]
            {
                use super::hf_capture::q;
                let tick = ctrl_seq_number as i16;
                let gyro = self.last_imu_gyro_theta;
                let state = robot_controller.control_context.state_estimate;
                let u = robot_controller.body_vel_out;
                let (mfl, mbl, mbr, mfr) = (
                    &self.motor_fl,
                    &self.motor_bl,
                    &self.motor_br,
                    &self.motor_fr,
                );
                hf_capture.tick(|| {
                    [
                        tick,
                        q(gyro, 1e3),
                        q(state[(0, 0)], 1e4),
                        q(state[(1, 0)], 1e4),
                        q(state[(2, 0)], 1e4),
                        q(wheel_vel_meas.x, 100.0),
                        q(wheel_vel_meas.y, 100.0),
                        q(wheel_vel_meas.z, 100.0),
                        q(wheel_vel_meas.w, 100.0),
                        q(wheel_vel_cmd.x, 100.0),
                        q(wheel_vel_cmd.y, 100.0),
                        q(wheel_vel_cmd.z, 100.0),
                        q(wheel_vel_cmd.w, 100.0),
                        wheel_ma.x as i16,
                        wheel_ma.y as i16,
                        wheel_ma.z as i16,
                        wheel_ma.w as i16,
                        mfl.read_current_setpoint_ma(),
                        mbl.read_current_setpoint_ma(),
                        mbr.read_current_setpoint_ma(),
                        mfr.read_current_setpoint_ma(),
                        q(u.x, 1e3),
                        q(u.y, 1e3),
                        q(u.z, 1e3),
                    ]
                });
            }

            let t_after_control = Instant::now();

            ///////////////////////////////////
            //  send commands and telemetry  //
            ///////////////////////////////////

            let timestamp_us = (Instant::now() - task_start_time).as_micros();
            self.send_motor_commands_and_telemetry(
                ctrl_seq_number,
                timestamp_us,
                &mut robot_controller,
                cur_state,
            );

            // increment seq number
            ctrl_seq_number = (ctrl_seq_number + 1) & 0x00FF;

            let t_after_telem = Instant::now();

            let motor_packet_process_time = t_after_motor - t_loop_start;
            let command_packet_process_time = t_after_cmd - t_after_motor;
            let control_update_time = t_after_control - t_after_cmd;
            let channel_update_time = t_after_telem - t_after_control;
            let loop_execution_time_us = (t_after_telem - t_loop_start).as_micros();

            /////////// TRACE LOGGING ///////////
            if ticks_since_trace_print > TRACE_PRINT_INTERVAL_TICKS {
                defmt::trace!(
                    "control loop trace: motor_pkt_proc: {} us, cmd_pkt_proc: {} us, control_update: {} us, publish: {} us",
                    motor_packet_process_time.as_micros(),
                    command_packet_process_time.as_micros(),
                    control_update_time.as_micros(),
                    channel_update_time.as_micros(),
                );
                defmt::trace!(
                    "TOTAL CONTROL LOOP EXECUTION TIME: {} us",
                    loop_execution_time_us
                );
            }
            if ticks_since_trace_print > TRACE_PRINT_INTERVAL_TICKS {
                ticks_since_trace_print = 0;
            }
            ticks_since_trace_print += 1;
            /////////////////////////////////////

            ////////// WARNING LOGGING //////////
            // threshold for logging a warning about control loop execution time
            const LOOP_EXECUTION_TIME_THRESHOLD_US: u64 = 600; // 60% of execution frame
            if loop_execution_time_us > LOOP_EXECUTION_TIME_THRESHOLD_US
                && self.loop_exec_err_limiter.is_allowed()
            {
                defmt::warn!(
                        "control loop trace: motor_pkt_proc: {} us, cmd_pkt_proc: {} us, control_update: {} us, publish: {} us",
                        motor_packet_process_time.as_micros(),
                        command_packet_process_time.as_micros(),
                        control_update_time.as_micros(),
                        channel_update_time.as_micros(),
                    );
                defmt::warn!("control loop is taking >{}us: {} us (it may be interrupted by higher priority tasks)", LOOP_EXECUTION_TIME_THRESHOLD_US, loop_execution_time_us);
                self.telemetry_publisher
                    .publish_immediate(TelemetryPacket::ErrorTelemetry(
                        create_error_telemetry_from_string("control loop execution time too high!"),
                    ));
            }
            /////////////////////////////////////

            loop_rate_ticker.next().await;
        }
    }

    async fn flash_motor_firmware(&mut self, debug: bool) {
        defmt::info!("flashing firmware");
        let force_flash = debug;
        if debug {
            let mut had_motor_error = false;
            if self
                .motor_fl
                .init_default_firmware_image(force_flash)
                .await
                .is_err()
            {
                defmt::error!("failed to flash FL");
                had_motor_error = true;
            } else {
                defmt::info!("FL flashed");
            }

            if self
                .motor_bl
                .init_default_firmware_image(force_flash)
                .await
                .is_err()
            {
                defmt::error!("failed to flash BL");
                had_motor_error = true;
            } else {
                defmt::info!("BL flashed");
            }

            if self
                .motor_br
                .init_default_firmware_image(force_flash)
                .await
                .is_err()
            {
                defmt::error!("failed to flash BR");
                had_motor_error = true;
            } else {
                defmt::info!("BR flashed");
            }

            if self
                .motor_fr
                .init_default_firmware_image(force_flash)
                .await
                .is_err()
            {
                defmt::error!("failed to flash FR");
                had_motor_error = true;
            } else {
                defmt::info!("FR flashed");
            }

            if had_motor_error {
                defmt::error!("one or more motors failed to flash.")
            } else {
                defmt::debug!("all motors flashed");
            }
        } else {
            let res = embassy_futures::join::join4(
                self.motor_fl.init_default_firmware_image(force_flash),
                self.motor_bl.init_default_firmware_image(force_flash),
                self.motor_br.init_default_firmware_image(force_flash),
                self.motor_fr.init_default_firmware_image(force_flash),
            )
            .await;

            let error_mask = res.0.is_err() as u8
                | ((res.1.is_err() as u8) & 0x01) << 1
                | ((res.2.is_err() as u8) & 0x01) << 2
                | ((res.3.is_err() as u8) & 0x01) << 3;

            self.shared_robot_state.set_wheels_inop(error_mask);

            if error_mask != 0 {
                defmt::error!(
                    "failed to flash drive motor (FL, BL, BR, FR, DRIB): {}",
                    res
                );
            } else {
                defmt::debug!("motor firmware flashed");
            }
        }
    }

    // fn get_robot_model(&mut self) -> motion::robot_model::RobotModel {
    //     let robot_model_constants: RobotConstants = RobotConstants {
    //         wheel_angles_rad: Vector4::new(
    //             WHEEL_ANGLES_DEG[0].to_radians(),
    //             WHEEL_ANGLES_DEG[1].to_radians(),
    //             WHEEL_ANGLES_DEG[2].to_radians(),
    //             WHEEL_ANGLES_DEG[3].to_radians(),
    //         ),
    //         wheel_radius_m: Vector4::new(
    //             WHEEL_RADIUS_M,
    //             WHEEL_RADIUS_M,
    //             WHEEL_RADIUS_M,
    //             WHEEL_RADIUS_M,
    //         ),
    //         wheel_dist_to_cent_m: Vector4::new(
    //             WHEEL_DISTANCE_TO_ROBOT_CENTER_M,
    //             WHEEL_DISTANCE_TO_ROBOT_CENTER_M,
    //             WHEEL_DISTANCE_TO_ROBOT_CENTER_M,
    //             WHEEL_DISTANCE_TO_ROBOT_CENTER_M,
    //         ),
    //     };

    //     let robot_model: RobotModel = RobotModel::new(robot_model_constants);

    //     return robot_model;
    // }

    fn stop_wheels(&self) -> bool {
        // defmt::debug!("hco: {}, sd req: {}, estop: {}", self.last_power_telemetry.high_current_operations_allowed() == 0, self.shared_robot_state.shutdown_requested(), self.last_command.emergency_stop() != 0);

        // self.last_power_telemetry.high_current_operations_allowed() == 0
        self.shared_robot_state.shutdown_requested()
            || self.shared_robot_state.get_controls_err()
            || self.shared_robot_state.get_imu_inop()
            || self.last_command.reset_controller() != 0
    }
}

#[embassy_executor::task]
async fn control_task_entry(
    mut control_task: ControlTask<
        MAX_RX_PACKET_SIZE,
        MAX_TX_PACKET_SIZE,
        RX_BUF_DEPTH,
        TX_BUF_DEPTH,
    >,
) {
    loop {
        control_task.control_task_entry().await;
        defmt::error!("control task returned");
    }
}

pub async fn start_control_task(
    control_task_spawner: Spawner,
    uart_queue_spawner: SendSpawner,
    robot_state: &'static SharedRobotState,
    command_subscriber: CommandsSubscriber,
    telemetry_publisher: TelemetryPublisher,
    gyro_subscriber: GyroDataSubscriber,
    accel_subscriber: AccelDataSubscriber,
    power_telemetry_subscriber: PowerTelemetrySubscriber,
    kicker_telemetry_subscriber: KickerTelemetrySubscriber,
    motor_fl_uart: Peri<'static, MotorFLUart>,
    motor_fl_rx_pin: Peri<'static, MotorFLUartRxPin>,
    motor_fl_tx_pin: Peri<'static, MotorFLUartTxPin>,
    motor_fl_rx_dma: Peri<'static, MotorFLDmaRx>,
    motor_fl_tx_dma: Peri<'static, MotorFLDmaTx>,
    motor_fl_boot0_pin: Peri<'static, MotorFLBootPin>,
    motor_fl_nrst_pin: Peri<'static, MotorFLResetPin>,
    motor_bl_uart: Peri<'static, MotorBLUart>,
    motor_bl_rx_pin: Peri<'static, MotorBLUartRxPin>,
    motor_bl_tx_pin: Peri<'static, MotorBLUartTxPin>,
    motor_bl_rx_dma: Peri<'static, MotorBLDmaRx>,
    motor_bl_tx_dma: Peri<'static, MotorBLDmaTx>,
    motor_bl_boot0_pin: Peri<'static, MotorBLBootPin>,
    motor_bl_nrst_pin: Peri<'static, MotorBLResetPin>,
    motor_br_uart: Peri<'static, MotorBRUart>,
    motor_br_rx_pin: Peri<'static, MotorBRUartRxPin>,
    motor_br_tx_pin: Peri<'static, MotorBRUartTxPin>,
    motor_br_rx_dma: Peri<'static, MotorBRDmaRx>,
    motor_br_tx_dma: Peri<'static, MotorBRDmaTx>,
    motor_br_boot0_pin: Peri<'static, MotorBRBootPin>,
    motor_br_nrst_pin: Peri<'static, MotorBRResetPin>,
    motor_fr_uart: Peri<'static, MotorFRUart>,
    motor_fr_rx_pin: Peri<'static, MotorFRUartRxPin>,
    motor_fr_tx_pin: Peri<'static, MotorFRUartTxPin>,
    motor_fr_rx_dma: Peri<'static, MotorFRDmaRx>,
    motor_fr_tx_dma: Peri<'static, MotorFRDmaTx>,
    motor_fr_boot0_pin: Peri<'static, MotorFRBootPin>,
    motor_fr_nrst_pin: Peri<'static, MotorFRResetPin>,
) {
    let initial_motor_controller_uart_conifg = stm32_interface::get_bootloader_uart_config();

    //////////////////////////
    //  create motor uarts  //
    //////////////////////////

    let fl_uart = Uart::new(
        motor_fl_uart,
        motor_fl_rx_pin,
        motor_fl_tx_pin,
        motor_fl_tx_dma,
        motor_fl_rx_dma,
        SystemIrqs,
        initial_motor_controller_uart_conifg,
    )
    .unwrap();
    let bl_uart = Uart::new(
        motor_bl_uart,
        motor_bl_rx_pin,
        motor_bl_tx_pin,
        motor_bl_tx_dma,
        motor_bl_rx_dma,
        SystemIrqs,
        initial_motor_controller_uart_conifg,
    )
    .unwrap();
    let br_uart = Uart::new(
        motor_br_uart,
        motor_br_rx_pin,
        motor_br_tx_pin,
        motor_br_tx_dma,
        motor_br_rx_dma,
        SystemIrqs,
        initial_motor_controller_uart_conifg,
    )
    .unwrap();
    let fr_uart = Uart::new(
        motor_fr_uart,
        motor_fr_rx_pin,
        motor_fr_tx_pin,
        motor_fr_tx_dma,
        motor_fr_rx_dma,
        SystemIrqs,
        initial_motor_controller_uart_conifg,
    )
    .unwrap();

    //////////////////////////////////////////////
    //  register motor queues and DMA hardware  //
    //////////////////////////////////////////////

    FRONT_LEFT_IDLE_BUFFERED_UART.init();
    BACK_LEFT_IDLE_BUFFERED_UART.init();
    BACK_RIGHT_IDLE_BUFFERED_UART.init();
    FRONT_RIGHT_IDLE_BUFFERED_UART.init();

    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, FRONT_LEFT, fl_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, BACK_LEFT, bl_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, BACK_RIGHT, br_uart);
    idle_buffered_uart_spawn_tasks!(uart_queue_spawner, FRONT_RIGHT, fr_uart);

    ////////////////////////////////
    //  create motor controllers  //
    ////////////////////////////////

    let motor_fl = ControlWheelMotor::new_from_pins(
        &FRONT_LEFT_IDLE_BUFFERED_UART,
        FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        FRONT_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
        motor_fl_boot0_pin.into(),
        motor_fl_nrst_pin.into(),
        WHEEL_FW_IMG,
    );
    let motor_bl = ControlWheelMotor::new_from_pins(
        &BACK_LEFT_IDLE_BUFFERED_UART,
        BACK_LEFT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        BACK_LEFT_IDLE_BUFFERED_UART.get_uart_write_queue(),
        motor_bl_boot0_pin.into(),
        motor_bl_nrst_pin.into(),
        WHEEL_FW_IMG,
    );
    let motor_br = ControlWheelMotor::new_from_pins(
        &BACK_RIGHT_IDLE_BUFFERED_UART,
        BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        BACK_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
        motor_br_boot0_pin.into(),
        motor_br_nrst_pin.into(),
        WHEEL_FW_IMG,
    );
    let motor_fr = ControlWheelMotor::new_from_pins(
        &FRONT_RIGHT_IDLE_BUFFERED_UART,
        FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_read_queue(),
        FRONT_RIGHT_IDLE_BUFFERED_UART.get_uart_write_queue(),
        motor_fr_boot0_pin.into(),
        motor_fr_nrst_pin.into(),
        WHEEL_FW_IMG,
    );

    let control_task = ControlTask::new(
        robot_state,
        command_subscriber,
        telemetry_publisher,
        gyro_subscriber,
        accel_subscriber,
        power_telemetry_subscriber,
        kicker_telemetry_subscriber,
        motor_fl,
        motor_bl,
        motor_br,
        motor_fr,
    );

    control_task_spawner.spawn(defmt::unwrap!(control_task_entry(control_task)));
}
