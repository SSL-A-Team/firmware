use ateam_common_packets::{
    bindings::BasicTelemetry,
    radio::{is_data_packet_safe, TelemetryPacket},
};
use ateam_lib_stm32::{
    drivers::radio::nora_w36x::ReadStep,
    idle_buffered_uart_read_task, idle_buffered_uart_write_task, static_idle_buffered_uart,
    uart::queue::{IdleBufferedUart, UartReadQueue, UartWriteQueue},
};
use credentials::WifiCredential;
use embassy_executor::{SendSpawner, Spawner};
use embassy_futures::select::{select, Either};
use embassy_stm32::{
    gpio::{AnyPin, Input, Pull},
    usart::{self, DataBits, Parity, StopBits, Uart},
    Peri,
};
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::{
    create_error_telemetry_from_string,
    drivers::radio_robot::TeamColor,
    drivers::radio_robot_nora::{NoraLinkMode, RobotRadioNora},
    pins::*,
    robot_state::SharedRobotState,
    tasks::dotstar_task::{ControlBoardLedCommand, RadioStatusLedCommand},
    SystemIrqs, DEBUG_RADIO_UART_QUEUES,
};

#[macro_export]
macro_rules! create_radio_nora_task {
    ($main_spawner:ident, $rx_uart_queue_spawner:ident, $tx_uart_queue_spawner:ident, $robot_state:ident,
        $radio_command_publisher:ident, $radio_telemetry_subscriber:ident, $led_command_pub:ident,
        $wifi_credentials:ident, $p:ident) => {
        ateam_control_board::tasks::radio_nora_task::start_radio_nora_task(
            $main_spawner,
            $rx_uart_queue_spawner,
            $tx_uart_queue_spawner,
            $robot_state,
            $radio_command_publisher,
            $radio_telemetry_subscriber,
            $led_command_pub,
            &$wifi_credentials,
            $p.USART2,
            $p.PD6,
            $p.PD5,
            $p.PD3,
            $p.PD4,
            $p.DMA2_CH1,
            $p.DMA2_CH0,
            $p.PD7,
            $p.PA15,
        )
        .await;
    };
}

pub const RADIO_LOOP_RATE_MS: u64 = 10;

// AT+USOWB=<socket> (max 11 bytes) + SOH + 2-byte length header
const NORA_USOWB_WIRE_OVERHEAD: usize = 14;
/// Time to let in-flight fire-and-forget write acks arrive before resetting the
/// software session.
const SESSION_RESET_RX_SETTLE_MS: u64 = 20;
pub const RADIO_MAX_TX_PACKET_SIZE: usize =
    ateam_common_packets::MAX_ROBOT_TX_PACKET_SIZE + NORA_USOWB_WIRE_OVERHEAD;

/// Unicast data path once connected to software. The hello handshake always uses binary mode.
pub const RADIO_NORA_LINK_MODE: NoraLinkMode = NoraLinkMode::Transparent;

pub const RADIO_TX_BUF_DEPTH: usize = 4;
// Each DMA read must end on line idle: when a burst fills the buffer, bytes that
// arrive before the next read is armed are lost (3.3 us/byte at 3 Mbaud) and the
// stream desyncs. At 256 bytes about 1 command packet per second failed its CRC.
pub const RADIO_MAX_RX_PACKET_SIZE: usize = 1024;
// NORA-W36x at 3 Mbaud emits each AT response as many tiny idle-separated
// fragments; a shallow queue overflows (silently dropping fragments) while
// the thread-mode consumer is preempted by the control loop.
pub const RADIO_RX_BUF_DEPTH: usize = 32;

static_idle_buffered_uart!(RADIO_NORA, RADIO_MAX_RX_PACKET_SIZE, RADIO_RX_BUF_DEPTH, RADIO_MAX_TX_PACKET_SIZE, RADIO_TX_BUF_DEPTH, DEBUG_RADIO_UART_QUEUES, #[link_section = ".axisram.buffers"]);

#[derive(Clone, Copy, PartialEq, PartialOrd, Debug)]
enum RadioConnectionState {
    Unconnected,
    ConnectedPhys,
    ConnectedUart,
    ConnectedNetwork,
    Connected,
}

pub struct RadioNoraTask<
    const RADIO_MAX_TX_PACKET_SIZE: usize,
    const RADIO_MAX_RX_PACKET_SIZE: usize,
    const RADIO_TX_BUF_DEPTH: usize,
    const RADIO_RX_BUF_DEPTH: usize,
    const DEBUG_UART_QUEUES: bool,
> {
    shared_robot_state: &'static SharedRobotState,
    command_publisher: CommandsPublisher,
    telemetry_subscriber: TelemetrySubcriber,
    led_command_pub: LedCommandPublisher,
    radio: RobotRadioNora<
        'static,
        RADIO_MAX_TX_PACKET_SIZE,
        RADIO_MAX_RX_PACKET_SIZE,
        RADIO_TX_BUF_DEPTH,
        RADIO_RX_BUF_DEPTH,
        DEBUG_UART_QUEUES,
    >,
    radio_ndet_input: Input<'static>,

    connection_state: RadioConnectionState,
    wifi_credentials: &'static [WifiCredential],

    last_software_packet: Instant,
    last_basic_telemetry: BasicTelemetry,
    seq_number: u16,
}

impl<
        const RADIO_MAX_TX_PACKET_SIZE: usize,
        const RADIO_MAX_RX_PACKET_SIZE: usize,
        const RADIO_TX_BUF_DEPTH: usize,
        const RADIO_RX_BUF_DEPTH: usize,
        const DEBUG_UART_QUEUES: bool,
    >
    RadioNoraTask<
        RADIO_MAX_TX_PACKET_SIZE,
        RADIO_MAX_RX_PACKET_SIZE,
        RADIO_TX_BUF_DEPTH,
        RADIO_RX_BUF_DEPTH,
        DEBUG_UART_QUEUES,
    >
{
    const RETRY_DELAY_MS: u64 = 1000;
    const RESPONSE_FROM_PC_TIMEOUT_MS: u64 = 1000;
    /// Hello retry period; the bridge answers in ~100 ms, so retry quickly to rejoin
    /// soon after the link comes back.
    const HELLO_RESPONSE_TIMEOUT_MS: u64 = 300;
    const UART_CONNECT_TIMEOUT_MS: u64 = 8000;

    pub fn new(
        robot_state: &'static SharedRobotState,
        command_publisher: CommandsPublisher,
        telemetry_subscriber: TelemetrySubcriber,
        led_command_pub: LedCommandPublisher,
        radio: RobotRadioNora<
            'static,
            RADIO_MAX_TX_PACKET_SIZE,
            RADIO_MAX_RX_PACKET_SIZE,
            RADIO_TX_BUF_DEPTH,
            RADIO_RX_BUF_DEPTH,
            DEBUG_UART_QUEUES,
        >,
        radio_ndet_input: Input<'static>,
        wifi_credentials: &'static [WifiCredential],
    ) -> Self {
        RadioNoraTask {
            shared_robot_state: robot_state,
            command_publisher,
            telemetry_subscriber,
            led_command_pub,
            radio,
            radio_ndet_input,
            connection_state: RadioConnectionState::Unconnected,
            wifi_credentials,
            last_software_packet: Instant::now(),
            last_basic_telemetry: Default::default(),
            seq_number: Default::default(),
        }
    }

    pub fn new_from_pins(
        robot_state: &'static SharedRobotState,
        command_publisher: CommandsPublisher,
        telemetry_subscriber: TelemetrySubcriber,
        led_command_pub: LedCommandPublisher,
        radio_uart: &'static IdleBufferedUart<
            RADIO_MAX_RX_PACKET_SIZE,
            RADIO_RX_BUF_DEPTH,
            RADIO_MAX_TX_PACKET_SIZE,
            RADIO_TX_BUF_DEPTH,
            DEBUG_UART_QUEUES,
        >,
        radio_rx_uart_queue: &'static UartReadQueue<
            RADIO_MAX_RX_PACKET_SIZE,
            RADIO_RX_BUF_DEPTH,
            DEBUG_UART_QUEUES,
        >,
        radio_tx_uart_queue: &'static UartWriteQueue<
            RADIO_MAX_TX_PACKET_SIZE,
            RADIO_TX_BUF_DEPTH,
            DEBUG_UART_QUEUES,
        >,
        radio_reset_pin: Peri<'static, AnyPin>,
        radio_ndet_pin: Peri<'static, AnyPin>,
        wifi_credentials: &'static [WifiCredential],
    ) -> Self {
        let radio = RobotRadioNora::new(
            radio_uart,
            radio_rx_uart_queue,
            radio_tx_uart_queue,
            radio_reset_pin,
            robot_state.hw_wifi_driver_use_flow_control(),
            RADIO_NORA_LINK_MODE,
        );

        let radio_ndet = Input::new(radio_ndet_pin, Pull::None);

        Self::new(
            robot_state,
            command_publisher,
            telemetry_subscriber,
            led_command_pub,
            radio,
            radio_ndet,
            wifi_credentials,
        )
    }

    async fn radio_task_entry(&mut self) {
        defmt::info!("radio nora task startup");

        let mut radio_loop_rate_ticker = Ticker::every(Duration::from_millis(RADIO_LOOP_RATE_MS));
        let mut last_loop_term_time = Instant::now();

        let mut tx_ctr = 0;

        // initialize a copy of the robot state so we can track updates
        let mut last_robot_state = self.shared_robot_state.get_state();

        // allow default fallback state transition of none
        #[allow(unused_assignments)]
        loop {
            tx_ctr += 1;
            tx_ctr &= 0x03;

            let loop_start_time = Instant::now();
            let connected_at_loop_start = self.connection_state == RadioConnectionState::Connected;
            let loop_invocation_dead_time = loop_start_time - last_loop_term_time;
            if loop_start_time - last_loop_term_time > Duration::from_millis(11) {
                defmt::warn!("radio loop scheuling lagged. Expected ~10ms between loop invocations, but got {:?}us", loop_invocation_dead_time.as_micros());
            }

            // Keep a local flag of radio issues.
            let mut radio_inop_flag_local = false;
            // check for hardware config changes that affect radio connection

            let cur_robot_state = self.shared_robot_state.get_state();
            if cur_robot_state != last_robot_state {
                // we are connected to software and robot id or team was changed on hardware
                if self.connection_state == RadioConnectionState::Connected
                    && (cur_robot_state.hw_robot_id != last_robot_state.hw_robot_id
                        || cur_robot_state.hw_robot_team_is_blue
                            != last_robot_state.hw_robot_team_is_blue)
                {
                    defmt::info!("shell state change triggering software reconnect");
                    self.connection_state = self.reset_software_session().await;
                }

                // We are at least connected on UART and the wifi network id changed
                if self.connection_state >= RadioConnectionState::ConnectedUart
                    && cur_robot_state.hw_wifi_network_index
                        != last_robot_state.hw_wifi_network_index
                {
                    defmt::info!("dip state change triggering wifi network change");

                    if self.radio.is_transparent() {
                        // No AT commands in transparent mode, reset the radio and reconnect.
                        self.connection_state = RadioConnectionState::ConnectedPhys;
                    } else {
                        if self.radio.disconnect_network().await.is_err() {
                            // this is really only an error if we think we're connected
                            // this separation is really poorly handled right now
                            // TODO move all statefulness down into driver
                            defmt::error!("failed to cleanly disconnect - consider radio reboot");
                        }

                        // Go back to reset the full network flow.
                        self.connection_state = RadioConnectionState::ConnectedUart;
                    }
                }
            }

            // Check for missing radio. Highest priority clear of state.
            if self.radio_ndet_input.is_high() {
                defmt::error!("radio appears unplugged.");
                radio_inop_flag_local = true;
                self.connection_state = RadioConnectionState::Unconnected;
                self.led_command_pub
                    .publish(ControlBoardLedCommand::Radio(RadioStatusLedCommand::Off))
                    .await;
            }

            // execute on the connection state

            match self.connection_state {
                RadioConnectionState::Unconnected => {
                    // Radio detect pin says unplugged from above.
                    if radio_inop_flag_local {
                        self.connection_state = RadioConnectionState::Unconnected;
                    } else {
                        // Pin is detected, so connected physically.
                        self.connection_state = RadioConnectionState::ConnectedPhys;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedPhys,
                            ))
                            .await;
                    }
                }
                RadioConnectionState::ConnectedPhys => {
                    if self.connect_uart().await.is_err() {
                        radio_inop_flag_local = true;
                        // If the pin is unconnected, will be overridden out of the state.
                        // So just check UART again.
                        self.connection_state = RadioConnectionState::ConnectedPhys;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedPhys,
                            ))
                            .await;
                    } else {
                        // UART is not in error, so good to go.
                        self.connection_state = RadioConnectionState::ConnectedUart;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedUart,
                            ))
                            .await;
                    }
                }
                RadioConnectionState::ConnectedUart => {
                    let wifi_network_ind = cur_robot_state.hw_wifi_network_index;
                    let wifi_credential = if wifi_network_ind >= self.wifi_credentials.len() {
                        self.wifi_credentials[self.wifi_credentials.len() - 1]
                    } else {
                        self.wifi_credentials[wifi_network_ind]
                    };

                    defmt::debug!(
                        "connecting to network ({}): ssid: {}, password: {}",
                        wifi_network_ind,
                        wifi_credential.get_ssid(),
                        wifi_credential.get_password()
                    );
                    if self
                        .connect_network(wifi_credential, cur_robot_state.hw_robot_id)
                        .await
                        .is_err()
                    {
                        // If network connection failed, go back up to verify UART.

                        self.connection_state = RadioConnectionState::ConnectedPhys;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedPhys,
                            ))
                            .await;
                    } else {
                        self.connection_state = RadioConnectionState::ConnectedNetwork;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedNetwork,
                            ))
                            .await;
                    }

                    radio_loop_rate_ticker.reset();
                }
                RadioConnectionState::ConnectedNetwork => {
                    if let Ok(connected) = self
                        .connect_software(
                            cur_robot_state.hw_robot_id,
                            cur_robot_state.hw_robot_team_is_blue,
                        )
                        .await
                    {
                        if connected {
                            // Refresh last software packet on first connect.
                            self.last_software_packet = Instant::now();
                            self.connection_state = RadioConnectionState::Connected;
                            self.led_command_pub
                                .publish(ControlBoardLedCommand::Radio(
                                    RadioStatusLedCommand::ConnectedSoftware,
                                ))
                                .await;
                        } else {
                            // Software didn't respond to our hello, it may not be started yet.

                            self.connection_state = RadioConnectionState::ConnectedNetwork;
                            self.led_command_pub
                                .publish(ControlBoardLedCommand::Radio(
                                    RadioStatusLedCommand::ConnectedNetwork,
                                ))
                                .await;
                        }
                    } else {
                        // If network connection failed, go back up to verify UART.
                        self.connection_state = RadioConnectionState::ConnectedPhys;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedPhys,
                            ))
                            .await;
                    }

                    radio_loop_rate_ticker.reset();
                }
                RadioConnectionState::Connected => {
                    let _ = self.process_packets(tx_ctr).await;
                    // if we're stably connected, process packets at 100Hz

                    // If timeout have elapsed since we last got a packet, drop the
                    // software session and go back to sending hellos (unless we had a
                    // shutdown request).
                    let cur_time = Instant::now();
                    if !cur_robot_state.shutdown_requested
                        && Instant::duration_since(&cur_time, self.last_software_packet).as_millis()
                            > Self::RESPONSE_FROM_PC_TIMEOUT_MS
                    {
                        defmt::warn!("software timeout - reconnecting");
                        self.connection_state = self.reset_software_session().await;
                        self.led_command_pub
                            .publish(ControlBoardLedCommand::Radio(
                                RadioStatusLedCommand::ConnectedNetwork,
                            ))
                            .await;
                    }
                }
            }

            // set global radio connected flag
            self.shared_robot_state.set_radio_network_ok(
                self.connection_state >= RadioConnectionState::ConnectedNetwork,
            );
            self.shared_robot_state
                .set_radio_bridge_ok(self.connection_state == RadioConnectionState::Connected);
            self.shared_robot_state
                .set_radio_inop(radio_inop_flag_local);

            if radio_inop_flag_local {
                // If hardware problems is present, adds a delay.
                Timer::after_millis(Self::RETRY_DELAY_MS).await;
            }

            last_robot_state = cur_robot_state;

            let loop_end_time = Instant::now();
            let loop_execution_time = loop_end_time - loop_start_time;
            // Skip the iteration that completes the connection: it includes the
            // hello handshake.
            if loop_execution_time > Duration::from_millis(10) && connected_at_loop_start {
                // delay is probably due to delay in ack from the module. This task async awaits the module ack, so it's not hanging up the system.
                defmt::warn!("radio loop is connected and taking >10ms to complete (it may be interrupted by higher priority tasks). This is >100% of an execution frame. Did transmit ack pile up in a brust transfer? Loop execution time {:?}", loop_execution_time.as_micros());
            }

            last_loop_term_time = Instant::now();

            radio_loop_rate_ticker.next().await;
        }
    }

    async fn connect_uart(&mut self) -> Result<(), ()> {
        defmt::info!("connecting radio uart");
        match select(
            self.radio.connect_uart(),
            Timer::after_millis(Self::UART_CONNECT_TIMEOUT_MS),
        )
        .await
        {
            Either::First(res) => {
                if res.is_err() {
                    defmt::error!("failed to establish radio UART connection.");
                    Err(())
                } else {
                    defmt::debug!("established radio uart coms");
                    Ok(())
                }
            }
            Either::Second(_) => {
                defmt::error!("initial radio uart connection timed out");
                Err(())
            }
        }
    }

    async fn connect_network(
        &mut self,
        wifi_network: WifiCredential,
        robot_id: u8,
    ) -> Result<(), ()> {
        if self
            .radio
            .connect_to_network(wifi_network, robot_id)
            .await
            .is_err()
        {
            defmt::error!("failed to connect to wifi network.");
            return Err(());
        }
        defmt::info!("radio connected");

        let res = self.radio.open_multicast().await;
        if res.is_err() {
            defmt::error!("failed to establish multicast socket to network.");
            return Err(());
        }
        defmt::info!("multicast open");

        Ok(())
    }

    /// Drop the software session (unicast peer) and reopen the hello socket, keeping
    /// the WiFi link. Returns the state to continue from: `ConnectedNetwork` to
    /// re-send hellos, or `ConnectedUart` to redo the network connection if the
    /// sockets could not be reset.
    async fn reset_software_session(&mut self) -> RadioConnectionState {
        if self.radio.is_transparent() {
            // No AT commands in transparent mode, reset the radio and reconnect.
            return RadioConnectionState::ConnectedPhys;
        }

        // Fire-and-forget write acks may still be in flight; let them arrive and drop
        // them so they are not taken as responses to the socket commands below.
        self.radio.set_fire_and_forget_sends(false);
        Timer::after_millis(SESSION_RESET_RX_SETTLE_MS).await;
        self.radio.discard_pending_rx();

        let res = match self.radio.close_peer().await {
            Ok(()) => self
                .radio
                .open_multicast()
                .await
                .map_err(|e| ("open hello socket", e)),
            Err(e) => Err(("close peer", e)),
        };
        match res {
            Ok(()) => RadioConnectionState::ConnectedNetwork,
            Err((step, e)) => {
                defmt::warn!(
                    "could not reset the software session ({}: {}), reconnecting network",
                    step,
                    e
                );
                let _ = self.radio.disconnect_network().await;
                RadioConnectionState::ConnectedUart
            }
        }
    }

    async fn connect_software(&mut self, robot_id: u8, is_blue: bool) -> Result<bool, ()> {
        defmt::info!("sending hello");

        let team_color = if is_blue {
            TeamColor::Blue
        } else {
            TeamColor::Yellow
        };

        if self.radio.send_hello(robot_id, team_color).await.is_err() {
            defmt::error!("send hello failed.");
            return Err(());
        }

        let hello = self
            .radio
            .wait_hello(Duration::from_millis(Self::HELLO_RESPONSE_TIMEOUT_MS))
            .await;
        match hello {
            Ok(hello) => {
                defmt::info!(
                    "recieved hello resp to: {}.{}.{}.{}:{}",
                    hello.ipv4[0],
                    hello.ipv4[1],
                    hello.ipv4[2],
                    hello.ipv4[3],
                    hello.port
                );

                let start_time = Instant::now();
                // Socket state is uncertain if either step fails, so return Err to
                // re-establish the network connection instead of retrying the hello.
                if let Err(e) = self.radio.close_peer().await {
                    defmt::warn!("failed to close multicast peer: {}", e);
                    return Err(());
                }

                if let Err(e) = self.radio.open_unicast(hello.ipv4, hello.port).await {
                    defmt::warn!("failed to open unicast port: {}", e);
                    return Err(());
                }
                // Data phase: don't block on per-write acks (they're drained by the read loop).
                self.radio.set_fire_and_forget_sends(true);
                defmt::info!("unicast open ({})", self.radio.link_mode());

                let end_time = Instant::now();
                defmt::info!(
                    "multicast peer closed (took {} ms)",
                    (end_time - start_time).as_millis()
                );

                Ok(true)
            }
            Err(e) => {
                defmt::warn!("hello response failed: {}", e);
                Ok(false)
            }
        }
    }

    /// Exchange packets with software.
    ///
    /// This task shares the thread-mode executor with the 1 kHz control loop, and
    /// none of the reads or (fire-and-forget) writes below actually suspend. To keep
    /// a burst of packets from delaying the control tick, every read step and every
    /// write is followed by a `yield_now()`.
    async fn process_packets(&mut self, _tx_ctr: i32) -> Result<(), ()> {
        // read any packets
        loop {
            match self.radio.read_packet_step() {
                Ok(ReadStep::Data(c2_pkt)) => {
                    // update the last packet timestamp
                    self.last_software_packet = Instant::now();
                    if is_data_packet_safe(&c2_pkt) {
                        self.command_publisher.publish_immediate(c2_pkt);
                    } else {
                        defmt::error!("RadioNoraTask - received unsafe packet");
                        let error_telemetry = create_error_telemetry_from_string(
                            "Received unsafe command packet - check for NaNs",
                        );
                        if self
                            .radio
                            .send_error_telemetry(error_telemetry)
                            .await
                            .is_err()
                        {
                            defmt::warn!("RadioNoraTask - failed to send error telemetry packet");
                        }
                    }
                }
                Ok(ReadStep::Pending) => {}
                Ok(ReadStep::Empty) => break,
                Err(()) => {
                    defmt::warn!("RadioNoraTask - error reading data packet");
                    break;
                }
            }
            embassy_futures::yield_now().await;
        }

        // write outbound packets
        // At most one extended telemetry packet (the latest) per radio loop: bursts
        // of these ~570 byte packets above ~100 Hz jam the NORA-W36 (it stops both
        // directions for seconds and the session has to be rebuilt).
        let mut extended = None;
        loop {
            if let Some(telemetry) = self.telemetry_subscriber.try_next_message_pure() {
                match telemetry {
                    TelemetryPacket::Basic(basic) => {
                        self.last_basic_telemetry = basic;
                    }
                    TelemetryPacket::Extended(control) => {
                        if self.shared_robot_state.get_radio_send_extended_telem() {
                            extended = Some(control);
                        }
                    }
                    TelemetryPacket::ParameterCommandResponse(pc_resp) => {
                        if self.radio.send_parameter_response(pc_resp).await.is_err() {
                            defmt::warn!(
                                "RadioNoraTask - failed to send control parameter response packet"
                            );
                        }
                    }
                    TelemetryPacket::ErrorTelemetry(error_packet) => {
                        if self.radio.send_error_telemetry(error_packet).await.is_err() {
                            defmt::warn!("RadioNoraTask - failed to send error packet");
                        }
                    }
                }
                embassy_futures::yield_now().await;
            } else {
                break;
            }
        }

        if let Some(control) = extended {
            if self
                .radio
                .send_control_debug_telemetry(control)
                .await
                .is_err()
            {
                defmt::warn!("RadioNoraTask - failed to send control debug telemetry packet");
            }
            embassy_futures::yield_now().await;
        }

        // always send the latest telemetry
        // if tx_ctr == 0 {
        self.last_basic_telemetry.transmission_sequence_number = self.seq_number as u8;
        self.seq_number = (self.seq_number + 1) & 0x00FF;

        if let Err(e) = self.radio.send_telemetry(self.last_basic_telemetry).await {
            defmt::warn!("RadioNoraTask - failed to send basic telem packet {:?}", e);
        }
        // }

        Ok(())
    }
}

pub fn startup_uart_config() -> usart::Config {
    let mut radio_uart_config = usart::Config::default();
    // radio_uart_config.baudrate = 115_200;
    radio_uart_config.baudrate = 3_000_000;
    radio_uart_config.data_bits = DataBits::DataBits8;
    radio_uart_config.stop_bits = StopBits::STOP1;
    radio_uart_config.parity = Parity::ParityNone;

    radio_uart_config
}

#[embassy_executor::task]
async fn radio_nora_task_entry(
    mut radio_task: RadioNoraTask<
        RADIO_MAX_TX_PACKET_SIZE,
        RADIO_MAX_RX_PACKET_SIZE,
        RADIO_TX_BUF_DEPTH,
        RADIO_RX_BUF_DEPTH,
        DEBUG_RADIO_UART_QUEUES,
    >,
) {
    loop {
        radio_task.radio_task_entry().await;
        defmt::error!("radio nora task returned");
    }
}

pub async fn start_radio_nora_task(
    radio_task_spawner: Spawner,
    rx_queue_spawner: SendSpawner,
    tx_queue_spawner: SendSpawner,
    robot_state: &'static SharedRobotState,
    command_publisher: CommandsPublisher,
    telemetry_subscriber: TelemetrySubcriber,
    led_command_pub: LedCommandPublisher,
    wifi_credentials: &'static [WifiCredential],
    radio_uart: Peri<'static, RadioUART>,
    radio_uart_rx_pin: Peri<'static, RadioUartRxPin>,
    radio_uart_tx_pin: Peri<'static, RadioUartTxPin>,
    _radio_uart_cts_pin: Peri<'static, RadioUartCtsPin>,
    _radio_uart_rts_pin: Peri<'static, RadioUartRtsPin>,
    radio_uart_rx_dma: Peri<'static, RadioRxDMA>,
    radio_uart_tx_dma: Peri<'static, RadioTxDMA>,
    radio_reset_pin: Peri<'static, RadioResetPin>,
    radio_ndet_pin: Peri<'static, RadioNDetectPin>,
) {
    let uart_conifg = startup_uart_config();

    // wait for IO task to read dip switches
    loop {
        let cur_robot_state = robot_state.get_state();
        if !cur_robot_state.hw_init_state_valid {
            Timer::after_millis(10).await;
        } else {
            break;
        }
    }

    let radio_uart = if robot_state.hw_wifi_driver_use_flow_control() {
        defmt::info!("radio will use flow control");
        Uart::new_with_rtscts(
            radio_uart,
            radio_uart_rx_pin,
            radio_uart_tx_pin,
            _radio_uart_rts_pin,
            _radio_uart_cts_pin,
            radio_uart_tx_dma,
            radio_uart_rx_dma,
            SystemIrqs,
            uart_conifg,
        )
        .unwrap()
    } else {
        defmt::info!("radio will NOT use flow control");
        Uart::new(
            radio_uart,
            radio_uart_rx_pin,
            radio_uart_tx_pin,
            radio_uart_tx_dma,
            radio_uart_rx_dma,
            SystemIrqs,
            uart_conifg,
        )
        .unwrap()
    };
    let (radio_uart_tx, radio_uart_rx) = Uart::split(radio_uart);

    defmt::info!("uart initialized");
    RADIO_NORA_IDLE_BUFFERED_UART.init();

    defmt::info!("uart queue init");

    rx_queue_spawner.spawn(idle_buffered_uart_read_task!(RADIO_NORA, radio_uart_rx).unwrap());
    defmt::info!("radio uart read task online");
    tx_queue_spawner.spawn(idle_buffered_uart_write_task!(RADIO_NORA, radio_uart_tx).unwrap());
    defmt::info!("radio uart write task online");

    let radio_task = RadioNoraTask::new_from_pins(
        robot_state,
        command_publisher,
        telemetry_subscriber,
        led_command_pub,
        &RADIO_NORA_IDLE_BUFFERED_UART,
        RADIO_NORA_IDLE_BUFFERED_UART.get_uart_read_queue(),
        RADIO_NORA_IDLE_BUFFERED_UART.get_uart_write_queue(),
        radio_reset_pin.into(),
        radio_ndet_pin.into(),
        wifi_credentials,
    );

    radio_task_spawner.spawn(defmt::unwrap!(radio_nora_task_entry(radio_task)));
    defmt::info!("radio nora task online");
}
