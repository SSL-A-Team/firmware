use crate::crc::crc32;
use ateam_common_packets::bindings::{
    self, BasicControl, BasicTelemetry, CommandCode, ErrorTelemetry, ExtendedTelemetry,
    HelloRequest, HelloResponse, ParameterCommand, RadioData, RadioHeader, RadioPacket,
};
use ateam_common_packets::radio::DataPacket;
use ateam_lib_stm32::ateam_lib_crossarch::stream_deframer::{FrameCheck, StreamDeframer};
use ateam_lib_stm32::drivers::radio::nora_w36x::{
    DataMode, NoraRadioError, NoraW36x, ReadStep, SocketConnection, TransparentLinkType, WifiAuth,
};
use ateam_lib_stm32::drivers::radio::w36x::at_protocol::SocketProtocol;
use ateam_lib_stm32::uart::queue::{IdleBufferedUart, UartReadQueue, UartWriteQueue};
use core::cell::{Cell, RefCell};
use core::fmt::Write;
use core::mem::size_of;
use credentials::WifiCredential;
use embassy_futures::select::{select, Either};
use embassy_stm32::gpio::{AnyPin, Level, Output, Speed};
use embassy_stm32::usart::{self, DataBits, Parity, StopBits};
use embassy_stm32::{uid, Peri};
use embassy_time::{Duration, Instant, Timer};
use heapless::String;

use defmt::Format;

use super::radio_robot::TeamColor;

const MULTICAST_IP: &str = "224.4.20.69";
const MULTICAST_PORT: u16 = 42069;
const LOCAL_PORT: u16 = 42069;

// Holds up to two max-size packets so a partial frame plus a following full frame fit.
// The size is a literal in the type: a const item path there makes RobotRadioNora invariant over 'a.
type TmDeframer = StreamDeframer<1112>;
const _: () = assert!(TmDeframer::CAPACITY >= 2 * size_of::<RadioPacket>());
// A partial frame older than this is assumed to be corrupt (lost bytes) and dropped.
const TM_PARTIAL_FRAME_TIMEOUT: Duration = Duration::from_millis(50);

/// How unicast data is exchanged with the radio once software is connected.
/// The hello handshake always uses binary (AT) mode.
#[derive(Clone, Copy, PartialEq, Debug, Format)]
pub enum NoraLinkMode {
    /// AT+USOWB writes and +UESODB direct binary receive events.
    Binary,
    /// AT+UTM on the unicast UDP socket: raw UART <-> UDP passthrough.
    Transparent,
}

/// Validates an A-Team radio packet at the head of a transparent mode byte stream.
/// Frame length is derived from the command code; header data_length must agree.
fn tm_frame_check(buf: &[u8]) -> FrameCheck {
    const HEADER_SIZE: usize = size_of::<RadioHeader>();
    const CMD_CODE_OFFSET: usize = 4;
    const DATA_LEN_OFFSET: usize = 6;

    if buf.len() <= CMD_CODE_OFFSET {
        return FrameCheck::NeedMore;
    }

    let payload_size = match buf[CMD_CODE_OFFSET] {
        CommandCode::CC_CONTROL => size_of::<BasicControl>(),
        CommandCode::CC_ROBOT_PARAMETER_COMMAND => size_of::<ParameterCommand>(),
        CommandCode::CC_HELLO_RESP => size_of::<HelloResponse>(),
        _ => return FrameCheck::Invalid,
    };

    if buf.len() < HEADER_SIZE {
        return FrameCheck::NeedMore;
    }

    let data_length = u16::from_le_bytes([buf[DATA_LEN_OFFSET], buf[DATA_LEN_OFFSET + 1]]) as usize;
    if data_length != payload_size {
        return FrameCheck::Invalid;
    }

    let total = HEADER_SIZE + payload_size;
    if buf.len() < total {
        FrameCheck::NeedMore
    } else {
        FrameCheck::Complete(total)
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Format)]
pub enum RobotRadioNoraError {
    DriverError(NoraRadioError),

    RequestTimedOut,

    ConnectUartBadStartup,
    ConnectUartBadEcho,
    ConnectUartBadRadioConfigUpdate,
    ConnectUartBadHostConfigUpdate,

    ConnectWifiBadHostName,
    ConnectWifiBadConfig,
    ConnectWifiConnectionFailed,

    OpenMulticastError,
    OpenSocketError,

    DisconnectFailed,

    SocketMissing,
    TransparentModeActive,

    SoftwareConnectAckHeaderInvalid,
    SoftwareHelloHeaderInvalid,

    ControlPacketDecodeInvalid,
    ParameterPacketDecodeInvalid,
    PacketTypeUnknown,
    PacketCrcMismatch,
}

impl From<NoraRadioError> for RobotRadioNoraError {
    fn from(err: NoraRadioError) -> Self {
        RobotRadioNoraError::DriverError(err)
    }
}

unsafe impl<
        'a,
        const LEN_RX: usize,
        const LEN_TX: usize,
        const DEPTH_TX: usize,
        const DEPTH_RX: usize,
        const DEBUG_UART_QUEUES: bool,
    > Send for RobotRadioNora<'a, LEN_RX, LEN_TX, DEPTH_TX, DEPTH_RX, DEBUG_UART_QUEUES>
{
}

pub struct RobotRadioNora<
    'a,
    const LEN_TX: usize,
    const LEN_RX: usize,
    const DEPTH_TX: usize,
    const DEPTH_RX: usize,
    const DEBUG_UART_QUEUES: bool,
> {
    nora_driver: NoraW36x<'a, LEN_TX, LEN_RX, DEPTH_TX, DEPTH_RX, DEBUG_UART_QUEUES>,
    reset_pin: Output<'a>,
    #[allow(dead_code)]
    use_flow_control: bool,
    socket: Option<SocketConnection>,
    fire_and_forget_sends: bool,
    link_mode: NoraLinkMode,
    tm_deframer: RefCell<TmDeframer>,
    tm_last_rx: Cell<Instant>,
}

impl<
        'a,
        const LEN_TX: usize,
        const LEN_RX: usize,
        const DEPTH_TX: usize,
        const DEPTH_RX: usize,
        const DEBUG_UART_QUEUES: bool,
    > RobotRadioNora<'a, LEN_TX, LEN_RX, DEPTH_TX, DEPTH_RX, DEBUG_UART_QUEUES>
{
    pub fn new(
        uart: &'a IdleBufferedUart<LEN_RX, DEPTH_RX, LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
        read_queue: &'a UartReadQueue<LEN_RX, DEPTH_RX, DEBUG_UART_QUEUES>,
        write_queue: &'a UartWriteQueue<LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
        reset_pin: Peri<'static, AnyPin>,
        use_flow_control: bool,
        link_mode: NoraLinkMode,
    ) -> RobotRadioNora<'a, LEN_TX, LEN_RX, DEPTH_TX, DEPTH_RX, DEBUG_UART_QUEUES> {
        let reset_pin = Output::new(reset_pin, Level::High, Speed::Medium);
        let radio = NoraW36x::new(read_queue, write_queue, uart);

        Self {
            nora_driver: radio,
            reset_pin,
            socket: None,
            use_flow_control,
            fire_and_forget_sends: false,
            link_mode,
            tm_deframer: RefCell::new(StreamDeframer::new()),
            tm_last_rx: Cell::new(Instant::now()),
        }
    }

    pub fn link_mode(&self) -> NoraLinkMode {
        self.link_mode
    }

    /// True once the unicast link has entered transparent mode. AT commands (socket
    /// close, wifi disconnect, ...) are unavailable until the radio is reset.
    pub fn is_transparent(&self) -> bool {
        self.nora_driver.is_transparent()
    }

    /// Leave transparent mode via the +++ escape sequence (takes > 2s with default guards).
    /// The robot task recovers via hardware reset instead; this is for tools/tests.
    pub async fn exit_transparent_mode(&mut self) -> Result<(), RobotRadioNoraError> {
        self.nora_driver.exit_transparent_mode().await?;
        self.tm_deframer.borrow_mut().clear();
        Ok(())
    }

    pub fn get_startup_uart_config(&self) -> usart::Config {
        let mut startup_radio_uart_config = usart::Config::default();
        startup_radio_uart_config.baudrate = 3_000_000;
        startup_radio_uart_config.data_bits = DataBits::DataBits8;
        startup_radio_uart_config.stop_bits = StopBits::STOP1;
        startup_radio_uart_config.parity = Parity::ParityNone;

        startup_radio_uart_config
    }

    pub fn get_highspeed_uart_config(&self) -> usart::Config {
        let mut highspeed_radio_uart_config = usart::Config::default();
        highspeed_radio_uart_config.baudrate = 3_000_000;
        highspeed_radio_uart_config.stop_bits = StopBits::STOP1;
        highspeed_radio_uart_config.data_bits = DataBits::DataBits8;
        // NORA-W36 AT+USYUS only configures baudrate and flow control;
        // data format is fixed at 8N1, so parity must stay None
        highspeed_radio_uart_config.parity = usart::Parity::ParityNone;

        highspeed_radio_uart_config
    }

    pub async fn connect_uart(&mut self) -> Result<(), RobotRadioNoraError> {
        // reset host uart config to match the startup config before resetting the radio
        // if self
        //     .nora_driver
        //     .update_host_uart_config(self.get_startup_uart_config())
        //     .await
        //     .is_err()
        // {
        //     defmt::debug!("failed to reset host uart to startup config.");
        // }

        defmt::trace!("Will reset the radio for baseline.");
        // reset the radio so we can listen for the startup event
        // PD7 drives an inverting transistor to the radio's active-low nRESET:
        //   PD7 Low  → nRESET High (radio running)
        //   PD7 High → nRESET Low  (radio in reset)
        // Ensure a clean reset pulse: release first, then assert, then release
        self.reset_pin.set_low();
        Timer::after(Duration::from_millis(10)).await;
        self.reset_pin.set_high();
        // t_RESET is Minimum 1ms (4.2.3 in the datasheet), but we'll give it a bit more time to be safe
        Timer::after(Duration::from_millis(10)).await;
        self.reset_pin.set_low();
        defmt::trace!("Reset released, waiting for radio boot.");

        // Wait for radio to boot (t_STARTUP is 2.3s per datasheet section 4.2.3)
        defmt::trace!("Waiting for radio startup with timeout.");
        match select(
            self.nora_driver.wait_startup(),
            Timer::after(Duration::from_millis(5000)),
        )
        .await
        {
            Either::First(res) => {
                if res.is_err() {
                    defmt::debug!("radio startup packet wait failed");
                    return Err(RobotRadioNoraError::ConnectUartBadStartup);
                }
            }
            Either::Second(_) => {
                defmt::debug!("radio startup packet wait timed out");
                return Err(RobotRadioNoraError::ConnectUartBadStartup);
            }
        }

        defmt::trace!("Radio UART Startup received");

        // The module rebooted: old sockets are gone and it is back in AT mode.
        self.socket = None;
        self.tm_deframer.borrow_mut().clear();

        //defmt::trace!("increasing link speed");
        //// NORA config_uart only takes baudrate and flow control (no data_bits/parity params)
        //if self
        //    .nora_driver
        //    .config_uart(baudrate, self.use_flow_control)
        //    .await
        //    .is_err()
        //{
        //    defmt::debug!("error increasing radio baud rate.");
        //    return Err(RobotRadioNoraError::ConnectUartBadRadioConfigUpdate);
        //}
        //defmt::trace!("configured radio link speed");

        // TODO Make this happen ahead of time.
        //if self
        //    .nora_driver
        //    .update_host_uart_config(self.get_highspeed_uart_config())
        //    .await
        //    .is_err()
        //{
        //    defmt::debug!("error increasing host baud rate.");
        //    return Err(RobotRadioNoraError::ConnectUartBadHostConfigUpdate);
        //}
        //defmt::trace!("configured host link speed");

        // Allow the radio time to stabilize after baud rate switch
        //Timer::after(Duration::from_millis(50)).await;

        // NORA-W36x does not use EDM mode - it stays in AT command mode.
        // Enable direct binary mode for inline data delivery in +UESODB/+UESODBF events
        // (replaces the 2-step buffered approach of +UESODA then AT+USORB).
        if self
            .nora_driver
            .set_socket_receive_mode(DataMode::DirectBinaryMode)
            .await
            .is_err()
        {
            defmt::debug!("error setting direct binary receive mode");
            return Err(RobotRadioNoraError::ConnectUartBadRadioConfigUpdate);
        }
        defmt::trace!("configured direct binary receive mode");

        Ok(())
    }

    pub async fn disconnect_network(&mut self) -> Result<(), RobotRadioNoraError> {
        if self.nora_driver.is_transparent() {
            // AT commands can't be issued in transparent mode; caller must reset the radio.
            defmt::warn!("cannot disconnect network in transparent mode, radio reset required");
            self.socket = None;
            return Err(RobotRadioNoraError::TransparentModeActive);
        }

        let mut had_error = false;
        if let Some(socket) = self.socket.take() {
            defmt::debug!("closing socket..");
            if self
                .nora_driver
                .close_socket(socket.socket_id)
                .await
                .is_err()
            {
                defmt::warn!("failed to close socket on network dc");
                had_error = true;
            } else {
                defmt::debug!("closed socket.")
            }
        }

        defmt::debug!("closing wifi.");
        // NORA disconnect_wifi takes no config_id parameter
        if self.nora_driver.disconnect_wifi().await.is_err() {
            defmt::warn!("failed to disconnect network.");
            had_error = true;
        } else {
            defmt::debug!("disconnected wifi.")
        }

        if had_error {
            Err(RobotRadioNoraError::DisconnectFailed)
        } else {
            Ok(())
        }
    }

    pub async fn connect_to_network(
        &mut self,
        wifi_credential: WifiCredential,
        robot_number: u8,
    ) -> Result<(), RobotRadioNoraError> {
        // set radio hardware name enumeration
        let uid = uid::uid();
        let uid_u16 = (uid[1] as u16) << 8 | uid[0] as u16;

        let mut s = String::<25>::new();
        core::write!(
            &mut s,
            "A-Team Robot #{:02X} ({:04X})",
            robot_number,
            uid_u16
        )
        .unwrap();
        if self.nora_driver.set_host_name(s.as_str()).await.is_err() {
            defmt::trace!("could not set radio host name");
            return Err(RobotRadioNoraError::ConnectWifiBadHostName);
        }

        // Load the wifi network configuration (only supports one profile, at index 0)
        let wifi_ssid = wifi_credential.get_ssid();
        let wifi_pass = WifiAuth::WPA {
            passphrase: wifi_credential.get_password(),
        };
        if self
            .nora_driver
            .config_wifi(wifi_ssid, wifi_pass)
            .await
            .is_err()
        {
            defmt::trace!("could not configure wifi profile");
            return Err(RobotRadioNoraError::ConnectWifiBadConfig);
        }

        // Connect to config slot (only supports one, at index 0)
        if self.nora_driver.connect_wifi().await.is_err() {
            defmt::trace!("could not connect to wifi");

            let _ = self.disconnect_network().await;

            return Err(RobotRadioNoraError::ConnectWifiConnectionFailed);
        }

        // if we made it this far, we're connected
        Ok(())
    }

    pub async fn open_multicast(&mut self) -> Result<(), RobotRadioNoraError> {
        // Create an unconnected socket bound to LOCAL_PORT. Unconnected so it receives
        // from any source (HelloResponse comes from software's unicast address).
        // Bound to LOCAL_PORT so software knows exactly which port to reply to.
        // send_hello creates its own temporary connected TX socket for the multicast send.
        let socket_id = self
            .nora_driver
            .create_socket(SocketProtocol::UDP)
            .await
            .map_err(|_| RobotRadioNoraError::OpenSocketError)?;

        self.nora_driver
            .bind_socket(socket_id, LOCAL_PORT)
            .await
            .map_err(|_| RobotRadioNoraError::OpenSocketError)?;

        self.socket = Some(SocketConnection { socket_id });
        Ok(())
    }

    pub async fn open_unicast(
        &mut self,
        ipv4: [u8; 4],
        port: u16,
    ) -> Result<(), RobotRadioNoraError> {
        let mut addr = String::<16>::new();
        core::write!(&mut addr, "{}.{}.{}.{}", ipv4[0], ipv4[1], ipv4[2], ipv4[3],).unwrap();

        let socket_id = self
            .nora_driver
            .create_socket(SocketProtocol::UDP)
            .await
            .map_err(|_| RobotRadioNoraError::OpenSocketError)?;

        self.nora_driver
            .bind_socket(socket_id, LOCAL_PORT)
            .await
            .map_err(|_| RobotRadioNoraError::OpenSocketError)?;

        let socket = self
            .nora_driver
            .connect_socket(socket_id, addr.as_str(), port, SocketProtocol::UDP)
            .await?;

        if self.link_mode == NoraLinkMode::Transparent {
            // UART data now goes to the connected peer; received datagrams are written raw to UART.
            let mut res = self
                .nora_driver
                .enter_transparent_mode(TransparentLinkType::Udp, socket.socket_id)
                .await;
            if res.is_err() {
                defmt::warn!(
                    "AT+UTM with UDP link type rejected, retrying with generic socket type"
                );
                res = self
                    .nora_driver
                    .enter_transparent_mode(TransparentLinkType::Socket, socket.socket_id)
                    .await;
            }
            if let Err(e) = res {
                defmt::error!("failed to enter transparent mode: {:?}", e);
                let _ = self.nora_driver.close_socket(socket.socket_id).await;
                return Err(e.into());
            }
            self.tm_deframer.borrow_mut().clear();
            self.tm_last_rx.set(Instant::now());
        }

        self.socket = Some(socket);
        Ok(())
    }

    pub async fn close_peer(&mut self) -> Result<(), RobotRadioNoraError> {
        if self.nora_driver.is_transparent() {
            defmt::warn!("cannot close peer in transparent mode, radio reset required");
            return Err(RobotRadioNoraError::TransparentModeActive);
        }
        if let Some(socket) = &self.socket {
            self.nora_driver.close_socket(socket.socket_id).await?;
            self.socket = None;
            Ok(())
        } else {
            Err(RobotRadioNoraError::SocketMissing)
        }
    }

    /// Discard all pending receive data (see `NoraW36x::discard_pending_rx`).
    pub fn discard_pending_rx(&self) {
        self.nora_driver.discard_pending_rx();
    }

    pub fn set_fire_and_forget_sends(&mut self, enabled: bool) {
        self.fire_and_forget_sends = enabled;
    }

    pub async fn send_data(&self, data: &[u8]) -> Result<(), RobotRadioNoraError> {
        if let Some(socket) = &self.socket {
            if self.nora_driver.is_transparent() {
                self.nora_driver.send_raw(data)?;
            } else if self.fire_and_forget_sends {
                self.nora_driver
                    .send_data_no_ack(socket.socket_id, data)
                    .await?;
            } else {
                self.nora_driver.send_data(socket.socket_id, data).await?;
            }
            Ok(())
        } else {
            Err(RobotRadioNoraError::SocketMissing)
        }
    }

    pub async fn read_data<RET, FN>(&self, fn_read: FN) -> Result<RET, RobotRadioNoraError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        if let Some(socket) = &self.socket {
            let ret = self
                .nora_driver
                .read_data(socket.socket_id, size_of::<RadioPacket>() as u16, fn_read)
                .await?;
            Ok(ret)
        } else {
            Err(RobotRadioNoraError::SocketMissing)
        }
    }

    pub fn read_data_nonblocking<RET, FN>(
        &self,
        mut fn_read: FN,
    ) -> Result<Option<RET>, RobotRadioNoraError>
    where
        FN: FnMut(&[u8]) -> RET,
    {
        if self.socket.is_some() {
            if self.nora_driver.is_transparent() {
                return self.read_frame_transparent(fn_read);
            }
            // In direct binary mode, +UESODB/+UESODBF events contain inline data.
            // Fire-and-forget write acks arrive as many small non-data fragments at
            // 3 Mbaud, so drain those here rather than stalling the read loop on them.
            while self.nora_driver.can_read_data() {
                match self.nora_driver.try_read_data_binary(&mut fn_read) {
                    Ok(Some(ret)) => return Ok(Some(ret)),
                    Ok(None) => return Ok(None),
                    Err(NoraRadioError::ReadLowLevelBufferEmpty) => return Ok(None),
                    Err(NoraRadioError::ReadDataInvalid) => {
                        defmt::trace!("non-data event in queue, skipping");
                        continue;
                    }
                    Err(e) => {
                        defmt::trace!("try_read_data_binary failed: {:?}", e);
                        return Err(RobotRadioNoraError::DriverError(e));
                    }
                }
            }
            Ok(None)
        } else {
            defmt::trace!("socket was none");
            Err(RobotRadioNoraError::SocketMissing)
        }
    }

    /// Read raw UART chunks into the deframer until it holds a complete A-Team packet.
    fn read_frame_transparent<RET, FN>(
        &self,
        mut fn_read: FN,
    ) -> Result<Option<RET>, RobotRadioNoraError>
    where
        FN: FnMut(&[u8]) -> RET,
    {
        loop {
            match self.read_frame_transparent_step(&mut fn_read)? {
                ReadStep::Data(ret) => return Ok(Some(ret)),
                ReadStep::Pending => continue,
                ReadStep::Empty => return Ok(None),
            }
        }
    }

    /// Do a bounded part of `read_frame_transparent`: return one complete packet, or take in
    /// one raw UART chunk.
    fn read_frame_transparent_step<RET, FN>(
        &self,
        fn_read: FN,
    ) -> Result<ReadStep<RET>, RobotRadioNoraError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        let mut deframer = self.tm_deframer.borrow_mut();

        let resyncs_before = deframer.resync_count();
        let frame = deframer.next_frame(tm_frame_check, fn_read);
        let dropped = deframer.resync_count().wrapping_sub(resyncs_before);
        if dropped > 0 {
            defmt::debug!("transparent mode resync dropped {} bytes", dropped);
        }
        if let Some(ret) = frame {
            return Ok(ReadStep::Data(ret));
        }

        let now = Instant::now();
        let res = self.nora_driver.try_read_raw(|chunk| {
            if !deframer.is_empty() && now - self.tm_last_rx.get() > TM_PARTIAL_FRAME_TIMEOUT {
                defmt::warn!("dropping stale partial frame ({} bytes)", deframer.len());
                deframer.clear();
            }
            if deframer.push(chunk).is_err() {
                defmt::warn!("transparent mode deframer overflow, buffered data dropped");
            }
        });
        match res {
            Ok(Some(())) => {
                self.tm_last_rx.set(now);
                Ok(ReadStep::Pending)
            }
            Ok(None) | Err(NoraRadioError::ReadLowLevelBufferBusy) => Ok(ReadStep::Empty),
            Err(e) => Err(e.into()),
        }
    }

    /// Transparent mode only: read one raw UART chunk without A-Team deframing.
    /// Chunk boundaries follow UART idle detection, not peer datagram boundaries.
    pub fn read_raw_nonblocking<RET, FN>(
        &self,
        fn_read: FN,
    ) -> Result<Option<RET>, RobotRadioNoraError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        Ok(self.nora_driver.try_read_raw(fn_read)?)
    }

    pub async fn send_ack(&self, nack: bool) -> Result<(), RobotRadioNoraError> {
        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                _reserved: 0,
                command_code: if nack {
                    CommandCode::CC_NACK
                } else {
                    CommandCode::CC_ACK
                },
                data_length: 0,
            },
            data: unsafe { core::mem::zeroed() },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>(),
            )
        };
        self.send_data(packet_bytes).await?;

        Ok(())
    }

    pub async fn wait_ack(&self, timeout: Duration) -> Result<bool, RobotRadioNoraError> {
        let read_fut = self.read_data(|data| {
            if data.len() != size_of::<RadioPacket>() - size_of::<RadioData>() {
                return Err(RobotRadioNoraError::SoftwareConnectAckHeaderInvalid);
            }
            let packet = unsafe { &*(data as *const _ as *const RadioPacket) };

            match packet.header.command_code {
                CommandCode::CC_ACK => Ok(true),
                CommandCode::CC_NACK => Ok(false),
                _ => Err(RobotRadioNoraError::SoftwareConnectAckHeaderInvalid),
            }
        });
        match select(read_fut, Timer::after(timeout)).await {
            Either::First(ret) => ret?,
            Either::Second(_) => Err(RobotRadioNoraError::RequestTimedOut),
        }
    }

    pub async fn send_hello(&self, id: u8, team: TeamColor) -> Result<(), RobotRadioNoraError> {
        use crate::git_version;

        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                command_code: CommandCode::CC_HELLO_REQ,
                _reserved: 0,
                data_length: size_of::<HelloRequest>() as u16,
            },
            data: RadioData {
                hello_request: HelloRequest {
                    robot_id: id,
                    color: match team {
                        TeamColor::Yellow => bindings::TeamColor::TC_YELLOW,
                        TeamColor::Blue => bindings::TeamColor::TC_BLUE,
                    },
                    _bitfield_1: HelloRequest::new_bitfield_1(
                        git_version::COMS_DIRTY.into(),
                        git_version::CONTROLS_DIRTY.into(),
                        git_version::FIRMWARE_DIRTY.into(),
                        0,
                    ),
                    _bitfield_align_1: Default::default(),
                    reserved: Default::default(),
                    coms_hash: git_version::COMS_HASH,
                    controls_hash: git_version::CONTROLS_HASH,
                    firmware_hash: git_version::FIRMWARE_HASH,
                },
            },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<HelloRequest>(),
            )
        };

        // Temporary connected TX socket for the multicast send.
        // self.socket is the unconnected RX socket (bound to LOCAL_PORT) and stays open.
        // AT+USOWB requires a connected socket; after send close TX immediately.
        // Software must reply to LOCAL_PORT (not the hello source port) for the
        // unconnected RX socket to receive the HelloResponse.
        let tx_id = self
            .nora_driver
            .create_socket(SocketProtocol::UDP)
            .await
            .map_err(|_| RobotRadioNoraError::OpenSocketError)?;
        let tx = self
            .nora_driver
            .connect_socket(tx_id, MULTICAST_IP, MULTICAST_PORT, SocketProtocol::UDP)
            .await
            .map_err(|_| RobotRadioNoraError::OpenMulticastError)?;
        let send_result = self.nora_driver.send_data(tx.socket_id, packet_bytes).await;
        let _ = self.nora_driver.close_socket(tx.socket_id).await;
        send_result?;

        Ok(())
    }

    pub async fn send_telemetry(
        &self,
        telemetry: BasicTelemetry,
    ) -> Result<(), RobotRadioNoraError> {
        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                _reserved: 0,
                command_code: CommandCode::CC_TELEMETRY,
                data_length: size_of::<BasicTelemetry>() as u16,
            },
            data: RadioData { telemetry },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<BasicTelemetry>(),
            )
        };
        self.send_data(packet_bytes).await?;

        Ok(())
    }

    pub async fn send_control_debug_telemetry(
        &self,
        telemetry: ExtendedTelemetry,
    ) -> Result<(), RobotRadioNoraError> {
        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                _reserved: 0,
                command_code: CommandCode::CC_CONTROL_DEBUG_TELEMETRY,
                data_length: size_of::<ExtendedTelemetry>() as u16,
            },
            data: RadioData {
                extended_telemetry: telemetry,
            },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<ExtendedTelemetry>(),
            )
        };
        self.send_data(packet_bytes).await?;

        Ok(())
    }

    pub async fn send_parameter_response(
        &self,
        parameter_cmd: ParameterCommand,
    ) -> Result<(), RobotRadioNoraError> {
        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                _reserved: 0,
                command_code: CommandCode::CC_ROBOT_PARAMETER_COMMAND,
                data_length: size_of::<ParameterCommand>() as u16,
            },
            data: RadioData {
                robot_parameter_command: parameter_cmd,
            },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<ParameterCommand>(),
            )
        };
        self.send_data(packet_bytes).await?;

        Ok(())
    }

    pub async fn send_error_telemetry(
        &self,
        error_telemetry: ErrorTelemetry,
    ) -> Result<(), RobotRadioNoraError> {
        let packet = RadioPacket {
            header: RadioHeader {
                crc32: 0,
                _reserved: 0,
                command_code: CommandCode::CC_ERROR_TELEMETRY,
                data_length: size_of::<ParameterCommand>() as u16,
            },
            data: RadioData { error_telemetry },
        };
        let packet_bytes = unsafe {
            core::slice::from_raw_parts(
                &packet as *const _ as *const u8,
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<ErrorTelemetry>(),
            )
        };
        self.send_data(packet_bytes).await?;

        Ok(())
    }

    pub async fn wait_hello(
        &self,
        timeout: Duration,
    ) -> Result<HelloResponse, RobotRadioNoraError> {
        let deadline = Instant::now() + timeout;

        loop {
            if Instant::now() >= deadline {
                return Err(RobotRadioNoraError::RequestTimedOut);
            }

            if !self.nora_driver.can_read_data() {
                Timer::after_millis(1).await;
                continue;
            }

            const PACKET_SIZE: usize =
                size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<HelloResponse>();

            match self.nora_driver.try_read_data_binary(|data| {
                defmt::trace!("wait_hello read data: {:?}", data);
                let mut data_copy = [0u8; size_of::<RadioPacket>()];
                let n = data.len().min(size_of::<RadioPacket>());
                data_copy[..n].copy_from_slice(&data[..n]);
                (data.len(), data_copy)
            }) {
                Ok(Some((data_len, data_copy))) => {
                    if data_len != PACKET_SIZE {
                        defmt::warn!("wait_hello: unexpected packet size {}, skipping", data_len);
                        continue;
                    }
                    let packet = unsafe { &*(&data_copy as *const _ as *const RadioPacket) };
                    if packet.header.command_code != CommandCode::CC_HELLO_RESP {
                        defmt::warn!("wait_hello: unexpected command code, skipping");
                        continue;
                    }
                    return Ok(unsafe { packet.data.hello_response });
                }
                Ok(None) => {
                    Timer::after_millis(1).await;
                    continue;
                }
                Err(NoraRadioError::ReadLowLevelBufferEmpty) => {
                    Timer::after_millis(1).await;
                    continue;
                }
                Err(NoraRadioError::ReadDataInvalid) => {
                    defmt::trace!("wait_hello: non-data event in queue, skipping");
                    continue;
                }
                Err(e) => return Err(RobotRadioNoraError::DriverError(e)),
            }
        }
    }

    pub fn parse_data_packet(&self, data: &[u8]) -> Result<DataPacket, RobotRadioNoraError> {
        const CONTROL_PACKET_SIZE: usize =
            size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<BasicControl>();
        const PARAMERTER_PACKET_SIZE: usize =
            size_of::<RadioPacket>() - size_of::<RadioData>() + size_of::<ParameterCommand>();

        // The header's crc32 covers everything after it (set by the radio bridge).
        if (data.len() == CONTROL_PACKET_SIZE || data.len() == PARAMERTER_PACKET_SIZE)
            && u32::from_le_bytes([data[0], data[1], data[2], data[3]]) != crc32(&data[4..])
        {
            return Err(RobotRadioNoraError::PacketCrcMismatch);
        }

        if data.len() == CONTROL_PACKET_SIZE {
            let mut data_copy = [0u8; size_of::<RadioPacket>()];
            data_copy[0..CONTROL_PACKET_SIZE].clone_from_slice(&data[0..CONTROL_PACKET_SIZE]);

            let packet = unsafe { &*(&data_copy as *const _ as *const RadioPacket) };

            if packet.header.command_code != CommandCode::CC_CONTROL {
                return Err(RobotRadioNoraError::ControlPacketDecodeInvalid);
            }

            Ok(unsafe { DataPacket::BasicControl(packet.data.control) })
        } else if data.len() == PARAMERTER_PACKET_SIZE {
            let mut data_copy = [0u8; size_of::<RadioPacket>()];
            data_copy[0..PARAMERTER_PACKET_SIZE].clone_from_slice(&data[0..PARAMERTER_PACKET_SIZE]);

            let packet = unsafe { &*(&data_copy as *const _ as *const RadioPacket) };

            if packet.header.command_code != CommandCode::CC_ROBOT_PARAMETER_COMMAND {
                return Err(RobotRadioNoraError::ParameterPacketDecodeInvalid);
            }

            Ok(unsafe { DataPacket::ParameterCommand(packet.data.robot_parameter_command) })
        } else {
            Err(RobotRadioNoraError::PacketTypeUnknown)
        }
    }

    pub async fn read_packet(&self) -> Result<DataPacket, RobotRadioNoraError> {
        self.read_data(|data| self.parse_data_packet(data)).await?
    }

    /// Do a bounded part of reading the next packet: return one packet, or take in one queued
    /// UART buffer. Lets the caller yield between steps.
    pub fn read_packet_step(&self) -> Result<ReadStep<DataPacket>, ()> {
        let read = |data: &[u8]| self.parse_data_packet(data);
        let res = if self.socket.is_none() {
            Err(RobotRadioNoraError::SocketMissing)
        } else if self.nora_driver.is_transparent() {
            self.read_frame_transparent_step(read)
        } else {
            match self.nora_driver.read_data_binary_step(read) {
                Err(NoraRadioError::ReadLowLevelBufferEmpty) => Ok(ReadStep::Empty),
                res => res.map_err(RobotRadioNoraError::DriverError),
            }
        };

        match res {
            Ok(ReadStep::Data(Ok(pkt))) => Ok(ReadStep::Data(pkt)),
            Ok(ReadStep::Data(Err(e))) => {
                defmt::warn!("radio: undecodable data packet: {:?}", e);
                Err(())
            }
            Ok(ReadStep::Pending) => Ok(ReadStep::Pending),
            Ok(ReadStep::Empty) => Ok(ReadStep::Empty),
            Err(e) => {
                defmt::warn!("radio: read failed: {:?}", e);
                Err(())
            }
        }
    }
}
