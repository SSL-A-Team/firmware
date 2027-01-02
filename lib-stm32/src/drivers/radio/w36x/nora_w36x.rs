use core::cell::{Cell, RefCell};
use core::fmt::Write;
use defmt::Format;
use embassy_futures::select::select;
use embassy_stm32::usart;
use embassy_time::{Instant, Timer};
use heapless::{Deque, String, Vec};

use crate::uart::queue::{IdleBufferedUart, UartReadQueue, UartWriteQueue};
use ateam_lib_crossarch::queue;

use super::at_protocol::{ATEvent, ATResponse, AtPacketError, SocketProtocol};

/// Parsed AT packet from UART — either a command response or an unsolicited result code (URC).
/// NORA-W36 does not use EDM. It runs in AT command mode, optionally switching a single link to
/// transparent mode (AT+UTM), where UART bytes are raw peer data and this parser is not used.
#[derive(defmt::Format)]
pub enum NoraPacket<'a> {
    Response(ATResponse<'a>),
    Event(ATEvent<'a>),
}

#[derive(Copy, Clone, PartialEq, Debug, Format)]
pub enum NoraRadioError {
    CommandConstructionFailed,
    AtPacketError(AtPacketError),
    SendCommandLowLevelBufferFull,
    ReadDataInvalid,
    ReadLowLevelBufferEmpty,
    ReadLowLevelBufferBusy,
    AtEventUnsupported,
    AuthModeUnsupported,
    OperationTimedOut,
    SocketCreationFailed,
    SocketConnectionFailed,
    SocketCloseFailed,
    SocketWriteFailed,
    SocketReadFailed,
    HostNameTooLong,
    SsidTooLong,
    TransparentModeActive,
    NotInTransparentMode,
}

impl From<AtPacketError> for NoraRadioError {
    fn from(err: AtPacketError) -> Self {
        NoraRadioError::AtPacketError(err)
    }
}

#[allow(dead_code)]
pub enum WifiAuth<'a> {
    Open,
    WPA { passphrase: &'a str },
    LEAP,
    PEAP,
    EAPTLS,
    // TODO (W36): W36 supports WPA3/SAE via AT+UWSSS=<handle>,<passphrase>
}

pub struct SocketConnection {
    pub socket_id: u8,
}

#[derive(Copy, Clone, PartialEq, Debug, Format)]
#[repr(u8)]
pub enum DataMode {
    BufferedMode = 0,
    DirectBinaryMode = 2,
}

/// Link type for AT+UTM.
/// The 3.5.0 docs disagree: the AT command reference lists 0=SPS, 1=Socket, while the user
/// guide lists 0=SPS, 1=TCP socket, 2=UDP socket. Callers should fall back from `Udp` to
/// `Socket` if the module rejects the former.
#[derive(Copy, Clone, PartialEq, Debug, Format)]
#[repr(u8)]
pub enum TransparentLinkType {
    Sps = 0,
    Socket = 1,
    Udp = 2,
}

const TM_DEFAULT_PRE_GUARD_MS: u16 = 1000;
const TM_DEFAULT_POST_GUARD_MS: u16 = 1000;

pub struct NoraW36x<
    'a,
    const LEN_TX: usize,
    const LEN_RX: usize,
    const DEPTH_TX: usize,
    const DEPTH_RX: usize,
    const DEBUG_UART_QUEUES: bool,
> {
    reader: &'a UartReadQueue<LEN_RX, DEPTH_RX, DEBUG_UART_QUEUES>,
    writer: &'a UartWriteQueue<LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
    uart: &'a IdleBufferedUart<LEN_RX, DEPTH_RX, LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
    data_mode: Cell<DataMode>,
    // Data-phase receive stream. The UART is idle-line framed and the module pauses
    // mid-event, so +UESODB events arrive split across buffers, prefixed with \r\n, or
    // packed behind write acks. Events are reassembled here from the byte stream.
    rx_accum: RefCell<Vec<u8, RX_ACCUM_LEN>>,
    // Complete data events that arrived while an AT response was being awaited, held for
    // try_read_data_binary.
    rx_pending: RefCell<Deque<Vec<u8, RX_PENDING_PAYLOAD_MAX>, RX_PENDING_DEPTH>>,
    transparent: Cell<bool>,
    tm_pre_guard_ms: Cell<u16>,
    tm_post_guard_ms: Cell<u16>,
}

const RX_ACCUM_LEN: usize = 2048;
// Largest payload the module delivers in one data event (AT+USOWB / +UESODB limit).
const RX_PENDING_PAYLOAD_MAX: usize = 1460;
const RX_PENDING_DEPTH: usize = 4;
const UESODB_PREFIX: &[u8] = b"+UESODB";
// Longest header between the event prefix and the 0x01 marker (+UESODBF carries ip,port).
const UESODB_MAX_HEADER_LEN: usize = 64;

// Write ack the module may interleave inside a +UESODB event (see rx_accum_next_event).
const USOWB_ACK_PREFIX: &[u8] = b"\r\n+USOWB:";
const USOWB_ACK_SUFFIX: &[u8] = b"\r\nOK\r\n";
const USOWB_ACK_MAX_LEN: usize = 32;

/// True if `accum` holds an OK terminating a command response. The OK that ends a
/// "+USOWB:<id>,<len>" write ack (from an earlier fire-and-forget send) does not count:
/// those can arrive late and would otherwise complete the wrong command.
fn has_command_ok(accum: &[u8]) -> bool {
    let mut search_from = 0;
    while let Some(pos) = accum[search_from..].windows(4).position(|w| w == b"OK\r\n") {
        let ok_at = search_from + pos;
        let before = &accum[..ok_at];
        let before = before.strip_suffix(b"\r\n").unwrap_or(before);
        let line_start = before
            .windows(2)
            .rposition(|w| w == b"\r\n")
            .map_or(0, |p| p + 2);
        if !before[line_start..].starts_with(b"+USOWB:") {
            return true;
        }
        search_from = ok_at + 4;
    }
    false
}

/// Remove `n` bytes starting at `at` from the accumulator.
fn rx_accum_remove(accum: &mut Vec<u8, RX_ACCUM_LEN>, at: usize, n: usize) {
    let n = n.min(accum.len() - at);
    let remaining = accum.len() - n;
    accum.copy_within(at + n.., at);
    accum.truncate(remaining);
}

/// Drop the first `n` bytes of the accumulator.
fn rx_accum_consume(accum: &mut Vec<u8, RX_ACCUM_LEN>, n: usize) {
    let n = n.min(accum.len());
    let remaining = accum.len() - n;
    accum.copy_within(n.., 0);
    accum.truncate(remaining);
}

/// Length of the longest tail of `accum` that could be the start of an event prefix split
/// across buffers.
fn partial_prefix_len(accum: &[u8]) -> usize {
    (1..UESODB_PREFIX.len().min(accum.len() + 1))
        .rev()
        .find(|&n| accum[accum.len() - n..] == UESODB_PREFIX[..n])
        .unwrap_or(0)
}

/// Result of one bounded read step.
pub enum ReadStep<T> {
    /// A complete event was read.
    Data(T),
    /// Bytes were taken in; there may be more to read.
    Pending,
    /// Nothing is left to read.
    Empty,
}

/// Find the next complete +UESODB / +UESODBF event in the accumulator.
///
/// Bytes that are not part of an event (\r\n, write acks, OK, other URCs) are passed to
/// `on_other` and removed. Returns the payload range of a complete event at the front of
/// the accumulator, or None if more bytes are needed. A trailing partial event is kept for
/// the next call.
fn rx_accum_next_event(
    accum: &mut Vec<u8, RX_ACCUM_LEN>,
    on_other: &mut impl FnMut(&[u8]),
) -> Option<(usize, usize)> {
    loop {
        let Some(start) = accum
            .windows(UESODB_PREFIX.len())
            .position(|w| w == UESODB_PREFIX)
        else {
            let drop = accum.len() - partial_prefix_len(accum);
            if drop > 0 {
                on_other(&accum[..drop]);
                rx_accum_consume(accum, drop);
            }
            return None;
        };
        if start > 0 {
            on_other(&accum[..start]);
            rx_accum_consume(accum, start);
        }

        // +UESODB:<socket_id><01><len_hi><len_lo><data>
        // +UESODBF:<socket_id>,<remote_ip>,<remote_port><01><len_hi><len_lo><data>
        let header_start = match (accum.get(7), accum.get(8)) {
            (None, _) => return None,
            (Some(b':'), _) => 8,
            (Some(b'F'), None) => return None,
            (Some(b'F'), Some(b':')) => 9,
            _ => {
                on_other(&accum[..1]);
                rx_accum_consume(accum, 1);
                continue;
            }
        };

        let mut marker = None;
        let mut corrupt = false;
        for (i, &b) in accum[header_start..]
            .iter()
            .enumerate()
            .take(UESODB_MAX_HEADER_LEN)
        {
            if b == 0x01 {
                marker = Some(header_start + i);
                break;
            }
            if !(0x20..=0x7E).contains(&b) {
                corrupt = true;
                break;
            }
        }
        let marker = match marker {
            Some(m) if !corrupt => m,
            None if !corrupt && accum.len() - header_start < UESODB_MAX_HEADER_LEN => return None,
            _ => {
                on_other(&accum[..1]);
                rx_accum_consume(accum, 1);
                continue;
            }
        };

        if accum.len() < marker + 3 {
            return None;
        }
        let data_len = ((accum[marker + 1] as usize) << 8) | (accum[marker + 2] as usize);
        let data_start = marker + 3;

        // The module can emit the response to a concurrent binary write
        // ("\r\n+USOWB:<id>,<len>\r\nOK\r\n") between the event header and its
        // payload or inside the payload. Splice it out so the payload is contiguous.
        let window_end = accum.len().min(data_start + data_len + USOWB_ACK_MAX_LEN);
        if let Some(rel) = accum[data_start..window_end]
            .windows(USOWB_ACK_PREFIX.len())
            .position(|w| w == USOWB_ACK_PREFIX)
        {
            let ack_start = data_start + rel;
            let ack_window = &accum[ack_start..accum.len().min(ack_start + USOWB_ACK_MAX_LEN)];
            match ack_window
                .windows(USOWB_ACK_SUFFIX.len())
                .position(|w| w == USOWB_ACK_SUFFIX)
            {
                Some(pos) => {
                    let ack_len = pos + USOWB_ACK_SUFFIX.len();
                    on_other(&accum[ack_start..ack_start + ack_len]);
                    rx_accum_remove(accum, ack_start, ack_len);
                    continue;
                }
                None if ack_window.len() < USOWB_ACK_MAX_LEN => return None,
                None => {}
            }
        }
        let data_end = data_start + data_len;
        if data_len == 0 || data_end > RX_ACCUM_LEN {
            on_other(&accum[..1]);
            rx_accum_consume(accum, 1);
            continue;
        }
        if accum.len() < data_end {
            return None;
        }
        return Some((data_start, data_end));
    }
}

impl<
        'a,
        const LEN_TX: usize,
        const LEN_RX: usize,
        const DEPTH_TX: usize,
        const DEPTH_RX: usize,
        const DEBUG_UART_QUEUES: bool,
    > NoraW36x<'a, LEN_TX, LEN_RX, DEPTH_TX, DEPTH_RX, DEBUG_UART_QUEUES>
{
    const AT_RESPONSE_TIMEOUT_MS: u64 = 3000;

    pub fn new(
        reader: &'a UartReadQueue<LEN_RX, DEPTH_RX, DEBUG_UART_QUEUES>,
        writer: &'a UartWriteQueue<LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
        uart: &'a IdleBufferedUart<LEN_RX, DEPTH_RX, LEN_TX, DEPTH_TX, DEBUG_UART_QUEUES>,
    ) -> Self {
        Self {
            reader,
            writer,
            uart,
            data_mode: Cell::new(DataMode::BufferedMode),
            rx_accum: RefCell::new(Vec::new()),
            rx_pending: RefCell::new(Deque::new()),
            transparent: Cell::new(false),
            tm_pre_guard_ms: Cell::new(TM_DEFAULT_PRE_GUARD_MS),
            tm_post_guard_ms: Cell::new(TM_DEFAULT_POST_GUARD_MS),
        }
    }

    pub async fn update_host_uart_config(&self, config: usart::Config) -> Result<(), ()> {
        self.uart.update_uart_config(config).await
    }

    pub async fn wait_startup(&self) -> Result<(), NoraRadioError> {
        loop {
            let found = self
                .reader
                .dequeue(|buf| {
                    defmt::debug!("wait_startup buf: {:?}", buf);
                    // Skip everything that isn't +STARTUP: pre-boot URCs, split fragments,
                    // unknown events. Outer select() in connect_uart() provides the timeout.
                    Ok::<bool, NoraRadioError>(matches!(
                        self.parse_packet(buf),
                        Ok(NoraPacket::Event(ATEvent::Startup))
                    ))
                })
                .await?;

            if found {
                // The module always boots into AT mode with default settings
                // (persistent TM via AT+UTMP is not used).
                self.transparent.set(false);
                self.tm_pre_guard_ms.set(TM_DEFAULT_PRE_GUARD_MS);
                self.tm_post_guard_ms.set(TM_DEFAULT_POST_GUARD_MS);
                self.clear_rx_accum();
                return Ok(());
            }
        }
    }

    /// Drain one queued packet from the read buffer (discard it).
    pub async fn drain_one(&self) {
        self.reader.dequeue(|_buf| {}).await;
    }

    /// Send a bare "AT" command and wait for OK to verify UART communication.
    pub async fn probe(&self) -> Result<(), NoraRadioError> {
        self.send_command("AT").await?;
        self.read_ok().await?;
        Ok(())
    }

    pub async fn set_echo(&self, echo_on: bool) -> Result<(), NoraRadioError> {
        let echo_on = if echo_on { '1' } else { '0' };
        let mut str: String<4> = String::new();
        write!(&mut str, "ATE{echo_on}").unwrap();
        self.send_command(str.as_str()).await?;
        self.read_ok().await?;
        Ok(())
    }

    /// Configure UART on the NORA-W36 module.
    /// Uses AT+USYUS=<baud_rate>[,<flow_control>[,<change_after_confirm>]]
    ///   - flow_control: 0=disabled (default), 1=CTS/RTS
    ///   - change_after_confirm: 0=switch after reboot (requires AT&W), 1=switch immediately after OK
    ///
    /// Note: data_bits, stop_bits, and parity are not configurable on W36.
    pub async fn config_uart(
        &self,
        baudrate: u32,
        flow_control: bool,
    ) -> Result<(), NoraRadioError> {
        let mut str: String<32> = String::new();
        let flow_control = if flow_control { 1 } else { 0 };
        write!(&mut str, "AT+USYUS={baudrate},{flow_control},0")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        self.read_ok().await?;
        Ok(())
    }

    /// Set socket receive mode for incoming data delivery.
    /// Uses AT+USORM=<receive_mode>
    ///   - 0: Buffered mode (default) — +UESODA event, then AT+USORB to read
    ///   - 2: Direct binary mode — +UESODB/+UESODBF events with inline data
    pub async fn set_socket_receive_mode(&self, mode: DataMode) -> Result<(), NoraRadioError> {
        let mode_num = mode as u8;
        let mut str: String<12> = String::new();
        write!(&mut str, "AT+USORM={mode_num}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        self.read_ok().await?;
        self.data_mode.set(mode);
        Ok(())
    }

    pub fn data_mode(&self) -> DataMode {
        self.data_mode.get()
    }

    pub fn is_transparent(&self) -> bool {
        self.transparent.get()
    }

    /// Configure transparent mode escape timing.
    /// Uses AT+UTMES=<pre_timeout>,<post_timeout>,<escape_timeout> (ms; defaults 1000,1000,200).
    /// Must be called in AT mode.
    pub async fn set_transparent_escape_timing(
        &self,
        pre_timeout_ms: u16,
        post_timeout_ms: u16,
        escape_timeout_ms: u16,
    ) -> Result<(), NoraRadioError> {
        let mut str: String<32> = String::new();
        write!(
            str,
            "AT+UTMES={pre_timeout_ms},{post_timeout_ms},{escape_timeout_ms}"
        )
        .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        self.read_ok().await?;
        self.tm_pre_guard_ms.set(pre_timeout_ms);
        self.tm_post_guard_ms.set(post_timeout_ms);
        Ok(())
    }

    /// Enter transparent mode on an existing connection.
    /// Uses AT+UTM=<link_type>,<handle>. After OK, all UART bytes are forwarded unmodified
    /// to/from the peer and no AT commands or URCs are processed until the escape sequence.
    /// For UDP, UART data is sent to the socket's connected (or last AT+USOST*) destination.
    pub async fn enter_transparent_mode(
        &self,
        link_type: TransparentLinkType,
        handle: u8,
    ) -> Result<(), NoraRadioError> {
        let link_num = link_type as u8;
        let mut str: String<16> = String::new();
        write!(str, "AT+UTM={link_num},{handle}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        self.read_ok().await?;
        self.transparent.set(true);
        // UART bytes are now raw peer data, never binary events.
        self.clear_rx_accum();
        defmt::debug!(
            "NoraW36x - entered transparent mode ({}, {})",
            link_type,
            handle
        );
        Ok(())
    }

    /// Leave transparent mode with the `+++` escape sequence.
    /// The module requires silence of at least the configured pre/post guard times around
    /// the sequence, so this takes > pre + post guard time (2s with defaults).
    /// Callers must not enqueue any other UART data while this runs.
    pub async fn exit_transparent_mode(&self) -> Result<(), NoraRadioError> {
        if !self.transparent.get() {
            return Err(NoraRadioError::NotInTransparentMode);
        }

        const GUARD_MARGIN_MS: u64 = 100;
        Timer::after_millis(self.tm_pre_guard_ms.get() as u64 + GUARD_MARGIN_MS).await;

        // Discard any peer data received before the escape so it isn't mistaken for the OK.
        while self.reader.try_dequeue().is_ok() {}

        if self.writer.enqueue_copy(b"+++").is_err() {
            return Err(NoraRadioError::SendCommandLowLevelBufferFull);
        }

        // OK is emitted after the post guard. Peer data may still arrive until then, so check
        // each UART chunk individually rather than accumulating.
        let wait_ok = async {
            loop {
                let done = self
                    .reader
                    .dequeue(|buf| buf.windows(4).any(|w| w == b"OK\r\n"))
                    .await;
                if done {
                    break;
                }
            }
        };
        let timeout_ms = self.tm_post_guard_ms.get() as u64 + 1000;
        match select(wait_ok, Timer::after_millis(timeout_ms)).await {
            embassy_futures::select::Either::First(_) => {
                self.transparent.set(false);
                defmt::debug!("NoraW36x - exited transparent mode");
                Ok(())
            }
            embassy_futures::select::Either::Second(_) => {
                defmt::warn!("NoraW36x - transparent mode escape timed out");
                Err(NoraRadioError::OperationTimedOut)
            }
        }
    }

    /// Write raw bytes to the peer while in transparent mode (no AT framing, no ack).
    pub fn send_raw(&self, data: &[u8]) -> Result<(), NoraRadioError> {
        if !self.transparent.get() {
            return Err(NoraRadioError::NotInTransparentMode);
        }
        if data.is_empty() || data.len() > LEN_TX {
            return Err(NoraRadioError::CommandConstructionFailed);
        }
        self.writer
            .enqueue_copy(data)
            .or(Err(NoraRadioError::SendCommandLowLevelBufferFull))
    }

    /// Non-blocking read of one raw UART chunk while in transparent mode.
    /// Chunk boundaries follow UART idle detection and need not match peer datagrams.
    /// Returns Ok(None) if nothing is queued.
    pub fn try_read_raw<RET, FN>(&self, fn_read: FN) -> Result<Option<RET>, NoraRadioError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        if !self.transparent.get() {
            return Err(NoraRadioError::NotInTransparentMode);
        }
        match self.reader.try_dequeue() {
            Ok(buf) => Ok(Some(fn_read(buf.data()))),
            Err(queue::Error::QueueEmpty) => Ok(None),
            Err(queue::Error::QueueFull) => Ok(None),
            Err(queue::Error::InProgress) => Err(NoraRadioError::ReadLowLevelBufferBusy),
        }
    }

    /// Set the host name on the NORA-W36 module.
    /// Uses AT+UWHN="<host_name>"
    pub async fn set_host_name(&self, host_name: &str) -> Result<(), NoraRadioError> {
        if host_name.len() > 40 {
            defmt::error!(
                "host name too long: {}, must be less than or equal to 40 characters",
                host_name
            );
            return Err(NoraRadioError::HostNameTooLong);
        }

        let mut str: String<64> = String::new();
        write!(str, "AT+UWHN=\"{host_name}\"")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        defmt::trace!("host configuration string: {}", str.as_str());
        self.send_command(str.as_str()).await?;
        defmt::trace!("sent host configuration command");
        self.read_ok().await?;
        defmt::trace!("read OK");

        Ok(())
    }

    /// Configure WiFi on the NORA-W36 module.
    /// Uses separate commands per configuration aspect:
    ///   1. Set SSID:     AT+UWSCP=<wlan_handle>,<ssid>
    ///      - <wlan_handle> can only be 0.
    ///      - <ssid> must be 32 characters or fewer.
    ///   2. Set security:
    ///      - Open:       AT+UWSSO=<wlan_handle>
    ///      - WPA:        AT+UWSSW=<wlan_handle>,<passphrase>,<wpa_threshold>
    ///        - <wlan_handle> can only be 0.
    ///        - <passphrase> must be 8 to 63 characters.
    ///        - <wpa_threshold> is optional, defaults to 0 (WPA2 or up), 1 WPA3 only.
    pub async fn config_wifi(&self, ssid: &str, auth: WifiAuth<'_>) -> Result<(), NoraRadioError> {
        // Set SSID
        if ssid.len() > 32 {
            defmt::error!(
                "SSID too long: {}, must be less than or equal to 32 characters",
                ssid
            );
            return Err(NoraRadioError::SsidTooLong);
        }

        // Bytes set to accommodate max command length with longest expected SSID and WPA passphrase.
        let mut str: String<76> = String::new();
        write!(str, "AT+UWSCP=0,\"{ssid}\"").or(Err(NoraRadioError::CommandConstructionFailed))?;

        self.send_command(str.as_str()).await?;
        defmt::trace!("WiFi network connection sent.");
        self.read_ok().await?;
        defmt::trace!("WiFi network connection accepted.");

        // Set authentication
        str.clear();
        match auth {
            WifiAuth::Open => {
                write!(str, "AT+UWSSO=0").or(Err(NoraRadioError::CommandConstructionFailed))?;
                self.send_command(str.as_str()).await?;
                defmt::trace!("WiFi open network authentication sent.");
                self.read_ok().await?;
                defmt::trace!("WiFi open network authentication accepted.");
            }
            WifiAuth::WPA { passphrase } => {
                if passphrase.len() < 8 || passphrase.len() > 63 {
                    defmt::error!(
                        "WPA passphrase length invalid: {}, must be between 8 and 63 characters",
                        passphrase
                    );
                    return Err(NoraRadioError::CommandConstructionFailed);
                }

                write!(str, "AT+UWSSW=0,\"{passphrase}\",0")
                    .or(Err(NoraRadioError::CommandConstructionFailed))?;
                self.send_command(str.as_str()).await?;
                defmt::trace!("WiFi WPA network authentication sent.");
                self.read_ok().await?;
                defmt::trace!("WiFi WPA network authentication accepted.");
            }
            _ => return Err(NoraRadioError::AuthModeUnsupported),
        }

        Ok(())
    }

    /// Disconnect WiFi on the NORA-W36 module.
    /// Uses AT+UWSDC (disconnects active WiFi station connection).
    pub async fn disconnect_wifi(&self) -> Result<(), NoraRadioError> {
        self.send_command("AT+UWSDC").await?;
        self.read_ok().await?;

        match select(
            async move {
                let mut run = true;
                while run {
                    let _ = self
                        .reader
                        .dequeue(|buf| {
                            let packet = self.parse_packet(buf);
                            if let Ok(packet) = packet {
                                if let NoraPacket::Event(ATEvent::StationNetworkDown) = packet {
                                    defmt::debug!("got station network down event.");
                                    run = false;
                                } else if let NoraPacket::Event(ATEvent::WifiLinkDown {
                                    wlan_handle: _,
                                    reason: _,
                                }) = packet
                                {
                                    defmt::debug!("got wifi link down event.");
                                    run = false;
                                } else if let NoraPacket::Response(ATResponse::Ok(_)) = packet {
                                    run = false;
                                } else if let NoraPacket::Event(ATEvent::Empty | ATEvent::Startup) =
                                    packet
                                {
                                    // framing artifact, skip
                                } else {
                                    defmt::warn!("got unexpected packet: {}", packet);
                                }
                            } else {
                                defmt::warn!("parsed invalid packet");
                            }
                        })
                        .await;
                }
            },
            Timer::after_millis(2500),
        )
        .await
        {
            embassy_futures::select::Either::First(_) => Ok(()),
            embassy_futures::select::Either::Second(_) => {
                defmt::warn!("disconnect timed out");
                Err(NoraRadioError::OperationTimedOut)
            }
        }
    }

    /// Connect to WiFi on the NORA-W36 module.
    /// Uses AT+UWSC=<config_id> to trigger connection using previously configured params.
    /// AT+UWSC=<wlan_handle>
    ///  - <wlan_handle> can only be 0.
    pub async fn connect_wifi(&self) -> Result<(), NoraRadioError> {
        let mut str: String<16> = String::new();
        write!(str, "AT+UWSC=0").or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        defmt::trace!("WiFi connection request sent.");
        self.read_ok().await?;
        defmt::trace!("WiFi connection request acknowledged.");

        let mut link_up = false;
        let mut network_up = false;

        // Wait for both link up and network up events before returning success.
        while !link_up || !network_up {
            self.reader
                .dequeue(|buf| {
                    let packet = self.parse_packet(buf)?;

                    match packet {
                        NoraPacket::Event(ATEvent::StationNetworkUp) => {
                            defmt::info!("nora - station network up");
                            network_up = true;
                        }
                        NoraPacket::Event(ATEvent::StationNetworkDown) => {
                            defmt::warn!("nora - station network down");
                            network_up = false;
                        }
                        NoraPacket::Event(ATEvent::WifiLinkUp {
                            wlan_handle,
                            bssid,
                            channel,
                        }) => {
                            defmt::info!("nora - wifi link up {} {} {}", wlan_handle, bssid, channel);
                            link_up = true;
                        }
                        NoraPacket::Event(ATEvent::WifiLinkDown {
                            wlan_handle,
                            reason,
                        }) => {
                            defmt::warn!("nora - got WifiLinkDown during initial connect. handle: {}, reason: {}", wlan_handle, reason);
                            link_up = false;
                        }
                        NoraPacket::Event(ATEvent::Empty | ATEvent::Startup) => {}
                        other => {
                            defmt::error!("nora - connect_wifi: unsupported packet: {}", other);
                            return Err(NoraRadioError::AtEventUnsupported);
                        }
                    }
                    Ok(())
                })
                .await?;
        }

        Ok(())
    }

    /// Create a TCP or UDP socket.
    /// AT+USOCR=<protocol>[,<pref_ip_ver>]
    /// - <protocol>: 6 for TCP, 17 for UDP
    /// - <pref_ip_ver> is optional, 0 for IPv4 (default) or 1 for IPv6.
    ///
    /// Returns the socket ID assigned by the module.
    pub async fn create_socket(&self, protocol: SocketProtocol) -> Result<u8, NoraRadioError> {
        self.clear_rx_accum();
        let mut str: String<16> = String::new();
        let proto_num = protocol as u8;
        write!(str, "AT+USOCR={proto_num},0").or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        defmt::debug!("create_socket: command sent ({})", str.as_str());

        let socket_handle = self
            .read_response_raw::<64, _, _>(|accum| {
                if accum.windows(5).any(|w| w == b"ERROR") {
                    return Some(Err(NoraRadioError::SocketCreationFailed));
                }
                if let Some(start) = accum.windows(7).position(|w| w == b"+USOCR:") {
                    let after = &accum[start + 7..];
                    let end = after
                        .iter()
                        .position(|&b| b == b'\r' || b == b'\n')
                        .unwrap_or(after.len());
                    if end > 0 {
                        if let Ok(s) = core::str::from_utf8(&after[..end]) {
                            if let Ok(id) = s.trim().parse::<u8>() {
                                // Wait for trailing OK\r\n so it isn't left in the queue
                                if !has_command_ok(accum) {
                                    return None;
                                }
                                return Some(Ok(id));
                            }
                        }
                    }
                }
                None
            })
            .await?;

        defmt::debug!("create_socket: socket handle {}", socket_handle);
        Ok(socket_handle)
    }

    /// Connect a socket to a remote address and port.
    /// Uses AT+USOC=<socket_handle>,"<host_address>",<remote_port>
    /// - <socket_handle> is assigned by the module when the socket is created.
    /// - <host_address> is the IP address or domain name of the remote host. Must be 0 to 128 characters. If using a domain name, the module will perform DNS resolution before connecting.
    /// - <remote_port> is the port number on the remote host to connect to. Must be 1-65535.
    ///
    /// protocol is the socket protocol (TCP or UDP). For TCP, waits for +UESOC URC confirming the connection.
    pub async fn connect_socket(
        &self,
        socket_handle: u8,
        addr: &str,
        port: u16,
        protocol: SocketProtocol,
    ) -> Result<SocketConnection, NoraRadioError> {
        if addr.len() > 128 {
            defmt::error!(
                "host address length invalid: {}, must be less than 128 characters",
                addr
            );
            return Err(NoraRadioError::HostNameTooLong);
        } else if port == 0 {
            defmt::error!(
                "port number out of range: {}, must be between 1 and 65535",
                port
            );
            return Err(NoraRadioError::CommandConstructionFailed);
        }

        // Bytes set to accommodate max command length with longest expected address (128 chars) and port (5 chars) plus AT command syntax.
        let mut str: String<148> = String::new();
        write!(str, "AT+USOC={socket_handle},\"{addr}\",{port}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        defmt::trace!("Socket connect command sent: {}", str.as_str());
        self.read_ok().await?;
        defmt::trace!("Socket connect command acknowledged");

        // TCP requires waiting for +UESOC URC confirming connection; UDP does not.
        if protocol == SocketProtocol::TCP {
            loop {
                let done = self
                    .reader
                    .dequeue(|buf| {
                        match self.parse_packet(buf) {
                            Ok(NoraPacket::Event(ATEvent::SocketConnected { socket_id: sid }))
                                if sid == socket_handle =>
                            {
                                defmt::trace!("Socket connect command accepted for TCP");
                                Ok(true)
                            }
                            Ok(NoraPacket::Response(ATResponse::Error)) => {
                                Err(NoraRadioError::SocketConnectionFailed)
                            }
                            Ok(NoraPacket::Event(ATEvent::Empty | ATEvent::Startup)) => Ok(false),
                            Ok(_) => Ok(false),
                            Err(_) => Ok(false), // echo fragment, skip
                        }
                    })
                    .await?;
                if done {
                    break;
                }
            }
        } else {
            defmt::trace!("No socket connection confirmation needed for UDP");
        }

        Ok(SocketConnection {
            socket_id: socket_handle,
        })
    }

    /// Bind a socket to a specific local port.
    /// AT+USOB=<socket_handle>,<local_port>
    /// Must be called after create_socket and before connect_socket or send.
    pub async fn bind_socket(
        &self,
        socket_handle: u8,
        local_port: u16,
    ) -> Result<(), NoraRadioError> {
        let mut str: String<24> = String::new();
        write!(str, "AT+USOB={socket_handle},{local_port}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;
        defmt::debug!(
            "bind_socket: socket {} bound to port {}",
            socket_handle,
            local_port
        );
        self.read_ok().await
    }

    /// Close a socket.
    /// Uses AT+USOCL=<socket_handle>
    /// NORA-W36x returns OK for explicit close; +UESOCL is only unsolicited (remote peer close).
    pub async fn close_socket(&self, socket_handle: u8) -> Result<(), NoraRadioError> {
        self.clear_rx_accum();
        let mut str: String<16> = String::new();
        write!(str, "AT+USOCL={socket_handle}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;

        self.read_response_raw::<64, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::SocketCloseFailed));
            }
            if has_command_ok(accum) {
                defmt::debug!("nora - close socket - OK");
                return Some(Ok(()));
            }
            None
        })
        .await
    }

    /// Write binary data to a socket.
    /// AT+USOWB=<socket_handle>{binary_data}
    /// - <socket_handle> is assigned by the module when the socket is created.
    /// - {binary_data} uses the u-blox binary format: 0x01 (SOH), MSB of length, LSB of length,
    ///   followed by the raw data bytes. No \r terminator is used.
    /// - The response is +USOWB:<socket_handle>,<written_length>.
    pub async fn send_data(&self, socket_handle: u8, data: &[u8]) -> Result<(), NoraRadioError> {
        if self.transparent.get() {
            return Err(NoraRadioError::TransparentModeActive);
        }
        let data_len = data.len() as u16;

        if data_len == 0 || data_len > 1460 {
            defmt::error!(
                "data length out of range: {}, must be between 1 and 1460",
                data_len
            );
            return Err(NoraRadioError::CommandConstructionFailed);
        }

        // Prepare the command string with the socket handle.
        let mut cmd: String<24> = String::new();
        write!(cmd, "AT+USOWB={socket_handle}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;

        // Send command + binary header + data in one buffer write (no \r terminator).
        let res = self.writer.enqueue(|buf| {
            let cmd_bytes = cmd.as_bytes();
            let cmd_len = cmd_bytes.len();
            buf[..cmd_len].copy_from_slice(cmd_bytes);
            buf[cmd_len] = 0x01; // SOH
            buf[cmd_len + 1] = (data_len >> 8) as u8; // MSB
            buf[cmd_len + 2] = (data_len & 0xFF) as u8; // LSB
            buf[cmd_len + 3..cmd_len + 3 + data.len()].copy_from_slice(data);
            defmt::trace!("send_data buffer: {:?}", &buf[..cmd_len + 3 + data.len()]);
            cmd_len + 3 + data.len()
        });

        if res.is_err() {
            return Err(NoraRadioError::SendCommandLowLevelBufferFull);
        }

        let ack_t0 = Instant::now();
        let r = self.wait_send_ack(data.len()).await;
        defmt::trace!(
            "NoraW36x - wait_send_ack took {}us",
            (Instant::now() - ack_t0).as_micros()
        );
        r
    }

    /// Write binary data to a socket without waiting for the +USOWB acknowledgement.
    /// The ack arrives later and will be silently consumed by try_read_data_binary.
    /// Only safe to use when no other AT command response is expected before the ack drains
    /// (i.e. the connected data-phase loop, not during handshake or socket setup).
    pub async fn send_data_no_ack(
        &self,
        socket_handle: u8,
        data: &[u8],
    ) -> Result<(), NoraRadioError> {
        if self.transparent.get() {
            return Err(NoraRadioError::TransparentModeActive);
        }
        let data_len = data.len() as u16;
        if data_len == 0 || data_len > 1460 {
            defmt::error!(
                "data length out of range: {}, must be between 1 and 1460",
                data_len
            );
            return Err(NoraRadioError::CommandConstructionFailed);
        }
        let mut cmd: String<24> = String::new();
        write!(cmd, "AT+USOWB={socket_handle}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        let res = self.writer.enqueue(|buf| {
            let cmd_bytes = cmd.as_bytes();
            let cmd_len = cmd_bytes.len();
            buf[..cmd_len].copy_from_slice(cmd_bytes);
            buf[cmd_len] = 0x01;
            buf[cmd_len + 1] = (data_len >> 8) as u8;
            buf[cmd_len + 2] = (data_len & 0xFF) as u8;
            buf[cmd_len + 3..cmd_len + 3 + data.len()].copy_from_slice(data);
            cmd_len + 3 + data.len()
        });
        if res.is_err() {
            return Err(NoraRadioError::SendCommandLowLevelBufferFull);
        }
        Ok(())
    }

    async fn wait_send_ack(&self, intended_len: usize) -> Result<(), NoraRadioError> {
        // Read +USOWB:<socket_handle>,<written_length>\r\nOK\r\n response and validate written length.
        // Must also see OK\r\n before returning so the trailing OK is not left in the queue.
        // The timeout guards against NORA becoming unresponsive (socket failure, firmware hang).
        // Acks usually arrive within ~4 ms but can take well over 7 ms under load.
        let ack_future = self.read_response_raw::<64, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::SocketWriteFailed));
            }
            if let Some(start) = accum.windows(7).position(|w| w == b"+USOWB:") {
                let after = &accum[start + 7..];
                if let Some(comma) = after.iter().position(|&b| b == b',') {
                    let len_bytes = &after[comma + 1..];
                    let end = len_bytes
                        .iter()
                        .position(|&b| b == b'\r' || b == b'\n')
                        .unwrap_or(len_bytes.len());
                    if end > 0 {
                        if let Ok(s) = core::str::from_utf8(&len_bytes[..end]) {
                            if let Ok(written) = s.trim().parse::<usize>() {
                                if !accum.windows(4).any(|w| w == b"OK\r\n") {
                                    return None;
                                }
                                if written != intended_len {
                                    defmt::warn!(
                                        "AT+USOWB: written {} != intended {}",
                                        written,
                                        intended_len
                                    );
                                }
                                return Some(Ok(()));
                            }
                        }
                    }
                }
            }
            None
        });
        match select(ack_future, Timer::after_millis(20)).await {
            embassy_futures::select::Either::First(r) => r?,
            embassy_futures::select::Either::Second(_) => {
                defmt::warn!("NoraW36x - wait_send_ack timed out (NORA unresponsive)");
                return Err(NoraRadioError::OperationTimedOut);
            }
        }
        Ok(())
    }

    /// Read binary data from a socket.
    /// Uses AT+USORB=<socket_handle>,<length>
    /// - <socket_handle> is assigned by the module when the socket is created.
    /// - <length> is the number of bytes to read, from 1 to 1000.
    ///
    /// Response: `+USORB:<socket_handle>{binary_data}\r\nOK\r\n`
    /// The `{binary_data}` uses the u-blox binary format: 0x01 (SOH), MSB of length, LSB of length,
    /// followed by the raw data bytes.
    pub async fn read_data<RET, FN>(
        &self,
        socket_handle: u8,
        max_length: u16,
        fn_read: FN,
    ) -> Result<RET, NoraRadioError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        if max_length == 0 || max_length > 1000 {
            defmt::error!(
                "read length out of range: {}, must be between 1 and 1000",
                max_length
            );
            return Err(NoraRadioError::CommandConstructionFailed);
        }

        let mut str: String<24> = String::new();
        write!(str, "AT+USORB={socket_handle},{max_length}")
            .or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(str.as_str()).await?;

        let ret = self
            .reader
            .dequeue(|buf| {
                match self.parse_packet(buf)? {
                    NoraPacket::Response(ATResponse::Ok(resp)) => {
                        // Response is +USORB:<socket_handle>{binary_data}
                        // Find the +USORB: prefix, skip socket_handle, then decode binary header.
                        if let Some(i) = resp.find("+USORB:") {
                            let after_prefix = &resp.as_bytes()[i + 7..];
                            // Find the SOH (0x01) byte that starts the binary header
                            if let Some(soh_pos) = after_prefix.iter().position(|&b| b == 0x01) {
                                let binary = &after_prefix[soh_pos..];
                                if binary.len() >= 3 {
                                    let data_len =
                                        ((binary[1] as usize) << 8) | (binary[2] as usize);
                                    let data_start = 3;
                                    if binary.len() >= data_start + data_len {
                                        return Ok(fn_read(
                                            &binary[data_start..data_start + data_len],
                                        ));
                                    }
                                }
                            }
                        }
                        Err(NoraRadioError::SocketReadFailed)
                    }
                    _ => Err(NoraRadioError::ReadDataInvalid),
                }
            })
            .await?;

        self.read_ok().await?;
        Ok(ret)
    }

    pub fn can_read_data(&self) -> bool {
        self.reader.can_dequque()
            || !self.rx_accum.borrow().is_empty()
            || !self.rx_pending.borrow().is_empty()
    }

    /// Discard any partially received or set-aside data events (e.g. when the socket changes).
    pub fn clear_rx_accum(&self) {
        self.rx_accum.borrow_mut().clear();
        self.rx_pending.borrow_mut().clear();
    }

    /// Append received bytes to the data-phase stream, setting aside complete data events
    /// and passing all other bytes (command responses, acks, URCs) to `on_other`.
    fn feed_rx_stream(&self, buf: &[u8], mut on_other: impl FnMut(&[u8])) {
        let mut accum = self.rx_accum.borrow_mut();
        if accum.extend_from_slice(buf).is_err() {
            defmt::warn!(
                "NoraW36x - receive stream overflow, discarding {} bytes",
                accum.len()
            );
            accum.clear();
            let _ = accum.extend_from_slice(buf);
        }
        while let Some((data_start, data_end)) = rx_accum_next_event(&mut accum, &mut on_other) {
            let mut pending = self.rx_pending.borrow_mut();
            if pending.is_full() {
                defmt::warn!("NoraW36x - pending data events full, dropping oldest");
                pending.pop_front();
            }
            match Vec::from_slice(&accum[data_start..data_end]) {
                Ok(payload) => {
                    let _ = pending.push_back(payload);
                }
                Err(_) => defmt::warn!(
                    "NoraW36x - data event of {} bytes too large, dropping",
                    data_end - data_start
                ),
            }
            drop(pending);
            rx_accum_consume(&mut accum, data_end);
        }
    }

    /// Discard everything received so far (accumulator and queued UART buffers), e.g.
    /// stale write acks from fire-and-forget sends before issuing new commands.
    pub fn discard_pending_rx(&self) {
        self.clear_rx_accum();
        while self.reader.try_dequeue().is_ok() {}
    }

    /// Try to read a queued +UESODA URC indicating data is available.
    /// Returns the socket_id and length of available data, or an error if nothing queued.
    /// Used in buffered mode (AT+USORM=0).
    pub fn try_read_data_ready(&self) -> Result<(u8, u16), NoraRadioError> {
        match self.reader.try_dequeue() {
            Ok(buf) => match self.parse_packet(buf.data()) {
                Ok(NoraPacket::Event(ATEvent::SocketDataAvailable { socket_id, length })) => {
                    Ok((socket_id, length))
                }
                _ => Err(NoraRadioError::ReadDataInvalid),
            },
            Err(queue::Error::QueueFull) => {
                defmt::warn!("NoraW36x - ReadLowLevelBufferEmpty - QueueFull");
                Err(NoraRadioError::ReadLowLevelBufferEmpty)
            }
            Err(queue::Error::QueueEmpty) => {
                defmt::warn!("NoraW36x - ReadLowLevelBufferEmpty - QueueEmpty");
                Err(NoraRadioError::ReadLowLevelBufferEmpty)
            }
            Err(queue::Error::InProgress) => {
                defmt::error!("NoraW36x - ReadLowLevelBufferBusy");
                Err(NoraRadioError::ReadLowLevelBufferBusy)
            }
        }
    }

    /// Try to read inline binary data from a +UESODB or +UESODBF event.
    /// Used in direct binary mode (AT+USORM=2).
    /// Queued UART buffers are reassembled into a byte stream (see `rx_accum`) so events
    /// split across buffers or packed behind other output are not lost. Returns the data
    /// of the next complete event via the provided callback, or None if none is complete.
    /// Events that arrived while an AT response was being awaited are delivered first.
    pub fn try_read_data_binary<RET, FN>(
        &self,
        mut fn_read: FN,
    ) -> Result<Option<RET>, NoraRadioError>
    where
        FN: FnMut(&[u8]) -> RET,
    {
        loop {
            match self.read_data_binary_step(&mut fn_read)? {
                ReadStep::Data(ret) => return Ok(Some(ret)),
                ReadStep::Pending => continue,
                ReadStep::Empty => return Ok(None),
            }
        }
    }

    /// Do a bounded part of `try_read_data_binary`: return one complete event, or take in
    /// one queued UART buffer. Lets the caller yield between buffers.
    pub fn read_data_binary_step<RET, FN>(
        &self,
        fn_read: FN,
    ) -> Result<ReadStep<RET>, NoraRadioError>
    where
        FN: FnOnce(&[u8]) -> RET,
    {
        let pending = self.rx_pending.borrow_mut().pop_front();
        if let Some(payload) = pending {
            return Ok(ReadStep::Data(fn_read(&payload)));
        }

        let mut accum = self.rx_accum.borrow_mut();
        let event = rx_accum_next_event(&mut accum, &mut |other| {
            defmt::trace!("NoraW36x - skipping non-data rx bytes: {:?}", other);
        });
        if let Some((data_start, data_end)) = event {
            let ret = fn_read(&accum[data_start..data_end]);
            rx_accum_consume(&mut accum, data_end);
            return Ok(ReadStep::Data(ret));
        }

        match self.reader.try_dequeue() {
            Ok(buf) => {
                if accum.extend_from_slice(buf.data()).is_err() {
                    defmt::warn!(
                        "NoraW36x - receive stream overflow, discarding {} bytes",
                        accum.len()
                    );
                    accum.clear();
                    let _ = accum.extend_from_slice(buf.data());
                }
                Ok(ReadStep::Pending)
            }
            Err(queue::Error::QueueEmpty) => Ok(ReadStep::Empty),
            Err(queue::Error::QueueFull) => {
                defmt::warn!("NoraW36x - ReadLowLevelBufferEmpty - QueueFull");
                Err(NoraRadioError::ReadLowLevelBufferEmpty)
            }
            Err(queue::Error::InProgress) => {
                defmt::error!("NoraW36x - ReadLowLevelBufferBusy");
                Err(NoraRadioError::ReadLowLevelBufferBusy)
            }
        }
    }

    /// Read manufacturer identification string (AT+CGMI).
    /// Response has no prefix — typically "u-blox".
    pub async fn read_manufacturer(&self) -> Result<String<32>, NoraRadioError> {
        self.send_command("AT+CGMI").await?;
        self.read_response_raw::<128, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if !has_command_ok(accum) {
                return None;
            }
            let s = match ATResponse::new(accum) {
                Ok(ATResponse::Ok(s)) => s,
                _ => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            let mut out: String<32> = String::new();
            if out.push_str(s.trim().trim_matches('"')).is_err() {
                return Some(Err(NoraRadioError::CommandConstructionFailed));
            }
            Some(Ok(out))
        })
        .await
    }

    /// Read model identification string (AT+CGMM).
    /// Response has no prefix — e.g. "NORA-W36-OINK".
    pub async fn read_model(&self) -> Result<String<32>, NoraRadioError> {
        self.send_command("AT+CGMM").await?;
        self.read_response_raw::<128, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if !has_command_ok(accum) {
                return None;
            }
            let s = match ATResponse::new(accum) {
                Ok(ATResponse::Ok(s)) => s,
                _ => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            let mut out: String<32> = String::new();
            if out.push_str(s.trim().trim_matches('"')).is_err() {
                return Some(Err(NoraRadioError::CommandConstructionFailed));
            }
            Some(Ok(out))
        })
        .await
    }

    /// Read firmware version string (AT+CGMR).
    /// Response has no prefix — e.g. "3.4.1".
    pub async fn read_firmware_version(&self) -> Result<String<32>, NoraRadioError> {
        self.send_command("AT+CGMR").await?;
        self.read_response_raw::<128, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if !has_command_ok(accum) {
                return None;
            }
            let s = match ATResponse::new(accum) {
                Ok(ATResponse::Ok(s)) => s,
                _ => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            let mut out: String<32> = String::new();
            if out.push_str(s.trim().trim_matches('"')).is_err() {
                return Some(Err(NoraRadioError::CommandConstructionFailed));
            }
            Some(Ok(out))
        })
        .await
    }

    /// Read current UART settings (AT+USYUS?).
    /// Returns (baud_rate, flow_control_enabled).
    pub async fn read_uart_settings(&self) -> Result<(u32, bool), NoraRadioError> {
        self.send_command("AT+USYUS?").await?;
        self.read_response_raw::<128, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if !has_command_ok(accum) {
                return None;
            }
            let s = match ATResponse::new(accum) {
                Ok(ATResponse::Ok(s)) => s,
                _ => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            let payload = s.trim().trim_start_matches("+USYUS:");
            let mut parts = payload.splitn(2, ',');
            let baud: u32 = match parts.next().and_then(|x| x.trim().parse().ok()) {
                Some(v) => v,
                None => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            let flow: u8 = match parts.next().and_then(|x| x.trim().parse().ok()) {
                Some(v) => v,
                None => return Some(Err(NoraRadioError::ReadDataInvalid)),
            };
            Some(Ok((baud, flow != 0)))
        })
        .await
    }

    /// Store current configuration to persistent memory (AT&W).
    pub async fn store_config(&self) -> Result<(), NoraRadioError> {
        self.send_command("AT&W").await?;
        self.read_ok().await
    }

    /// Read current Wi-Fi regulatory domain (AT+UWRD?).
    /// 0=World, 1=ETSI, 2=FCC, 3=IC/ISED — see AT command spec for full list.
    pub async fn read_regulatory_domain(&self) -> Result<u8, NoraRadioError> {
        self.send_command("AT+UWRD?").await?;
        self.read_response_raw::<64, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                defmt::warn!("read_regulatory_domain: AT+UWRD? returned ERROR");
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if !has_command_ok(accum) {
                return None;
            }
            let s = match ATResponse::new(accum) {
                Ok(ATResponse::Ok(s)) => s,
                _ => {
                    defmt::warn!("read_regulatory_domain: ATResponse::new failed");
                    return Some(Err(NoraRadioError::ReadDataInvalid));
                }
            };
            let val_str = s
                .trim()
                .trim_start_matches("+UWRD:")
                .trim()
                .trim_matches('"');
            match val_str.parse::<u8>() {
                Ok(v) => Some(Ok(v)),
                Err(_) => {
                    defmt::warn!("read_regulatory_domain: parse failed on {:?}", val_str);
                    Some(Err(NoraRadioError::ReadDataInvalid))
                }
            }
        })
        .await
    }

    /// Set Wi-Fi regulatory domain (AT+UWRD=<domain>).
    /// Call store_config() to persist. Must be set before starting AP or Station.
    pub async fn set_regulatory_domain(&self, domain: u8) -> Result<(), NoraRadioError> {
        let mut cmd: String<16> = String::new();
        write!(&mut cmd, "AT+UWRD={domain}").or(Err(NoraRadioError::CommandConstructionFailed))?;
        self.send_command(cmd.as_str()).await?;
        self.read_ok().await
    }

    /// Restore factory defaults (AT+USYFR).
    /// Requires store_config() + radio reboot to take effect.
    /// Resets all settings; removes certificates and BT bonding info.
    pub async fn factory_restore(&self) -> Result<(), NoraRadioError> {
        self.send_command("AT+USYFR").await?;
        self.read_ok().await
    }

    /// Accumulate raw UART bytes across multiple idle-triggered DMA transfers until the
    /// provided predicate signals completion. The predicate receives the full accumulated
    /// buffer on every new chunk and returns `Some(result)` when done, `None` to keep going.
    /// N is the accumulation buffer capacity in bytes; excess bytes are silently dropped.
    async fn read_response_raw<const N: usize, T, F>(&self, mut f: F) -> Result<T, NoraRadioError>
    where
        F: FnMut(&[u8]) -> Option<Result<T, NoraRadioError>>,
    {
        let mut accum: Vec<u8, N> = Vec::new();
        let read_fut = async {
            loop {
                self.reader
                    .dequeue(|buf| {
                        defmt::trace!("read_response_raw: {:?}", buf);
                        // Keep the newest bytes so a trailing OK/ERROR is never dropped on
                        // overflow.
                        let mut push = |buf: &[u8]| {
                            let buf = &buf[buf.len().saturating_sub(N)..];
                            let overflow = (accum.len() + buf.len()).saturating_sub(N);
                            if overflow > 0 {
                                let remaining = accum.len() - overflow;
                                accum.copy_within(overflow.., 0);
                                accum.truncate(remaining);
                            }
                            let _ = accum.extend_from_slice(buf);
                        };
                        // In direct binary mode data events can arrive while waiting for a
                        // response. Set them aside for try_read_data_binary instead of losing
                        // them, and keep their payload out of the response match.
                        if self.data_mode.get() == DataMode::DirectBinaryMode {
                            self.feed_rx_stream(buf, push);
                        } else {
                            push(buf);
                        }
                    })
                    .await;
                if let Some(result) = f(&accum) {
                    return result;
                }
            }
        };
        // A lost or desynced response (e.g. a late +USOWB ack consumed by the wrong
        // reader) must not hang the caller forever; surface it so the task can reset.
        match select(read_fut, Timer::after_millis(Self::AT_RESPONSE_TIMEOUT_MS)).await {
            embassy_futures::select::Either::First(r) => r,
            embassy_futures::select::Either::Second(_) => {
                defmt::warn!("NoraW36x - AT response timed out");
                Err(NoraRadioError::OperationTimedOut)
            }
        }
    }

    /// Send an AT command string over UART with \r terminator.
    /// Refused in transparent mode, where the bytes would be forwarded to the peer.
    pub async fn send_command(&self, cmd: &str) -> Result<(), NoraRadioError> {
        if self.transparent.get() {
            defmt::warn!(
                "NoraW36x - refusing AT command in transparent mode: {}",
                cmd
            );
            return Err(NoraRadioError::TransparentModeActive);
        }

        let res = self.writer.enqueue(|buf| {
            buf[..cmd.len()].clone_from_slice(cmd.as_bytes());
            buf[cmd.len()] = b'\r';
            cmd.len() + 1
        });

        if res.is_err() {
            return Err(NoraRadioError::SendCommandLowLevelBufferFull);
        }

        Ok(())
    }

    /// Accumulate raw bytes until `OK\r\n` or `ERROR` appears.
    /// Any interleaved URCs (WiFi events, socket events) are included in the buffer
    /// but do not affect the outcome — only the terminal OK/ERROR matters.
    async fn read_ok(&self) -> Result<(), NoraRadioError> {
        self.read_response_raw::<256, _, _>(|accum| {
            if accum.windows(5).any(|w| w == b"ERROR") {
                return Some(Err(NoraRadioError::ReadDataInvalid));
            }
            if has_command_ok(accum) {
                return Some(Ok(()));
            }
            None
        })
        .await
    }

    /// Parse a raw UART buffer into either an AT response or an AT event (URC).
    /// URCs start with \r\n+ and don't end with OK/ERROR.
    /// Responses end with OK or ERROR.
    /// Binary data events (+UESODB/+UESODBF) are checked first since they
    /// contain raw bytes that would fail UTF-8 text parsing.
    fn parse_packet<'b>(&self, buf: &'b [u8]) -> Result<NoraPacket<'b>, AtPacketError> {
        // Check for binary data events first (before UTF-8 conversion).
        // These contain raw binary payloads that cannot be parsed as text.
        if let Some(event) = ATEvent::try_parse_binary(buf)? {
            return Ok(NoraPacket::Event(event));
        }

        // Try parsing as ATResponse first
        if let Ok(resp) = ATResponse::new(buf) {
            match resp {
                ATResponse::Ok(_) | ATResponse::Error => {
                    return Ok(NoraPacket::Response(resp));
                }
                ATResponse::Other(_) => {
                    // Could be a URC — try parsing as event
                    if let Ok(event) = ATEvent::new(buf) {
                        return Ok(NoraPacket::Event(event));
                    }
                    // Not a recognized event, return as Other response
                    return Ok(NoraPacket::Response(resp));
                }
            }
        }

        // Try as event (for cases where ATResponse::new fails on framing)
        if let Ok(event) = ATEvent::new(buf) {
            return Ok(NoraPacket::Event(event));
        }

        Err(AtPacketError::FramingDecodeFailed)
    }
}
