//! USB CDC link for bench test images.
//!
//! Carries whole `RadioPacket`s, the same packets the control image sends over
//! radio, so the radio bridge can decode them with its existing conversions.
//! Each packet's header crc32 covers every byte after the crc field, as on
//! radio. Packets are COBS encoded and terminated by a 0x00 byte, then split
//! across 64 byte CDC writes.
//!
//! Robot to host: anything queued with `send` (telemetry, parameter
//! responses), plus a `HelloRequest` on connect and every second with the
//! robot id from the ID rotary switch. No response is expected.
//!
//! Host to robot: `ParameterCommand` packets, CRC checked, handed to the image
//! through `try_recv_parameter`. Anything else is counted and dropped.
//!
//! The control image does not use this module; it talks over radio only.

use core::mem::size_of;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use ateam_common_packets::bindings::{
    CommandCode, HelloRequest, ParameterCommand, RadioData, RadioHeader, RadioPacket,
    TeamColor as PacketTeamColor,
};
use ateam_lib_stm32::drivers::switches::{dip::DipSwitch, rotary_encoder::RotaryEncoder};
use embassy_executor::Spawner;
use embassy_stm32::{
    interrupt::typelevel::Binding,
    peripherals::{PA11, PA12, USB_OTG_HS},
    usb::{Driver, InterruptHandler},
    Peri,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Ticker};
use embassy_futures::select::{select, Either};
use embassy_usb::UsbDevice;
use static_cell::StaticCell;

use crate::{
    cobs,
    crc::crc32,
    git_version,
    usb_cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State},
};

/// Full speed bulk endpoint size.
pub const USB_PACKET_SIZE: usize = 64;

const HEADER_SIZE: usize = size_of::<RadioHeader>();
const MAX_PACKET_SIZE: usize = size_of::<RadioPacket>();
/// Largest encoded frame, including the 0x00 delimiter.
const MAX_FRAME_SIZE: usize = cobs::max_encoded_len(MAX_PACKET_SIZE) + 1;

/// Packets waiting for the USB writer. At 1 kHz extended plus bench telemetry
/// the slots telemetry may use cover about 6 ms of host stall before packets
/// drop, and a dropped packet shows up on the host as a gap in the telemetry
/// timestamps.
const TX_QUEUE_DEPTH: usize = 16;
/// Queue slots that only `send_priority` may fill.
const TX_RESERVED_SLOTS: usize = 4;
const RX_PARAM_QUEUE_DEPTH: usize = 8;

/// Largest single USB transfer the writer makes: several frames when the
/// queue has backed up.
const TX_BATCH_SIZE: usize = 2048;
const _: () = assert!(TX_BATCH_SIZE >= MAX_FRAME_SIZE);

const HELLO_INTERVAL: Duration = Duration::from_secs(1);

/// One unencoded packet. The writer fills in the CRC and encodes it, so
/// producers (the 1 kHz bench loop) only copy bytes.
struct TxPacket {
    len: u16,
    bytes: [u8; MAX_PACKET_SIZE],
}

static TX_QUEUE: Channel<CriticalSectionRawMutex, TxPacket, TX_QUEUE_DEPTH> = Channel::new();
static RX_PARAM_QUEUE: Channel<CriticalSectionRawMutex, ParameterCommand, RX_PARAM_QUEUE_DEPTH> =
    Channel::new();

static CONNECTED: AtomicBool = AtomicBool::new(false);

static TX_PACKETS: AtomicU32 = AtomicU32::new(0);
static TX_BYTES: AtomicU32 = AtomicU32::new(0);
static TX_TRANSFERS: AtomicU32 = AtomicU32::new(0);
static TX_DROPPED: AtomicU32 = AtomicU32::new(0);
static TX_QUEUE_HIGH_WATER: AtomicU32 = AtomicU32::new(0);
static RX_PACKETS: AtomicU32 = AtomicU32::new(0);
static RX_CRC_ERRORS: AtomicU32 = AtomicU32::new(0);
static RX_FRAMING_ERRORS: AtomicU32 = AtomicU32::new(0);
static RX_UNHANDLED: AtomicU32 = AtomicU32::new(0);

/// Cumulative link counters since boot.
#[derive(Clone, Copy, Default, defmt::Format)]
pub struct UsbLinkStats {
    /// packets written to USB
    pub tx_packets: u32,
    /// bytes written to USB, after framing
    pub tx_bytes: u32,
    /// USB transfers, each carrying one or more frames
    pub tx_transfers: u32,
    /// packets dropped because the queue was full
    pub tx_dropped: u32,
    /// most packets ever waiting in the queue
    pub tx_queue_high_water: u32,
    /// valid packets received
    pub rx_packets: u32,
    pub rx_crc_errors: u32,
    /// frames that failed COBS decoding, overflowed, or had a bad length
    pub rx_framing_errors: u32,
    /// valid packets with a command code the link does not handle
    pub rx_unhandled: u32,
}

pub fn stats() -> UsbLinkStats {
    UsbLinkStats {
        tx_packets: TX_PACKETS.load(Ordering::Relaxed),
        tx_bytes: TX_BYTES.load(Ordering::Relaxed),
        tx_transfers: TX_TRANSFERS.load(Ordering::Relaxed),
        tx_dropped: TX_DROPPED.load(Ordering::Relaxed),
        tx_queue_high_water: TX_QUEUE_HIGH_WATER.load(Ordering::Relaxed),
        rx_packets: RX_PACKETS.load(Ordering::Relaxed),
        rx_crc_errors: RX_CRC_ERRORS.load(Ordering::Relaxed),
        rx_framing_errors: RX_FRAMING_ERRORS.load(Ordering::Relaxed),
        rx_unhandled: RX_UNHANDLED.load(Ordering::Relaxed),
    }
}

/// True while a host has the CDC port open (DTR set).
pub fn is_connected() -> bool {
    CONNECTED.load(Ordering::Relaxed)
}

/// Queues `payload` as one `RadioPacket` with the given command code, for
/// streamed data such as telemetry. Returns false if no host is connected or
/// the queue is full (counted as dropped). The last TX_RESERVED_SLOTS slots of
/// the queue are left for `send_priority`, so a host that falls behind loses
/// telemetry but still gets its parameter responses.
pub fn send<T: Copy>(command_code: CommandCode::Type, payload: &T) -> bool {
    enqueue(command_code, payload, TX_RESERVED_SLOTS)
}

/// As `send`, but may use the reserved slots: for packets the host must not
/// miss, such as parameter responses.
pub fn send_priority<T: Copy>(command_code: CommandCode::Type, payload: &T) -> bool {
    enqueue(command_code, payload, 0)
}

fn enqueue<T: Copy>(command_code: CommandCode::Type, payload: &T, reserved_slots: usize) -> bool {
    if size_of::<T>() > size_of::<RadioData>() {
        defmt::error!("usb_link: payload larger than RadioData");
        return false;
    }
    if !is_connected() {
        return false;
    }

    let len = HEADER_SIZE + size_of::<T>();
    let mut pkt = TxPacket {
        len: len as u16,
        bytes: [0; MAX_PACKET_SIZE],
    };

    let header = RadioHeader {
        crc32: 0,
        command_code,
        _reserved: 0,
        data_length: size_of::<T>() as u16,
    };
    // SAFETY: both are plain C structs from the packet bindings
    let header_bytes = unsafe {
        core::slice::from_raw_parts(&header as *const _ as *const u8, HEADER_SIZE)
    };
    let payload_bytes = unsafe {
        core::slice::from_raw_parts(payload as *const T as *const u8, size_of::<T>())
    };
    pkt.bytes[..HEADER_SIZE].copy_from_slice(header_bytes);
    pkt.bytes[HEADER_SIZE..len].copy_from_slice(payload_bytes);

    if TX_QUEUE.len() + reserved_slots >= TX_QUEUE_DEPTH || TX_QUEUE.try_send(pkt).is_err() {
        TX_DROPPED.fetch_add(1, Ordering::Relaxed);
        return false;
    }
    TX_QUEUE_HIGH_WATER.fetch_max(TX_QUEUE.len() as u32, Ordering::Relaxed);
    true
}

/// Sends a parameter command response (ACK or NACK) to the host.
pub fn send_parameter_response(response: &ParameterCommand) -> bool {
    send_priority(CommandCode::CC_ROBOT_PARAMETER_COMMAND, response)
}

/// Next parameter command from the host, if any.
pub fn try_recv_parameter() -> Option<ParameterCommand> {
    RX_PARAM_QUEUE.try_receive().ok()
}

/// Starts the USB device and the link tasks. Call once.
///
/// The USB serial number is the STM32 unique device ID, so udev rules and logs
/// can tell control boards apart. `robot_id_rotary` and `team_color_dip` are the
/// same switches the control image reads in `user_io_task` (team is blue on
/// `team_color_dip` pin 1).
pub fn start(
    spawner: Spawner,
    usb: Peri<'static, USB_OTG_HS>,
    irqs: impl Binding<
            <USB_OTG_HS as embassy_stm32::usb::Instance>::Interrupt,
            InterruptHandler<USB_OTG_HS>,
        > + 'static,
    dp: Peri<'static, PA12>,
    dm: Peri<'static, PA11>,
    robot_id_rotary: RotaryEncoder<'static, 4>,
    team_color_dip: DipSwitch<'static, 2>,
) {
    static EP_OUT_BUFFER: StaticCell<[u8; 4096]> = StaticCell::new();
    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    static CDC_STATE: StaticCell<State> = StaticCell::new();

    let mut hw_config = embassy_stm32::usb::Config::default();
    hw_config.vbus_detection = false;

    // full speed: new_hs does not work on this board (see profile-lin-fric)
    let driver = Driver::new_fs(
        usb,
        irqs,
        dp,
        dm,
        EP_OUT_BUFFER.init([0; 4096]),
        hw_config,
    );

    let mut usb_config = embassy_usb::Config::new(0xc0de, 0xcafe);
    usb_config.manufacturer = Some("A-Team");
    usb_config.product = Some("Control Board");
    usb_config.serial_number = Some(embassy_stm32::uid::uid_hex());

    let mut builder = embassy_usb::Builder::new(
        driver,
        usb_config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 256]),
    );
    let cdc = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), USB_PACKET_SIZE as u16);
    let device = builder.build();
    let (sender, receiver, control) = cdc.split_with_control();

    defmt::info!("usb_link: serial number {}", embassy_stm32::uid::uid_hex());

    spawner.spawn(usb_device_task(device).expect("usb_link: device task"));
    spawner.spawn(usb_writer_task(sender, control).expect("usb_link: writer task"));
    spawner.spawn(usb_reader_task(receiver).expect("usb_link: reader task"));
    spawner.spawn(usb_hello_task(robot_id_rotary, team_color_dip).expect("usb_link: hello task"));
}

#[embassy_executor::task]
async fn usb_device_task(mut device: UsbDevice<'static, Driver<'static, USB_OTG_HS>>) {
    device.run().await;
}

#[embassy_executor::task]
async fn usb_writer_task(
    mut sender: Sender<'static, Driver<'static, USB_OTG_HS>>,
    control: ControlChanged<'static>,
) {
    let mut batch = [0u8; TX_BATCH_SIZE];

    loop {
        sender.wait_connection().await;
        // Enumeration alone is not a reader: wait for a program to open the port,
        // which sets DTR. Until then `send` drops packets instead of queueing them.
        while !control.dtr() {
            control.control_changed().await;
        }
        defmt::info!("usb_link: host opened the port");
        // anything queued before the port was opened is stale
        TX_QUEUE.clear();
        CONNECTED.store(true, Ordering::Relaxed);

        loop {
            let pkt = match select(TX_QUEUE.receive(), control.control_changed()).await {
                Either::First(pkt) => pkt,
                Either::Second(()) if control.dtr() => continue,
                Either::Second(()) => break,
            };

            // Frames are self-delimiting, so everything queued goes out as one
            // transfer: the driver keeps the endpoint's FIFO loaded across packets.
            let mut len = encode_frame(pkt, &mut batch);
            let mut frames = 1u32;
            while len + MAX_FRAME_SIZE <= batch.len() {
                match TX_QUEUE.try_receive() {
                    Ok(pkt) => {
                        len += encode_frame(pkt, &mut batch[len..]);
                        frames += 1;
                    }
                    Err(_) => break,
                }
            }

            // A transfer ends on a short packet; the zero length packet ends one
            // that is a whole number of packets, so it is not held by the host
            // until the next transfer. If the port closes while the host is not
            // reading, drop the write: the driver stops the endpoint.
            let write = sender.write_transfer(&batch[..len], true);
            let closed = async {
                loop {
                    control.control_changed().await;
                    if !control.dtr() {
                        break;
                    }
                }
            };
            match select(write, closed).await {
                Either::First(Ok(())) => {}
                Either::First(Err(_)) | Either::Second(()) => break,
            }
            TX_PACKETS.fetch_add(frames, Ordering::Relaxed);
            TX_BYTES.fetch_add(len as u32, Ordering::Relaxed);
            TX_TRANSFERS.fetch_add(1, Ordering::Relaxed);
        }

        CONNECTED.store(false, Ordering::Relaxed);
        defmt::warn!("usb_link: host closed the port or disconnected");
    }
}

/// Fills in the CRC, COBS-encodes `pkt` and appends the 0x00 delimiter.
/// `out` must hold MAX_FRAME_SIZE bytes. Returns the frame length.
fn encode_frame(mut pkt: TxPacket, out: &mut [u8]) -> usize {
    let len = pkt.len as usize;

    // crc32 covers everything after the crc field, as on radio
    let crc = crc32(&pkt.bytes[4..len]);
    pkt.bytes[0..4].copy_from_slice(&crc.to_le_bytes());

    // MAX_FRAME_SIZE covers the worst case, so encode cannot fail
    let enc_len = cobs::encode(&pkt.bytes[..len], out).unwrap_or(0);
    out[enc_len] = 0;
    enc_len + 1
}

#[embassy_executor::task]
async fn usb_reader_task(mut receiver: Receiver<'static, Driver<'static, USB_OTG_HS>>) {
    let mut usb_buf = [0u8; USB_PACKET_SIZE];
    let mut frame = [0u8; MAX_FRAME_SIZE];

    loop {
        receiver.wait_connection().await;
        let mut frame_len = 0usize;
        // set when a frame overflows: discard bytes until the next delimiter
        let mut discarding = false;

        loop {
            let n = match receiver.read_packet(&mut usb_buf).await {
                Ok(n) => n,
                Err(_) => break,
            };

            for &byte in &usb_buf[..n] {
                if byte == 0 {
                    if !discarding && frame_len > 0 {
                        handle_frame(&frame[..frame_len]);
                    }
                    frame_len = 0;
                    discarding = false;
                } else if discarding {
                    // waiting for the next delimiter
                } else if frame_len < frame.len() {
                    frame[frame_len] = byte;
                    frame_len += 1;
                } else {
                    RX_FRAMING_ERRORS.fetch_add(1, Ordering::Relaxed);
                    discarding = true;
                    frame_len = 0;
                }
            }
        }
    }
}

fn handle_frame(frame: &[u8]) {
    let mut pkt = [0u8; MAX_PACKET_SIZE];
    let len = match cobs::decode(frame, &mut pkt) {
        Some(len) if len >= HEADER_SIZE => len,
        decoded => {
            defmt::warn!(
                "usb_link: rx frame of {} bytes failed to decode ({:?} bytes)",
                frame.len(),
                decoded
            );
            RX_FRAMING_ERRORS.fetch_add(1, Ordering::Relaxed);
            return;
        }
    };

    let crc = u32::from_le_bytes([pkt[0], pkt[1], pkt[2], pkt[3]]);
    if crc != crc32(&pkt[4..len]) {
        RX_CRC_ERRORS.fetch_add(1, Ordering::Relaxed);
        return;
    }

    // SAFETY: pkt is at least HEADER_SIZE long and RadioHeader is a packed C struct
    let header = unsafe { core::ptr::read_unaligned(pkt.as_ptr() as *const RadioHeader) };
    if header.data_length as usize != len - HEADER_SIZE {
        let (data_length, command_code) = (header.data_length, header.command_code);
        defmt::warn!(
            "usb_link: rx packet of {} bytes says data_length {} (command {})",
            len,
            data_length,
            command_code
        );
        RX_FRAMING_ERRORS.fetch_add(1, Ordering::Relaxed);
        return;
    }
    RX_PACKETS.fetch_add(1, Ordering::Relaxed);

    if header.command_code == CommandCode::CC_ROBOT_PARAMETER_COMMAND
        && len - HEADER_SIZE == size_of::<ParameterCommand>()
    {
        // SAFETY: length checked above; ParameterCommand is a plain C struct
        let cmd = unsafe {
            core::ptr::read_unaligned(pkt[HEADER_SIZE..].as_ptr() as *const ParameterCommand)
        };
        if RX_PARAM_QUEUE.try_send(cmd).is_err() {
            defmt::warn!("usb_link: parameter queue full, command dropped");
        }
    } else {
        RX_UNHANDLED.fetch_add(1, Ordering::Relaxed);
    }
}

/// Reads the robot id and team the same way the control image does, so the
/// bridge can tell which robot is on the bench.
fn hello_request(rotary: &RotaryEncoder<'static, 4>, team_dip: &DipSwitch<'static, 2>) -> HelloRequest {
    HelloRequest {
        robot_id: rotary.read_value(),
        color: if team_dip.read_pin(1) {
            PacketTeamColor::TC_BLUE
        } else {
            PacketTeamColor::TC_YELLOW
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
    }
}

#[embassy_executor::task]
async fn usb_hello_task(rotary: RotaryEncoder<'static, 4>, team_dip: DipSwitch<'static, 2>) {
    // poll fast enough to send the first hello promptly after a connect
    let mut ticker = Ticker::every(Duration::from_millis(50));
    let mut was_connected = false;
    let mut since_hello = Duration::from_ticks(0);

    loop {
        ticker.next().await;
        since_hello += Duration::from_millis(50);

        let connected = is_connected();
        if connected && (!was_connected || since_hello >= HELLO_INTERVAL) {
            let hello = hello_request(&rotary, &team_dip);
            if send_priority(CommandCode::CC_HELLO_REQ, &hello) {
                since_hello = Duration::from_ticks(0);
            }
        }
        was_connected = connected;
    }
}
