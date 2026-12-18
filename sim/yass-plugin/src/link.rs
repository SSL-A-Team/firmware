//! A simulated robot's radio link to the software: discovery hellos, then
//! unicast control/parameter packets in and telemetry out, framed like the
//! control board's radio (`RadioHeader` + payload).

use crate::config::PluginConfig;
use ateam_common_packets::bindings::{
    BasicControl, BasicTelemetry, CommandCode, ExtendedTelemetry, HelloRequest, HelloResponse,
    ParameterCommand, RadioHeader, TeamColor,
};
use ateam_common_packets::radio::{is_data_packet_safe, DataPacket};
use socket2::{Domain, Protocol, Socket, Type};
use std::io::ErrorKind;
use std::mem::size_of;
use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use crate::sensors::{telemetry_delay_trace_ms, Rng, TELEMETRY_DELAY_TRACE_PERIOD_S};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

const HEADER_LEN: usize = size_of::<RadioHeader>();
const MAX_PACKET_LEN: usize = 1024;

/// Standard CRC-32 (IEEE 802.3, reflected), as the radio bridge computes it.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn as_bytes<T: Copy>(value: &T) -> &[u8] {
    // SAFETY: packet payloads are plain C structs.
    unsafe { std::slice::from_raw_parts(value as *const T as *const u8, size_of::<T>()) }
}

fn read_payload<T: Copy>(packet: &[u8]) -> T {
    // SAFETY: the caller checked the length; packet payloads are plain C structs.
    unsafe { std::ptr::read_unaligned(packet[HEADER_LEN..].as_ptr() as *const T) }
}

/// Encode a packet. `with_crc` sets the CRC over everything after it (the
/// robot itself sends 0).
pub fn encode<T: Copy>(command_code: CommandCode::Type, payload: &T, with_crc: bool) -> Vec<u8> {
    let mut out = Vec::with_capacity(HEADER_LEN + size_of::<T>());
    out.extend_from_slice(&[0; 4]);
    out.push(command_code);
    out.push(0);
    out.extend_from_slice(&(size_of::<T>() as u16).to_le_bytes());
    out.extend_from_slice(as_bytes(payload));
    if with_crc {
        let crc = crc32(&out[4..]);
        out[..4].copy_from_slice(&crc.to_le_bytes());
    }
    out
}

/// Decode a control or parameter packet from the software, checking its
/// length, CRC and command code like the control board's radio.
pub fn decode_data_packet(packet: &[u8]) -> Option<DataPacket> {
    let control_len = HEADER_LEN + size_of::<BasicControl>();
    let param_len = HEADER_LEN + size_of::<ParameterCommand>();
    if packet.len() != control_len && packet.len() != param_len {
        return None;
    }
    let crc = u32::from_le_bytes([packet[0], packet[1], packet[2], packet[3]]);
    if crc != crc32(&packet[4..]) {
        return None;
    }
    match packet[4] {
        CommandCode::CC_CONTROL if packet.len() == control_len => {
            Some(DataPacket::BasicControl(read_payload(packet)))
        }
        CommandCode::CC_ROBOT_PARAMETER_COMMAND if packet.len() == param_len => {
            Some(DataPacket::ParameterCommand(read_payload(packet)))
        }
        _ => None,
    }
}

fn parse_hash(hex: &str) -> [u8; 4] {
    let mut out = [0u8; 4];
    for (i, byte) in out.iter_mut().enumerate() {
        *byte = hex.get(2 * i..2 * i + 2).and_then(|s| u8::from_str_radix(s, 16).ok()).unwrap_or(0);
    }
    out
}

enum LinkState {
    /// Sending hellos; waiting for the software's response.
    Hello { last_sent: Option<Instant> },
    Connected { peer: SocketAddrV4, last_rx: Instant },
}

pub struct RadioLink {
    socket: UdpSocket,
    robot_id: u8,
    color: TeamColor::Type,
    discovery: SocketAddrV4,
    coms_hash: [u8; 4],
    hello_period: Duration,
    software_timeout: Duration,
    state: LinkState,
    buf: [u8; MAX_PACKET_LEN],
    /// Outbound packets waiting for their simulated radio delay: (due, peer, bytes).
    outbox: VecDeque<(Instant, SocketAddrV4, Vec<u8>)>,
    uplink_latency: Duration,
    uplink_jitter_scale: f32,
    /// Start of the delay trace replay: (wall time, trace offset in s).
    uplink_trace_start: Option<(Instant, f32)>,
    uplink_rng: Rng,
}

impl RadioLink {
    pub fn new(config: &PluginConfig, robot_id: u8, blue: bool) -> std::io::Result<Self> {
        let addr = SocketAddrV4::new(config.robot_ip(robot_id), config.discovery_port);
        let socket = Socket::new(Domain::IPV4, Type::DGRAM, Some(Protocol::UDP))?;
        socket.bind(&addr.into())?;
        socket.set_multicast_if_v4(&config.multicast_interface)?;
        socket.set_multicast_loop_v4(true)?;
        socket.set_nonblocking(true)?;
        let coms_hash = config
            .coms_hash
            .as_deref()
            .map(parse_hash)
            .unwrap_or_else(|| parse_hash(env!("GIT_COMS_HASH")));
        Ok(Self {
            socket: socket.into(),
            robot_id,
            color: if blue { TeamColor::TC_BLUE } else { TeamColor::TC_YELLOW },
            discovery: SocketAddrV4::new(config.discovery_address, config.discovery_port),
            coms_hash,
            hello_period: Duration::from_millis(config.hello_period_ms),
            software_timeout: Duration::from_millis(config.software_timeout_ms),
            state: LinkState::Hello { last_sent: None },
            buf: [0; MAX_PACKET_LEN],
            outbox: VecDeque::new(),
            uplink_latency: Duration::ZERO,
            uplink_jitter_scale: 0.0,
            uplink_trace_start: None,
            uplink_rng: Rng::new(0x7E1E_0000 ^ robot_id as u64),
        })
    }

    /// Delay every outbound packet by `latency_ms` plus `jitter_scale` times the
    /// measured telemetry jitter, keeping packets in order.
    pub fn set_uplink_delay(&mut self, latency_ms: f32, jitter_scale: f32, seed: u64) {
        self.uplink_latency = Duration::from_secs_f32(latency_ms.max(0.0) / 1e3);
        self.uplink_jitter_scale = jitter_scale.max(0.0);
        self.uplink_rng = Rng::new(seed ^ 0x7E1E_0000 ^ self.robot_id as u64);
    }

    /// Measured delay variation (ms) at `now`, replayed from the real trace by
    /// time from a random start (per robot), looping.
    fn trace_delay_ms(&mut self, now: Instant) -> f32 {
        let trace = telemetry_delay_trace_ms();
        if trace.is_empty() {
            return 0.0;
        }
        let span = trace.len() as f32 * TELEMETRY_DELAY_TRACE_PERIOD_S;
        let rng = &mut self.uplink_rng;
        let (t0, offset) = *self.uplink_trace_start.get_or_insert_with(|| (now, rng.uniform() * span));
        let t = (now.duration_since(t0).as_secs_f32() + offset) % span;
        trace[((t / TELEMETRY_DELAY_TRACE_PERIOD_S) as usize).min(trace.len() - 1)]
    }

    /// Send the queued outbound packets whose delay has elapsed.
    pub fn flush(&mut self, now: Instant) {
        while let Some((due, peer, _)) = self.outbox.front() {
            if *due > now {
                break;
            }
            let peer = *peer;
            let (_, _, bytes) = self.outbox.pop_front().unwrap();
            let _ = self.socket.send_to(&bytes, peer);
        }
    }

    pub fn local_addr(&self) -> std::io::Result<std::net::SocketAddr> {
        self.socket.local_addr()
    }

    pub fn connected(&self) -> bool {
        matches!(self.state, LinkState::Connected { .. })
    }

    /// Send hellos while unconnected, receive pending packets, and drop the
    /// session after `software_timeout` of silence. Returns the received
    /// control and parameter packets; unsafe control packets (NaNs) are dropped.
    pub fn poll(&mut self, now: Instant) -> Vec<DataPacket> {
        self.flush(now);
        let mut received = Vec::new();
        loop {
            let (len, _src) = match self.socket.recv_from(&mut self.buf) {
                Ok(r) => r,
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => break,
            };
            let packet = &self.buf[..len];
            match self.state {
                LinkState::Hello { .. } => {
                    if len == HEADER_LEN + size_of::<HelloResponse>()
                        && packet[4] == CommandCode::CC_HELLO_RESP
                    {
                        let resp: HelloResponse = read_payload(packet);
                        let ip = Ipv4Addr::from(resp.ipv4);
                        self.state = LinkState::Connected {
                            peer: SocketAddrV4::new(ip, resp.port),
                            last_rx: now,
                        };
                    }
                }
                LinkState::Connected { ref mut last_rx, .. } => {
                    if let Some(data) = decode_data_packet(packet) {
                        *last_rx = now;
                        if is_data_packet_safe(&data) {
                            received.push(data);
                        }
                    }
                }
            }
        }

        match self.state {
            LinkState::Hello { last_sent } => {
                if last_sent.is_none_or(|t| now.duration_since(t) >= self.hello_period) {
                    self.send_hello();
                    self.state = LinkState::Hello { last_sent: Some(now) };
                }
            }
            LinkState::Connected { last_rx, .. } => {
                if now.duration_since(last_rx) > self.software_timeout {
                    self.state = LinkState::Hello { last_sent: None };
                }
            }
        }
        received
    }

    fn send_hello(&self) {
        let hello = HelloRequest {
            robot_id: self.robot_id,
            color: self.color,
            _bitfield_align_1: Default::default(),
            _bitfield_1: HelloRequest::new_bitfield_1(
                (env!("GIT_COMS_DIRTY") == "1") as u8,
                (env!("GIT_CONTROLS_DIRTY") == "1") as u8,
                (env!("GIT_FIRMWARE_DIRTY") == "1") as u8,
                0,
            ),
            reserved: Default::default(),
            coms_hash: self.coms_hash,
            controls_hash: parse_hash(env!("GIT_CONTROLS_HASH")),
            firmware_hash: parse_hash(env!("GIT_FIRMWARE_HASH")),
        };
        let _ = self
            .socket
            .send_to(&encode(CommandCode::CC_HELLO_REQ, &hello, false), self.discovery);
    }

    fn send<T: Copy>(&mut self, command_code: CommandCode::Type, payload: &T, now: Instant) {
        let LinkState::Connected { peer, .. } = self.state else {
            return;
        };
        let bytes = encode(command_code, payload, false);
        if self.uplink_latency.is_zero() && self.uplink_jitter_scale == 0.0 && self.outbox.is_empty()
        {
            let _ = self.socket.send_to(&bytes, peer);
            return;
        }
        let jitter_ms = self.uplink_jitter_scale * self.trace_delay_ms(now);
        let mut due = now + self.uplink_latency + Duration::from_secs_f32(jitter_ms / 1e3);
        // In order: a delayed packet holds back the ones behind it.
        if let Some((last_due, _, _)) = self.outbox.back() {
            due = due.max(*last_due);
        }
        self.outbox.push_back((due, peer, bytes));
        self.flush(now);
    }

    pub fn send_basic_telemetry(&mut self, telemetry: &BasicTelemetry, now: Instant) {
        self.send(CommandCode::CC_TELEMETRY, telemetry, now);
    }

    pub fn send_extended_telemetry(&mut self, telemetry: &ExtendedTelemetry, now: Instant) {
        self.send(CommandCode::CC_CONTROL_DEBUG_TELEMETRY, telemetry, now);
    }

    pub fn send_parameter_response(&mut self, response: &ParameterCommand, now: Instant) {
        self.send(CommandCode::CC_ROBOT_PARAMETER_COMMAND, response, now);
    }
}
