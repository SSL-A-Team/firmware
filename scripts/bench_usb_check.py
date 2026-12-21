#!/usr/bin/env python3
"""Check the bench USB link: framing, CRC, rates and timestamp gaps.

Reads COBS framed RadioPackets from a test image running usb_link (for
example bench-wheel-torque) and reports, per second and at the end:

  - packets per command code, CRC errors, framing errors
  - ExtendedTelemetry timestamp gaps (> --gap-us between consecutive packets)
  - BenchTelemetry packets whose timestamp does not match an ExtendedTelemetry
  - robot id from HelloRequest
  - torque_limited frames per wheel
  - commutation lock frames per wheel, and the BasicTelemetry lock bit

By default it only reads. --read-params reads the bench parameters. Writing
parameters (which can arm the wheels) needs --write-torque / --write-profile.

Example:
  uv run scripts/bench_usb_check.py --seconds 600
"""

import argparse
import glob
import struct
import sys
import time
import zlib
from collections import Counter

import serial

import current_pi

HEADER = struct.Struct("<IBBH")  # crc32, command code, reserved, data length
HEADER_SIZE = HEADER.size

CC_HELLO_REQ = 21
CC_TELEMETRY = 41
CC_CONTROL_DEBUG_TELEMETRY = 42
CC_ROBOT_PARAMETER_COMMAND = 43
CC_BENCH_TELEMETRY = 45
CC_NAMES = {
    CC_HELLO_REQ: "hello",
    CC_TELEMETRY: "basic",
    CC_CONTROL_DEBUG_TELEMETRY: "extended",
    CC_ROBOT_PARAMETER_COMMAND: "param",
    CC_BENCH_TELEMETRY: "bench",
}

EXTENDED_SIZE = 612
BENCH_SIZE = 24
# ExtendedTelemetry: timestamp (8), PowerTelemetry (28), then 4 x CcmTelemetry (60)
CCM_OFFSETS = [36 + 60 * i for i in range(4)]
TORQUE_LIMITED_BIT = 9  # bit in CcmTelemetry's first uint16 bitfield word
WHEELS = ["FL", "BL", "BR", "FR"]

PCC_READ, PCC_WRITE, PCC_ACK = 0, 1, 2
PCC_NAMES = {0: "READ", 1: "WRITE", 2: "ACK", 3: "NACK_INVALID_NAME", 4: "NACK_INVALID_TYPE_FOR_NAME",
             5: "NACK_INVALID_VALUE", 6: "NACK_NOT_ALLOWED", 7: "NACK_NO_RESPONSE"}
VEC2_F32, VEC4_F32, VEC5_F32, VEC6_F32, VEC7_F32 = 1, 3, 4, 5, 6
BENCH_WHEEL_TORQUE, BENCH_WHEEL_PROFILE, MOTOR_CURRENT_PI, BENCH_COMMUTATION_LOCK = 32, 33, 34, 35
# ExtendedTelemetry wheel_current_sense[4] (16 B each); cs_flags is at +12
CS_FLAGS_OFFSETS = [276 + 16 * i + 12 for i in range(4)]
CCM_CS_FLAG_COMMUTATION_LOCK = 1 << 5
# CcmCurrentSenseTelemetry.prof_slot / prof_value: one profiling slot per frame
PROF_SLOT_OFFSETS = [276 + 16 * i + 13 for i in range(4)]
PROF_IRQ_MAX, PROF_IRQ_PER_MS = 6, 7
CYCLES_PER_US = 48
# BasicTelemetry: the u32 bitfield word at offset 4, motor_commutation_lock is bit 27
BASIC_COMMUTATION_LOCK_BIT = 27


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx, code = len(out), 1
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes):
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        end = i + code
        if code == 0 or end > len(data) or 0 in data[i + 1:end]:
            return None
        out += data[i + 1:end]
        i = end
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def build_packet(command_code: int, payload: bytes) -> bytes:
    body = struct.pack("<BBH", command_code, 0, len(payload)) + payload
    crc = zlib.crc32(body) & 0xFFFFFFFF
    # The leading delimiter ends anything already in the board's receive buffer
    # (for example a ModemManager probe), so this frame decodes on its own.
    return b"\x00" + cobs_encode(struct.pack("<I", crc) + body) + b"\x00"


def parameter_command(code: int, fmt: int, name: int, values) -> bytes:
    data = list(values) + [0.0] * (7 - len(values))
    return struct.pack("<BBBx7f", code, fmt, name, *data)


def find_port():
    ports = sorted(glob.glob("/dev/serial/by-id/*A-Team*Control_Board*"))
    if not ports:
        sys.exit("no A-Team control board found under /dev/serial/by-id; pass --port")
    return ports[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial device (default: first A-Team control board by id)")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--gap-us", type=int, default=1500, help="extended timestamp step counted as a gap")
    ap.add_argument("--read-params", action="store_true", help="read the bench parameters at start")
    ap.add_argument("--write-profile", type=float, nargs=4, metavar=("PROFILE", "PERIOD_MS", "CYCLES", "TIMEOUT_MS"))
    ap.add_argument("--write-torque", type=float, nargs=7,
                    metavar=("MASK", "MODE", "ARM", "SP_FL", "SP_BL", "SP_BR", "SP_FR"),
                    help="CAN ARM THE WHEELS. mode 0 off, 1 current (mA), 2 voltage (mV)")
    ap.add_argument("--read-current-pi", type=int, metavar="MOTOR", help="read a motor's current PI (0 FL .. 3 FR)")
    ap.add_argument("--write-current-pi", type=int, nargs=6, metavar=("MOTOR", "KP", "KI", "ILIM", "ANTIJITTER", "FILTER_LEN"),
                    help="raw fixed point (see scripts/current_pi.py); bench must be off and disarmed")
    ap.add_argument("--read-commutation-lock", type=int, metavar="MOTOR",
                    help="read a motor's commutation lock (0 FL .. 3 FR)")
    ap.add_argument("--write-commutation-lock", type=int, nargs=2, metavar=("MOTOR", "HALL_CODE"),
                    help="hold a motor's commutation at hall code 1..6, or 0 to unlock; bench must be off and disarmed")
    args = ap.parse_args()

    port = args.port or find_port()
    ser = serial.Serial(port, timeout=0.05)
    print(f"reading {port} for {args.seconds:.0f} s")

    to_send = []
    if args.read_params:
        to_send.append(parameter_command(PCC_READ, VEC7_F32, BENCH_WHEEL_TORQUE, []))
        to_send.append(parameter_command(PCC_READ, VEC4_F32, BENCH_WHEEL_PROFILE, []))
    if args.write_profile:
        to_send.append(parameter_command(PCC_WRITE, VEC4_F32, BENCH_WHEEL_PROFILE, args.write_profile))
    if args.write_torque:
        to_send.append(parameter_command(PCC_WRITE, VEC7_F32, BENCH_WHEEL_TORQUE, args.write_torque))
    if args.read_current_pi is not None:
        to_send.append(parameter_command(PCC_READ, VEC6_F32, MOTOR_CURRENT_PI, [float(args.read_current_pi)]))
    if args.write_current_pi:
        motor, *raw = args.write_current_pi
        current_pi.describe(f"writing motor {motor}", current_pi.RawPi(*raw).check())
        to_send.append(parameter_command(PCC_WRITE, VEC6_F32, MOTOR_CURRENT_PI, [float(motor)] + [float(v) for v in raw]))
    if args.read_commutation_lock is not None:
        to_send.append(parameter_command(PCC_READ, VEC2_F32, BENCH_COMMUTATION_LOCK, [float(args.read_commutation_lock)]))
    if args.write_commutation_lock:
        to_send.append(parameter_command(PCC_WRITE, VEC2_F32, BENCH_COMMUTATION_LOCK,
                                         [float(v) for v in args.write_commutation_lock]))
    for p in to_send:
        ser.write(build_packet(CC_ROBOT_PARAMETER_COMMAND, p))

    counts = Counter()
    crc_errors = framing_errors = size_errors = 0
    gaps = bench_unpaired = 0
    max_step_us = 0
    last_ext_ts = None
    ext_ts_seen = set()
    tlim = [0, 0, 0, 0]
    locked = [0, 0, 0, 0]
    basic_locked = 0
    irq_max = [0, 0, 0, 0]
    irq_per_ms = [0, 0, 0, 0]
    robot_ids = set()
    rx_bytes = 0

    buf = bytearray()
    # The port can open in the middle of a frame (a transfer left over from the
    # last reader). Bytes before the first delimiter are not a whole frame.
    synced = False
    skipped_bytes = 0
    start = time.monotonic()
    next_report = start + 1.0
    sec_counts = Counter()

    while time.monotonic() - start < args.seconds:
        chunk = ser.read(4096)
        rx_bytes += len(chunk)
        buf += chunk
        while True:
            try:
                end = buf.index(0)
            except ValueError:
                break
            frame = bytes(buf[:end])
            del buf[: end + 1]
            if not synced:
                synced = True
                skipped_bytes = len(frame)
                continue
            if not frame:
                continue
            pkt = cobs_decode(frame)
            if pkt is None or len(pkt) < HEADER_SIZE:
                framing_errors += 1
                continue
            crc, code, _, length = HEADER.unpack_from(pkt)
            if crc != zlib.crc32(pkt[4:]) & 0xFFFFFFFF:
                crc_errors += 1
                continue
            if length != len(pkt) - HEADER_SIZE:
                framing_errors += 1
                continue
            data = pkt[HEADER_SIZE:]
            counts[code] += 1
            sec_counts[code] += 1

            if code == CC_CONTROL_DEBUG_TELEMETRY:
                if length != EXTENDED_SIZE:
                    size_errors += 1
                    continue
                lo, hi = struct.unpack_from("<II", data)
                ts = (hi << 32) | lo
                if last_ext_ts is not None:
                    step = ts - last_ext_ts
                    max_step_us = max(max_step_us, step)
                    if step > args.gap_us:
                        gaps += 1
                last_ext_ts = ts
                ext_ts_seen.add(ts)
                if len(ext_ts_seen) > 64:
                    ext_ts_seen = {t for t in ext_ts_seen if t > ts - 64_000}
                for w, off in enumerate(CCM_OFFSETS):
                    (bits,) = struct.unpack_from("<H", data, off)
                    if bits >> TORQUE_LIMITED_BIT & 1:
                        tlim[w] += 1
                for w, off in enumerate(CS_FLAGS_OFFSETS):
                    if data[off] & CCM_CS_FLAG_COMMUTATION_LOCK:
                        locked[w] += 1
                for w, off in enumerate(PROF_SLOT_OFFSETS):
                    slot = data[off]
                    (value,) = struct.unpack_from("<H", data, off + 1)
                    if slot == PROF_IRQ_MAX:
                        irq_max[w] = max(irq_max[w], value)
                    elif slot == PROF_IRQ_PER_MS:
                        irq_per_ms[w] = max(irq_per_ms[w], value)
            elif code == CC_BENCH_TELEMETRY:
                if length != BENCH_SIZE:
                    size_errors += 1
                    continue
                lo, hi = struct.unpack_from("<II", data)
                if ((hi << 32) | lo) not in ext_ts_seen:
                    bench_unpaired += 1
            elif code == CC_TELEMETRY:
                (word,) = struct.unpack_from("<I", data, 4)
                if word >> BASIC_COMMUTATION_LOCK_BIT & 1:
                    basic_locked += 1
            elif code == CC_HELLO_REQ:
                robot_ids.add(data[0])
            elif code == CC_ROBOT_PARAMETER_COMMAND:
                cc, fmt, name = struct.unpack_from("<BBB", data)
                vals = struct.unpack_from("<7f", data, 4)
                n = {VEC2_F32: 2, VEC4_F32: 4, VEC5_F32: 5, VEC6_F32: 6, VEC7_F32: 7}.get(fmt, 7)
                print(f"param {name}: {PCC_NAMES.get(cc, cc)} {[round(v, 3) for v in vals[:n]]}")
                if name == MOTOR_CURRENT_PI and cc == PCC_ACK:
                    current_pi.describe(f"motor {int(vals[0])} reports", current_pi.RawPi(*(int(v) for v in vals[1:6])))

        now = time.monotonic()
        if now >= next_report:
            rates = " ".join(f"{CC_NAMES.get(c, c)}={n}" for c, n in sorted(sec_counts.items()))
            print(f"{now - start:6.1f}s  {rates}  crc_err={crc_errors} framing_err={framing_errors} "
                  f"gaps={gaps} max_step={max_step_us}us tlim={tlim}")
            sec_counts.clear()
            next_report += 1.0

    elapsed = time.monotonic() - start
    print("\n== summary")
    print(f"port {port}, {elapsed:.1f} s, {rx_bytes / elapsed:.0f} B/s received")
    print(f"robot id from hello: {sorted(robot_ids) or 'none seen'}")
    for c, n in sorted(counts.items()):
        print(f"  {CC_NAMES.get(c, c):>9}: {n} ({n / elapsed:.1f}/s)")
    print(f"crc errors {crc_errors}, framing errors {framing_errors}, size errors {size_errors}")
    print(f"skipped {skipped_bytes} bytes before the first delimiter")
    print(f"extended gaps > {args.gap_us} us: {gaps}, largest step {max_step_us} us")
    print(f"bench packets without a matching extended timestamp: {bench_unpaired}")
    print("torque_limited frames: " + ", ".join(f"{w} {n}" for w, n in zip(WHEELS, tlim)))
    print("commutation lock frames: " + ", ".join(f"{w} {n}" for w, n in zip(WHEELS, locked))
          + f"; basic telemetry lock bit {basic_locked}")
    print("current loop interrupt, worst single (cycles): " + ", ".join(f"{w} {n}" for w, n in zip(WHEELS, irq_max))
          + f"; budget {25 * CYCLES_PER_US} per 25 us period")
    print("current loop interrupt, worst per 1 ms (cycles): " + ", ".join(f"{w} {n}" for w, n in zip(WHEELS, irq_per_ms))
          + f" ({[round(100 * n / (1000 * CYCLES_PER_US), 1) for n in irq_per_ms]}% of CPU)")
    ok = crc_errors == 0 and framing_errors == 0 and gaps == 0 and counts[CC_CONTROL_DEBUG_TELEMETRY] > 0
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
