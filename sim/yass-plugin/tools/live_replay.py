"""Replay a capture's driver commands through the live software stack and yass.

Plays the recorded `/robot_motion_commands/robot<R>` (the software side's
command to the radio bridge) from the capture bag with `ros2 bag play`, so the
exact messages go out with the original timing (or, without `--bag`,
republishes them from the extracted arrays), so the commands go
through the real `ateam_radio_bridge` to the simulated robot in yass, and
records the robot's extended telemetry as the bridge publishes it. The output
has the columns of `bag_to_replay.py`'s PREFIX.ref.csv on the same time base,
so `compare.py PREFIX --sim OUT` scores the live run against the real robot.

Needs a sourced ROS workspace (rclpy, ateam_msgs, ateam_radio_msgs), yass
running with the A-Team firmware plugin, and the radio bridge connected to the
robot; nothing else may publish the robot's motion commands (no kenobi).

    python3 live_replay.py capture.npz PREFIX --bag BAG_DIR --out PREFIX.live.csv [--robot 2]
        [--yass-control 127.0.0.1:10300] [--settle 2.0]

capture.npz is the `bag_extract.py` output; PREFIX the `bag_to_replay.py`
prefix of the same capture (for the start pose and the time base).
"""

from __future__ import annotations

import argparse
import socket
import struct
import subprocess
import threading
import time

import numpy as np
import rclpy
from ateam_msgs.msg import RobotMotionCommand
from ateam_radio_msgs.msg import ExtendedTelemetry
from rclpy.node import Node

MOTORS = ["front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor"]
BLUE = 2


def _varint(v: int) -> bytes:
    out = b""
    while True:
        b = v & 0x7F
        v >>= 7
        if v:
            out += bytes([b | 0x80])
        else:
            return out + bytes([b])


def _field(num: int, wire: int, payload: bytes) -> bytes:
    return _varint(num << 3 | wire) + payload


def _msg(num: int, body: bytes) -> bytes:
    return _field(num, 2, _varint(len(body)) + body)


def teleport_packet(robots) -> bytes:
    """SimulatorCommand{control{teleport_robot[...]}} for (id, x, y, th) tuples (blue)."""
    tps = b""
    for rid, x, y, th in robots:
        robot_id = _field(1, 0, _varint(rid)) + _field(2, 0, _varint(BLUE))
        tp = _msg(1, robot_id)
        for num, v in ((2, x), (3, y), (4, th), (5, 0.0), (6, 0.0), (7, 0.0)):
            tp += _field(num, 5, struct.pack("<f", v))
        tp += _field(8, 0, _varint(1))
        tps += _msg(2, tp)
    return _msg(1, tps)


def teleport_ball_packet(x: float, y: float) -> bytes:
    """SimulatorCommand{control{teleport_ball{x, y, z=0, v=0}}}."""
    tb = b"".join(_field(n, 5, struct.pack("<f", v)) for n, v in ((1, x), (2, y), (3, 0.0), (4, 0.0), (5, 0.0), (6, 0.0)))
    return _msg(1, _msg(1, tb))


def gc_command(addr: str, command: str) -> bool:
    """Send a referee command to the game controller's websocket API; False if it failed."""
    import asyncio
    import json

    try:
        import websockets
    except ImportError:
        return False

    async def send():
        async with websockets.connect(f"ws://{addr}/api/control", open_timeout=3) as ws:
            await ws.send(json.dumps({"change": {"origin": "UI", "revertible": True, "new_command_change": {
                "command": {"type": command, "for_team": "UNKNOWN"}}}}))

    try:
        asyncio.run(send())
        return True
    except Exception:  # noqa: BLE001
        return False


def set_path(msg, path: list[str], value: float):
    obj = msg
    for p in path[:-1]:
        obj = getattr(obj, p)
    cur = getattr(obj, path[-1])
    if isinstance(cur, bool):
        value = bool(value)
    elif isinstance(cur, int):
        value = int(round(value))
    else:
        value = float(value)
    setattr(obj, path[-1], value)


def build_commands(d) -> tuple[np.ndarray, list[RobotMotionCommand]]:
    keys = [k for k in d.files if k.startswith("cmd__") and k != "cmd__t_bag"]
    t = d["cmd__t_bag"]
    probe = RobotMotionCommand()
    usable = []
    for k in keys:
        path = k[len("cmd__"):].split("__")
        try:
            obj = probe
            for p in path:
                obj = getattr(obj, p)
            usable.append((k, path))
        except AttributeError:
            pass
    msgs = []
    for i in range(len(t)):
        m = RobotMotionCommand()
        for k, path in usable:
            v = d[k][i]
            if np.isfinite(v):
                set_path(m, path, v)
        msgs.append(m)
    return t, msgs


class Recorder(Node):
    def __init__(self, robot: int):
        super().__init__("live_replay")
        self.pub = self.create_publisher(RobotMotionCommand, f"/robot_motion_commands/robot{robot}", 10)
        self.rows = []
        self.lock = threading.Lock()
        self.cmd_times = []
        self.create_subscription(RobotMotionCommand, f"/robot_motion_commands/robot{robot}",
                                 lambda m: self.cmd_times.append(time.time()), 100)
        self.create_subscription(ExtendedTelemetry, f"/robot_feedback/extended/robot{robot}", self.on_ext, 100)

    def on_ext(self, m):
        t_host = time.time()
        b = m.body_control_telemetry
        row = {"t_host": t_host, "t_robot": (m.timestamp_us_hi * 2.0**32 + m.timestamp_us_lo) * 1e-6,
               "body_control_mode": float(b.body_control_mode)}
        for n in ["pos_est", "vel_est", "traj_pos", "traj_vel", "traj_accel", "vel_u", "accel_u", "vision_pos"]:
            v = getattr(b, n)
            for i in range(3):
                row[f"{n}_{i}"] = float(v[i])
        ff = getattr(b, "wheel_ff_current_ma", None)
        for i, mn in enumerate(MOTORS):
            mm = getattr(m, mn)
            row[f"wheel_ff_current_ma_{i}"] = float(ff[i]) if ff is not None else np.nan
            row[f"current_setpoint_ma_{i}"] = float(mm.current_telemetry.current_setpoint_ma)
            row[f"wheel_vel_rads_{i}"] = float(mm.velocity_telemetry.wheel_vel_rads)
        row["imu_gyro_w"] = float(b.imu_gyro_w)
        row["imu_accel_xy_0"], row["imu_accel_xy_1"] = float(b.imu_accel_xy[0]), float(b.imu_accel_xy[1])
        for n in ["vision_update", "vision_old", "vision_insert_age_us", "ff_current_clamped", "active_brake",
                  "motors_off"]:
            row[n] = float(getattr(b, n)) if hasattr(b, n) else np.nan
        with self.lock:
            self.rows.append(row)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz")
    ap.add_argument("prefix")
    ap.add_argument("--out", required=True)
    ap.add_argument("--bag", help="capture bag directory: play its command topic with ros2 bag play")
    ap.add_argument("--robot", type=int, default=2)
    ap.add_argument("--yass-control", default="127.0.0.1:10300")
    ap.add_argument("--settle", type=float, default=2.0, help="s between the teleport and the first command")
    ap.add_argument("--park", default="0,1,3,4,5", help="other robot ids moved off the replay area")
    ap.add_argument("--ball", default="3.5,2.5", help="where to put the ball, away from the replay area")
    ap.add_argument("--gc", default="172.17.0.2:8081",
                    help="game controller websocket (host:port); empty to leave the game state alone")
    ap.add_argument("--gc-command", default="FORCE_START",
                    help="game state for the replay (the captures ran in play: STOP would cap the "
                         "robot's speed at the stop-state limit and HALT brakes it); STOP is restored after")
    args = ap.parse_args()

    d = np.load(args.npz)
    # the extracted arrays are only needed when not playing the bag itself
    t_bag, msgs = (None, None) if args.bag else build_commands(d)
    with open(args.prefix + ".cmd.csv") as f:
        f.readline()
        t_cmd0 = float(f.readline().split(",")[0])
    init = [float(v) for v in open(args.prefix + ".init").read().split(",")]

    host, port = args.yass_control.split(":")
    park = [int(p) for p in args.park.split(",") if p.strip() and int(p) != args.robot]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(teleport_packet([(args.robot, *init)] + [(r, -3.0 + 0.4 * k, -2.5, 0.0) for k, r in enumerate(park)]),
                (host, int(port)))
    bx, by = (float(v) for v in args.ball.split(","))
    sock.sendto(teleport_ball_packet(bx, by), (host, int(port)))
    if args.gc:
        # the radio bridge forwards STOP/HALT to the robot, so leave them for the replay
        ok = gc_command(args.gc, "STOP") and gc_command(args.gc, args.gc_command)
        if not ok:
            print(f"warning: could not set the game state to {args.gc_command} at {args.gc}")

    rclpy.init()
    node = Recorder(args.robot)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    # hold the robot off while the estimator takes the teleported pose
    off = RobotMotionCommand()
    t_end = time.time() + args.settle
    while time.time() < t_end:
        node.pub.publish(off)
        time.sleep(0.01)
    with node.lock:
        node.rows.clear()

    node.cmd_times.clear()
    if args.bag:
        topic = f"/robot_motion_commands/robot{args.robot}"
        subprocess.run(["ros2", "bag", "play", args.bag, "--topics", topic, "--disable-keyboard-controls"],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(0.3)
        # the first played command marks the capture's first command
        t0 = node.cmd_times[0]
        n_sent = len(node.cmd_times)
        n_total = int(len(d["cmd__t_bag"]))
    else:
        t0 = time.time()
        for i, m in enumerate(msgs):
            due = t0 + (t_bag[i] - t_bag[0])
            dt = due - time.time()
            if dt > 0:
                time.sleep(dt)
            node.pub.publish(m)
        time.sleep(0.3)
        n_sent = n_total = len(msgs)
    with node.lock:
        rows = [r for r in node.rows if r["t_host"] >= t0 - 0.05]
    if args.gc:
        gc_command(args.gc, "STOP")
    node.destroy_node()
    rclpy.shutdown()

    if not rows:
        raise SystemExit("no extended telemetry received")
    t_host = np.array([r["t_host"] for r in rows])
    t_robot = np.array([r["t_robot"] for r in rows])
    # robot clock -> host clock: a line under the arrival times (the fastest
    # uplink); its slope absorbs simulated time running slower than real time
    slope, icpt = np.polyfit(t_robot, t_host, 1)
    icpt += np.percentile(t_host - (slope * t_robot + icpt), 1)
    if abs(slope - 1.0) > 0.002:
        print(f"note: simulated time ran at {1 / slope:.3f}x real time")
    # host time -> the capture's robot time base (bag_to_replay: t = t_bag - offset)
    t = slope * t_robot + icpt - t0 + t_cmd0
    names = ["t"] + [k for k in rows[0] if k not in ("t_host", "t_robot")]
    data = np.column_stack([t] + [np.array([r[k] for r in rows]) for k in names[1:]])
    np.savetxt(args.out, data, delimiter=",", header=",".join(names), comments="", fmt="%.6f")
    late = np.diff(t_robot)
    print(f"{args.out}: {len(rows)} telemetry frames over {t[-1] - t[0]:.1f} s "
          f"({len(rows) / (t[-1] - t[0]):.0f} Hz, max gap {late.max() * 1e3:.0f} ms), {n_sent} of {n_total} commands")


if __name__ == "__main__":
    main()
