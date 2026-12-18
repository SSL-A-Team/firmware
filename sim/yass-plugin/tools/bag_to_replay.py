"""Prepare a recorded robot capture for `examples/replay.rs`.

Input: a bag extracted with `bag_extract.py` (the capture folder's `tools/`) to
.npz: `ext__*` extended telemetry and `cmd__*` host motion commands.

Writes, next to `--out PREFIX`:
  PREFIX.cmd.csv  host commands on the robot clock (replay `--commands`)
  PREFIX.ref.csv  the real robot's extended telemetry, same columns as the replay output
  PREFIX.init     the initial pose (replay `--init`)

The host clock is mapped to the robot clock by the smallest telemetry
host-receive minus robot-time offset (fastest uplink), so a command published
at host time T reaches the replayed bridge at robot time T - offset.

    python3 bag_to_replay.py star1_amax15.npz --out /tmp/star1_amax15
"""

from __future__ import annotations

import argparse

import numpy as np

B = "ext__body_control_telemetry__"
MOTORS = ["front_left_motor", "back_left_motor", "back_right_motor", "front_right_motor"]


def robot_time(d) -> np.ndarray:
    return (d["ext__timestamp_us_hi"] * 2.0**32 + d["ext__timestamp_us_lo"]) * 1e-6


def host_to_robot_offset(d) -> float:
    off = d["ext__t_bag"] - robot_time(d)
    return float(np.percentile(off, 1))


def reference_columns(d) -> dict[str, np.ndarray]:
    cols = {"t": robot_time(d), "body_control_mode": d[B + "body_control_mode"]}
    for n in ["pos_est", "vel_est", "traj_pos", "traj_vel", "traj_accel", "vel_u", "accel_u", "vision_pos"]:
        for i in range(3):
            cols[f"{n}_{i}"] = d[f"{B}{n}_{i}"]
    for i, m in enumerate(MOTORS):
        k = f"{B}wheel_ff_current_ma_{i}"
        cols[f"wheel_ff_current_ma_{i}"] = d[k] if k in d else np.full(len(cols["t"]), np.nan)
        cols[f"current_setpoint_ma_{i}"] = d[f"ext__{m}__current_telemetry__current_setpoint_ma"]
        cols[f"wheel_vel_rads_{i}"] = d[f"ext__{m}__velocity_telemetry__wheel_vel_rads"]
    cols["imu_gyro_w"] = d[B + "imu_gyro_w"]
    for i in range(2):
        cols[f"imu_accel_xy_{i}"] = d[f"{B}imu_accel_xy_{i}"]
    for n in ["vision_update", "vision_old", "vision_insert_age_us", "ff_current_clamped", "active_brake", "motors_off"]:
        cols[n] = d[B + n] if B + n in d else np.full(len(cols["t"]), np.nan)
    return cols


def write_csv(path: str, cols: dict[str, np.ndarray]):
    names = list(cols)
    data = np.column_stack([np.asarray(cols[n], dtype=float) for n in names])
    np.savetxt(path, data, delimiter=",", header=",".join(names), comments="", fmt="%.6f")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("npz")
    ap.add_argument("--out", required=True, help="output prefix")
    args = ap.parse_args()
    d = np.load(args.npz)
    if "cmd__t_bag" not in d:
        raise SystemExit(f"{args.npz}: no motion commands")

    offset = host_to_robot_offset(d)
    t_cmd = d["cmd__t_bag"] - offset
    cmd = {
        "t": t_cmd,
        "mode": d["cmd__body_control_mode"],
        "x": d["cmd__pose__x"],
        "y": d["cmd__pose__y"],
        "th": d["cmd__pose__theta"],
        "vx": d["cmd__velocity__x"],
        "vy": d["cmd__velocity__y"],
        "vw": d["cmd__velocity__theta"],
        "lim_vel_lin": d["cmd__limit_vel_linear"],
        "lim_vel_ang": d["cmd__limit_vel_angular"],
        "lim_acc_lin": d["cmd__limit_acc_linear"],
        "lim_acc_ang": d["cmd__limit_acc_angular"],
    }
    write_csv(args.out + ".cmd.csv", cmd)

    ref = reference_columns(d)
    keep = ref["t"] >= t_cmd[0]
    write_csv(args.out + ".ref.csv", {k: v[keep] for k, v in ref.items()})

    i0 = int(np.argmax(keep))
    init = [ref[f"pos_est_{i}"][i0] for i in range(3)]
    with open(args.out + ".init", "w") as f:
        f.write(",".join(f"{v:.6f}" for v in init))
    print(f"{args.out}: {len(t_cmd)} commands over {t_cmd[-1] - t_cmd[0]:.1f} s, init {init}")


if __name__ == "__main__":
    main()
