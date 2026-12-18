"""Score a replayed capture against the real robot.

Reads the replay inputs and outputs of one recording (`bag_to_replay.py`
PREFIX.cmd.csv and PREFIX.ref.csv, `examples/replay.rs` output) and computes the
same metrics on the real and the simulated telemetry:

* rest / hold: pose estimate and velocity jitter, gyro jitter, wheel current noise
* vision: applied rate and age at insertion
* per position move (a change of the commanded target): direction in the robot
  frame, peak and rms tracking error against the firmware trajectory, overshoot
  past the target along the move, heading deviation, time to within 2 cm,
  peak speed, achieved / planned peak acceleration, peak wheel current and FF
  clamp share
* frequency response of the pose estimate to the commanded target (sweeps)
* the rms difference between the simulated and the real pose estimate

    python3 compare.py PREFIX --sim PREFIX.sim.csv            # table
    python3 compare.py PREFIX --sim PREFIX.sim.csv --json out.json
"""

from __future__ import annotations

import argparse
import json
import math

import numpy as np


def load_csv(path: str) -> dict[str, np.ndarray]:
    with open(path) as f:
        names = f.readline().strip().split(",")
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    return {n: data[:, i] for i, n in enumerate(names)}


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def periodic(d):
    """Drop frames closer than 4 ms to the previous kept one (the extra
    vision-event frames; the real 100 Hz frames arrive with jitter)."""
    t = d["t"]
    keep = np.ones(len(t), bool)
    last = -1.0
    for i, ti in enumerate(t):
        if ti - last < 0.004:
            keep[i] = False
        else:
            last = ti
    return {k: v[keep] for k, v in d.items()}


def moves(cmd: dict[str, np.ndarray]):
    """Position moves: (t_start, t_end, start target, target, accel limit)."""
    pos = cmd["mode"] == 10
    t, x, y, th = cmd["t"], cmd["x"], cmd["y"], cmd["th"]
    out = []
    i0 = None
    for i in range(len(t)):
        if not pos[i]:
            if i0 is not None:
                out.append((i0, i))
            i0 = None
            continue
        if i0 is None:
            i0 = i
        elif abs(x[i] - x[i - 1]) + abs(y[i] - y[i - 1]) + abs(wrap(th[i] - th[i - 1])) > 1e-4:
            out.append((i0, i))
            i0 = i
    if i0 is not None:
        out.append((i0, len(t)))
    res = []
    for k, (a, b) in enumerate(out):
        if k == 0:
            continue
        p0 = (x[out[k - 1][0]], y[out[k - 1][0]], th[out[k - 1][0]])
        p1 = (x[a], y[a], th[a])
        res.append(dict(t0=t[a], t1=t[b - 1] if b < len(t) else t[-1], p0=p0, p1=p1,
                        amax=cmd["lim_acc_lin"][a], vmax=cmd["lim_vel_lin"][a]))
    return res


def move_metrics(d, m):
    sel = (d["t"] >= m["t0"]) & (d["t"] <= m["t1"])
    if sel.sum() < 20:
        return None
    t = d["t"][sel]
    px, py, pth = d["pos_est_0"][sel], d["pos_est_1"][sel], d["pos_est_2"][sel]
    tx, ty, tth = d["traj_pos_0"][sel], d["traj_pos_1"][sel], d["traj_pos_2"][sel]
    dx, dy = m["p1"][0] - m["p0"][0], m["p1"][1] - m["p0"][1]
    dist = math.hypot(dx, dy)
    track = np.hypot(px - tx, py - ty)
    r = {"dist": dist, "amax": m["amax"], "dur": m["t1"] - m["t0"]}
    r["track_peak_mm"] = 1e3 * float(np.max(track))
    r["track_rms_mm"] = 1e3 * float(np.sqrt(np.mean(track**2)))
    r["heading_dev_deg"] = math.degrees(float(np.max(np.abs(wrap(pth - tth)))))
    v = np.hypot(d["vel_est_0"][sel], d["vel_est_1"][sel])
    r["peak_speed"] = float(np.max(v))
    if dist > 0.02:
        ux, uy = dx / dist, dy / dist
        # direction of travel in the robot frame (deg, 0 = forward, 90 = left)
        r["dir_deg"] = math.degrees(math.atan2(uy, ux) - float(np.median(pth))) % 360
        along = (px - m["p1"][0]) * ux + (py - m["p1"][1]) * uy
        r["overshoot_mm"] = 1e3 * max(0.0, float(np.max(along)))
        err = np.hypot(px - m["p1"][0], py - m["p1"][1])
        inside = np.where(err > 0.02)[0]
        r["t_2cm"] = float(t[inside[-1]] - t[0]) if len(inside) else 0.0
        # achieved / planned acceleration along the move: the slope of a
        # linear fit of the speed along the move over each constant
        # acceleration (braking) phase of the planned trajectory, over the
        # planned acceleration of that phase
        va = _field_speed_along(d, sel, ux, uy)
        vt = d["traj_vel_0"][sel] * ux + d["traj_vel_1"][sel] * uy
        at = np.gradient(vt, t)
        a_peak = np.max(np.abs(at)) if len(at) else 0.0
        if a_peak > 0.2:
            for key, phase in (("acc_ratio", at > 0.8 * a_peak), ("dec_ratio", at < -0.8 * a_peak)):
                idx = np.where(phase)[0]
                if len(idx) >= 8:
                    # the longest contiguous run of the phase
                    runs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
                    k = max(runs, key=len)
                    if len(k) >= 8:
                        slope = np.polyfit(t[k], va[k], 1)[0]
                        r[key] = float(slope / np.mean(at[k]))
        r["final_err_mm"] = 1e3 * float(err[-1])
    cur = np.column_stack([d[f"current_setpoint_ma_{i}"][sel] for i in range(4)])
    r["peak_current_a"] = float(np.max(np.abs(cur))) * 1e-3
    if "ff_current_clamped" in d and not np.all(np.isnan(d["ff_current_clamped"][sel])):
        r["ff_clamp_pct"] = 100 * float(np.nanmean(d["ff_current_clamped"][sel]))
    return r


def _field_speed_along(d, sel, ux, uy):
    # vel_est is robot frame; rotate to the field with the estimated heading
    th = d["pos_est_2"][sel]
    vx, vy = d["vel_est_0"][sel], d["vel_est_1"][sel]
    fx = np.cos(th) * vx - np.sin(th) * vy
    fy = np.sin(th) * vx + np.cos(th) * vy
    return fx * ux + fy * uy


def _smooth(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def rest_metrics(d, cmd):
    """Jitter while holding still: position mode with no move for >= 1 s."""
    out = {}
    hold = d["body_control_mode"] == 10
    v = np.hypot(d["traj_vel_0"], d["traj_vel_1"]) + np.abs(d["traj_vel_2"])
    still = hold & (v < 1e-4)
    # drop the first 0.5 s of each still interval (settling)
    idx = np.where(still)[0]
    if len(idx) < 100:
        return out
    starts = np.r_[0, np.where(np.diff(idx) > 1)[0] + 1]
    keep = np.zeros(len(d["t"]), bool)
    for s, e in zip(starts, np.r_[starts[1:], len(idx)]):
        seg = idx[s:e]
        seg = seg[d["t"][seg] > d["t"][seg[0]] + 0.5]
        keep[seg] = True
    if keep.sum() < 50:
        return out
    for i, n in enumerate(["x", "y"]):
        e = d[f"pos_est_{i}"][keep] - d[f"traj_pos_{i}"][keep]
        out[f"hold_{n}_std_mm"] = 1e3 * float(np.std(e))
    out["hold_th_std_mrad"] = 1e3 * float(np.std(wrap(d["pos_est_2"][keep] - d["traj_pos_2"][keep])))
    out["hold_vxy_std_mms"] = 1e3 * float(np.std(np.hypot(d["vel_est_0"][keep], d["vel_est_1"][keep])))
    out["hold_gyro_std_mrads"] = 1e3 * float(np.std(d["imu_gyro_w"][keep]))
    cur = np.column_stack([d[f"current_setpoint_ma_{i}"][keep] for i in range(4)])
    out["hold_current_std_ma"] = float(np.mean(np.std(cur, axis=0)))
    return out


def vision_metrics(d):
    upd = d["vision_update"] > 0
    dur = d["t"][-1] - d["t"][0]
    out = {"vision_rate_hz": float(upd.sum() / dur)}
    if upd.sum() > 5:
        age = d["vision_insert_age_us"][upd] * 1e-3
        out["vision_age_p50_ms"] = float(np.percentile(age, 50))
        out["vision_age_p95_ms"] = float(np.percentile(age, 95))
    return out


def response(d, cmd, axis: int, fmin=0.2, fmax=5.0):
    """Frequency response of the pose estimate to the commanded target: per
    frequency where the command has energy, gain and phase (deg)."""
    from scipy import signal

    t = np.arange(d["t"][0], d["t"][-1], 0.01)
    u = np.interp(t, cmd["t"], [cmd["x"], cmd["y"], cmd["th"]][axis])
    if axis == 2:
        y = np.interp(t, d["t"], np.unwrap(d["pos_est_2"]))
        u = np.unwrap(u)
    else:
        y = np.interp(t, d["t"], d[f"pos_est_{axis}"])
    u, y = signal.detrend(u), signal.detrend(y)
    f, puu = signal.welch(u, fs=100, nperseg=1024)
    _, puy = signal.csd(u, y, fs=100, nperseg=1024)
    band = (f >= fmin) & (f <= fmax) & (puu > 0.02 * np.max(puu[(f >= fmin) & (f <= fmax)]))
    h = puy[band] / puu[band]
    return f[band], np.abs(h), np.degrees(np.angle(h))


def align_lag(ref, sim, max_lag=0.3):
    """Time shift (s) to add to the sim so its firmware trajectory lines up
    with the real one: the command delivery latency differs between the
    capture and the simulated run, and the planner starts each move when the
    command arrives."""
    t = np.arange(max(ref["t"][0], sim["t"][0]) + max_lag, min(ref["t"][-1], sim["t"][-1]) - max_lag, 0.01)
    if len(t) < 100:
        return 0.0
    rx, ry = np.interp(t, ref["t"], ref["traj_pos_0"]), np.interp(t, ref["t"], ref["traj_pos_1"])
    rth = np.interp(t, ref["t"], np.unwrap(ref["traj_pos_2"]))
    sth_u = np.unwrap(sim["traj_pos_2"])
    best, best_lag = np.inf, 0.0
    for lag in np.arange(-max_lag, max_lag + 1e-9, 0.002):
        sx, sy = np.interp(t, sim["t"] + lag, sim["traj_pos_0"]), np.interp(t, sim["t"] + lag, sim["traj_pos_1"])
        sth = np.interp(t, sim["t"] + lag, sth_u)
        # heading weighted as the arc at 0.1 m
        e = np.mean((sx - rx) ** 2 + (sy - ry) ** 2 + (0.1 * wrap(sth - rth)) ** 2)
        if e < best:
            best, best_lag = e, lag
    return float(best_lag)


def score(prefix: str, sim_path: str, align: bool = True):
    cmd = load_csv(prefix + ".cmd.csv")
    ref = load_csv(prefix + ".ref.csv")
    sim = load_csv(sim_path)
    lag = align_lag(ref, sim) if align else 0.0
    sim["t"] = sim["t"] + lag
    t_end = min(ref["t"][-1], sim["t"][-1])
    ref = {k: v[ref["t"] <= t_end] for k, v in ref.items()}
    sim = {k: v[sim["t"] <= t_end] for k, v in sim.items()}
    # the recording firmware reports the body control mode; main's does not
    # (the replay reports the commanded mode)
    for d in (ref, sim):
        if np.all(d["body_control_mode"] == 0):
            d["body_control_mode"] = np.interp(d["t"], cmd["t"], cmd["mode"], left=0)
    out = {"real": {}, "sim": {}}
    rp, sp = periodic(ref), periodic(sim)
    for name, d, dp in (("real", ref, rp), ("sim", sim, sp)):
        out[name].update(vision_metrics(d))
        out[name].update(rest_metrics(dp, cmd))
        out[name]["moves"] = [mm for m in moves(cmd) if (mm := move_metrics(dp, m)) is not None]
    # pose difference on the shared clock, from 2 s into position control
    # (the estimators seed from vision first)
    t_pos = cmd["t"][np.argmax(cmd["mode"] == 10)] + 2.0
    t = rp["t"][rp["t"] >= t_pos]
    rp_ = {k: v[rp["t"] >= t_pos] for k, v in rp.items()}
    dx = np.interp(t, sp["t"], sp["pos_est_0"]) - rp_["pos_est_0"]
    dy = np.interp(t, sp["t"], sp["pos_est_1"]) - rp_["pos_est_1"]
    dth = wrap(np.interp(t, sp["t"], np.unwrap(sp["pos_est_2"])) - rp_["pos_est_2"])
    out["sim_time_shift_ms"] = 1e3 * lag
    out["pose_diff_rms_mm"] = 1e3 * float(np.sqrt(np.mean(dx**2 + dy**2)))
    out["heading_diff_rms_deg"] = math.degrees(float(np.sqrt(np.mean(dth**2))))
    return out, cmd, rp, sp


MOVE_KEYS = ["track_peak_mm", "track_rms_mm", "overshoot_mm", "heading_dev_deg", "t_2cm",
             "peak_speed", "acc_ratio", "dec_ratio", "final_err_mm", "peak_current_a", "ff_clamp_pct"]


def summarize_moves(ms, dir_bins=(0, 45, 90, 135, 180, 225, 270, 315)):
    """Median per move metric by robot-frame direction bin (45 deg bins)."""
    rows = {}
    for m in ms:
        if "dir_deg" not in m:
            continue
        b = min(dir_bins, key=lambda c: abs(((m["dir_deg"] - c + 180) % 360) - 180))
        rows.setdefault(b, []).append(m)
    return {b: {k: float(np.nanmedian([m.get(k, np.nan) for m in v])) for k in MOVE_KEYS} | {"n": len(v)}
            for b, v in sorted(rows.items())}


def print_report(res):
    print(f"pose estimate rms difference sim - real: {res['pose_diff_rms_mm']:.1f} mm, "
          f"heading {res['heading_diff_rms_deg']:.2f} deg")
    keys = [k for k in res["real"] if k != "moves"]
    for k in keys:
        print(f"  {k:24s} real {res['real'][k]:9.3f}  sim {res['sim'].get(k, float('nan')):9.3f}")
    r, s = summarize_moves(res["real"]["moves"]), summarize_moves(res["sim"]["moves"])
    if r:
        print("moves by robot-frame direction (median real / sim):")
        print("  dir   n  " + "  ".join(f"{k[:13]:>15s}" for k in MOVE_KEYS))
        for b in r:
            cells = [f"{r[b][k]:7.2f}/{s.get(b, {}).get(k, float('nan')):<7.2f}" for k in MOVE_KEYS]
            print(f"  {b:3d} {r[b]['n']:3d}  " + "  ".join(cells))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefix")
    ap.add_argument("--sim", required=True)
    ap.add_argument("--json")
    ap.add_argument("--response", action="store_true", help="also print the frequency response")
    args = ap.parse_args()
    res, cmd, rp, sp = score(args.prefix, args.sim)
    print_report(res)
    if args.response:
        for axis in range(3):
            fr, gr, phr = response(rp, cmd, axis)
            if len(fr) == 0:
                continue
            fs, gs, phs = response(sp, cmd, axis)
            print(f"response axis {axis}: f Hz, gain real/sim, phase real/sim")
            for i in range(len(fr)):
                print(f"  {fr[i]:5.2f}  {gr[i]:5.2f}/{gs[i]:5.2f}  {phr[i]:7.1f}/{phs[i]:7.1f}")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
