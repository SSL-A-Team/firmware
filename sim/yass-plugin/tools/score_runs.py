"""Score many simulated runs against the real captures and summarize.

For each capture PREFIX (from `bag_to_replay.py`) and its simulated telemetry
(live `live_replay.py` or offline `examples/replay.rs` output, PREFIX + SUFFIX),
reports the rms difference sim - real over the run of the pose estimate,
heading and body speed, and of the tracking error (estimate - firmware
trajectory), then the per-move metrics of `compare.py` (median real / sim)
grouped by experiment, robot-frame direction and acceleration limit.

    python3 score_runs.py --sim-dir /tmp/live /tmp/caps/star1_amax15 /tmp/caps/game1_amax15 ...
    python3 score_runs.py --suffix .live.csv --json summary.json PREFIX...
"""

from __future__ import annotations

import argparse
import json
import math
import os

import numpy as np

from compare import periodic, score, wrap

MOVE_KEYS = ["track_peak_mm", "track_rms_mm", "overshoot_mm", "heading_dev_deg", "t_2cm", "peak_speed",
             "peak_current_a", "final_err_mm"]
# scale of each metric for the overall mismatch (one unit = this much)
SCALES = {"track_peak_mm": 10.0, "heading_dev_deg": 2.0, "overshoot_mm": 3.0, "t_2cm": 0.1, "peak_current_a": 0.5}


def direction_class(d: float) -> str:
    d %= 180
    if d < 22.5 or d >= 157.5:
        return "fwd"
    return "side" if 67.5 <= d < 112.5 else "diag"


def experiment(prefix: str) -> str:
    n = os.path.basename(prefix)
    for e in ("star", "game", "sweep", "spin", "hold"):
        if n.startswith(e):
            return e
    return "straight" if n.startswith("straight") else n


def series_rms(rp, sp, t_from):
    """rms sim - real of the 100 Hz series on the real time base."""
    keep = rp["t"] >= t_from
    t = rp["t"][keep]
    r = {k: v[keep] for k, v in rp.items()}
    s = {k: np.interp(t, sp["t"], sp[k]) for k in ("pos_est_0", "pos_est_1", "traj_pos_0", "traj_pos_1",
                                                   "vel_est_0", "vel_est_1")}
    s["pos_est_2"] = wrap(np.interp(t, sp["t"], np.unwrap(sp["pos_est_2"])))
    s["traj_pos_2"] = wrap(np.interp(t, sp["t"], np.unwrap(sp["traj_pos_2"])))
    pos = np.hypot(s["pos_est_0"] - r["pos_est_0"], s["pos_est_1"] - r["pos_est_1"])
    hdg = wrap(s["pos_est_2"] - r["pos_est_2"])
    spd = np.hypot(s["vel_est_0"], s["vel_est_1"]) - np.hypot(r["vel_est_0"], r["vel_est_1"])
    trk_r = np.column_stack([r["pos_est_0"] - r["traj_pos_0"], r["pos_est_1"] - r["traj_pos_1"]])
    trk_s = np.column_stack([s["pos_est_0"] - s["traj_pos_0"], s["pos_est_1"] - s["traj_pos_1"]])
    rms = lambda x: float(np.sqrt(np.mean(np.square(x))))
    return {
        "pos_rms_mm": 1e3 * rms(pos),
        "hdg_rms_deg": math.degrees(rms(hdg)),
        "speed_rms_mms": 1e3 * rms(spd),
        "track_err_rms_real_mm": 1e3 * rms(np.linalg.norm(trk_r, axis=1)),
        "track_err_rms_sim_mm": 1e3 * rms(np.linalg.norm(trk_s, axis=1)),
        "track_err_diff_rms_mm": 1e3 * rms(np.linalg.norm(trk_s - trk_r, axis=1)),
        "hdg_track_rms_real_deg": math.degrees(rms(wrap(r["pos_est_2"] - r["traj_pos_2"]))),
        "hdg_track_rms_sim_deg": math.degrees(rms(wrap(s["pos_est_2"] - s["traj_pos_2"]))),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefixes", nargs="+")
    ap.add_argument("--suffix", default=".live.csv")
    ap.add_argument("--sim-dir", help="directory of the simulated runs (default: next to PREFIX)")
    ap.add_argument("--json")
    args = ap.parse_args()

    runs, groups = {}, {}
    for p in args.prefixes:
        sim = os.path.join(args.sim_dir, os.path.basename(p)) + args.suffix if args.sim_dir else p + args.suffix
        if not os.path.exists(sim):
            print(f"skip {p}: no {sim}")
            continue
        res, cmd, rp, sp = score(p, sim)
        t_from = cmd["t"][np.argmax(cmd["mode"] != 0)] + 2.0
        res["series"] = series_rms(rp, sp, t_from)
        runs[os.path.basename(p)] = res
        for who in ("real", "sim"):
            for m in res[who]["moves"]:
                if "dir_deg" not in m or m["dist"] < 0.1:
                    continue
                key = (experiment(p), direction_class(m["dir_deg"]), round(float(m["amax"]), 2))
                groups.setdefault(key, {"real": [], "sim": []})[who].append(m)

    print("whole-run rms, sim - real (from 2 s after the first command):")
    cols = ["pos_rms_mm", "hdg_rms_deg", "speed_rms_mms", "track_err_rms_real_mm", "track_err_rms_sim_mm",
            "track_err_diff_rms_mm", "hdg_track_rms_real_deg", "hdg_track_rms_sim_deg"]
    hdr = ["pos mm", "hdg deg", "spd mm/s", "trk real", "trk sim", "trk diff", "hdgtrk real", "hdgtrk sim"]
    print(f"  {'run':24s}" + "".join(f"{h:>12s}" for h in hdr))
    for n, r in runs.items():
        print(f"  {n:24s}" + "".join(f"{r['series'][c]:12.2f}" for c in cols) + f"   (sim shifted {r['sim_time_shift_ms']:+.0f} ms)")

    print("per move, median real / sim:")
    print(f"  {'group':22s}{'n':>4s}  " + "".join(f"{k[:13]:>15s}" for k in MOVE_KEYS))
    errs = []
    for key in sorted(groups):
        r, s = groups[key]["real"], groups[key]["sim"]
        cells = []
        for k in MOVE_KEYS:
            a = float(np.nanmedian([m.get(k, np.nan) for m in r])) if r else np.nan
            b = float(np.nanmedian([m.get(k, np.nan) for m in s])) if s else np.nan
            cells.append(f"{a:7.1f}/{b:<7.1f}")
            if k in SCALES and np.isfinite(a) and np.isfinite(b):
                errs.append(((a - b) / SCALES[k]) ** 2)
        label = f"{key[0]} {key[1]} {key[2]:g}"
        print(f"  {label:22s}{len(r):4d}  " + "".join(cells))
    print(f"move metric mismatch (rms of scaled differences): {math.sqrt(np.mean(errs)) if errs else float('nan'):.2f}")

    if args.json:
        with open(args.json, "w") as f:
            json.dump({"runs": runs, "groups": {" ".join(map(str, k)): v for k, v in groups.items()}}, f, indent=1)


if __name__ == "__main__":
    main()
