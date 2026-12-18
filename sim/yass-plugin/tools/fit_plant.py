"""Fit the simulated plant to real captures with offline replays.

Each evaluation writes a replay config (the base config with the fitted
parameters substituted), replays every training capture with
`examples/replay.rs` in parallel, scores them with `compare.py`, and combines:

  objective = mean over runs of min(CAP, (pose rms / POS_SCALE)^2 + (heading rms / HDG_SCALE)^2)
              + (move metric mismatch)^2      (per experiment / direction / accel group, see score_runs.py)

Nelder-Mead runs in parameters normalized to their bounds (clipped). Every
evaluation is appended to LOG (one line, the objective and its parts), and the
best config so far is written to OUT. Held-out captures are scored with the
best config at the end.

    python3 fit_plant.py --base base.yaml --caps DIR --train star1_amax15 game1_amax15 ... \\
        --holdout star2_amax15 ... --param plant.traction_mu=0.3:0:1.5 ... --out best.yaml --log fit.log

`--param path=x0:lo:hi` names a config key by its dotted path (list items as
`plant.wheel_torque_scale.3`). DIR holds the `bag_to_replay.py` outputs.
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from compare import score  # noqa: E402
from score_runs import SCALES, direction_class, experiment, series_rms  # noqa: E402

REPLAY = os.path.join(HERE, "..", "target", "release", "examples", "replay")
POS_SCALE_MM = 20.0
HDG_SCALE_DEG = 3.0
RUN_TERM_CAP = 9.0


def set_path(cfg: dict, path: str, value: float):
    keys = path.split(".")
    obj = cfg
    for k in keys[:-1]:
        obj = obj[int(k)] if isinstance(obj, list) else obj.setdefault(k, {})
    last = keys[-1]
    if isinstance(obj, list):
        obj[int(last)] = value
    else:
        obj[last] = value


def run_one(job):
    caps, name, config_path, out_dir, seed = job
    prefix = os.path.join(caps, name)
    out = os.path.join(out_dir, f"{name}.{seed}.sim.csv")
    init = open(prefix + ".init").read().strip()
    subprocess.run([REPLAY, "--config", config_path, "--commands", prefix + ".cmd.csv", "--init", init, "--out", out,
                    "--seed", str(seed)], check=True, capture_output=True)
    res, cmd, rp, sp = score(prefix, out)
    t_from = cmd["t"][np.argmax(cmd["mode"] != 0)] + 2.0
    ser = series_rms(rp, sp, t_from)
    groups = {}
    for who in ("real", "sim"):
        for m in res[who]["moves"]:
            if "dir_deg" not in m or m["dist"] < 0.1:
                continue
            key = (experiment(prefix), direction_class(m["dir_deg"]), round(float(m["amax"]), 2))
            groups.setdefault(key, {"real": [], "sim": []})[who].append(m)
    return name, ser, groups


def evaluate(pool, caps, names, cfg, seeds=(0,)):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "config.yaml")
        with open(path, "w") as f:
            yaml.safe_dump(cfg, f)
        results = list(pool.map(run_one, [(caps, n, path, d, sd) for n in names for sd in seeds]))
    groups, per_run = {}, {}
    for (name, ser, g), sd in zip(results, [sd for _ in names for sd in seeds]):
        per_run[f"{name}#{sd}" if len(seeds) > 1 else name] = ser
        for k, v in g.items():
            gg = groups.setdefault(k, {"real": [], "sim": []})
            gg["real"] += v["real"]
            gg["sim"] += v["sim"]
    # capped, so one run that diverges (chaotic once traction is lost) cannot dominate
    run_terms = [min(RUN_TERM_CAP, (s["pos_rms_mm"] / POS_SCALE_MM) ** 2 + (s["hdg_rms_deg"] / HDG_SCALE_DEG) ** 2)
                 for s in per_run.values()]
    errs = []
    for g in groups.values():
        for k, sc in SCALES.items():
            a = np.nanmedian([m.get(k, np.nan) for m in g["real"]]) if g["real"] else np.nan
            b = np.nanmedian([m.get(k, np.nan) for m in g["sim"]]) if g["sim"] else np.nan
            if np.isfinite(a) and np.isfinite(b):
                errs.append(((a - b) / sc) ** 2)
    mismatch = math.sqrt(np.mean(errs)) if errs else 0.0
    obj = float(np.mean(run_terms)) + mismatch**2
    return obj, {
        "pos_mm": float(np.mean([s["pos_rms_mm"] for s in per_run.values()])),
        "hdg_deg": float(np.mean([s["hdg_rms_deg"] for s in per_run.values()])),
        "trk_diff_mm": float(np.mean([s["track_err_diff_rms_mm"] for s in per_run.values()])),
        "move_mismatch": mismatch,
    }, per_run


def nelder_mead(f, x0, step, max_evals, tol=1e-3):
    n = len(x0)
    pts = [np.array(x0, float)]
    for i in range(n):
        p = np.array(x0, float)
        p[i] += step
        pts.append(p)
    vals = [f(p) for p in pts]
    evals = len(pts)
    while evals < max_evals:
        order = np.argsort(vals)
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        if abs(vals[-1] - vals[0]) < tol * max(1.0, abs(vals[0])):
            break
        c = np.mean(pts[:-1], axis=0)
        xr = c + (c - pts[-1])
        fr = f(xr); evals += 1
        if fr < vals[0]:
            xe = c + 2 * (c - pts[-1])
            fe = f(xe); evals += 1
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = c + 0.5 * (pts[-1] - c)
            fc = f(xc); evals += 1
            if fc < vals[-1]:
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, len(pts)):
                    pts[i] = pts[0] + 0.5 * (pts[i] - pts[0])
                    vals[i] = f(pts[i]); evals += 1
    i = int(np.argmin(vals))
    return pts[i], vals[i]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", required=True, help="base replay config (yaml)")
    ap.add_argument("--caps", required=True, help="directory of bag_to_replay.py outputs")
    ap.add_argument("--train", nargs="+", required=True)
    ap.add_argument("--holdout", nargs="*", default=[])
    ap.add_argument("--param", action="append", default=[], help="path=x0:lo:hi")
    ap.add_argument("--max-evals", type=int, default=150)
    ap.add_argument("--step", type=float, default=0.15, help="initial simplex step, fraction of each range")
    ap.add_argument("--seeds", type=int, default=1, help="noise seeds per capture (averages the noise)")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", required=True)
    ap.add_argument("--log", required=True)
    args = ap.parse_args()

    base = yaml.safe_load(open(args.base))
    specs = []
    for p in args.param:
        path, rng = p.split("=")
        x0, lo, hi = (float(v) for v in rng.split(":"))
        specs.append((path, x0, lo, hi))

    def config_for(u):
        cfg = yaml.safe_load(yaml.safe_dump(base))
        vals = {}
        for (path, _, lo, hi), ui in zip(specs, u):
            v = lo + float(np.clip(ui, 0.0, 1.0)) * (hi - lo)
            set_path(cfg, path, v)
            vals[path] = v
        return cfg, vals

    log = open(args.log, "a")
    best = {"obj": math.inf}
    n_eval = [0]
    t_start = time.time()

    with ProcessPoolExecutor(args.workers) as pool:
        def f(u):
            cfg, vals = config_for(u)
            obj, parts, _ = evaluate(pool, args.caps, args.train, cfg, range(args.seeds))
            n_eval[0] += 1
            mark = ""
            if obj < best["obj"]:
                best.update(obj=obj, cfg=cfg, vals=vals, parts=parts)
                with open(args.out, "w") as fo:
                    yaml.safe_dump(cfg, fo, sort_keys=False)
                mark = " *best"
            line = (f"{n_eval[0]:4d} {time.time() - t_start:6.0f}s obj {obj:7.3f}  pos {parts['pos_mm']:6.1f}mm "
                    f"hdg {parts['hdg_deg']:5.2f}deg trkdiff {parts['trk_diff_mm']:5.1f}mm "
                    f"moves {parts['move_mismatch']:5.2f} | "
                    + " ".join(f"{k.split('.', 1)[-1]}={v:.4g}" for k, v in vals.items()) + mark)
            print(line, flush=True)
            log.write(line + "\n")
            log.flush()
            return obj

        u0 = [(x0 - lo) / (hi - lo) for _, x0, lo, hi in specs]
        if specs:
            nelder_mead(f, u0, args.step, args.max_evals)
        else:
            f([])

        summary = ["best: obj %.3f " % best["obj"] + " ".join(f"{k}={v:.4g}" for k, v in best["vals"].items())]
        if args.holdout:
            for label, cfg in (("start", config_for(u0)[0]), ("best", best["cfg"])):
                obj, parts, per_run = evaluate(pool, args.caps, args.holdout, cfg, range(args.seeds))
                summary.append(f"holdout {label}: obj {obj:.3f} pos {parts['pos_mm']:.1f}mm hdg {parts['hdg_deg']:.2f}deg "
                               f"moves {parts['move_mismatch']:.2f}")
        for s in summary:
            print(s, flush=True)
            log.write(s + "\n")
    log.close()


if __name__ == "__main__":
    main()
