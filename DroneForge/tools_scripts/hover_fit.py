#!/usr/bin/env python3
"""BFL Hover-Throttle Fitter (modeled on NimbusOS 2.10.0-beta HoverCalibration).
Reads one or more Betaflight .BFL logs and fits the steady-hover throttle (thr_hover0) + per-motor balance.
Read-only by default; pass --apply to update thr_hover0 in config/flight_settings.json.

usage: hover_fit.py [LOG1.BFL ...] [--apply]"""
from __future__ import annotations

import glob
import json
import os
import statistics
import sys
from typing import Optional

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
PC = os.path.join(ROOT, "software", "pc")
CFG_PATH = os.path.join(ROOT, "config", "flight_settings.json")
LOG_ROOT = os.path.join(ROOT, "docs", "fc_logs")
sys.path.insert(0, PC)

from nimbus_gcs import bfl  # noqa: E402


def fit_bfl(path: str) -> Optional[dict]:
    """Decode one .BFL log and return steady-hover throttle statistics, or None if not airborne."""
    lg = bfl.Log(path)
    lg.decode()
    if not lg.rows or "surfaceRaw" not in lg.ix:
        return None
    t = [x / 1e6 for x in lg.column("time")]
    mot = list(zip(*[lg.column(f"motor[{i}]") for i in range(4)]))
    lo, hi = lg.motor_output
    span = max(hi - lo, 1)
    frac = [[(m - lo) / span for m in row] for row in mot]
    mean_m = [sum(row) / 4.0 for row in frac]
    armed = next((k for k, m in enumerate(mean_m) if m > 0.05), None)
    if armed is None:
        return None
    rg = lg.column("surfaceRaw")
    gnd = sorted(rg[:max(5, armed)])[len(rg[:max(5, armed)]) // 2]
    up = next((k for k in range(armed, len(rg)) if rg[k] >= gnd + 5), None)
    if up is None:
        return None

    # Steady-hover filter: airborne (>= 15 cm above floor), excluding last 0.8 s, |vz| <= 0.15 m/s
    t_end = t[-1] - 0.8
    win = max(1, int(0.25 / max(1e-4, (t[-1] - t[0]) / max(1, len(t)))))
    hover_vals = []
    m_cols = [[], [], [], []]
    for k in range(up + win, len(t) - win):
        if t[k] > t_end:
            break
        if rg[k] < gnd + 15:
            continue
        dt = t[k + win] - t[k - win]
        if dt <= 0:
            continue
        vz = ((rg[k + win] - rg[k - win]) * 0.01) / dt
        if abs(vz) <= 0.15 and 0.35 <= mean_m[k] <= 0.92:
            hover_vals.append(mean_m[k])
            for i in range(4):
                m_cols[i].append(frac[k][i])
    if len(hover_vals) < 20:
        return None
    hover_vals.sort()
    n = len(hover_vals)
    motors = [sum(c) / len(c) for c in m_cols]
    vbat = None
    if "vbatLatest" in lg.ix:
        vb = [v / 100.0 for v in lg.column("vbatLatest") if v > 0]
        if vb:
            vbat = sum(vb) / len(vb)
    return {
        "file": os.path.basename(path),
        "samples": n,
        "thr_median": statistics.median(hover_vals),
        "thr_p10": hover_vals[int(0.10 * (n - 1))],
        "thr_p90": hover_vals[int(0.90 * (n - 1))],
        "motors": motors,
        "spread": max(motors) - min(motors),
        "vbat_mean": vbat,
    }


def main(argv: list[str]) -> int:
    apply_cfg = "--apply" in argv
    files = [a for a in argv if not a.startswith("-")]
    if not files:
        files = sorted(glob.glob(os.path.join(LOG_ROOT, "*", "*.BFL")))[-1:]
    if not files:
        print("No .BFL files found.")
        return 1
    try:
        cfg = json.load(open(CFG_PATH))
        cur = float(cfg.get("thr_hover0", 0.66))
    except OSError:
        cfg, cur = {}, None

    all_meds = []
    for p in files:
        res = fit_bfl(p)
        if res is None:
            print(f"{os.path.basename(p)}: no steady-hover samples")
            continue
        all_meds.append(res["thr_median"])
        vb = f"  vbat {res['vbat_mean']:.2f} V" if res["vbat_mean"] is not None else ""
        mot_s = "  ".join(f"{x:.2f}" for x in res["motors"])
        print(f"{res['file']}: fitted thr_hover0 = {res['thr_median']:.4f} (p10..p90 {res['thr_p10']:.3f}..{res['thr_p90']:.3f}, n={res['samples']}){vb}")
        print(f"  motors M1..M4: {mot_s}  (spread {res['spread']:.2f})")

    if all_meds:
        rec = round(statistics.median(all_meds), 4)
        if cur is not None:
            print(f"\nConfigured thr_hover0: {cur:.4f}  ->  Fitted median: {rec:.4f} (delta {rec - cur:+.4f})")
        if apply_cfg:
            cfg["thr_hover0"] = rec
            with open(CFG_PATH, "w") as f:
                json.dump(cfg, f, indent=2)
            print(f"Updated {CFG_PATH} thr_hover0 = {rec:.4f}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
