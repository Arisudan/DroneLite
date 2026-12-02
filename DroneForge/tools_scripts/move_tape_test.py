#!/usr/bin/env python3
"""MOVE tape test (2026-12-02). READ-ONLY: it never arms, never sends a command, never touches the FC or the radio.
You fly with the GCS as usual; this script walks you through each flight with Enter prompts, reads the GCS hold log that is being written live,
and asks you for the tape measurement. It then compares, per flight: what you asked, what the GCS commanded, what the FC's EKF measured, the raw optical
flow, and what the tape says (the truth). Run it on the laptop that runs the GCS (the hold CSV is on that laptop), from the DroneForge folder:
    python3 tools_scripts/move_tape_test.py                      # plan: 0.5 fwd, 0.5 right, 1.0 fwd (one MOVE per flight)
    python3 tools_scripts/move_tape_test.py --plan "0.5,0;0,0.5"  # forward,right metres per flight, flights separated by ;
Before each flight: a mark (tape cross / chalk) on the floor under the drone's centre at take-off, nose pointing at a fixed spot, GCS connected.
Results are written to docs/flights/<date>_move_tape_test.csv + .txt; then run tools_scripts/push_logs.sh so they can be read on the other laptop."""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
HOLD_DIR = os.path.join(ROOT, "docs", "status_logs", "hold_live")
OUT_DIR = os.path.join(ROOT, "docs", "flights")
COAST_S = 4.0                       # after "move finished" the drone still glides a little: integrate this long
FLUSH_WAIT_S = 90.0                 # the hold CSV is flushed in batches (about every 2 s); wait at most this long for the events to appear


def num(x) -> float:
    try: return float(x)
    except (TypeError, ValueError): return float("nan")


def newest_csv(d: str = HOLD_DIR):
    files = sorted(glob.glob(os.path.join(d, "*_hold.csv")), key=os.path.getmtime)
    return files[-1] if files else None


def read_rows(path: str) -> list[dict]:
    try:
        with open(path, newline="") as f: return list(csv.DictReader(f))
    except (OSError, csv.Error): return []


def integrate(rows: list[dict], key: str) -> float:
    """Trapezoid integral of a velocity column (m/s) over the rows; NaN samples count as 0, gaps over 1.5 s are not bridged."""
    total = 0.0
    for a, b in zip(rows, rows[1:]):
        dt = num(b["t_s"]) - num(a["t_s"])
        if not (0.0 < dt < 1.5): continue
        va, vb = num(a.get(key)), num(b.get(key))
        va = 0.0 if math.isnan(va) else va; vb = 0.0 if math.isnan(vb) else vb
        total += 0.5 * (va + vb) * dt
    return total


def find_window(rows: list[dict], first_idx: int):
    """(start_idx, end_idx, aborted) of the first MOVE that starts at or after first_idx, or None while it has not appeared / not finished yet."""
    s = next((i for i in range(first_idx, len(rows)) if "move started" in rows[i].get("events", "")), None)
    if s is None: return None
    for i in range(s + 1, len(rows)):
        ev = rows[i].get("events", "")
        if "move finished" in ev or "move stopped" in ev or "SAFE pressed" in ev:
            return s, i, ("move finished" not in ev)
    return None


def analyze(rows: list[dict], s: int, e: int, aborted: bool) -> dict:
    t_end = num(rows[e]["t_s"]) + COAST_S
    seg = [r for r in rows[s:] if num(r["t_s"]) <= t_end]
    rg = [num(r["range_m"]) for r in seg if not math.isnan(num(r["range_m"]))]
    pre = [num(r["range_m"]) for r in rows[max(0, s - 20):s] if not math.isnan(num(r["range_m"]))]
    q = [num(r["flow_q"]) for r in seg if not math.isnan(num(r["flow_q"]))]
    tilt = [max(abs(num(r["roll_deg"])), abs(num(r["pitch_deg"]))) for r in seg if not math.isnan(num(r["roll_deg"]))]
    return {"cmd_f": integrate(seg, "sent_vel_fwd_mps"), "cmd_r": integrate(seg, "sent_vel_right_mps"),
            "ekf_f": integrate(seg, "fc_vfwd_mps"), "ekf_r": integrate(seg, "fc_vright_mps"),
            "flow_f": integrate(seg, "flow_fwd_mps"), "flow_r": integrate(seg, "flow_right_mps"),
            "range_before": sum(pre) / len(pre) if pre else float("nan"), "range_min": min(rg) if rg else float("nan"), "range_end": rg[-1] if rg else float("nan"),
            "tilt_max_deg": max(tilt) if tilt else float("nan"), "flow_q_mean": sum(q) / len(q) if q else float("nan"),
            "duration_s": num(rows[e]["t_s"]) - num(rows[s]["t_s"]), "aborted": aborted}


def ask_float(prompt: str, skip_ok: bool = True) -> float:
    while True:
        s = input(prompt).strip().replace(",", ".")
        if not s and skip_ok: return float("nan")
        try: return float(s)
        except ValueError: print("  a number in metres please (or just Enter to skip)")


def ask_text(prompt: str) -> str:
    return input(prompt).strip()


def parse_plan(text: str) -> list[tuple[float, float]]:
    out = []
    for part in text.split(";"):
        a, b = part.split(",")
        out.append((float(a), float(b)))
    return out


def fmt(x: float) -> str:
    return "  n/a" if (x is None or math.isnan(x)) else f"{x:+.2f}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--plan", default="0.5,0;0,0.5;1.0,0", help='"forward,right;forward,right;..." metres, one MOVE per flight')
    ap.add_argument("--dir", default=HOLD_DIR, help="folder of the live GCS hold CSVs")
    a = ap.parse_args()
    plan = parse_plan(a.plan)
    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = time.strftime("%Y-%m-%d_%H%M%S")
    print("MOVE TAPE TEST. This script is read-only: it never arms and never sends anything. YOU arm and fly in the GCS.\n")
    print(f"Plan: {len(plan)} flights, one MOVE each: " + ", ".join(f"{f:+.2f} fwd / {r:+.2f} right" for f, r in plan))
    pack = ask_text("Battery pack label / how many flights it has flown (Enter to skip) > ")
    results = []
    for n, (want_f, want_r) in enumerate(plan, 1):
        print(f"\n===== FLIGHT {n}/{len(plan)}: MOVE {want_f:+.2f} m forward, {want_r:+.2f} m right =====")
        v0 = ask_float("Pack voltage at rest before this flight (V, Enter to skip) > ")
        path = newest_csv(a.dir)
        if not path: print(f"no hold CSV in {a.dir}: start the GCS and connect first, then rerun."); return 1
        age = time.time() - os.path.getmtime(path)
        print(f"hold log: {os.path.basename(path)} (updated {age:.0f} s ago)" + ("   <-- NOT updating: is the GCS connected? (the file is written while it runs)" if age > 15 else ""))
        print("1) Mark the floor under the drone's centre. Nose to a fixed spot. In the GCS: connect, then arm and take off to the hold height.")
        print("   THIS ARMS THE DRONE (you do it in the GCS): the motors will spin. Props are on. Clear the area.")
        input("   Press Enter when the drone is hovering steady at the hold height > ")
        first_idx = len(read_rows(path))
        print(f"2) In the GCS MOVE card enter forward {want_f:g} m, right {want_r:g} m, speed 0.1, then press RUN MOVE.")
        input("   Press Enter right AFTER you pressed RUN MOVE > ")
        input("   Wait for the GCS to say the move finished and the drone hovers still, then press Enter > ")
        print(f"3) Let it hover about {COAST_S:.0f} s, then LAND it in the GCS (do not move it by hand). Wait for the motors to stop.")
        win = None; t0 = time.time()
        while time.time() - t0 < FLUSH_WAIT_S:
            rows = read_rows(path); win = find_window(rows, first_idx)
            if win: break
            time.sleep(1.0)
        if not win:
            print("   could not find the MOVE in the hold log (the GCS may have closed, or the move never started). Skipping the log numbers for this flight.")
            res = {"cmd_f": float("nan")}
        else:
            res = analyze(rows, *win)
        input("   When the drone has landed and the motors are off, press Enter > ")
        print("4) Tape: measure from your floor mark to the spot under the drone's centre now.")
        tf = ask_float("   Forward distance (m, + forward of the mark, - behind it; Enter to skip) > ")
        tr = ask_float("   Right distance (m, + to the right of the mark, - left of it; Enter to skip) > ")
        v1 = ask_float("   Pack voltage at rest now (V, Enter to skip) > ")
        note = ask_text("   Anything odd? (drift, wobble, SAFE pressed, height loss...) > ")
        res.update({"flight": n, "want_f": want_f, "want_r": want_r, "tape_f": tf, "tape_r": tr, "v_before": v0, "v_after": v1, "pack": pack, "note": note, "csv": os.path.basename(path)})
        results.append(res)
        if win:
            print(f"   GCS commanded fwd {fmt(res['cmd_f'])} right {fmt(res['cmd_r'])} | EKF fwd {fmt(res['ekf_f'])} right {fmt(res['ekf_r'])} | raw flow fwd {fmt(res['flow_f'])} right {fmt(res['flow_r'])} | tape fwd {fmt(tf)} right {fmt(tr)}")
            if res["aborted"]: print("   NOTE: the move was stopped before it finished (SAFE / stop).")
            if not math.isnan(res["range_before"]) and res["range_end"] < 0.7 * res["range_before"]:
                print(f"   WARNING: height fell from {res['range_before']:.2f} m to {res['range_end']:.2f} m during the move: distance numbers of this flight are not trustworthy (check the pack).")
        if n < len(plan): input("Swap or check the pack if needed, then press Enter to start the next flight > ")
    cols = ["flight", "want_f", "want_r", "cmd_f", "cmd_r", "ekf_f", "ekf_r", "flow_f", "flow_r", "tape_f", "tape_r", "range_before", "range_min", "range_end", "tilt_max_deg", "flow_q_mean", "duration_s", "aborted", "v_before", "v_after", "pack", "note", "csv"]
    base = os.path.join(OUT_DIR, f"{stamp}_move_tape_test")
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore"); w.writeheader()
        for r in results: w.writerow({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
    lines = ["flight  asked(f,r)    GCS cmd(f,r)   EKF(f,r)       flow(f,r)      TAPE(f,r)      tape/asked(f,r)"]
    for r in results:
        ratio = lambda t, w_: ("n/a" if (math.isnan(t) or abs(w_) < 1e-6) else f"{t / w_:.2f}")
        lines.append(f"{r['flight']:>3}   {r['want_f']:+.2f},{r['want_r']:+.2f}   {fmt(r.get('cmd_f', float('nan')))},{fmt(r.get('cmd_r', float('nan')))}   {fmt(r.get('ekf_f', float('nan')))},{fmt(r.get('ekf_r', float('nan')))}   "
                     f"{fmt(r.get('flow_f', float('nan')))},{fmt(r.get('flow_r', float('nan')))}   {fmt(r['tape_f'])},{fmt(r['tape_r'])}   {ratio(r['tape_f'], r['want_f'])},{ratio(r['tape_r'], r['want_r'])}")
    with open(base + ".txt", "w") as f: f.write("\n".join(lines) + "\n")
    print("\n=== SUMMARY ===\n" + "\n".join(lines))
    print(f"\nwritten: {base}.csv / .txt\nNext: tools_scripts/push_logs.sh (then git pull + pull_logs.sh on the other laptop) and tell me it is done.")
    return 0


if __name__ == "__main__":
    try: raise SystemExit(main())
    except KeyboardInterrupt: print("\nstopped (nothing was sent to the drone)"); raise SystemExit(130)
