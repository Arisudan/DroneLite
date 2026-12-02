#!/usr/bin/env python3
"""Did the flight reach HOLDING, did VO aid reach the FC, and how did height/velocity/range behave?
Reads a hold CSV (docs/status_logs/hold_live/*_hold.csv). Read-only; no radio, no drone.
usage: hold_report.py [file.csv ...]     (no argument: the newest one)"""
import csv, glob, math, os, statistics, sys

HOLD_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "status_logs", "hold_live")


def _num(v):
    try: return float(v)
    except (TypeError, ValueError): return None


def _flag(us):
    n = _num(us)
    return n is not None and n > 1900


def report(rows):
    """rows: dicts of one hold CSV -> dict of counts; only armed rows count."""
    armed = [r for r in rows if _num(r.get("sent_arm")) == 1 or str(r.get("sent_arm")).lower() == "true"]
    phases = []
    for r in armed:
        if r.get("phase") and (not phases or phases[-1] != r["phase"]): phases.append(r["phase"])
    out = dict(armed_rows=len(armed), phases=phases, reached_holding="holding" in phases)
    for name, sel in (("all_armed", armed), ("holding", [r for r in armed if r.get("phase") == "holding"])):
        out[name] = dict(rows=len(sel), sent=sum(_flag(r.get("sent_aid_valid_us")) for r in sel), at_fc=sum(_flag(r.get("fc_aid_valid_us")) for r in sel))
    return out


def verdict(r):
    if not r["armed_rows"]: return "no armed rows: this is not a flight"
    if not r["reached_holding"]: return "never reached HOLDING (phases: %s); aid at the FC in %d of %d armed rows" % (" > ".join(r["phases"]), r["all_armed"]["at_fc"], r["armed_rows"])
    h = r["holding"]
    if not h["sent"]: return "HOLDING reached, but the GCS never sent a valid aid (check vo_state / vo_msg)"
    if not h["at_fc"]: return "HOLDING reached and the aid was sent, but the FC read-back never showed it (check the ELRS switch mode, DIAGNOSTICS channel test)"
    return "HOLDING reached; aid sent in %d and seen at the FC in %d of %d holding rows" % (h["sent"], h["at_fc"], h["rows"])


def _axis_coherence(rows, cmd_key: str, ekf_key: str):
    pairs = []
    for r in rows:
        c, e = _num(r.get(cmd_key)), _num(r.get(ekf_key))
        if c is not None and e is not None and abs(c) >= 0.03:
            pairs.append((c, e))
    if not pairs:
        return None
    mc = sum(c for c, _ in pairs) / len(pairs)
    me = sum(e for _, e in pairs) / len(pairs)
    same_sign = sum(1 for c, e in pairs if c * e > 0) / len(pairs) * 100.0
    sum_abs_c = sum(abs(c) for c, _ in pairs)
    ratio = (sum(math.copysign(e, c) if c * e >= 0 else -abs(e) for c, e in pairs) / sum_abs_c) if sum_abs_c > 1e-6 else 0.0
    return dict(n=len(pairs), cmd_mean=mc, ekf_mean=me, ratio=ratio, sign_pct=same_sign)


def critic(rows) -> dict:
    """DataOps-style post-flight critic: height hold, range age/flatline, and velocity reference/response coherence."""
    armed = [r for r in rows if _num(r.get("sent_arm")) == 1 or str(r.get("sent_arm")).lower() == "true"]
    holding = [r for r in armed if r.get("phase") == "holding"]
    rng_h = [v for v in (_num(r.get("range_m")) for r in holding) if v is not None]
    ages = [v for v in (_num(r.get("range_age_s")) for r in armed) if v is not None]
    # Optrange flatline while airborne (identical range + EKF vx/vy across consecutive rows)
    flat_run = flat_max = 0
    prev_sig = None
    for r in armed:
        rm = _num(r.get("range_m"))
        if rm is not None and rm > 0.10:
            sig = (r.get("range_m"), r.get("fc_vfwd_mps"), r.get("fc_vright_mps"))
            flat_run = (flat_run + 1) if sig == prev_sig else 1
            flat_max = max(flat_max, flat_run)
            prev_sig = sig
        else:
            flat_run = 0; prev_sig = None
    return {
        "holding_range": (min(rng_h), statistics.median(rng_h), max(rng_h)) if rng_h else None,
        "range_age": (statistics.median(ages), max(ages)) if ages else None,
        "flatline_max_run": flat_max,
        "vel_fwd": _axis_coherence(armed, "sent_vel_fwd_mps", "fc_vfwd_mps"),
        "vel_right": _axis_coherence(armed, "sent_vel_right_mps", "fc_vright_mps"),
    }


def format_critic(c: dict) -> list[str]:
    lines = []
    if c["holding_range"]:
        lo, med, hi = c["holding_range"]
        lines.append(f"  height (HOLDING range): min {lo:.2f} m, med {med:.2f} m, max {hi:.2f} m")
    if c["range_age"]:
        med_a, max_a = c["range_age"]
        lines.append(f"  range_age_s: med {med_a:.2f} s, max {max_a:.2f} s")
    if c["flatline_max_run"] >= 10:
        lines.append(f"  WARN optrange flatline: {c['flatline_max_run']} identical airborne rows")
    for label, key in (("vel fwd", "vel_fwd"), ("vel right", "vel_right")):
        ax = c[key]
        if ax:
            note = "  [EKF under-reading]" if ax["ratio"] < 0.6 else ""
            lines.append(f"  {label} ({ax['n']} rows): cmd {ax['cmd_mean']:+.3f}, ekf {ax['ekf_mean']:+.3f} m/s, ratio {ax['ratio']:.2f}, sign {ax['sign_pct']:.0f}%{note}")
    return lines


def main(argv):
    files = argv or sorted(glob.glob(os.path.join(HOLD_DIR, "*_hold.csv")))[-1:]
    if not files: print("no hold CSV found"); return 1
    for f in files:
        with open(f, newline="") as fh: rows = list(csv.DictReader(fh))
        r = report(rows)
        print(os.path.basename(f)); print("  " + verdict(r))
        for line in format_critic(critic(rows)):
            print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
