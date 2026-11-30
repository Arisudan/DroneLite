#!/usr/bin/env python3
"""Manual speed steps for the EXPLORE velocity mode (firmware v4.9), without the explorer (2026-11-30). THIS ONLY SENDS WISHES TO THE GCS: it never arms; the GCS must be flying
in POS HOLD with EXPLORE switched on (the GCS applies the commands only then, and answers every packet with {"explore": true/false}). SAFE / LAND in the GCS stay in charge.

    python3 tools_scripts/steer_test.py                       # default: forward 0.15 m/s 3 s, stop 3 s, back, stop, right, stop, left, stop
    python3 tools_scripts/steer_test.py --speed 0.20 --step-s 4
    python3 tools_scripts/steer_test.py --plan "f0.15:3,0:3,r0.15:3,0:3"     # f = forward, r = right (negative = back / left), seconds after the colon
Sends 20 packets/s to 127.0.0.1:5766 ({"vf","vr","seq"}, m/s; the GCS caps at 0.25 m/s). Ctrl+C or the end of the plan: it sends zero for 1 s, then {"done": true}.
Compare afterwards with the hold log CSV: the commanded speed is in debug[2], debug[3] (--debug-hold firmware); the real one in debug[0], debug[1]."""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import time

OTHER_SENDERS = r"^\S*python3 \S*(real_explore|house_explore)\.py"       # programs that also send steering to the GCS (the GCS refuses two senders: zero command)


def parse_plan(text: str):
    out = []
    for part in text.split(","):
        part = part.strip()
        if not part: continue
        head, secs = part.rsplit(":", 1)
        vf = vr = 0.0
        if head and head[0] in "fr": 
            v = float(head[1:]); vf, vr = (v, 0.0) if head[0] == "f" else (0.0, v)
        else:
            if float(head) != 0.0: raise ValueError(f"step '{part}': start with f or r, or use 0")
        out.append((vf, vr, float(secs)))
    return out


def default_plan(speed: float, step_s: float):
    pause = step_s
    return [(speed, 0, step_s), (0, 0, pause), (-speed, 0, step_s), (0, 0, pause), (0, speed, step_s), (0, 0, pause), (0, -speed, step_s), (0, 0, pause)]


def run(plan, port: int = 5766, rate_hz: float = 20.0, sleep=time.sleep, clock=time.monotonic, sock=None) -> dict:
    s = sock or socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.01)
    seq = 0; explore_seen = None; dt = 1.0 / rate_hz
    def send(vf, vr, **kw):
        nonlocal seq, explore_seen
        seq += 1; s.sendto(json.dumps({"vf": vf, "vr": vr, "seq": seq, **kw}).encode(), ("127.0.0.1", port))
        try:
            r = json.loads(s.recvfrom(512)[0].decode()); explore_seen = bool(r.get("explore"))
        except (socket.timeout, ValueError, OSError):
            pass
    try:
        for vf, vr, secs in plan:
            print(f"  forward {vf:+.2f} m/s, right {vr:+.2f} m/s for {secs:.1f} s   (GCS EXPLORE: {explore_seen})")
            t_end = clock() + secs
            while clock() < t_end:
                send(vf, vr); sleep(dt)
    except KeyboardInterrupt:
        print("  interrupted")
    finally:
        for _ in range(int(rate_hz)): send(0.0, 0.0); sleep(dt)
        send(0.0, 0.0, done=True, reason="steer_test finished")
    return {"packets": seq, "explore": explore_seen}


def other_senders() -> list:
    """PIDs of explorers that would send steering at the same time (2026-11-30: a forgotten real_explore.py made the first real velocity test meaningless)."""
    try: out = subprocess.run(["pgrep", "-f", OTHER_SENDERS], capture_output=True, text=True, timeout=5).stdout.split()
    except (OSError, subprocess.SubprocessError): return []
    return [p for p in out if p.isdigit() and int(p) != os.getpid()]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--speed", type=float, default=0.15); ap.add_argument("--step-s", type=float, default=3.0)
    ap.add_argument("--plan"); ap.add_argument("--port", type=int, default=5766)
    ap.add_argument("--force", action="store_true", help="start even if an explorer process is running (the GCS then sees two senders and holds still)")
    a = ap.parse_args()
    if not 0.0 < a.speed <= 0.25: print("speed must be 0 < speed <= 0.25 m/s"); return 1
    others = other_senders()
    if others and not a.force:
        print(f"STOP: another program is sending steering (pid {', '.join(others)}: real_explore.py / house_explore.py). Stop it first: ./map.sh stop ; ./sim.sh stop   (or --force)"); return 3
    plan = parse_plan(a.plan) if a.plan else default_plan(a.speed, a.step_s)
    r = run(plan, a.port)
    print(f"sent {r['packets']} packets; GCS said EXPLORE = {r['explore']} (None = no answer: is the GCS running?)")
    return 0 if r["explore"] is not None else 2


if __name__ == "__main__":
    raise SystemExit(main())
