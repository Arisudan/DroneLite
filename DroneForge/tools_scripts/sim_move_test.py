#!/usr/bin/env python3
"""Gazebo test of the scripted moves and of the FC velocity mode, headless, no depth model needed (2026-12-01). SIMULATION ONLY.

Start the light simulation first (gazebo/run_light_sim.sh start), then:
    python3 tools_scripts/sim_move_test.py [--legs 1.0,0 0,0.5] [--speed 0.15] [--steer]
It acts as the GCS (NimbusCore on the simulated radio): arms, takes off to 0.5 m, flies the legs through director.move() and compares the TRUE Gazebo displacement (odometry topic) with the
commanded one. --steer also sends a forward / right speed step through the steering link (EXPLORE) like tools_scripts/steer_test.py. Lands at the end. Never touches a real radio port."""
from __future__ import annotations

import argparse
import dataclasses
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "software", "pc"))
from nimbus_core import settings as S                     # noqa: E402
from nimbus_core.core import NimbusCore                    # noqa: E402

RADIO = os.path.expanduser("~/.config/droneforge/sim_radio")


class Truth:
    """Gazebo's true pose from /droneforge/odometry (ENU, yaw counter-clockwise)."""
    def __init__(self) -> None:
        import rclpy
        from nav_msgs.msg import Odometry
        rclpy.init(); self.node = rclpy.create_node("sim_move_test"); self.pose = None
        self.node.create_subscription(Odometry, "/droneforge/odometry", self._cb, 10); self.rclpy = rclpy

    def _cb(self, m) -> None:
        q = m.pose.pose.orientation; p = m.pose.pose.position
        self.pose = (p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def spin(self) -> None:
        self.rclpy.spin_once(self.node, timeout_sec=0.0)


def body_disp(p0, p1):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]; c, s = math.cos(p0[3]), math.sin(p0[3])
    return dx * c + dy * s, dx * s - dy * c                  # forward, right


def main() -> int:
    ap = argparse.ArgumentParser(); ap.add_argument("--legs", nargs="+", default=["1.0,0", "0,0.5"]); ap.add_argument("--speed", type=float, default=0.15); ap.add_argument("--steer", action="store_true")
    a = ap.parse_args(); legs = [tuple(float(v) for v in s.split(",")) for s in a.legs]
    if not os.path.exists(RADIO): print("no simulated radio at", RADIO, "- start gazebo/run_light_sim.sh first"); return 2
    tr = Truth(); core = NimbusCore(); d = core.director; au = d._au
    st = dataclasses.replace(au.settings, hover_height=0.5, ceiling_m=1.5, thr_hover0=0.66, thr_max=0.85, measured=True, batt_ref_v=13.8, profile="fc")
    print("settings:", d.apply_settings(st, persist=False).message); core.connect(RADIO)
    def wait(cond, timeout, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            core.tick(); tr.spin(); time.sleep(0.01)
            if cond(): return True
        print("TIMEOUT waiting for", what, "| phase", d.state().phase, "|", d.state().message); return False
    def run(sec):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end: core.tick(); tr.spin(); time.sleep(0.01)
    ok = False
    try:
        if not wait(lambda: d.preflight_input().get("range_m") is not None and (d.preflight_input().get("link_lq") or 0) > 0 and tr.pose is not None, 60, "telemetry + truth pose"): return 1
        run(6); r = d.arm(); print("arm:", r.message)
        if not wait(lambda: d.state().phase == "armed", 40, "armed"): return 1
        r = d.takeoff(0.5); print("takeoff:", r.message)
        if not wait(lambda: d.state().phase == "holding", 120, "holding"): return 1
        run(8); p0 = tr.pose; print("hover at true height %.2f m" % p0[2])
        r = d.move(legs, a.speed); print("move:", r.message)
        if not r.ok: return 1
        t0 = time.monotonic(); last = 0.0
        while au.move is not None and time.monotonic() - t0 < 120:
            core.tick(); tr.spin(); time.sleep(0.01)
            if time.monotonic() - last > 2.0: last = time.monotonic(); print("   ", au.move_status()["text"], "| true", tuple(round(v, 2) for v in body_disp(p0, tr.pose)))
        print("move result:", au.move_text, "| took %.1f s" % (time.monotonic() - t0)); run(6)
        f, rt = body_disp(p0, tr.pose); wf, wr = sum(l[0] for l in legs), sum(l[1] for l in legs)
        print("TRUE displacement: forward %+.2f m, right %+.2f m   (commanded %+.2f / %+.2f)   height now %.2f m" % (f, rt, wf, wr, tr.pose[2]))
        ok = abs(f - wf) < 0.35 and abs(rt - wr) < 0.35
        if a.steer:
            from nimbus_core.steering import SteerLink
            import json
            print("steer:", d.explore(True).message)
            p1 = tr.pose
            for vf, vr, name in ((0.15, 0.0, "forward"), (0.0, 0.15, "right")):
                t_end = time.monotonic() + 4.0; n = 0
                while time.monotonic() < t_end:
                    core.tick(); tr.spin(); time.sleep(0.01); n += 1
                    if n % 5 == 0: au.steer.feed(json.dumps({"vf": vf, "vr": vr}).encode())
                run(5); f, rt = body_disp(p1, tr.pose); print("  steer %-8s 0.15 m/s for 4 s: moved forward %+.2f, right %+.2f m" % (name, f, rt)); p1 = tr.pose
            d.explore(False)
    finally:
        try: print("land:", d.land().message); wait(lambda: d.state().phase in ("landed", "ready", "idle"), 60, "landed")
        except Exception as e: print("land failed:", e)
        core.disconnect()
    print("RESULT:", "PASS" if ok else "CHECK THE NUMBERS ABOVE"); return 0 if ok else 3


if __name__ == "__main__":
    raise SystemExit(main())
