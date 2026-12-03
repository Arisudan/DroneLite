#!/usr/bin/env python3
"""ONE-SCRIPT MOVE FLIGHT TEST (2026-12-02).   *** THIS ARMS THE DRONE: the motors WILL SPIN, props are on. ***
Sequence (you press Enter at each step):
    arm -> take off to 0.5 m -> hover -> [Enter] -> move 0.5 m FORWARD, hover there -> [Enter] -> move 0.5 m RIGHT, hover there -> [Enter] -> land -> done.
Then it asks for the tape numbers (optional) and writes a result file next to the hold log.
Run it INSTEAD of the GCS (only one program can hold the radio port: close the GCS first), on the laptop with the radio dongle:
    cd ~/DroneLite/DroneForge && python3 tools_scripts/move_flight_test.py
Before you start: the FC USB cable is UNPLUGGED (it refuses to start if it sees the FC on USB), a full pack, a mark on the floor under the drone's centre,
nose pointing at a fixed spot, clear space of 2 m around, a hand on the transmitter / ready to press S.
While it runs, at any prompt or wait you can type + Enter:   L = land now      S = SAFE (cuts the motors, the drone drops)
Ctrl+C = by height: above 0.15 m it LANDS, at or below 0.15 m (or still on the ground) it DISARMS at once; Ctrl+C again while landing = SAFE.  A refusal or timeout at any step lands the drone and ends the script."""
from __future__ import annotations

import argparse
import glob
import math
import os
import select
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "software", "pc"))
from nimbus_core.core import NimbusCore          # noqa: E402

HEIGHT_M, LEG_M, SPEED_MPS = 0.5, 0.5, 0.10
HOVER_TOL_M, HOVER_STEADY_S = 0.20, 3.0          # 2026-12-03: the real hover bobs +-0.15 m (log 121106); +-0.07 m never held for 3 s
LOW_M = 0.15                                     # Ctrl+C at or below this height (or not flying yet): disarm at once; above it: land
SETTLE_S = 3.0                                   # hover time after a move before the "at the new spot" prompt
T_ARM_S, T_CLIMB_S, T_MOVE_S, T_LAND_S = 40.0, 30.0, 25.0, 45.0


class Abort(Exception):
    def __init__(self, how: str, why: str = ""): super().__init__(why); self.how, self.why = how, why       # how: "land" | "safe"


class Flight:
    def __init__(self, core: NimbusCore, sleep=time.sleep):
        self.core, self.d, self.sleep = core, core.director, sleep
        self.acc = {"ekf_f": 0.0, "ekf_r": 0.0, "flow_f": 0.0, "flow_r": 0.0}; self._last = time.monotonic(); self.recording = False; self.speed = SPEED_MPS

    # -- one tick of the core (must run all the time while armed: the safety checks and the controller live in it)
    def tick(self) -> None:
        self.core.tick(); now = time.monotonic(); dt = now - self._last; self._last = now
        if self.recording and 0.0 < dt < 0.5:
            L = self.core.hold_log.last; k = L.get("kinematic") or {}; o = L.get("optrange") or {}
            for key, val in (("ekf_f", k.get("vx_mps")), ("ekf_r", k.get("vy_mps")), ("flow_f", o.get("velocity_forward")), ("flow_r", o.get("velocity_right"))):
                if val is not None and not math.isnan(val): self.acc[key] += val * dt
        self.sleep(0.02)

    def _keys(self) -> None:
        r, _, _ = select.select([sys.stdin], [], [], 0)
        if r:
            s = sys.stdin.readline().strip().lower()
            if s == "l": raise Abort("land", "L typed")
            if s == "s": raise Abort("safe", "S typed")

    def wait_until(self, cond, timeout_s: float, what: str) -> None:
        t0 = time.monotonic()
        while not cond():
            self.tick(); self._keys()
            if self.core.safety.disarm_latched: raise Abort("safe", "safety fault latched: " + str(getattr(self.core.safety, "disarm_reason", "")))
            if time.monotonic() - t0 > timeout_s: raise Abort("land", f"timeout waiting for: {what}")

    def pump(self, seconds: float) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds: self.tick(); self._keys()

    def enter(self, prompt: str) -> None:
        print(prompt + "   [Enter = go on, L = land, S = SAFE] > ", end="", flush=True)
        while True:
            self.tick()
            r, _, _ = select.select([sys.stdin], [], [], 0)
            if r:
                s = sys.stdin.readline().strip().lower()
                if s == "": return
                if s == "l": raise Abort("land", "L typed")
                if s == "s": raise Abort("safe", "S typed")
                print("   (Enter to go on, L to land, S for SAFE) > ", end="", flush=True)

    def state(self):
        return self.d.state()

    def height(self):
        return self.state().height_m

    # -- steps
    def preflight_report(self) -> None:
        bad = [c for c in self.d.preflight() if not c.ok]
        for c in bad: print(f"   {'BLOCKS' if c.blocking else 'warn  '} {c.label}: {c.detail}")
        if not bad: print("   all preflight checks pass")

    def arm_and_take_off(self) -> None:
        rc_ok = lambda: next((c.ok for c in self.d.preflight() if c.id == "rc_channels"), False)
        print("   waiting for the RC channel test to pass (about 12 s; the GCS flow always arms only after it)...")
        self.wait_until(rc_ok, 45.0, "the RC channel test to pass (radio link to the FC)")
        print("   RC channels OK")
        print("   THIS ARMS THE DRONE: the motors will spin. Arming in 5 s. Ctrl+C now cancels.")
        for i in (5, 4, 3, 2, 1): print(f"   {i}", flush=True); self.pump(1.0)
        res = self.d.arm(); print("  ", res.message)
        if not res.ok: raise Abort("land", "arm refused")
        self.wait_until(lambda: self.state().phase == "armed", T_ARM_S, "the FC to arm (gyro calibration, keep it still)")
        res = self.d.takeoff(HEIGHT_M); print("  ", res.message)
        if not res.ok: raise Abort("land", "take-off refused")
        self.wait_until(lambda: self.state().phase == "holding", T_CLIMB_S, "the climb to the hold height")
        t_ok = None; hs: list = []
        def steady():
            nonlocal t_ok
            h = self.height()
            if h is not None: hs.append(h)
            if h is not None and abs(h - HEIGHT_M) <= HOVER_TOL_M: t_ok = t_ok or time.monotonic()
            else: t_ok = None
            return t_ok is not None and time.monotonic() - t_ok >= HOVER_STEADY_S
        self.wait_until(steady, T_CLIMB_S, f"a steady hover at {HEIGHT_M} m")
        if getattr(self.core.autonomy, "flight_mode", "") != "pos_hold":
            r = self.d.set_mode("pos_hold"); print("  ", r.message)
            if not r.ok: raise Abort("land", "POS HOLD refused")
            self.pump(1.0)
        print(f"   hovering at {self.height():.2f} m (height seen while settling: {min(hs):.2f} to {max(hs):.2f} m)" if hs else f"   hovering at {self.height():.2f} m")

    def move(self, fwd: float, right: float, label: str) -> dict:
        self.acc = {k: 0.0 for k in self.acc}; self.recording = True
        res = self.d.move([(fwd, right)], self.speed); print("  ", res.message)
        if not res.ok: self.recording = False; raise Abort("land", "move refused: " + res.message)
        self.pump(0.5)
        self.wait_until(lambda: not self.core.autonomy.move_status()["active"], T_MOVE_S, f"the {label} move to finish")
        self.pump(SETTLE_S); self.recording = False
        h = self.height()
        print(f"   move done, hovering at {h:.2f} m" if h is not None else "   move done")
        out = dict(self.acc); out["height_after"] = h if h is not None else float("nan")
        print(f"   FC measured: forward {out['ekf_f']:+.2f} m, right {out['ekf_r']:+.2f} m   (raw flow: forward {out['flow_f']:+.2f}, right {out['flow_r']:+.2f})")
        return out

    def land(self) -> None:
        print("   landing...")
        self.d.land()
        self.wait_until(lambda: self.state().phase in ("landed", "ready") and not self.state().armed, T_LAND_S, "landing and disarm")
        print("   landed, disarmed")


def port_guard(sim: bool) -> bool:
    fc = glob.glob("/dev/serial/by-id/*Betaflight*")
    if fc and not sim:
        print("STOP: the FC is plugged into this laptop by USB (" + fc[0] + "). Unplug the FC USB cable before arming (rule), then rerun."); return False
    return True


def ask_float(prompt: str) -> float:
    while True:
        s = input(prompt).strip().lower().replace(",", ".").replace(" ", "")
        if not s: return float("nan")
        scale = 1.0
        if s.endswith("cm"): s, scale = s[:-2], 0.01          # "45cm" -> 0.45
        elif s.endswith("m"): s = s[:-1]                       # "-1.65m" -> -1.65
        try: return float(s) * scale
        except ValueError: print("  one number please, e.g. -1.65 or 45cm (or Enter to skip)")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port"); ap.add_argument("--sim", action="store_true", help="in-process simulator, no hardware (test of this script)")
    ap.add_argument("--hover", type=float, default=0.0, metavar="SECS", help="no moves: hover this many seconds, then land (drift baseline)")
    ap.add_argument("--speed", type=float, default=SPEED_MPS, metavar="M/S", help="leg speed 0.05..0.50 m/s (Slow 0.25, Normal 0.35, Fast 0.50; default 0.10)")
    ap.add_argument("--legs", default="0.5,0;0,0.5", metavar="F,R;F,R", help='legs in metres, forward,right per leg, one flight, Enter before each (default "0.5,0;0,0.5")')
    a = ap.parse_args()
    print("THIS ARMS THE DRONE: the motors will spin. Props on. Keep clear, hand ready.\n")
    if not port_guard(a.sim): return 1
    core = NimbusCore()
    if a.sim: core.connect_sim()
    else:
        port = a.port or next(iter(sorted(glob.glob("/dev/serial/by-id/*CP2102*"))), None)
        if not port: print("no radio dongle in /dev/serial/by-id (is the GCS still running? close it first)"); return 1
        try: core.connect(port)
        except Exception as e: print("cannot connect:", e); return 1
    f = Flight(core); f.speed = a.speed
    res: dict = {}; how = None; why = ""
    try:
        print("connecting, waiting for telemetry (10 s)...")
        f.pump(10.0); f.preflight_report()
        f.arm_and_take_off()
        if a.hover > 0:
            f.enter(f"1) Hovering at 0.5 m. Press Enter to start the {a.hover:.0f} s drift hover (no moves)")
            f.acc = {k: 0.0 for k in f.acc}; f.recording = True; f.pump(a.hover); f.recording = False
            h = f.height(); o = dict(f.acc); o["height_after"] = h if h is not None else float("nan"); res["hover"] = o
            print(f"   FC measured over {a.hover:.0f} s: forward {o['ekf_f']:+.2f} m, right {o['ekf_r']:+.2f} m   (raw flow: forward {o['flow_f']:+.2f}, right {o['flow_r']:+.2f})")
            f.enter("2) Press Enter to LAND")
            f.land()
        else:
            legs = [tuple(float(x) for x in part.split(",")) for part in a.legs.split(";") if part.strip()]
            res["legs"] = []
            for k, (lf, lr) in enumerate(legs, 1):
                f.enter(f"{k}) Hovering at the {'start' if k == 1 else 'new'} spot. Press Enter to move {lf:+.2f} m forward / {lr:+.2f} m right")
                o = f.move(lf, lr, f"{lf:+.2f} fwd / {lr:+.2f} right"); o["asked"] = (lf, lr); res["legs"].append(o)
            f.enter(f"{len(legs) + 1}) Hovering at the new spot. Press Enter to LAND")
            f.land()
    except Abort as ab:
        how, why = ab.how, ab.why
    except KeyboardInterrupt:
        try:
            ph = f.state().phase; h = f.height()
        except Exception: ph, h = "", None
        flying = ph in ("takeoff", "climbing", "holding", "landing") and h is not None and h > LOW_M
        how, why = ("land", f"Ctrl+C at {h:.2f} m: landing") if flying else ("safe", f"Ctrl+C on the ground or low (phase {ph or '?'}, height {'?' if h is None else format(h, '.2f')} m): disarming")
    if how:
        print(f"\nABORT ({why}): " + ("SAFE, motors off" if how == "safe" else "landing"))
        try:
            if how == "safe": f.d.safe(); f.pump(1.0)
            else: f.land()
        except (Abort, KeyboardInterrupt):
            try: f.d.safe(); f.pump(1.0); print("   SAFE")
            except Exception: pass
        except Exception as e: print("   landing failed:", e); f.d.safe()
    path = core.hold_log.path
    core.hold_log.close(); core.disconnect()
    print(f"\nhold log: {path}")
    if res:
        print("\nTape: measure from your floor mark to the spot under the drone's centre now (Enter skips).")
        tf = ask_float("   forward distance (m, + forward of the mark, - behind) > "); tr = ask_float("   right distance (m, + right of the mark, - left) > ")
        if "hover" in res:
            hv = res["hover"]; line = f"HOVER {a.hover:.0f} s no moves | FC measured {hv['ekf_f']:+.2f} f / {hv['ekf_r']:+.2f} r ; raw flow {hv['flow_f']:+.2f} f / {hv['flow_r']:+.2f} r | tape: {tf:+.2f} f / {tr:+.2f} r | abort: {how or 'no'} {why}"
        else:
          g = lambda o, k: o.get(k, float("nan"))
          line = ("LEGS " + " ; ".join(f"leg {n}: asked {o['asked'][0]:+.2f} f / {o['asked'][1]:+.2f} r -> FC {g(o, 'ekf_f'):+.2f} f / {g(o, 'ekf_r'):+.2f} r, raw flow {g(o, 'flow_f'):+.2f} / {g(o, 'flow_r'):+.2f}" for n, o in enumerate(res.get("legs", []), 1))
                  + f" | tape total: {tf:+.2f} f / {tr:+.2f} r | abort: {how or 'no'} {why}")
        out = path.replace("_hold.csv", "") + "_move_flight_test.txt" if path else os.path.join(HERE, "..", "docs", "flights", time.strftime("%Y-%m-%d_%H%M%S") + "_move_flight_test.txt")
        try: open(out, "w").write(line + "\n"); print("written:", out)
        except OSError as e: print("could not write result file:", e)
        print(line)
    return 0 if not how else 2


if __name__ == "__main__":
    raise SystemExit(main())
