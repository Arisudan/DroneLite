#!/usr/bin/env python3
"""FC LEVEL CHECK (2026-12-03). READ-ONLY: it only reads the FC's attitude and accelerometer over USB (MSP). It never arms, never writes a setting, never calibrates.
Why: the FC held 'level' = roll -4.3 deg in the 12-02 hand test, and the drone drifts the same way every flight (left / back). If the FC's level reference is off by a degree or two, the
drone leans while the FC thinks it is level. This separates the TABLE's tilt from the FC's own offset by reading twice with the drone turned 180 degrees on the SAME spot:
    sensor offset = (reading_0 + reading_180) / 2        table tilt = (reading_0 - reading_180) / 2
Use: battery OFF, FC on USB, GCS closed. Put the drone (props on is fine) on a flat, rigid, level-as-possible surface, nose toward a mark.
    cd ~/Music/DroneForge && python3 tools_scripts/level_check.py"""
from __future__ import annotations

import glob
import os
import statistics as st
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from imu_axes_test import sample          # noqa: E402  (MSP_RAW_IMU + MSP_ATTITUDE)

SECS, THRESH_DEG = 5.0, 0.7


def read(ser, secs: float):
    r, p, ax, ay, az = [], [], [], [], []
    t0 = time.time()
    while time.time() - t0 < secs:
        s = sample(ser)
        if s: (a, b, c), (roll, pitch, _yaw) = s[0], s[1]; ax.append(a); ay.append(b); az.append(c); r.append(roll); p.append(pitch)
        time.sleep(0.05)
    if len(r) < 20: return None
    return {"roll": st.mean(r), "pitch": st.mean(p), "roll_sd": st.pstdev(r), "pitch_sd": st.pstdev(p), "acc": (st.mean(ax), st.mean(ay), st.mean(az)), "n": len(r)}


def main() -> int:
    ports = sorted(glob.glob("/dev/serial/by-id/*Betaflight*"))
    if not ports: print("no FC on USB: plug it in (battery off), close the GCS"); return 1
    ser = serial.Serial(ports[0], 115200, timeout=0.05)
    if sample(ser) is None: print("the FC does not answer MSP (power-cycle the USB, wait 75 s)"); return 1
    out = []
    for label in ("nose toward the mark (0 deg)", "turned 180 deg on the same spot (nose AWAY from the mark)"):
        input(f"\nPlace the drone level on the table, {label}. Do not touch it. Press Enter, then wait {SECS:.0f} s > ")
        time.sleep(1.5); r = read(ser, SECS)
        if not r: print("not enough readings"); return 1
        out.append(r)
        print(f"   roll {r['roll']:+.2f} deg (sd {r['roll_sd']:.2f})   pitch {r['pitch']:+.2f} deg (sd {r['pitch_sd']:.2f})   acc raw x,y,z = {r['acc'][0]:+.0f} {r['acc'][1]:+.0f} {r['acc'][2]:+.0f}   n={r['n']}")
    a, b = out
    off_r, off_p = (a["roll"] + b["roll"]) / 2, (a["pitch"] + b["pitch"]) / 2
    tab_r, tab_p = (a["roll"] - b["roll"]) / 2, (a["pitch"] - b["pitch"]) / 2
    print("\n=== RESULT ===")
    print(f"FC sensor offset (what the FC thinks is level but is not): roll {off_r:+.2f} deg, pitch {off_p:+.2f} deg")
    print(f"table tilt (not an FC fault):                              roll {tab_r:+.2f} deg, pitch {tab_p:+.2f} deg")
    bad = abs(off_r) > THRESH_DEG or abs(off_p) > THRESH_DEG
    print("VERDICT: " + (f"the FC level reference is OFF by more than {THRESH_DEG} deg: an accelerometer level calibration / trim is needed (I will ask your go-ahead before changing anything)." if bad
                         else f"the FC level reference is within {THRESH_DEG} deg: level trim is not the cause of the drift."))
    if max(abs(tab_r), abs(tab_p)) > 2.0: print("note: the table itself is tilted more than 2 deg; use a better surface and repeat.")
    if max(a["roll_sd"], a["pitch_sd"], b["roll_sd"], b["pitch_sd"]) > 0.3: print("note: the readings were noisy (the drone or the table moved); repeat.")
    return 0


if __name__ == "__main__":
    try: raise SystemExit(main())
    except KeyboardInterrupt: print("\nstopped (nothing was changed)"); raise SystemExit(130)
