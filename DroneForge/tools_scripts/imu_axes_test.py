#!/usr/bin/env python3
"""Which way do the FC's accelerometer axes point? (2026-12-02) READ ONLY, DISARMED: it only asks the FC for MSP_RAW_IMU and MSP_ATTITUDE over USB; it never arms or writes anything.

    python3 tools_scripts/imu_axes_test.py            # FC on USB (the Betaflight port), battery OFF, GCS closed (only one program may hold the port)
Hold the drone level for 3 s, then tilt it NOSE DOWN about 30 degrees and hold 3 s, back to level, then tilt it RIGHT SIDE DOWN about 30 degrees and hold 3 s. The script tells you which accelerometer axis
moved for each tilt and with which sign (the filter's body frame is whatever these axes are). Used to decide how the optical flow must be rotated before it enters the EKF."""
from __future__ import annotations

import glob
import struct
import sys
import time

import serial


def msp(ser, cmd, timeout=0.5):
    ser.reset_input_buffer(); ser.write(b"$M<" + bytes([0, cmd, cmd]))
    t0 = time.time(); buf = b""
    while time.time() - t0 < timeout:
        buf += ser.read(64)
        i = buf.find(b"$M>")
        if i >= 0 and len(buf) >= i + 5:
            n = buf[i + 3]
            if len(buf) >= i + 5 + n + 1: return buf[i + 5: i + 5 + n]
    return None


def sample(ser):
    a = msp(ser, 102); b = msp(ser, 108)
    if not a or len(a) < 12 or not b or len(b) < 6: return None
    ax, ay, az, gx, gy, gz = struct.unpack("<6h", a[:12]); roll, pitch, yaw = struct.unpack("<3h", b[:6])
    return (ax, ay, az), (roll / 10.0, pitch / 10.0, yaw)


def mean_for(ser, secs):
    t0 = time.time(); acc = []; att = []
    while time.time() - t0 < secs:
        s = sample(ser)
        if s: acc.append(s[0]); att.append(s[1])
        time.sleep(0.05)
    import statistics as st
    return [st.mean(x[i] for x in acc) for i in range(3)], [st.mean(x[i] for x in att) for i in range(2)]


def main() -> int:
    ports = sorted(glob.glob("/dev/serial/by-id/*Betaflight*"))
    if not ports: print("no Betaflight USB port found: plug the FC in over USB (battery off), close the GCS"); return 1
    ser = serial.Serial(ports[0], 115200, timeout=0.05)
    if sample(ser) is None: print("the FC does not answer MSP on", ports[0]); return 1
    print("port", ports[0]); res = {}
    for name, prompt in (("level", "hold the drone LEVEL and still"), ("nose_down", "tilt the NOSE DOWN about 30 degrees and hold"), ("right_down", "tilt the RIGHT SIDE DOWN about 30 degrees and hold")):
        input(f"\n{prompt}, then press Enter (it samples for 3 s after a 2 s pause) > "); time.sleep(2.0); res[name] = mean_for(ser, 3.0)
        print(f"  {name:10s}: acc raw x,y,z = {res[name][0][0]:+7.0f} {res[name][0][1]:+7.0f} {res[name][0][2]:+7.0f}   FC attitude roll {res[name][1][0]:+5.1f} pitch {res[name][1][1]:+5.1f} deg")
    z = res["level"][0]; one_g = abs(z[2]) or 1.0
    for name, label in (("nose_down", "NOSE DOWN"), ("right_down", "RIGHT SIDE DOWN")):
        d = [res[name][0][i] - z[i] for i in range(3)]; k = max(range(2), key=lambda i: abs(d[i])); frac = d[k] / one_g
        print(f"\n{label}: the accelerometer axis that moved most is {'xyz'[k]} ({d[k]:+.0f} = {frac:+.2f} g); the FC attitude said roll {res[name][1][0]:+.1f}, pitch {res[name][1][1]:+.1f} deg")
        print(f"   -> accelerometer {'xyz'[k]} {'+' if d[k] > 0 else '-'} when the drone leans {label.lower()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
