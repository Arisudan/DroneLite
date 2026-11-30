"""Bench for the FC VELOCITY MODE (v4.9 xyUpdateVel): hold, then a speed command for T seconds, then the command ends (brake, hold where it stopped).
Same imperfect plant as xy_bench.py (flow 25 Hz noise 0.081 m/s, 50 ms old, EKF low-pass 0.1 s, +-3 % scale, level error 1 deg, tilt lag 0.08 s, drag 0.15 /s).
   python3 xy_vel_bench.py [lib.so]"""
import ctypes, math, os, random, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); G = 9.81
F = ctypes.c_float


def lib(path):
    L = ctypes.CDLL(path)
    L.xy_params.restype = ctypes.POINTER(F)
    L.xy_update_st.argtypes = [F] * 4 + [ctypes.c_int, F, F, ctypes.c_int, F, F, ctypes.POINTER(F)]
    L.xy_update_vel.argtypes = [F] * 6 + [ctypes.POINTER(F)]
    return L


def run(L, seed, vcmd=(0.20, 0.0), t0=8.0, t1=14.0, t_end=26.0, sigma=0.081, scale_sd=0.03, level=(1.0, 0.0), delay=0.05, ekf_tau=0.10, flow_hz=25.0):
    rng = random.Random(seed); L.xy_defaults()
    scale = [1.0 + rng.gauss(0, scale_sd), 1.0 + rng.gauss(0, scale_sd)]
    push = [G * math.tan(math.radians(level[1])), G * math.tan(math.radians(level[0]))]
    dt = 0.002; tilt = [0.0, 0.0]; vel = [0.0, 0.0]; pos = [0.0, 0.0]; hist = []; cmd = [0.0, 0.0]; out = (F * 2)()
    meas = [0.0, 0.0]; est = [0.0, 0.0]; t = 0.0; n = 0; t_flow = 0.0; vel_was = False; rows = []
    L.xy_reposition()
    while t < t_end:
        hist.append((t, vel[0], vel[1]))
        if len(hist) > 200: hist.pop(0)
        if t - t_flow >= 1.0 / flow_hz:
            t_flow = t; old = min(hist, key=lambda h: abs(h[0] - (t - delay)))
            meas = [scale[0] * old[1] + rng.gauss(0, sigma), scale[1] * old[2] + rng.gauss(0, sigma)]
        if n % 10 == 0:                                                       # FC loop 50 Hz
            for a in (0, 1): est[a] += (meas[a] - est[a]) * min(1.0, 0.02 / ekf_tau)
            active = t0 <= t < t1 and (abs(vcmd[0]) >= 0.02 or abs(vcmd[1]) >= 0.02)
            if active:
                L.xy_update_vel(0.02, est[0], est[1], 0.8, vcmd[0], vcmd[1], out); vel_was = True
            else:
                if vel_was: L.xy_brake(); vel_was = False
                L.xy_update_st(0.02, est[0], est[1], 0.8, 1, 0.0, 0.0, 0, 0.0, 0.0, out)
            cmd = [out[1], out[0]]     # (pitch, roll) deg
        for a in (0, 1):
            tilt[a] += (cmd[a] - tilt[a]) * dt / 0.08
            vel[a] += (G * math.tan(math.radians(tilt[a])) + push[a] - 0.15 * vel[a]) * dt; pos[a] += vel[a] * dt
        t += dt; n += 1
        if n % 25 == 0: rows.append((t, vel[0], vel[1], pos[0], pos[1]))
    r = np.array(rows); T = r[:, 0]
    sp_cmd = (T >= t1 - 2.5) & (T < t1)                                   # the last 2.5 s of the command
    vf_mean, vr_mean = r[sp_cmd, 1].mean(), r[sp_cmd, 2].mean()
    spd = np.hypot(r[:, 1], r[:, 2]); end_pos = r[T >= t1][0, 3:5]; fin = r[-1, 3:5]
    rise = None
    vt = math.hypot(*vcmd); dirv = np.array(vcmd) / (vt or 1)
    prog = r[:, 1] * dirv[0] + r[:, 2] * dirv[1]
    ok = np.where((T >= t0) & (prog >= 0.9 * vt))[0]
    rise = T[ok[0]] - t0 if len(ok) else None
    return dict(vf=vf_mean, vr=vr_mean, vmax=spd.max(), rise=rise, stop_dist=float(np.hypot(*(fin - end_pos))), resid=float(spd[T >= t_end - 4].mean()), end_pos=end_pos, fin=fin,
                travelled=float(np.hypot(*end_pos)))


if __name__ == "__main__":
    L = lib(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "libhh_v49.so"))
    for name, vc in (("forward 0.20", (0.20, 0.0)), ("right 0.20", (0.0, 0.20)), ("back 0.20", (-0.20, 0.0)), ("left 0.20", (0.0, -0.20)), ("diagonal 0.15/0.15", (0.15, 0.15)), ("forward 0.50 (clamped to 0.30)", (0.50, 0.0))):
        R = [run(L, s, vcmd=vc) for s in range(10)]
        f = lambda k: np.mean([x[k] for x in R])
        print(f"{name:32s} true speed at the end of the command: fwd {f('vf'):+.3f} right {f('vr'):+.3f} m/s | peak {max(x['vmax'] for x in R):.2f} | rise (90 %) {np.mean([x['rise'] for x in R if x['rise']]):.1f} s | after the stop: distance {f('stop_dist'):.2f} m, speed {f('resid'):.3f} m/s | travelled {f('travelled'):.2f} m")
