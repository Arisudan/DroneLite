"""OFFLINE replay: real ekf/kinematic*.c + flight/estimator_gates.c (libekf_host2.so, firmware wrapper replica) on the real BFL IMU + CSV flow of LOG00003_2 / 20261203_130128_hold.csv.
Usage: python3 -I replay_real.py  (needs /tmp/ek/l3.pkl from decode_bfl.py). SIMULATION ONLY, touches no hardware."""
import ctypes, math, pickle, csv, sys, numpy as np
HERE = "/home/htic/Music/DroneForge/tools_scripts/ekf_host_sim/"
L = ctypes.CDLL(HERE + "libekf_host2.so"); fl = ctypes.c_float
L.h_init.argtypes = [fl]; L.h_predict.argtypes = [fl]*8; L.h2_flow.argtypes = [fl]*11; L.h2_flow.restype = ctypes.c_int
L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]; L.h_set_opts.argtypes = [ctypes.c_int, ctypes.c_int, fl]
G = 9.80665; DT = 0.002; OFF = 31.52          # CSV t = BFL t + OFF (found by correlating BFL debug[0..1] with CSV fc_vfwd/fc_vright)
H0, H1 = 47.0, 92.0                              # hover window in CSV time
d = pickle.load(open("/tmp/ek/l3.pkl", "rb")); R = np.array(d["rows"], dtype=np.int64); ix = {k: i for i, k in enumerate(d["names"])}
tb = (R[:, ix["time"]] - R[0, ix["time"]]) / 1e6
rows = list(csv.DictReader(open("/home/htic/Music/DroneForge/docs/status_logs/hold_live/20261203_130128_hold.csv")))
def col(k): return np.array([float(x[k]) if x[k] != "" else np.nan for x in rows])
ct = col("t_s"); cf = col("flow_fwd_mps"); cr = col("flow_right_mps"); cq = col("flow_q"); cok = col("flow_ok"); crng = col("range_m"); croll = col("roll_deg"); cpit = col("pitch_deg")
cvf = col("fc_vfwd_mps"); cvr = col("fc_vright_mps")
# ---- 500 Hz grid: bin-mean (boxcar anti-alias, 8 samples of the 4 kHz log) of acc and gyro; empty bins (log gaps) linearly interpolated
nb = int(tb[-1] / DT); idx = np.minimum((tb / DT).astype(int), nb - 1)
def binmean(name):
    s = np.bincount(idx, weights=R[:, ix[name]].astype(float), minlength=nb); c = np.bincount(idx, minlength=nb).astype(float)
    m = np.where(c > 0, s / np.maximum(c, 1), np.nan); k = np.arange(nb); ok = ~np.isnan(m); return np.interp(k, k[ok], m[ok]), c
acc = np.stack([binmean("accSmooth[%d]" % i)[0] for i in range(3)], 1) / 2048.0 * G      # m/s^2 (acc_1G=2048, accADC as logged)
gyr = np.stack([binmean("gyroADC[%d]" % i)[0] for i in range(3)], 1)                     # deg/s (gyro_scale 1.0)
cnt = binmean("accSmooth[0]")[1]; tg = (np.arange(nb) + 0.5) * DT
dbg = np.stack([R[:, ix["debug[0]"]], R[:, ix["debug[1]"]]], 1) / 1000.0                  # FC logged EKF body speed fwd/right m/s

def mahony(gyr, acc, kp=0.25):
    q = np.array([1.0, 0, 0, 0]); out = np.zeros((nb, 4)); rm = np.zeros((nb, 3))
    for k in range(nb):
        qw, qx, qy, qz = q; r20 = 2*(qx*qz - qw*qy); r21 = 2*(qy*qz + qw*qx); r22 = 1 - 2*qx*qx - 2*qy*qy
        a = acc[k]; n2 = (a @ a) / G**2; ex = ey = ez = 0.0
        if 0.81 < n2 < 1.21:
            a = a / np.linalg.norm(a); ex = a[1]*r22 - a[2]*r21; ey = a[2]*r20 - a[0]*r22; ez = a[0]*r21 - a[1]*r20
        g = np.radians(gyr[k]) + kp * np.array([ex, ey, ez]); gx, gy, gz = g * 0.5 * DT
        q = np.array([qw + (-qx*gx - qy*gy - qz*gz), qx + (qw*gx + qy*gz - qz*gy), qy + (qw*gy - qx*gz + qz*gx), qz + (qw*gz + qx*gy - qy*gx)]); q /= np.linalg.norm(q)
        out[k] = q; rm[k] = (r20, r21, r22)
    return out, rm
qM, rM = mahony(gyr, acc)
def rp(q):
    r20 = 2*(q[:, 1]*q[:, 3] - q[:, 0]*q[:, 2]); r21 = 2*(q[:, 2]*q[:, 3] + q[:, 0]*q[:, 1]); r22 = 1 - 2*q[:, 1]**2 - 2*q[:, 2]**2
    return np.degrees(np.arctan2(r21, r22)), np.degrees(np.pi/2 - np.arccos(np.clip(-r20, -1, 1)))
roll_m, pit_m = rp(qM)
def q_from_rpy(roll, pit, yaw):
    r, p, y = np.radians(roll)/2, np.radians(pit)/2, np.radians(yaw)/2
    # BF: roll=atan2(r21,r22), pitch=asin(-r20): ZYX Euler (rotation about y by +pitch gives r20=-sin(pitch))
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.stack([cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy], 1)
yaw_m = np.degrees(np.arctan2(2*(qM[:, 0]*qM[:, 3] + qM[:, 1]*qM[:, 2]), 1 - 2*(qM[:, 2]**2 + qM[:, 3]**2)))
roll_c = np.interp(tg + OFF, ct, croll); pit_c = np.interp(tg + OFF, ct, cpit)
qC = q_from_rpy(roll_c, pit_c, yaw_m)
roll_c2, pit_c2 = rp(qC)
hov = (tg + OFF >= H0) & (tg + OFF <= H1)

def run(q, accin, flow=True, gate=1, flow_every=1, label=""):
    """flow_every=1: ZOH at 50 Hz from the CSV; returns body speed (fwd,right) at 50 Hz and times."""
    L.h_init(1e-2); L.h_set_opts(gate, 1, 1.0); out = (fl*2)(); ts = []; est = []; ap = nc = 0; kf = 0
    nxt = 0.0
    for k in range(nb):
        L.h_predict(*accin[k], *q[k], DT)
        if tg[k] >= nxt:
            nxt += 0.02
            if flow:
                j = np.searchsorted(ct, tg[k] + OFF, side="right") - 1
                if j >= 0 and cok[j] == 1 and not np.isnan(crng[j]) and crng[j] > 0 and not np.isnan(cf[j]):
                    alt = crng[j] * 100.0; sx = cr[j] / (alt * 1e-4); sy = cf[j] / (alt * 1e-4)     # sensor X=right, Y=forward counts
                    ap += L.h2_flow(sx, sy, alt, cq[j], gyr[k, 0], gyr[k, 1], gyr[k, 2], *q[k]); nc += 1
            L.h_body(*q[k], out); ts.append(tg[k]); est.append((out[0], out[1]))
    return np.array(ts), np.array(est), ap, nc

def stats(ts, est):
    m = (ts + OFF >= H0) & (ts + OFF <= H1); v = est[m]; t = ts[m]; dt = np.gradient(t)
    sl = [np.polyfit(t, v[:, i], 1)[0] for i in range(2)]
    return dict(mean=v.mean(0), rms=np.sqrt((v**2).mean(0)), disp=(v * dt[:, None]).sum(0), slope=sl)

if __name__ == "__main__":
    P = print
    P("== attitude: Mahony vs CSV (hover window, deg) ==")
    hc = (ct >= H0) & (ct <= H1); rr = np.interp(ct[hc] - OFF, tg, roll_m); pp = np.interp(ct[hc] - OFF, tg, pit_m)
    P("roll  mahony mean %.3f csv mean %.3f  rms diff %.3f | pitch mahony %.3f csv %.3f rms diff %.3f" % (rr.mean(), croll[hc].mean(), np.sqrt(((rr - croll[hc])**2).mean()), pp.mean(), cpit[hc].mean(), np.sqrt(((pp - cpit[hc])**2).mean())))
    P("corr roll %.3f pitch %.3f; whole flight rms diff roll %.3f pitch %.3f" % (np.corrcoef(rr, croll[hc])[0, 1], np.corrcoef(pp, cpit[hc])[0, 1], 0, 0))
    P("roll_c rebuild check rms vs csv roll %.4f pitch %.4f" % (np.sqrt(((roll_c2 - roll_c)**2).mean()), np.sqrt(((pit_c2 - pit_c)**2).mean())))
    # accel stats in hover
    ah = acc[hov]; rh = rM[hov]; res = ah - G * rh
    P("hover acc mean (m/s2) x %.4f y %.4f z %.4f | std %.4f %.4f %.4f | |a| mean %.4f g" % (*ah.mean(0), *ah.std(0), np.linalg.norm(ah, axis=1).mean() / G))
    P("hover acc residual vs g*rMat row (Mahony tilt) mean x %.4f y %.4f z %.4f  std %.4f %.4f %.4f" % (*res.mean(0), *res.std(0)))
    P("hover gyro mean deg/s %.4f %.4f %.4f std %.3f %.3f %.3f" % (*gyr[hov].mean(0), *gyr[hov].std(0)))
    # FC logged
    mh = (tb + OFF >= H0) & (tb + OFF <= H1); dtb = np.gradient(tb[mh]); dtb = np.minimum(dtb, 0.01)
    fcm = dbg[mh].mean(0); fcd = (dbg[mh] * dtb[:, None]).sum(0); P("FC logged (BFL debug) hover mean %s disp %s span %.1f s" % (fcm, fcd, dtb.sum()))
    hh = (ct >= H0) & (ct <= H1) & ~np.isnan(cvf); P("FC logged (CSV tel) mean %.4f %.4f" % (cvf[hh].mean(), cvr[hh].mean()))
    dtc = np.diff(ct[(ct >= H0) & (ct <= H1)], append=ct[(ct >= H0) & (ct <= H1)][-1] + 0.1)
    fm = (ct >= H0) & (ct <= H1); rawd = (cf[fm] * dtc).sum(), (cr[fm] * dtc).sum()
    P("raw flow hover mean fwd %.4f right %.4f | integral disp fwd %.3f right %.3f over %.1f s" % (cf[fm].mean(), cr[fm].mean(), *rawd, dtc.sum()))
    # variants
    synth0 = G * rM
    rng = np.random.default_rng(1)
    accstd = ah.std(0)
    biasres = res.mean(0)
    V = {}
    V["A real IMU, Mahony att, real flow"] = (qM, acc, True)
    V["B real IMU, CSV roll/pitch att, real flow"] = (qC, acc, True)
    V["C synthetic IMU (g*rMat + 0.02 noise), real flow"] = (qM, synth0 + rng.normal(0, 0.02, acc.shape), True)
    V["D synthetic IMU + REAL noise std (white), real flow"] = (qM, synth0 + rng.normal(0, 1, acc.shape) * accstd, True)
    V["E real IMU with hover-mean bias removed, real flow"] = (qM, acc - biasres, True)
    V["F real IMU, no flow at all"] = (qM, acc, False)
    V["G synthetic IMU, no flow"] = (qM, synth0, False)
    V["H real IMU, bias only (g*rMat + mean residual, no noise), real flow"] = (qM, synth0 + biasres, True)
    # split the real IMU residual (acc - g*rMat) into slow part (moving mean 5 s) and fast part
    from numpy.lib.stride_tricks import sliding_window_view
    full = acc - G * rM; k = int(5.0 / DT) | 1; cs = np.cumsum(np.pad(full, ((k//2 + 1, k//2), (0, 0)), mode="edge"), axis=0); slow = (cs[k:] - cs[:-k]) / k; slow = slow[:nb]; fast = full - slow
    P("hover residual slow(5 s mean) std x %.4f y %.4f z %.4f | fast std %.4f %.4f %.4f" % (*slow[hov].std(0), *fast[hov].std(0)))
    V["J real FAST residual only (vibration) + synth gravity, Mahony att, real flow"] = (qM, synth0 + fast, True)
    V["K real SLOW residual only (5 s mean) + synth gravity, Mahony att, real flow"] = (qM, synth0 + slow, True)
    V["L real IMU residual, CSV roll/pitch att + FAST only"] = (qC, G * np.stack([2*(qC[:,1]*qC[:,3]-qC[:,0]*qC[:,2]), 2*(qC[:,2]*qC[:,3]+qC[:,0]*qC[:,1]), 1-2*qC[:,1]**2-2*qC[:,2]**2], 1) + fast, True)
    rC = G * np.stack([2*(qC[:,1]*qC[:,3]-qC[:,0]*qC[:,2]), 2*(qC[:,2]*qC[:,3]+qC[:,0]*qC[:,1]), 1-2*qC[:,1]**2-2*qC[:,2]**2], 1)
    fullC = acc - rC; csC = np.cumsum(np.pad(fullC, ((k//2 + 1, k//2), (0, 0)), mode="edge"), axis=0); slowC = ((csC[k:] - csC[:-k]) / k)[:nb]
    V["M real SLOW residual (5 s mean) vs CSV attitude + synth gravity(CSV att), real flow"] = (qC, rC + slowC, True)
    ramp = np.clip((tg + OFF - H0) / (H1 - H0), 0, 1)[:, None] * np.array([0.1, -0.1, 0.0])
    V["N synthetic IMU + linear accel-bias ramp 0.1 m/s2 over the hover (x,y=+,-), real flow"] = (qM, synth0 + ramp, True)
    res_all = {}
    for name, (q, a, fl_on) in V.items():
        ts, est, ap, nc = run(q, a, flow=fl_on); s = stats(ts, est); res_all[name] = s
        P("%-62s mean f/r %+.4f %+.4f rms %.4f %.4f disp %+.3f %+.3f m  applied %d/%d" % (name, *s["mean"], *s["rms"], *s["disp"], ap, nc))
    pickle.dump(res_all, open("/tmp/ek/res.pkl", "wb"))
    P("== slow residual (acc - g*rMat, m/s2) in 5 s blocks over the hover [x y] and CSV tilt ==")
    for t0 in np.arange(H0, H1, 5.0):
        m = (tg + OFF >= t0) & (tg + OFF < t0 + 5); P("t %.0f-%.0f  res x %+.3f y %+.3f | acc raw x %+.3f y %+.3f | roll %.2f pit %.2f" % (t0, t0 + 5, *full[m, :2].mean(0), *acc[m, :2].mean(0), np.mean(roll_m[m]), np.mean(pit_m[m])))
