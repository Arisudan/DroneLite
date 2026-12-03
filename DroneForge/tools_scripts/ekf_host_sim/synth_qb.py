"""Synthetic checks for Qb (OFFLINE SIM). Truth velocity forward/LEFT in m/s; flow = dither-quantised (20 cnt steps, cm/s @1 m), h=0.5+-0.15 m bob; IMU = gravity + white noise (std 0.43/0.37/1.05 m/s2 like the real hover)."""
import ctypes, math, numpy as np, sys
sys.path.insert(0, "/home/htic/Music/DroneForge/tools_scripts/ekf_host_sim")
fl = ctypes.c_float; L = ctypes.CDLL("/home/htic/Music/DroneForge/tools_scripts/ekf_host_sim/libekf_host3.so")
L.h_init.argtypes = [fl]; L.h3_predict.argtypes = [fl]*10; L.h2_flow.argtypes = [fl]*11; L.h2_flow.restype = ctypes.c_int
L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]; L.h_set_opts.argtypes = [ctypes.c_int, ctypes.c_int, fl]
G = 9.80665; DT = 0.002
def sim(vf, vl, qb, T=60.0, ramp=(0, 0), pulse=None, seed=1, flowrate_noise=True):
    rng = np.random.default_rng(seed); L.h_init(1e-2); L.h_set_opts(1, 1, 1.0); out = (fl*2)(); qa = (1.0, 0, 0, 0); est = []; tt = []
    for k in range(int(T/DT)):
        t = k*DT; ax = rng.normal(0, .43) + ramp[0]*t/T; ay = rng.normal(0, .37) + ramp[1]*t/T
        if pulse and pulse[0] <= t < pulse[0] + 0.5: ax += pulse[1]
        L.h3_predict(ax, ay, G + rng.normal(0, 1.05), *qa, DT, qb, 0.0)
        if k % 10 == 0:
            h = 0.5 + 0.15*math.sin(2*math.pi*0.3*t); sx = 20*math.floor((-vl/h*100)/20 + rng.random()); sy = 20*math.floor((vf/h*100)/20 + rng.random())
            L.h2_flow(sx, sy, round(h*100), 160 + rng.integers(-20, 21), rng.normal(0, 1.5), rng.normal(0, 1.3), rng.normal(0, 1.1), *qa)
        if k % 25 == 0: L.h_body(*qa, out); tt.append(t); est.append((out[0], -out[1]))    # (fwd, left)
    return np.array(tt), np.array(est)
if __name__ == "__main__":
    for qb in (0, 2e-4, 5e-4, 1e-3):
        print("== Qb %.0e ==" % qb)
        for lab, vf, vl, kw in (("stationary", 0, 0, {}), ("stationary + accel-bias ramp 0.1 m/s2/60 s", 0, 0, dict(ramp=(0.1, -0.1))), ("drift 0.04 fwd/0.04 left", .04, .04, {}), ("drift 0.15 fwd/0.15 left", .15, .15, {})):
            r = []
            for s in (1, 2, 3, 4):
                tt, e = sim(vf, vl, qb, seed=s, **kw); m = tt >= 30; r.append(e[m].mean(0))
            r = np.mean(r, 0); print("  %-44s mean fwd/left %+.4f %+.4f  (true %.2f %.2f)" % (lab, *r, vf, vl))
        mx = []; after = []
        for s in (1, 2, 3, 4):
            tt, e = sim(0, 0, qb, seed=s, pulse=(30.0, 1.0)); m = (tt >= 30) & (tt < 40); mx.append(np.abs(e[m, 0]).max()); after.append(e[(tt >= 50)].mean(0)[0])
        print("  0.5 s 1 m/s2 spurious accel pulse (truth 0): max |v_fwd| in 10 s %.3f m/s (uncorrected IMU-only would reach 0.5), mean v after (50-60 s) %+.4f" % (np.mean(mx), np.mean(after)))
