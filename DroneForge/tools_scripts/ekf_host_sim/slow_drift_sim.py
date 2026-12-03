"""Slow-drift experiment (offline, SIMULATION ONLY): why does the FC EKF body speed stay ~0 when the drone drifts 0.04 m/s? Drives the REAL ekf/kinematic*.c + flight/estimator_gates.c through
libekf_host2.so (ekf_host2.c = exact replica of the firmware optical-flow wrapper). Frame: forward/LEFT/up. IMU predict 500 Hz (STATE task), flow update 50 Hz (TASK_OPTICALFLOW 50 Hz, MTF 20 ms).
Build: R=/home/htic/droneforge/bf_v473R/repo/src/main; mkdir -p stub && : > stub/platform.h
       gcc -O2 -shared -fPIC -I stub -I $R -o libekf_host2.so ekf_host2.c $R/ekf/kinematic_filter.c $R/ekf/kinematic.c $R/flight/estimator_gates.c -lm
Run:   python3 slow_drift_sim.py"""
import ctypes, math, numpy as np
L = ctypes.CDLL("./libekf_host2.so"); fl = ctypes.c_float
L.h_init.argtypes = [fl]; L.h_predict.argtypes = [fl]*8; L.h2_flow.argtypes = [fl]*11; L.h2_flow.restype = ctypes.c_int
L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]; L.h_set_Qvel.argtypes = [fl]; L.h_set_opts.argtypes = [ctypes.c_int, ctypes.c_int, fl]
L.h2_flow_direct.argtypes = [fl]*7; L.h_set_P.argtypes = [fl]
G = 9.80665; DT = 0.002; FLOW_EVERY = 10          # 500 Hz predict, 50 Hz flow

def quant(x, mode, rng, noise_sigma=0.0):
    """x in cm/s@1m. mode: 'dither' (stochastic, mean preserving), 'round' (plain), 'noisy_round' (gaussian noise sigma then plain round)."""
    if mode == "dither": return 20.0 * math.floor(x / 20.0 + rng.random())
    if mode == "round": return 20.0 * round(x / 20.0)
    return 20.0 * round((x + rng.normal(0, noise_sigma)) / 20.0)

def hist(true_v, h=0.5, mode="dither", noise_sigma=0.0, n=20000, seed=0):
    rng = np.random.default_rng(seed); x = true_v / h * 100.0
    q = np.array([quant(x, mode, rng, noise_sigma) for _ in range(n)])
    return {k: float((q == k).mean()) for k in (-40, -20, 0, 20, 40)}, float(q.mean() * h / 100)

def run(vf=-0.04, vl=-0.04, T=60.0, gate=1, qscale=1, varmult=1.0, qvel=0.0, mode="dither", noise_sigma=0.0, quality=150, seed=1,
        h0=0.5, bob=0.15, bob_hz=0.3, acc_sigma=0.1, gyro_sigma=1.0, patch=None, flow_var=1e-2):
    """patch: None = firmware wrapper; dict(avg=N) -> average N flow samples before the update (variance/N); dict(avg=N, gate_free=True) etc."""
    rng = np.random.default_rng(seed); L.h_init(flow_var); L.h_set_opts(gate, qscale, varmult); L.h_set_Qvel(qvel)
    qa = (1.0, 0.0, 0.0, 0.0); out = (fl * 2)(); n = int(T / DT); est = []; tt = []; applied = 0; calls = 0; qs = []
    acc = []; nacc = 0
    for k in range(n):
        t = k * DT
        L.h_predict(rng.normal(0, acc_sigma), rng.normal(0, acc_sigma), G + rng.normal(0, acc_sigma), *qa, DT)
        if k % FLOW_EVERY == 0:
            h = h0 + bob * math.sin(2 * math.pi * bob_hz * t)
            fx = -vl / h * 100.0; fy = vf / h * 100.0                       # sensor X = right, Y = forward (cm/s at 1 m)
            sx = quant(fx, mode, rng, noise_sigma); sy = quant(fy, mode, rng, noise_sigma); qs += [sy]
            alt = round(h * 100)
            if patch is None or patch.get("avg", 1) <= 1:
                applied += L.h2_flow(sx, sy, alt, quality + rng.integers(-20, 21), rng.normal(0, gyro_sigma), rng.normal(0, gyro_sigma), rng.normal(0, gyro_sigma), *qa); calls += 1
            else:
                acc.append((sx * alt * 1e-4, sy * alt * 1e-4)); 
                if len(acc) >= patch["avg"]:
                    m = np.mean(acc, axis=0); acc = []                      # block average in m/s (fwd,left rotation below), then ONE update with variance scale/N
                    qn = min(max((quality) / 255.0, 0), 1); vs = (1 + 4 * (1 - qn) ** 2) * (1 + 2.5 * (alt / 600.0) ** 2) / patch["avg"] if patch.get("scale_div", True) else 1.0
                    L.h2_flow_direct(m[1], -m[0], vs, *qa); applied += 1; calls += 1
        if k % 25 == 0:
            L.h_body(*qa, out); tt.append(t); est.append((out[0], out[1]))   # (forward, right)
    est = np.array(est); tt = np.array(tt); m = tt >= T / 2
    return dict(fwd=est[m, 0].mean(), left=-est[m, 1].mean(), applied=applied, calls=calls, est=est, t=tt)

def summarize(label, kw_list, seeds=(1, 2, 3, 4, 5), **kw):
    rs = [run(seed=s, **kw) for s in seeds]
    f = np.mean([r["fwd"] for r in rs]); l = np.mean([r["left"] for r in rs]); sd = np.std([r["fwd"] for r in rs])
    return f, l, sd, np.mean([r["applied"] / r["calls"] for r in rs])

if __name__ == "__main__":
    print("== quantiser histograms at 0.5 m (fraction of -40/-20/0/+20/+40), true 0.04 m/s ==")
    for mode, ns in (("dither", 0), ("round", 0), ("noisy_round", 5), ("noisy_round", 8), ("noisy_round", 10), ("noisy_round", 12)):
        hh, mean = hist(0.04, mode=mode, noise_sigma=ns); print(mode, ns, {k: round(v, 3) for k, v in hh.items()}, "mean m/s %.4f" % mean)
