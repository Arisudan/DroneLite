"""Host test of the FC's REAL EKF code (ekf/kinematic.c + kinematic_filter.c compiled for the PC), 2026-12-02. SIMULATION ONLY, nothing is flashed.

Build:  R=~/droneforge/bf_v473R/repo/src/main; mkdir -p stub && : > stub/platform.h
        gcc -O2 -shared -fPIC -I stub -I $R -o libekf_host.so ekf_host.c $R/ekf/kinematic_filter.c $R/ekf/kinematic.c -lm
Run:    python3 sim.py
It drives the filter with a simulated 0.15 m/s forward move (body frame as in Betaflight: x = right, y = forward, z = up; the flow sensor X = right, Y = forward) and prints what the filter reports.
Findings (HANDOFF 6aa): with correct flow the filter tracks within 2 % for accelerometer bias, attitude error, flow variance scale up to x20, other headings; if the flow SENSOR reads 0.25 x the
true speed the filter settles near 0.03 m/s (what the 2026-12-01 flights show); with NO flow updates it drifts away instead."""
import ctypes, math, numpy as np, sys
L = ctypes.CDLL("./libekf_host.so"); fl = ctypes.c_float
L.h_init.argtypes = [fl]; L.h_predict.argtypes = [fl]*8; L.h_flow.argtypes = [fl]*7; L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]; L.h_state.argtypes = [ctypes.POINTER(fl)]
G = 9.80665
def run(flow_scale=1.0, flow_sigma=0.08, acc_sigma=1.0, acc_bias=(0.0, 0.0), att_err_deg=0.0, flow_hz=25, T=14.0, yaw_deg=0.0, vmax=0.15, seed=1, flow_var=1e-2, dt=0.002, att_err_axis="x", flow_gain=1.0, no_flow=False):
    rng = np.random.default_rng(seed); L.h_init(flow_var)
    st = (fl * 10)(); out = (fl * 2)()
    psi = math.radians(yaw_deg); qt = (math.cos(psi / 2), 0.0, 0.0, math.sin(psi / 2))                 # true attitude: level, yaw psi (body x = right, y = forward, z = up)
    e = math.radians(att_err_deg)                                                                       # attitude estimate error about the body x axis (a pitch error: leaks gravity into forward accel)
    qe = (math.cos(e / 2), math.sin(e / 2), 0, 0) if att_err_axis == "x" else (math.cos(e / 2), 0, math.sin(e / 2), 0)
    def qmul(a, b): return (a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3], a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2], a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1], a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0])
    qest = qmul(qt, qe)
    c, s = math.cos(psi), math.sin(psi); Rbw = np.array([[c, -s], [s, c]])                              # body(x right, y forward) -> world (x, y)
    def prof(t):                                                                                        # forward speed (body y): hover 2 s, ramp 1 s, cruise 4 s, ramp 1 s, hover
        if t < 2: return 0.0, 0.0
        if t < 3: return vmax * (t - 2), vmax
        if t < 7: return vmax, 0.0
        if t < 8: return vmax * (8 - t), -vmax
        return 0.0, 0.0
    n = int(T / dt); tt = []; est = []; tru = []; flow_every = int(1 / (flow_hz * dt)); dist_est = 0.0; dist_tru = 0.0
    for k in range(n):
        t = k * dt; v, a = prof(t)
        a_w = Rbw @ np.array([0.0, a]); a_body = Rbw.T @ a_w                                           # true accel in the body axes (specific force adds +g on z)
        ab = np.array([a_body[0] + acc_bias[0] + rng.normal(0, acc_sigma), a_body[1] + acc_bias[1] + rng.normal(0, acc_sigma), G + rng.normal(0, acc_sigma)])
        L.h_predict(ab[0], ab[1], ab[2], *qest, dt)
        if (k % flow_every == 0) and not no_flow:
            L.h_flow(0.0 + rng.normal(0, flow_sigma), flow_gain * v + rng.normal(0, flow_sigma), *qt, flow_scale)  # the sensor: X = right, Y = forward; the flow update uses the (true) attitude
        if k % 10 == 0:
            L.h_body(*qest, out); tt.append(t); est.append(out[0]); tru.append(v)
    tt = np.array(tt); est = np.array(est); tru = np.array(tru); dtl = tt[1] - tt[0]
    m = (tt >= 3.5) & (tt < 7)
    return dict(mean_est=est[m].mean(), mean_true=tru[m].mean(), dist_est=est.sum() * dtl, dist_true=tru.sum() * dtl, t=tt, est=est, tru=tru)
if __name__ == "__main__":
    print("cruise 0.15 m/s forward; the real filter code (ekf/kinematic.c), flow 25 Hz sigma 0.08, accel noise 1.0 m/s2")
    print("%-58s %-18s %-18s" % ("case", "cruise speed est/true", "distance est/true"))
    for name, kw in (("baseline: no bias, no attitude error, flow scale 1", {}),
                     ("accel bias 0.2 m/s2 forward", dict(acc_bias=(0, 0.2))),
                     ("attitude error 1 deg (gravity leak 0.17 m/s2)", dict(att_err_deg=1.0)),
                     ("attitude error 2 deg", dict(att_err_deg=2.0)),
                     ("flow variance scale 5 (low quality)", dict(flow_scale=5.0)),
                     ("flow variance scale 20 (max)", dict(flow_scale=20.0)),
                     ("scale 20 + attitude error 1 deg", dict(flow_scale=20.0, att_err_deg=1.0)),
                     ("scale 20 + bias 0.2 + att err 1 deg", dict(flow_scale=20.0, acc_bias=(0, 0.2), att_err_deg=1.0)),
                     ("yaw 60 deg, scale 5, att err 1 deg", dict(flow_scale=5.0, att_err_deg=1.0, yaw_deg=60)),
                     ("flow only every 10 Hz, scale 5", dict(flow_scale=5.0, flow_hz=10))):
        r = [run(seed=s, **kw) for s in (1, 2, 3)]
        print("%-58s %5.3f / %5.3f       %5.2f / %5.2f m" % (name, np.mean([x["mean_est"] for x in r]), r[0]["mean_true"], np.mean([x["dist_est"] for x in r]), r[0]["dist_true"]))
