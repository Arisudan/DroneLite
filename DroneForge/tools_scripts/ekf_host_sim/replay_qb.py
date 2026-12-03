"""Accel-bias process-noise sweep (OFFLINE SIMULATION). Units: Qb in (m/s^2)^2/s, added to P[bias_i,bias_i] as Qb*dt each 500 Hz predict (libekf_host3.so)."""
import ctypes, sys, math, numpy as np
sys.path.insert(0, "/home/htic/Music/DroneForge/tools_scripts/ekf_host_sim")
import replay_real as rr
fl = ctypes.c_float; L = ctypes.CDLL(rr.HERE + "libekf_host3.so")
L.h_init.argtypes = [fl]; L.h3_predict.argtypes = [fl]*10; L.h2_flow.argtypes = [fl]*11; L.h2_flow.restype = ctypes.c_int
L.h_body.argtypes = [fl]*4 + [ctypes.POINTER(fl)]; L.h_set_opts.argtypes = [ctypes.c_int, ctypes.c_int, fl]; L.h3_bias.argtypes = [ctypes.c_int]; L.h3_bias.restype = fl
def run(q, accin, qb, qv=0.0, flow=True):
    L.h_init(1e-2); L.h_set_opts(1, 1, 1.0); out = (fl*2)(); ts = []; est = []; nxt = 0.0
    for k in range(rr.nb):
        L.h3_predict(*accin[k], *q[k], rr.DT, qb, qv)
        if rr.tg[k] >= nxt:
            nxt += 0.02
            j = np.searchsorted(rr.ct, rr.tg[k] + rr.OFF, side="right") - 1
            if j >= 0 and rr.cok[j] == 1 and rr.crng[j] > 0 and not np.isnan(rr.cf[j]):
                alt = rr.crng[j]*100.0; L.h2_flow(rr.cr[j]/(alt*1e-4), rr.cf[j]/(alt*1e-4), alt, rr.cq[j], *rr.gyr[k], *q[k])
            L.h_body(*q[k], out); ts.append(rr.tg[k]); est.append((out[0], out[1]))
    return np.array(ts), np.array(est)
if __name__ == "__main__":
    P = print; raw = (-0.0406, -0.0317)
    P("raw flow mean fwd %.4f right %.4f disp -1.829 -1.434 | FC logged mean -0.0039 +0.0018 disp -0.155 +0.104" % raw)
    for name, q in (("A Mahony", rr.qM), ("B CSV att", rr.qC)):
        for qb in (0, 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4):
            ts, est = run(q, rr.acc, qb); s = rr.stats(ts, est)
            P("%-10s Qb %.0e  mean f/r %+.4f %+.4f (%3.0f%% / %3.0f%% of flow) rms %.3f %.3f disp %+.3f %+.3f" % (name, qb, *s["mean"], 100*s["mean"][0]/raw[0], 100*s["mean"][1]/raw[1], *s["rms"], *s["disp"]))
