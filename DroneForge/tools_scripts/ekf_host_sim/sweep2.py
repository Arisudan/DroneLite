import sys; sys.path.insert(0, "/home/htic/Music/DroneForge/tools_scripts/ekf_host_sim")
from replay_qb import *
raw = (-0.0406, -0.0317)
for name, q in (("A Mahony", rr.qM), ("B CSV att", rr.qC)):
    for qb in (2e-4, 3e-4, 5e-4, 1e-3, 1e-2):
        ts, est = run(q, rr.acc, qb); s = rr.stats(ts, est)
        print("%-10s Qb %.0e  mean f/r %+.4f %+.4f (%3.0f%% / %3.0f%%) rms %.3f %.3f disp %+.3f %+.3f" % (name, qb, *s["mean"], 100*s["mean"][0]/raw[0], 100*s["mean"][1]/raw[1], *s["rms"], *s["disp"]))
for qv in (1e-4, 1e-3, 1e-2):
    ts, est = run(rr.qC, rr.acc, 0.0, qv); s = rr.stats(ts, est); print("B Qb 0 Qv %.0e mean %+.4f %+.4f" % (qv, *s["mean"]))
