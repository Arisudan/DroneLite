"""Experiment table for the slow-drift report. SIMULATION ONLY. Reports mean EKF forward / left speed over the last 30 s of a 60 s run (5 seeds), plus applied fraction of flow updates."""
import numpy as np, slow_drift_sim as S
def row(label, v, **kw):
    f, l, sd, ap = S.summarize(label, None, vf=-v, vl=-v, **kw)
    print("%-44s true %+.3f | est fwd %+.4f left %+.4f (sd %.4f) | applied %.0f%%" % (label, -v, f, l, sd, 100 * ap))
import sys
for mode, ns in (("noisy_round", 11.0), ("dither", 0.0), ("round", 0.0)):
    print("=== quantiser: %s noise %s ===" % (mode, ns))
    for v in (0.0, 0.02, 0.04, 0.06, 0.10, 0.15):
        row("shipped (gate+qscale+Q=0)", v, mode=mode, noise_sigma=ns)
    for lab, kw in (("gate off", dict(gate=0)), ("quality scale 1", dict(qscale=0)), ("flow var x0.1", dict(varmult=0.1)),
                    ("gate off+qscale1+var x0.1", dict(gate=0, qscale=0, varmult=0.1)), ("Qvel 1e-6", dict(qvel=1e-6)), ("Qvel 1e-4", dict(qvel=1e-4))):
        row(lab, 0.04, mode=mode, noise_sigma=ns, **kw)
