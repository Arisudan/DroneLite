"""Rate ablation + candidate patch (block averaging before the update, variance/N) check. SIMULATION ONLY."""
import numpy as np, slow_drift_sim as S
def cell(v, **kw):
    r = [S.run(vf=-v, vl=-v, seed=s, **kw) for s in (1, 2, 3, 4, 5)]
    return "%+.4f/%+.4f" % (np.mean([x["fwd"] for x in r]), np.mean([x["left"] for x in r]))
print("-- update-rate ablation (noisy_round 11), true 0.04, est fwd/left")
for fe, hz in ((10, 50), (20, 25), (50, 10), (100, 5)):
    S.FLOW_EVERY = fe; print("flow %2d Hz: %s" % (hz, cell(0.04, mode="noisy_round", noise_sigma=11)))
S.FLOW_EVERY = 10
print("-- candidate patch: average N flow samples then one update (variance scale / N); est fwd/left")
for mode, ns in (("noisy_round", 11.0), ("dither", 0.0), ("round", 0.0)):
    for patch in (None, dict(avg=5), dict(avg=10)):
        print("%-12s %-12s" % (mode, patch), "  ".join("v=%.2f %s" % (v, cell(v, mode=mode, noise_sigma=ns, patch=patch)) for v in (0.0, 0.02, 0.04, 0.10, 0.15)))
