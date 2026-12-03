"""Fit the quantiser model to the real hover histogram (60% 0, 26% -20, 7.5% +20, 2.4% -40). height 0.5 m +-0.15 m bobbing. SIMULATION ONLY."""
import numpy as np
tgt = {-40: .024, -20: .26, 0: .60, 20: .075}; rng = np.random.default_rng(0); N = 200000
h = 0.5 + 0.15 * np.sin(rng.uniform(0, 2 * np.pi, N))
def H(x, mode, ns):
    if mode == "dither": q = 20 * np.floor(x / 20 + rng.random(N))
    elif mode == "round": q = 20 * np.round(x / 20)
    else: q = 20 * np.round((x + rng.normal(0, ns, N)) / 20)
    return {k: float((q == k).mean()) for k in (-40, -20, 0, 20, 40)}
def err(hh): return sum((hh[k] - tgt[k]) ** 2 for k in tgt) + hh[40] ** 2 + hh.get(-60, 0) ** 2
for mode in ("round", "dither", "noisy_round"):
    best = None
    for v in np.arange(0.01, 0.07, 0.005):
        for ns in ((0,) if mode != "noisy_round" else (3, 5, 7, 9, 11, 13)):
            x = -v / h * 100.0; hh = H(x, mode, ns); e = err(hh)
            if best is None or e < best[0]: best = (e, v, ns, hh)
    print(mode, "best v=%.3f m/s noise=%s err=%.4f" % (best[1], best[2], best[0]), {k: round(x, 3) for k, x in best[3].items()})
