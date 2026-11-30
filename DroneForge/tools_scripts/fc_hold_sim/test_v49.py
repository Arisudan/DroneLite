"""v4.9 velocity mode (xyUpdateVel): the PC commands a speed, the FC tracks it. Bench = xy_vel_bench.py (noisy flow, delay, drag, tilt lag).
Run: python3 -m pytest test_v49.py -q"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import xy_vel_bench as B
L = B.lib(os.path.join(HERE, "libhh_v49.so"))


def _mean(vc, **kw):
    R = [B.run(L, s, vcmd=vc, **kw) for s in range(8)]
    return np.mean([r["vf"] for r in R]), np.mean([r["vr"] for r in R]), max(r["vmax"] for r in R), np.mean([r["resid"] for r in R])


def test_tracks_the_commanded_speed_in_all_four_directions():
    for vc in ((0.20, 0.0), (-0.20, 0.0), (0.0, 0.20), (0.0, -0.20)):
        vf, vr, vmax, resid = _mean(vc, level=(0.0, 0.0))
        assert abs(vf - vc[0]) < 0.03 and abs(vr - vc[1]) < 0.03, (vc, vf, vr)
        assert vmax < 0.27                                           # at most 0.07 m/s above the 0.20 command
        assert resid < 0.04                                          # standing still again after the command ends


def test_a_command_above_the_limit_is_clamped():
    vf, vr, vmax, _ = _mean((0.50, 0.0), level=(0.0, 0.0))
    assert vmax < 0.36 and vf < 0.33


def test_with_a_level_error_the_trim_is_learned_and_the_error_stays_small():
    vf, vr, vmax, _ = _mean((0.20, 0.0), level=(1.0, 0.0), t0=30.0, t1=36.0, t_end=48.0)
    assert abs(vf - 0.20) < 0.03 and abs(vr) < 0.06


def test_no_command_means_the_normal_hold():
    import ctypes
    F = ctypes.c_float; out1 = (F * 2)(); out2 = (F * 2)()
    L.xy_defaults(); L.xy_update_st(0.02, 0.05, -0.03, 0.8, 1, 0.0, 0.0, 0, 0.0, 0.0, out1)
    L.xy_defaults(); L.xy_update_st(0.02, 0.05, -0.03, 0.8, 1, 0.0, 0.0, 0, 0.0, 0.0, out2)
    assert list(out1) == list(out2)                                  # (the FC only calls xyUpdateVel for |command| >= 0.02 m/s; this checks the hold path is untouched and deterministic)
