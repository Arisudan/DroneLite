"""Scripted relative moves (nimbus_core/moves.py + the GCS autonomy): validation, the leg tracker with a lagged speed loop, safety stops, and the whole path through the simulated FC (firmware v4.9 model)."""
import dataclasses
import math
import os
import tempfile
import time
import unittest

from nimbus_core import fc_hold_model as M
from nimbus_core import moves as MV
from nimbus_core import settings as S
from nimbus_core.core import NimbusCore
from nimbus_pc.mapper import MODE_VEL_TICKS

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
V49 = os.path.join(ROOT, "tools_scripts", "fc_hold_sim", "libhh_v49.so")


class TestValidate(unittest.TestCase):
    def test_accepts_and_rejects(self):
        ok, why = MV.validate([(1.0, 0.0), (0.0, 0.5)], 0.15); self.assertEqual(why, ""); self.assertEqual(len(ok), 2)
        for legs, spd in (([], 0.15), ([(4.0, 0.0)], 0.15), ([(1, 0)], 0.6), ([(1, 0)], 0.01), ([(float("nan"), 0)], 0.15), ([("a", 0)], 0.15), ([(0.0, 0.01)], 0.15),
                          ([(3, 0)] * 4, 0.15), ([(1, 0)] * 7, 0.15)):
            r, why = MV.validate(legs, spd); self.assertIsNone(r, (legs, spd)); self.assertTrue(why)
        r, _ = MV.validate([(1.0, 0.0), (0.0, 0.0), (0.0, 0.5)], 0.15); self.assertEqual(len(r), 2)           # an empty row is skipped

    def test_defaults_file_round_trip_and_missing_file(self):
        d = tempfile.mkdtemp(); p = os.path.join(d, "moves.json")
        self.assertEqual(MV.load_defaults(p), ([], 0.15))                                       # missing file: empty list, not a fixed distance
        MV.save_defaults([(1.0, 0.0), (0.0, -0.5)], 0.2, p); legs, spd = MV.load_defaults(p)
        self.assertEqual(legs, [(1.0, 0.0), (0.0, -0.5)]); self.assertAlmostEqual(spd, 0.2)
        legs, spd = MV.load_defaults(MV.DEFAULT_PATH); self.assertTrue(legs)                     # the shipped config/moves.json holds the example legs


def _fly(tracker, lag=0.6, delay=0.2, dt=0.02, t_max=90.0, vscale=1.0, gain=1.0, drift=(0.0, 0.0)):
    """The FC speed loop as a first-order lag + delay on the wanted speed; the tracker integrates the (scaled) speed it is told."""
    t = 0.0; vf = vr = 0.0; q = []; n_d = int(delay / dt); maxv = 0.0; track = []
    while t < t_max and tracker.state == "running":
        t += dt; tracker.feed(t, (vf + drift[0]) * vscale, (vr + drift[1]) * vscale); cf, cr = tracker.step(t); q.append((cf, cr))        # drift: a constant real push (wind, trim) the drone does not know about
        a, b = q.pop(0) if len(q) > n_d else (0.0, 0.0); a *= gain; b *= gain                     # gain: the real speed is gain x the commanded one (12-03: 0.11-0.19 m/s for a 0.10 m/s command)
        vf += (a - vf) * dt / lag; vr += (b - vr) * dt / lag; maxv = max(maxv, math.hypot(vf, vr)); track.append((t, vf + drift[0], vr + drift[1]))
    t_end = t
    while t < t_end + 6.0:                                                                      # after the move: the FC speed loop keeps gliding down (the drone holds at the end point)
        t += dt; a, b = q.pop(0) if q else (0.0, 0.0); a *= gain; b *= gain; vf += (a - vf) * dt / lag; vr += (b - vr) * dt / lag; track.append((t, vf, vr))
    return t_end, maxv, track


class TestTracker(unittest.TestCase):
    def test_two_legs_finish_in_order_without_overshooting_the_speed(self):
        tr = MV.MoveTracker([(1.0, 0.0), (0.0, 0.5)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); t, maxv, track = _fly(tr)
        self.assertEqual(tr.state, "done", tr.reason); self.assertLess(maxv, 0.15 + 0.03)       # never above the set speed (+ lag)
        x = sum(v * 0.02 for _, v, _r in track); y = sum(r * 0.02 for _, _v, r in track)         # the flown path (true speeds)
        self.assertAlmostEqual(x, 1.0, delta=0.2); self.assertAlmostEqual(y, 0.5, delta=0.2)
        self.assertGreater(t, 1.0 / 0.15)                                                        # it takes about the planned time, not a jump

    def test_leg_direction_signs(self):
        for leg in ((-0.6, 0.0), (0.0, -0.6), (0.4, 0.4)):
            tr = MV.MoveTracker([leg], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); _t, _m, track = _fly(tr); self.assertEqual(tr.state, "done")
            x = sum(v * 0.02 for _, v, _r in track); y = sum(r * 0.02 for _, _v, r in track)
            self.assertAlmostEqual(x, leg[0], delta=0.2); self.assertAlmostEqual(y, leg[1], delta=0.2)

    CL = {"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0, "closed_loop": 1.0, "glide_s": 1.6, "cross_gain": 0.5, "cross_max": 0.06}
    OL = {"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}

    @staticmethod
    def _flown(track):
        return sum(v * 0.02 for _, v, _r in track), sum(r * 0.02 for _, _v, r in track)

    def test_closed_loop_ends_on_the_real_distance_whatever_the_speed_gain(self):
        """The same 0.5 m leg with a drone that really flies 0.5x / 1.0x / 1.6x the commanded speed: closed loop lands near 0.5 m each time, open loop does not."""
        for gain in (0.5, 1.0, 1.6):
            tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.CL); _t, _m, track = _fly(tr, gain=gain); x, y = self._flown(track)
            self.assertEqual(tr.state, "done", (gain, tr.reason)); self.assertAlmostEqual(x, 0.5, delta=0.12, msg=f"closed loop gain {gain}: {x:.2f}"); self.assertAlmostEqual(y, 0.0, delta=0.05)
        tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.OL); _t, _m, track = _fly(tr, gain=1.6); x, _y = self._flown(track)
        self.assertGreater(x, 0.7)                                                                  # the open-loop leg overshoots by the gain (what the drone did on 12-03)

    def test_closed_loop_works_on_both_axes_and_diagonals(self):
        for leg in ((-0.6, 0.0), (0.0, 0.5), (0.0, -0.5), (0.4, 0.4)):
            tr = MV.MoveTracker([leg], 0.10, cal=self.CL); _t, _m, track = _fly(tr, gain=1.4); x, y = self._flown(track)
            self.assertEqual(tr.state, "done", (leg, tr.reason)); self.assertAlmostEqual(x, leg[0], delta=0.14, msg=str(leg)); self.assertAlmostEqual(y, leg[1], delta=0.14, msg=str(leg))

    def test_closed_loop_two_legs_do_not_carry_error_into_each_other(self):
        tr = MV.MoveTracker([(0.5, 0.0), (0.5, 0.0)], 0.10, cal=self.CL); _t, _m, track = _fly(tr, gain=1.6); x, _y = self._flown(track)
        self.assertEqual(tr.state, "done", tr.reason); self.assertAlmostEqual(x, 1.0, delta=0.2)

    def test_closed_loop_dead_speed_estimate_fails_the_leg_and_stops_commanding(self):
        tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.CL); _t, _m, track = _fly(tr, vscale=0.0); x, _y = self._flown(track)
        self.assertEqual(tr.state, "failed"); self.assertIn("shows only", tr.reason); self.assertLess(x, 1.6 * 0.5 + 0.2 + 0.3)     # never flies on without bound

    def test_closed_loop_default_calibration_and_the_switch(self):
        self.assertEqual(MV.CAL_DEFAULT["closed_loop"], 1.0); d = tempfile.mkdtemp(); p = os.path.join(d, "m.json")
        open(p, "w").write('{"closed_loop": 0, "glide_s": 9}'); c = MV.load_calibration(p); self.assertEqual(c["closed_loop"], 0.0); self.assertEqual(c["glide_s"], 3.0)      # switch off honoured, glide clamped
        self.assertTrue(MV.MoveTracker([(0.5, 0.0)], 0.1, cal=dict(self.CL)).closed); self.assertFalse(MV.MoveTracker([(0.5, 0.0)], 0.1, cal=dict(self.OL)).closed)

    def test_cross_track_correction_cancels_a_sideways_drift_during_a_leg(self):
        """A forward leg with a constant 0.03 m/s push to the right: without the correction the drone ends ~0.3 m to the right of the line, with it close to the line."""
        no = dict(self.CL, cross_gain=0.0); tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=no); t_end, _m, track = _fly(tr, drift=(0.0, 0.03))
        y_no = sum(r * 0.02 for t, _v, r in track if t <= t_end); self.assertGreater(y_no, 0.15)
        tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.CL); t_end, _m, track = _fly(tr, drift=(0.0, 0.03))
        x = sum(v * 0.02 for t, v, _r in track if t <= t_end); y = sum(r * 0.02 for t, _v, r in track if t <= t_end)
        self.assertEqual(tr.state, "done", tr.reason); self.assertLess(abs(y), 0.12, f"sideways {y:.2f}"); self.assertAlmostEqual(x, 0.5, delta=0.15)

    def test_cross_track_correction_works_for_a_right_leg_and_both_drift_signs_and_stays_capped(self):
        for leg, drift in (((0.0, 0.5), (0.03, 0.0)), ((0.0, 0.5), (-0.03, 0.0)), ((0.5, 0.0), (0.0, -0.03))):
            tr = MV.MoveTracker([leg], 0.10, cal=self.CL); biggest = 0.0; t = 0.0; vf = vr = 0.0
            t_end, _m, track = _fly(tr, drift=drift)
            cross = sum((r if leg[1] == 0 else v) * 0.02 for t_, v, r in track if t_ <= t_end)             # the sideways component (right for a forward leg, forward for a right leg)
            self.assertLess(abs(cross), 0.14, (leg, drift, cross))
        tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.CL); tr.feed(1.0, 0.0, 0.0); tr.dy = 5.0              # absurd sideways error: the correction is still capped
        cf, cr = tr.step(1.02); self.assertLessEqual(abs(cr), tr.cross_max + 1e-9)

    def test_open_loop_never_commands_sideways(self):
        tr = MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.OL); t = 0.0; vf = vr = 0.0
        for _ in range(200):
            t += 0.02; tr.feed(t, 0.0, 0.4); cf, cr = tr.step(t); self.assertEqual(cr, 0.0)

    def test_presets_and_acceleration_limits_follow_the_speed(self):
        self.assertEqual(MV.MAX_SPEED_MPS, 0.49); self.assertEqual(MV.PRESETS["Slow"], (0.25, 0.35, 0.8)); self.assertEqual(MV.PRESETS["Fast"], (0.48, 0.80, 2.0))
        a0, j0 = MV.limits_for_speed(0.10); a1, j1 = MV.limits_for_speed(0.25); a2, j2 = MV.limits_for_speed(0.35); a3, j3 = MV.limits_for_speed(0.48); a4, j4 = MV.limits_for_speed(0.42)
        self.assertEqual((a0, j0), (0.35, 0.8)); self.assertEqual((a1, j1), (0.35, 0.8)); self.assertEqual((a2, j2), (0.55, 1.25)); self.assertEqual((a3, j3), (0.80, 2.0)); self.assertTrue(0.55 < a4 < 0.80 and 1.25 < j4 < 2.0)
        self.assertEqual(MV.MoveTracker([(0.5, 0.0)], 0.10, cal=self.CL).accel, 0.35); self.assertEqual(MV.MoveTracker([(1.0, 0.0)], 0.48, cal=self.CL).accel, 0.80)

    def test_fast_legs_stop_on_the_measured_distance(self):
        for speed, gain, dist in ((0.35, 1.3, 1.0), (0.48, 1.2, 1.5), (0.48, 0.8, 1.0)):
            tr = MV.MoveTracker([(dist, 0.0)], speed, cal=self.CL); _t, maxv, track = _fly(tr, gain=gain); x, y = self._flown(track)
            self.assertEqual(tr.state, "done", (speed, tr.reason)); self.assertAlmostEqual(x, dist, delta=0.2, msg=f"speed {speed} gain {gain}: {x:.2f} for {dist}"); self.assertAlmostEqual(y, 0.0, delta=0.1)

    def test_a_short_telemetry_gap_keeps_the_command_and_the_ramp(self):
        """12-03: a 0.9 s gap in the FC speed at 0.35 m/s must not zero the command and restart the ramp. Feed a 0.9 s gap in the middle of a leg: the leg still ends near its distance."""
        tr = MV.MoveTracker([(1.0, 0.0)], 0.35, cal=self.CL); dt = 0.02; t = 0.0; vf = vr = 0.0; q = []; n_d = int(0.2 / dt); x = 0.0; mid = None; pre = 0.0
        while t < 60.0 and tr.state == "running":
            t += dt
            gap = 2.4 <= t <= 3.3
            if not gap: tr.feed(t, vf, vr)
            cf, cr = tr.step(t); q.append((cf, cr))
            if gap and mid is None: mid = cf
            if gap: pre = max(pre, cf)
            a, b = q.pop(0) if len(q) > n_d else (0.0, 0.0); vf += (a - vf) * dt / 0.6; vr += (b - vr) * dt / 0.6; x += vf * dt
        self.assertEqual(tr.state, "done", tr.reason); self.assertGreater(pre, 0.2)                    # the command kept running through the gap (it did not drop to 0)
        for _ in range(int(6.0 / dt)): t += dt; a, b = q.pop(0) if q else (0.0, 0.0); vf += (a - vf) * dt / 0.6; x += vf * dt
        self.assertAlmostEqual(x, 1.0, delta=0.25)

    def test_the_fast_speed_command_never_reaches_the_value_the_fc_rejects(self):
        from nimbus_pc import mapper as MP
        for v in (0.1, 0.25, 0.35, 0.48, 0.49, 0.50, 0.6, -0.49, -0.6):
            ticks = MP.vel_to_ticks(v); fc_us = 5 * ticks // 8 + 881                                    # Betaflight CRSF: tick * 5 / 8 + 881
            self.assertTrue(1000 <= fc_us <= 2000, (v, ticks, fc_us))

    def test_the_speed_estimate_does_not_change_the_distance_it_is_open_loop(self):
        for vs in (0.25, 0.4, 0.8, 1.25):                                                      # the FC speed reads 75 % low ... 25 % high: the flown distance stays the commanded 1.0 m
            tr = MV.MoveTracker([(1.0, 0.0)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); _t, _m, track = _fly(tr, vscale=vs)
            self.assertEqual(tr.state, "done"); self.assertAlmostEqual(sum(v * 0.02 for _, v, _r in track), 1.0, delta=0.06, msg=f"vscale {vs}")

    def test_calibration_scale_and_coast_set_the_flown_distance_per_axis(self):
        tr = MV.MoveTracker([(1.0, 0.0), (0.0, 1.0)], 0.15, cal={"scale_fwd": 0.8, "scale_right": 1.25, "coast_m": 0.0}); _t, _m, track = _fly(tr)
        x = sum(v * 0.02 for _, v, _r in track); y = sum(r * 0.02 for _, _v, r in track)
        self.assertAlmostEqual(x, 0.8, delta=0.06); self.assertAlmostEqual(y, 1.25, delta=0.06)         # real = commanded x scale: the operator measures with a tape and sets the scale
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.2}); _t, _m, track = _fly(tr)
        self.assertAlmostEqual(sum(v * 0.02 for _, v, _r in track), 0.8, delta=0.06)                    # the command stops 0.2 m early (the drone glides the rest)

    def test_calibration_file_is_read_clamped_and_kept_when_the_legs_are_saved(self):
        d = tempfile.mkdtemp(); p = os.path.join(d, "moves.json")
        import json
        json.dump({"speed_mps": 0.1, "legs": [], "scale_fwd": 0.9, "scale_right": 9.0, "coast_m": -1.0}, open(p, "w"))
        self.assertEqual(MV.load_calibration(p), {"scale_fwd": 0.9, "scale_right": 3.0, "coast_m": 0.0, "closed_loop": 1.0, "glide_s": 2.0, "cross_gain": 0.5, "cross_max": 0.06})   # clamped to the allowed range; the closed-loop keys keep their defaults
        self.assertEqual(MV.load_calibration(os.path.join(d, "none.json")), dict(MV.CAL_DEFAULT))
        MV.save_defaults([(1.0, 0.5)], 0.12, p); k = json.load(open(p)); self.assertEqual((k["scale_fwd"], k["coast_m"]), (0.9, -1.0))   # saving the legs never drops the calibration keys
        self.assertEqual(MV.load_defaults(p), ([(1.0, 0.5)], 0.12))

    def test_a_runaway_fc_reading_fails_the_move(self):
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); t = 0.0
        while t < 30 and tr.state == "running": t += 0.02; tr.feed(t, 0.8, 0.0); tr.step(t)               # the FC claims 0.8 m/s forward the whole time
        self.assertEqual(tr.state, "failed"); self.assertIn("FC reports", tr.reason)

    def test_no_speed_data_stops_and_fails(self):
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15); tr.feed(0.0, 0.0, 0.0)
        for k in range(1, 200): tr.step(k * 0.02)                                               # 4 s without any feed
        self.assertEqual(tr.state, "failed"); self.assertIn("no speed data", tr.reason); self.assertEqual(tr.step(5.0), (0.0, 0.0))

    def test_a_drone_that_does_not_move_still_ends_at_the_planned_time(self):
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); t = 0.0
        while t < 60 and tr.state == "running": t += 0.02; tr.feed(t, 0.0, 0.0); tr.step(t)
        self.assertEqual(tr.state, "done"); self.assertLess(t, 1.0 / 0.15 + 4.0)                         # no FC speed needed to end: the command ends by itself

    def test_cancel_stops_commanding(self):
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15); tr.feed(0.0, 0.0, 0.0); tr.step(0.02); tr.cancel("operator")
        self.assertEqual(tr.state, "failed"); self.assertEqual(tr.step(0.04), (0.0, 0.0))

    def test_under_reading_ekf_does_not_extend_or_stop_the_leg_early(self):
        tr = MV.MoveTracker([(1.0, 0.0)], 0.15, cal={"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0}); _t, _m, track = _fly(tr, vscale=0.4)           # the EKF reads 60 % low (the real floor)
        self.assertEqual(tr.state, "done"); self.assertAlmostEqual(sum(v * 0.02 for _, v, _r in track), 1.0, delta=0.06)

@unittest.skipUnless(M.lib_path() and os.path.exists(V49), "simulator library missing")
class TestMoveThroughTheGcsSimulator(unittest.TestCase):
    def _wait(self, core, cond, timeout, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            core.tick(); time.sleep(0.01)
            if cond(): return
        self.fail("timeout: " + what)

    def test_refusals_then_forward_one_metre_and_right_half_a_metre(self):
        old = M.LIB_CANDIDATES; M.LIB_CANDIDATES = (V49,)
        core = NimbusCore(); d = core.director; au = d._au
        st = dataclasses.replace(au.settings, hover_height=0.5, ceiling_m=1.5, thr_hover0=0.66, thr_max=0.85, measured=True, batt_ref_v=13.8, profile="fc")
        self.assertTrue(d.apply_settings(st, persist=False).ok)
        core.connect_sim(params=dataclasses.replace(S.plant_params(st), hover_thr=0.72), ctrl_delay_s=0.1)
        try:
            self._wait(core, lambda: d.preflight_input().get("range_m") is not None and (d.preflight_input().get("link_lq") or 0) > 0, 20, "telemetry")
            for _ in range(400): core.tick(); time.sleep(0.01)
            self.assertFalse(d.move([(1.0, 0.0)], 0.15).ok)                                      # on the ground: refused
            self.assertTrue(d.arm().ok); self._wait(core, lambda: d.state().phase == "armed", 25, "armed")
            self.assertTrue(d.takeoff(0.5).ok); self._wait(core, lambda: d.state().phase == "holding", 100, "holding")
            for _ in range(600): core.tick(); time.sleep(0.01)
            self.assertFalse(d.move([(5.0, 0.0)], 0.15).ok); self.assertFalse(d.move([(1.0, 0.0)], 0.9).ok); self.assertFalse(d.move([], 0.15).ok)
            sim = core.sess.sim; x0, y0 = sim.x, sim.y
            self.assertTrue(d.move([(1.0, 0.0), (0.0, 0.5)], 0.15).ok)
            self.assertFalse(d.move([(1.0, 0.0)], 0.15).ok)                                     # already running
            self.assertFalse(d.explore(True).ok)                                                # EXPLORE refused while a move runs
            c = au.controls(time.monotonic()); self.assertEqual(c.aux7, MODE_VEL_TICKS)         # the velocity mode is selected
            t0 = time.monotonic(); seen_leg2 = False
            while time.monotonic() - t0 < 80 and au.move is not None:
                core.tick(); time.sleep(0.01); seen_leg2 = seen_leg2 or au.move_status()["leg"] == 2
            self.assertIsNone(au.move, "the move should have finished"); self.assertTrue(seen_leg2)
            for _ in range(500): core.tick(); time.sleep(0.01)                                  # settle: the FC brakes and holds
            dx, dy = sim.x - x0, sim.y - y0
            self.assertAlmostEqual(dx, 1.0, delta=0.35); self.assertAlmostEqual(dy, 0.5, delta=0.35)     # the sim speed estimate is not perfect
            self.assertLess(math.hypot(sim.vx, sim.vy), 0.08); self.assertLess(abs(sim.z - 0.5), 0.25)
            self.assertTrue(d.move([(0.5, 0.0)], 0.1).ok); d.land()                              # a second move starts; LAND cancels it
            core.tick(); self.assertIsNone(au.move)
        finally:
            core.disconnect(); M.LIB_CANDIDATES = old

    def test_depth_obstacle_stops_forward_move(self):
        from nimbus_core.core import NimbusCore
        from nimbus_core.moves import MoveTracker
        from nimbus_pc.hover.controller import HoverState
        from nimbus_pc.sender import Controls
        core = NimbusCore(); au = core.autonomy
        au.phase = "flying"; au.ctl.state = HoverState.HOVER; au.flight_mode = "pos_hold"
        now = time.monotonic()
        au._kin = (now, 0.0, 0.0, True, True)
        ok, _ = au.start_move([(1.0, 0.0)], 0.15)
        self.assertTrue(ok)
        # stale obstacle reading (> 0.8 s old) does not stop
        au.feed_depth_obstacle(now - 2.0, 0.45)
        au._move_cmd(now, Controls())
        self.assertIsNotNone(au.move)
        # fresh obstacle < 0.80 m stops forward move immediately
        au.feed_depth_obstacle(now, 0.62)
        au._move_cmd(now + 0.02, Controls())
        self.assertIsNone(au.move)
        self.assertIn("obstacle 0.62 m ahead", au.move_text)
        # backward/right-only leg ignores forward obstacle
        au._kin = (now + 0.1, 0.0, 0.0, True, True)
        ok, _ = au.start_move([(-0.5, 0.0)], 0.15)
        self.assertTrue(ok)
        au.feed_depth_obstacle(now + 0.1, 0.50)
        au._move_cmd(now + 0.12, Controls())
        self.assertIsNotNone(au.move)
        au.abort()
        self.assertIsNone(au.move)


if __name__ == "__main__":
    unittest.main()
