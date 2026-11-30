"""EXPLORE velocity mode, PC side (firmware v4.9): explorer wish -> speed on CH12 / CH16 with CH11 = 1700 us; stale = zero speed (the FC brakes and holds); caps; the tool; the sim FC model."""
import dataclasses
import json
import os
import sys
import time
import unittest

from nimbus_core import fc_hold_model as M
from nimbus_core import settings as S
from nimbus_core.core import NimbusCore
from nimbus_core.steering import MAX_TILT_STICK, STALE_S, VEL_MAX_MPS, SteerLink
from nimbus_pc.mapper import MODE_VEL_TICKS, us_to_ticks, vel_to_ticks

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools_scripts"))
V49 = os.path.join(ROOT, "tools_scripts", "fc_hold_sim", "libhh_v49.so")


def us(ticks): return 5.0 * ticks / 8.0 + 880.0


class TestMapper(unittest.TestCase):
    def test_ticks(self):
        self.assertAlmostEqual(us(MODE_VEL_TICKS), 1700.0, delta=1.0)             # inside the FC's 1600..1800 us window
        self.assertAlmostEqual(us(vel_to_ticks(0.0)), 1500.0, delta=1.0)
        self.assertAlmostEqual(us(vel_to_ticks(0.15)), 1650.0, delta=1.0)           # 1 us = 1 mm/s
        self.assertAlmostEqual(us(vel_to_ticks(-0.15)), 1350.0, delta=1.0)
        self.assertEqual(vel_to_ticks(9.0), vel_to_ticks(VEL_MAX_MPS))              # capped in the GCS
        self.assertAlmostEqual(us(vel_to_ticks(VEL_MAX_MPS)), 1750.0, delta=1.0)


class TestSteerVel(unittest.TestCase):
    def test_sticks_read_as_speed_and_explicit_speed(self):
        s = SteerLink(port=0)
        s.feed(json.dumps({"roll": MAX_TILT_STICK, "pitch": -MAX_TILT_STICK / 2, "yaw": 0.2}).encode(), now=1.0)
        vf, vr, yw = s.latest_vel(1.0)
        self.assertAlmostEqual(vf, -VEL_MAX_MPS / 2); self.assertAlmostEqual(vr, VEL_MAX_MPS); self.assertAlmostEqual(yw, 0.2)
        s.feed(json.dumps({"vf": 9.0, "vr": -0.1}).encode(), now=2.0)                # explicit speeds, capped
        vf, vr, _ = s.latest_vel(2.0); self.assertAlmostEqual(vf, VEL_MAX_MPS); self.assertAlmostEqual(vr, -0.1)
        self.assertIsNone(s.latest_vel(2.0 + STALE_S + 0.01))                         # stale
        s.feed(b'{"vf": NaN, "vr": "x"}', now=3.0); self.assertEqual(s.latest_vel(3.0)[:2], (0.0, 0.0))
        s.feed(b'{"done": true}', now=4.0); self.assertIsNone(s.latest_vel(4.0))


class TestSteerTool(unittest.TestCase):
    def test_plan_parse_and_send(self):
        import steer_test as T
        self.assertEqual(T.parse_plan("f0.15:3,0:2,r-0.1:1"), [(0.15, 0.0, 3.0), (0.0, 0.0, 2.0), (0.0, -0.1, 1.0)])
        with self.assertRaises(ValueError): T.parse_plan("0.15:3")
        sent = []
        class Sock:
            def settimeout(self, t): pass
            def sendto(self, b, a): sent.append(json.loads(b.decode()))
            def recvfrom(self, n): return json.dumps({"explore": True}).encode(), ("x", 1)
        t = [0.0]
        def clock(): return t[0]
        def sleep(d): t[0] += d
        r = T.run([(0.15, 0.0, 0.5)], sleep=sleep, clock=clock, sock=Sock())
        self.assertTrue(r["explore"])
        self.assertTrue(all(abs(p.get("vf", 0.0)) <= 0.25 for p in sent))
        self.assertEqual(sent[-1].get("done"), True); self.assertEqual(sent[-2]["vf"], 0.0)   # ends with zero, then done
        self.assertEqual(len(T.default_plan(0.15, 3.0)), 8)


@unittest.skipUnless(M.lib_path(), "libhh.so not built (tools_scripts/fc_hold_sim/build.sh)")
class TestExploreVelocityGate(unittest.TestCase):
    def _wait(self, core, d, cond, timeout, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            core.tick(); time.sleep(0.01)
            if cond(): return
        self.fail(f"timeout waiting for {what}: phase {d.state().phase}, {d.state().message}")

    def test_velocity_channels_while_exploring(self):
        core = NimbusCore(); d = core.director; au = d._au
        st = dataclasses.replace(au.settings, hover_height=0.5, ceiling_m=0.8, thr_hover0=0.66, thr_max=0.85, measured=True, batt_ref_v=13.8, profile="fc")
        self.assertTrue(d.apply_settings(st, persist=False).ok)
        core.connect_sim(params=dataclasses.replace(S.plant_params(st), hover_thr=0.72))
        au.steer = SteerLink(port=0)
        try:
            self.assertTrue(au.explore_velocity)                                    # the default
            self._wait(core, d, lambda: d.preflight_input().get("range_m") is not None and (d.preflight_input().get("link_lq") or 0) > 0, 20, "telemetry")
            for _ in range(400): core.tick(); time.sleep(0.01)
            self.assertTrue(d.arm().ok); self._wait(core, d, lambda: d.state().phase == "armed", 25, "armed")
            self.assertTrue(d.takeoff(0.5).ok); self._wait(core, d, lambda: d.state().phase == "holding", 80, "holding")
            self.assertTrue(d.explore(True).ok)
            c = au.controls(time.monotonic())                                       # no packet yet: velocity mode with zero speed = the FC holds
            self.assertEqual(c.aux7, MODE_VEL_TICKS); self.assertEqual((c.aux8, c.aux12), (vel_to_ticks(0.0), vel_to_ticks(0.0)))
            au.steer.feed(json.dumps({"vf": 0.2, "vr": -0.1, "yaw": 0.1}).encode())
            c = au.controls(time.monotonic())
            self.assertEqual((c.roll, c.pitch), (0.0, 0.0))                          # no raw tilt: the FC does the tilting
            self.assertAlmostEqual(c.yaw, 0.1); self.assertEqual(c.aux7, MODE_VEL_TICKS)
            self.assertAlmostEqual(us(c.aux8), 1700.0, delta=1.0); self.assertAlmostEqual(us(c.aux12), 1400.0, delta=1.0)
            self.assertGreater(c.aux5, 172); self.assertTrue(c.arm)                  # height hold request kept
            time.sleep(STALE_S + 0.05)
            c = au.controls(time.monotonic())                                       # stale: speed 0 (brake and hold), yaw centred
            self.assertEqual((c.yaw, c.aux8, c.aux12), (0.0, vel_to_ticks(0.0), vel_to_ticks(0.0)))
            self.assertTrue(d.land().ok); self.assertFalse(au.explore)
            c = au.controls(time.monotonic()); self.assertNotEqual(c.aux7, MODE_VEL_TICKS)   # after LAND the velocity mode is not sent
            self._wait(core, d, lambda: d.state().phase in ("landed", "ready"), 60, "landed")
        finally:
            au.steer.stop(); core.disconnect()


@unittest.skipUnless(os.path.exists(V49), "libhh_v49.so missing")
class TestFcModelVelocity(unittest.TestCase):
    def test_model_tracks_command_like_firmware(self):
        old = M.LIB_CANDIDATES; M.LIB_CANDIDATES = (V49,)
        try:
            m = M.FcHoldModel()
        finally:
            M.LIB_CANDIDATES = old
        m.active = True
        m.set_mode_channel(MODE_VEL_TICKS); m.set_vel_channels(vel_to_ticks(0.2), vel_to_ticks(0.0))
        self.assertTrue(m.vel_mode); self.assertAlmostEqual(m.vref_f, 0.2, delta=0.002)
        m.xy_step(0.02, 0.0, 0.0, 0.5)
        self.assertGreater(abs(m.xy_pitch_deg), 0.5)                                # standing still but told to go: tilts to go
        m.xy_step(0.02, 0.2, 0.0, 0.5); a = abs(m.xy_pitch_deg)
        for _ in range(100): m.xy_step(0.02, 0.2, 0.0, 0.5)
        self.assertLess(abs(m.xy_pitch_deg), 4.01)                                  # the tilt limit
        m.set_vel_channels(vel_to_ticks(0.0), vel_to_ticks(0.0)); m.xy_step(0.02, 0.0, 0.0, 0.5)
        self.assertLess(abs(m.xy_pitch_deg), 0.5); self.assertLess(abs(m.xy_roll_deg), 0.5)   # no command, standing still: the normal hold, no tilt
        m.set_vel_channels(vel_to_ticks(0.0), 1)                                      # a broken channel value: no command
        self.assertEqual(m.vref_r, 0.0)


if __name__ == "__main__":
    unittest.main()


@unittest.skipUnless(os.path.exists(V49), "libhh_v49.so missing")
class TestVelocityThroughTheGcsSimulator(unittest.TestCase):
    """The whole PC path with the v4.9 firmware law in the simulated FC: explorer packet -> SteerLink -> autonomy (CH11 1700 us, CH12 / CH16) -> FC velocity mode -> plant."""

    def test_forward_speed_is_tracked_and_it_stops_when_the_command_stops(self):
        import math
        old = M.LIB_CANDIDATES; M.LIB_CANDIDATES = (V49,)
        core = NimbusCore(); d = core.director; au = d._au
        st = dataclasses.replace(au.settings, hover_height=0.5, ceiling_m=1.5, thr_hover0=0.66, thr_max=0.85, measured=True, batt_ref_v=13.8, profile="fc")
        self.assertTrue(d.apply_settings(st, persist=False).ok)
        core.connect_sim(params=dataclasses.replace(S.plant_params(st), hover_thr=0.72), ctrl_delay_s=0.1)
        au.steer = SteerLink(port=0)
        def run(sec, packet=None):
            t_end = time.monotonic() + sec; n = 0
            while time.monotonic() < t_end:
                core.tick(); time.sleep(0.01); n += 1
                if packet is not None and n % 5 == 0: au.steer.feed(json.dumps(packet).encode())
        try:
            t0 = time.monotonic()
            while time.monotonic() - t0 < 20 and not (d.preflight_input().get("range_m") is not None and (d.preflight_input().get("link_lq") or 0) > 0): core.tick(); time.sleep(0.01)
            run(4); self.assertTrue(d.arm().ok)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 25 and d.state().phase != "armed": core.tick(); time.sleep(0.01)
            self.assertEqual(d.state().phase, "armed"); self.assertTrue(d.takeoff(0.5).ok)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 100 and d.state().phase != "holding": core.tick(); time.sleep(0.01)
            self.assertEqual(d.state().phase, "holding"); run(6)
            self.assertTrue(d.explore(True).ok); sim = core.sess.sim; x0, y0 = sim.x, sim.y
            run(4, {"vf": 0.15, "vr": 0.0})                                              # speed up
            vs = []; t_end = time.monotonic() + 4
            while time.monotonic() < t_end: run(0.1, {"vf": 0.15, "vr": 0.0}); vs.append(sim.vx)
            self.assertGreater(sum(vs) / len(vs), 0.09); self.assertLess(sum(vs) / len(vs), 0.22)       # the FC tracks the commanded 0.15 m/s (the sim's flow model has noise and lag)
            self.assertLess(max(abs(v) for v in vs), 0.35); self.assertLess(abs(sim.y - y0), 0.6)         # no wild swing, no big sideways drift
            moved = sim.x - x0; self.assertGreater(moved, 0.8)
            run(8)                                                                           # no packets: stale = speed 0 = the FC brakes and holds
            self.assertLess(math.hypot(sim.vx, sim.vy), 0.06); stop_x = sim.x
            run(3); self.assertLess(abs(sim.x - stop_x), 0.15)                                # and it stays there
            self.assertLess(abs(sim.z - 0.5), 0.25)                                           # the height held throughout
            d.land()
        finally:
            au.steer.stop(); core.disconnect(); M.LIB_CANDIDATES = old
