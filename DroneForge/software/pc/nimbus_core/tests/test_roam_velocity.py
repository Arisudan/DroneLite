"""Roamer control "velocity" (2026-11-30): the explorer sends the wanted BODY speed, the FC (firmware v4.9 velocity mode) tracks it. No PC tilt loop."""
import math

import numpy as np

from nimbus_core.roam import Pose, RoamConfig, Roamer
from nimbus_core.tests.test_roam import _grid_room


def _roamer(**kw):
    r = Roamer(RoamConfig(control="velocity", cruise=0.25, **kw)); r.begin(0.0, 0.0, 0.0); return r


def test_world_velocity_becomes_body_forward_and_right():
    r = _roamer(); r.p_ref = (0.0, 0.0)
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.2, 0.0), False, None, 0.0, "t")
    assert c.velocity and abs(c.vf - 0.2) < 1e-9 and abs(c.vr) < 1e-9                       # facing +x, going +x: forward
    c = r._velocity_command(Pose(0, 0, math.pi / 2, 0, 0, 0), (0.0, 0.2), False, None, 0.0, "t")
    assert abs(c.vf - 0.2) < 1e-9 and abs(c.vr) < 1e-9                                      # facing +y, going +y: forward
    c = r._velocity_command(Pose(0, 0, math.pi / 2, 0, 0, 0), (0.2, 0.0), False, None, 0.0, "t")
    assert abs(c.vf) < 1e-9 and abs(c.vr - 0.2) < 1e-9                                      # facing +y, going +x: that is to the RIGHT (the roamer's yaw is counter-clockwise)
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.0, 0.2), False, None, 0.0, "t")
    assert abs(c.vf) < 1e-9 and abs(c.vr + 0.2) < 1e-9                                      # facing +x, going +y: LEFT = negative right
    assert (c.pitch, c.roll) == (0.0, 0.0)                                                  # no tilt sticks


def test_pull_to_the_reference_is_capped_and_total_speed_limited():
    r = _roamer(); r.p_ref = (5.0, 0.0)                                                     # far behind its reference
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.0, 0.0), False, None, 0.0, "t")
    assert abs(c.vf - 0.15) < 1e-6 and abs(c.vr) < 1e-9                                     # vcorr_max
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.6, 0.6), False, None, 0.0, "t")
    assert math.hypot(c.vf, c.vr) <= 0.25 + 0.15 + 1e-9                                      # cruise + vcorr_max, never more


def test_too_close_backs_off_slowly_and_walls_push_away():
    r = _roamer(); r.p_ref = (0.0, 0.0)
    c = r._velocity_command(Pose(0, 0, 0.0, 0.0, 0, 0), (0.2, 0.0), True, (0.3, 2.0, 2.0), 0.0, "t")
    assert c.vf == -0.10 and c.vr == 0.0                                                    # back off at vback
    c = r._velocity_command(Pose(0, 0, 0.0, -0.2, 0, 0), (0.2, 0.0), True, (0.3, 2.0, 2.0), 0.0, "t")
    assert c.vf == 0.0                                                                      # already going back fast: stop adding
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.0, 0.0), False, (2.0, 2.0, 0.3), 0.0, "t")   # wall 0.3 m on the RIGHT
    assert c.vr < 0.0                                                                       # pushes left, never toward it
    c = r._velocity_command(Pose(0, 0, 0.0, 0, 0, 0), (0.0, -0.2), False, (2.0, 2.0, 0.35), 0.0, "t")   # path to the right (vw y<0) with the wall on the right
    assert c.vr <= 0.0 and c.vr > -0.2 or c.vr <= 0.0


def test_hover_and_retreat_are_zero_speed_velocity_commands():
    r = _roamer(); c = r._hover(Pose(0, 0, 0, 0, 0, 0), 0.05, 0.3, "x")
    assert c.velocity and (c.vf, c.vr) == (0.0, 0.0) and c.yaw == 0.3 and not c.lateral     # the FC brakes and holds; the yaw still turns
    r.stage = "explore"; r.retreat_until = 10.0; r.path = []
    c = r.step(5.0, 5.0, 0.05, Pose(0, 0, 0, 0, 0, 0)); assert c.velocity and c.vf == -0.10


def test_closed_loop_with_a_first_order_speed_loop_goes_to_the_frontier_without_hunting():
    """The FC's velocity loop modelled as 0.6 s lag + 0.2 s delay on the commanded body speed; a 4 x 4 m room open on the right: it must head for the opening, stay within the speed cap
    and not oscillate (the tilt-stick version used to hunt when the FC closed its own speed loop under it)."""
    m = _grid_room([], unknown_right=True); r = Roamer(RoamConfig(control="velocity", cruise=0.25), m); r.begin(0.0, 0.0, 0.0)
    r.stage = "explore"; r.explore_t0 = -1000.0
    dt = 0.05; t = 0.0; x, y, yaw = -1.2, 0.0, 0.0; vf = vr = 0.0; q: list = []; vfs = []; cmds = []
    obs = {"rows": 6, "cols": 8, "min_m": [3.0] * 48, "floorplan": None}
    for k in range(int(70 / dt)):
        t += dt; r.push_pose(t, x, y, yaw); r.on_depth({**obs, "stamp": t, "latency_ms": 0}, 0.0, t)
        c = r.step(t, t, dt, Pose(x, y, yaw, vf, -vr, 0.0, 0.0))
        cmds.append((c.vf, c.vr)); q.append((c.vf, c.vr)); cf, cr = q.pop(0) if len(q) > 4 else (0.0, 0.0)          # 0.2 s delay
        vf += (cf - vf) * dt / 0.6; vr += (cr - vr) * dt / 0.6; yaw += c.yaw * 1.5 * dt
        x += (vf * math.cos(yaw) - (-vr) * math.sin(yaw)) * dt; y += (vf * math.sin(yaw) + (-vr) * math.cos(yaw)) * dt; vfs.append(math.hypot(vf, vr))
    assert x > 0.0                                                                            # it went toward the opening on the right (x > 0)
    assert max(math.hypot(a, b) for a, b in cmds) <= 0.25 + 0.15 + 1e-6                        # the cap
    sc = sum(1 for i in range(1, len(cmds)) if abs(cmds[i][0]) > 0.05 and abs(cmds[i - 1][0]) > 0.05 and cmds[i][0] * cmds[i - 1][0] < 0)
    assert sc <= 4, f"forward command changed sign {sc} times: hunting"
    assert max(vfs) < 0.5
