"""Scripted relative moves ("go forward 1 m, then right 0.5 m") on the FC velocity mode (firmware v4.9), 2026-12-01.

The operator gives a list of legs (forward m, right m) and a speed in the GCS; nothing here is a fixed distance. The legs are in the DRONE's axes at the moment RUN is pressed (the yaw is not turned).
Each leg is flown as a jerk-limited speed profile (the same SpeedProfile the explorer uses: 0.35 m/s^2, 0.8 m/s^3) sent to the FC as a wanted body speed; the distance flown is the FC's own
speed (EKF, forward / right) integrated while the leg runs. That is dead reckoning: it is as good as the EKF speed (bench 2026-11-30: x0.88 forward, x1.2 right, +-20 %), so a "1 m" leg really
covers about 0.8-1.2 m. Qt-free, ROS-free."""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from typing import List, Optional, Tuple

from .roam import SpeedProfile

MAX_LEG_M = 3.0                 # one leg, either axis
MAX_LEGS = 6
MAX_TOTAL_M = 8.0               # sum of the leg lengths
MIN_SPEED_MPS, MAX_SPEED_MPS = 0.05, 0.25
DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "config", "moves.json")


@dataclass(frozen=True)
class Leg:
    forward_m: float
    right_m: float

    @property
    def length_m(self) -> float:
        return math.hypot(self.forward_m, self.right_m)


def validate(legs, speed_mps) -> Tuple[Optional[List[Leg]], str]:
    """(legs, "") when the request is acceptable, else (None, reason). legs: iterable of (forward_m, right_m) or Leg."""
    try:
        out = [l if isinstance(l, Leg) else Leg(float(l[0]), float(l[1])) for l in legs]
        speed = float(speed_mps)
    except (TypeError, ValueError, IndexError):
        return None, "Legs must be numbers (forward m, right m) and the speed a number in m/s"
    if not out: return None, "No legs: enter at least one move"
    if len(out) > MAX_LEGS: return None, f"At most {MAX_LEGS} legs"
    if not all(math.isfinite(v) for l in out for v in (l.forward_m, l.right_m)) or not math.isfinite(speed): return None, "Legs and speed must be finite numbers"
    if any(abs(v) > MAX_LEG_M for l in out for v in (l.forward_m, l.right_m)): return None, f"One leg may be at most {MAX_LEG_M:.1f} m forward/back and {MAX_LEG_M:.1f} m right/left"
    out = [l for l in out if l.length_m >= 0.05]                                   # empty rows are skipped
    if not out: return None, "All legs are shorter than 0.05 m: nothing to do"
    if sum(l.length_m for l in out) > MAX_TOTAL_M: return None, f"Total path longer than {MAX_TOTAL_M:.0f} m"
    if not MIN_SPEED_MPS <= speed <= MAX_SPEED_MPS: return None, f"Speed must be between {MIN_SPEED_MPS:.2f} and {MAX_SPEED_MPS:.2f} m/s"
    return out, ""


class MoveTracker:
    """feed(now, vf, vr) every time the FC speed arrives; step(now) every control tick -> (wanted forward m/s, wanted right m/s). state: running | done | failed (reason in .reason)."""
    TOL_M = 0.08                # a leg is done within this distance of its end
    HOLD_S = 0.6                # stand still this long between legs
    STALE_S = 0.5               # no FC speed for this long: stop commanding (the FC holds)
    LOST_S = 2.0                # ... and this long: the move fails

    def __init__(self, legs, speed_mps: float, accel: float = 0.35, jerk: float = 0.8) -> None:
        ok, why = validate(legs, speed_mps)
        if ok is None: raise ValueError(why)
        self.legs: List[Leg] = ok; self.speed = float(speed_mps); self.accel = accel
        self.prof = SpeedProfile(accel, jerk)
        self.i = 0; self.dx = self.dy = 0.0                                          # distance flown on this leg (forward, right), m
        self.cmd_dist = 0.0                                                          # commanded distance on this leg (m), bounds under-reading EKF
        self.state = "running"; self.reason = ""
        self._t_last_feed: Optional[float] = None; self._t_last_step: Optional[float] = None; self._t_leg0: Optional[float] = None
        self._t_hold0: Optional[float] = None; self._t_stale0: Optional[float] = None; self._v = (0.0, 0.0)
        self.total_flown_m = 0.0

    # --- inputs
    def feed(self, now: float, vf: float, vr: float) -> None:
        if not (math.isfinite(vf) and math.isfinite(vr)): return
        if self._t_last_feed is not None:
            dt = min(max(now - self._t_last_feed, 0.0), 0.3)
            self.dx += vf * dt; self.dy += vr * dt; self.total_flown_m += math.hypot(vf, vr) * dt
        self._t_last_feed = now; self._v = (vf, vr)

    @property
    def leg(self) -> Leg:
        return self.legs[min(self.i, len(self.legs) - 1)]

    @property
    def remaining_m(self) -> float:
        l = self.leg; return math.hypot(l.forward_m - self.dx, l.right_m - self.dy)

    def status_text(self) -> str:
        if self.state == "done": return "Move finished"
        if self.state == "failed": return "Move stopped: " + self.reason
        return f"Move: leg {self.i + 1}/{len(self.legs)}, {self.remaining_m:.2f} m to go"

    def _fail(self, why: str):
        self.state = "failed"; self.reason = why; self.prof.v = 0.0; self.prof.a = 0.0

    def cancel(self, why: str) -> None:
        if self.state == "running": self._fail(why)

    # --- one control step
    def step(self, now: float) -> Tuple[float, float]:
        if self.state != "running": return 0.0, 0.0
        dt = 0.02 if self._t_last_step is None else min(max(now - self._t_last_step, 0.005), 0.1); self._t_last_step = now
        if self._t_leg0 is None: self._t_leg0 = now
        if self._t_last_feed is None or now - self._t_last_feed > self.STALE_S:        # no speed from the FC: stop commanding; fail if it stays missing
            self._t_stale0 = self._t_stale0 if self._t_stale0 is not None else now
            self.prof.v = 0.0; self.prof.a = 0.0
            if now - self._t_stale0 > self.LOST_S: self._fail("no speed data from the FC")
            return 0.0, 0.0
        self._t_stale0 = None
        l = self.leg; ex, ey = l.forward_m - self.dx, l.right_m - self.dy; d = math.hypot(ex, ey)
        limit_s = 1.8 * l.length_m / max(self.speed, 0.05) + 4.0                         # cap leg duration so an under-reading EKF cannot let a leg run far past its distance
        if now - self._t_leg0 > limit_s:
            self._fail(f"leg {self.i + 1} took more than {limit_s:.0f} s (is the FC velocity mode on? firmware v4.9)"); return 0.0, 0.0
        ekf_dist = math.hypot(self.dx, self.dy)
        done_leg = d <= self.TOL_M or (ekf_dist >= 0.25 * l.length_m and self.cmd_dist >= 1.15 * l.length_m)
        if done_leg:                                                                   # leg end: stand still, then the next leg
            self.prof.v = 0.0; self.prof.a = 0.0
            if self._t_hold0 is None: self._t_hold0 = now
            if now - self._t_hold0 >= self.HOLD_S:
                self._t_hold0 = None
                if self.i + 1 >= len(self.legs): self.state = "done"; return 0.0, 0.0
                self.i += 1; self.dx = self.dy = 0.0; self.cmd_dist = 0.0; self._t_leg0 = now
            return 0.0, 0.0
        self._t_hold0 = None
        v_t = min(self.speed, math.sqrt(2.0 * self.accel * max(0.0, d - 0.04)))         # brake so that the profile reaches zero at the end
        v_ref = self.prof.step(v_t, dt)
        self.cmd_dist += v_ref * dt
        return v_ref * ex / d, v_ref * ey / d


# --- the operator's default legs (config/moves.json: edited in the GCS, never fixed in code) --------------------------------------
def load_defaults(path: str = DEFAULT_PATH) -> Tuple[List[Tuple[float, float]], float]:
    """([(forward m, right m), ...], speed m/s) from config/moves.json; an empty list and 0.15 m/s when the file is missing or unreadable."""
    try:
        d = json.load(open(path))
        legs = [(float(x["forward_m"]), float(x["right_m"])) for x in d.get("legs", [])][:MAX_LEGS]
        speed = float(d.get("speed_mps", 0.15))
        return legs, min(max(speed, MIN_SPEED_MPS), MAX_SPEED_MPS)
    except (OSError, ValueError, KeyError, TypeError):
        return [], 0.15


def save_defaults(legs, speed_mps: float, path: str = DEFAULT_PATH) -> None:
    try:
        tmp = path + ".tmp"
        with open(tmp, "w") as f: json.dump({"speed_mps": round(float(speed_mps), 3), "legs": [{"forward_m": round(float(a), 3), "right_m": round(float(b), 3)} for a, b in legs]}, f, indent=2)
        os.replace(tmp, path)
    except OSError:
        pass
