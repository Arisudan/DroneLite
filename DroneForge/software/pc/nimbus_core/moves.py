"""Scripted relative moves ("go forward 1 m, then right 0.5 m") on the FC velocity mode (firmware v4.9), 2026-12-01.

The operator gives a list of legs (forward m, right m) and a speed in the GCS; nothing here is a fixed distance. The legs are in the DRONE's axes at the moment RUN is pressed (the yaw is not turned).
Each leg is flown as a jerk-limited speed profile (the same SpeedProfile the explorer uses: 0.35 m/s^2, 0.8 m/s^3) sent to the FC as a wanted body speed. OPEN LOOP since 2026-12-02: the leg ends on the
COMMANDED distance (the integral of the commanded speed), because the FC speed estimate reads only 0.1-0.5 x of the truth in flight (HANDOFF 6aa/6ab). config/moves.json holds a tape-measured calibration
(scale_fwd, scale_right, coast_m) that maps commanded to real distance. The FC speed (EKF) is integrated only for display and as a watchdog (stale data stops the move, a runaway reading fails it).
CLOSED LOOP since 2026-12-03 (firmware v4.9.2, bias process noise): with calibration key closed_loop >= 0.5 (the default from load_calibration) the leg ends on the EKF's MEASURED along-track distance, not the
commanded one: the same 0.5 m command gave 0.24, 0.85 and 1.00 m of real distance on 12-03 (speed 0.11-0.19 m/s for a 0.10 m/s command), but the v4.9.2 EKF agreed with the tape within 6-30 %. The command is reduced
with a braking curve on the remaining measured distance minus the glide (measured speed x glide_s), it creeps on after an undershoot, and a stall guard fails the leg when the EKF shows almost no progress after
1.6 x the leg was commanded. CROSS-TRACK correction (2026-12-03, same mode): the measured sideways drift from the leg line (12-03: +0.3 m right on a forward leg) is fought with a small
perpendicular speed, -cross_gain x error (0.5 per s), capped at cross_max (0.06 m/s) with a 0.02 m dead band. Without the closed_loop key (an explicit cal dict) the open-loop behaviour above is unchanged. Qt-free, ROS-free."""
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
MIN_SPEED_MPS, MAX_SPEED_MPS = 0.05, 0.49      # 0.49 m/s: the FC command carries 0.50 at most (CH12/CH16: 1 us = 1 mm/s, 1000..2000 us) and rejects 2001 us (see nimbus_pc/mapper.py VEL_MAX_MPS); firmware v4.9.3 vel_max 0.50
PRESETS = {"Slow": (0.25, 0.35, 0.8), "Normal": (0.35, 0.55, 1.25), "Fast": (0.48, 0.80, 2.0)}      # speed m/s, accel m/s^2, jerk m/s^3: Nimbus's waypoint-speed presets (01_electron-app.md s2.5; its Rocketship 1.0 m/s does not fit this command)


def limits_for_speed(speed_mps: float) -> Tuple[float, float]:
    """(accel, jerk) for a leg speed: Slow numbers up to 0.25 m/s, rising linearly through Normal (0.35) to Fast (0.50 m/s)."""
    pts = sorted((v, a, j) for v, a, j in PRESETS.values()); s = float(speed_mps)
    if s <= pts[0][0]: return pts[0][1], pts[0][2]
    for (v0, a0, j0), (v1, a1, j1) in zip(pts, pts[1:]):
        if s <= v1:
            k = (s - v0) / (v1 - v0); return a0 + k * (a1 - a0), j0 + k * (j1 - j0)
    return pts[-1][1], pts[-1][2]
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
    STALE_S = 1.0               # no FC speed for this long: the last command is KEPT (12-03: telemetry gaps of 0.9 s at 0.35 m/s made the old 0.5 s rule zero the command and restart the ramp); after it the command ramps down
    LOST_S = 2.5                # ... and this long without any FC speed: the move fails
    CROSS_DEAD_M = 0.02         # no sideways correction inside this distance of the leg line

    def __init__(self, legs, speed_mps: float, accel: Optional[float] = None, jerk: Optional[float] = None, cal: Optional[dict] = None) -> None:
        ok, why = validate(legs, speed_mps)
        if ok is None: raise ValueError(why)
        self.cal = dict(cal) if cal is not None else load_calibration()                 # scale_fwd / scale_right / coast_m from config/moves.json (calibrated with a tape measure)
        self.closed = float(self.cal.get("closed_loop", 0.0)) >= 0.5; self.glide_s = float(self.cal.get("glide_s", 2.0))
        self.cross_gain = float(self.cal.get("cross_gain", 0.0)); self.cross_max = float(self.cal.get("cross_max", 0.06))
        self.legs: List[Leg] = ok; self.speed = float(speed_mps)
        la, lj = limits_for_speed(self.speed); self.accel = la if accel is None else accel                  # faster legs get the Normal / Fast acceleration and jerk
        self.prof = SpeedProfile(self.accel, lj if jerk is None else jerk)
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

    def _plan(self):
        """This leg in COMMANDED terms: unit direction, commanded length Lc (leg x scale) and the distance at which the command ends (Lc - coast)."""
        l = self.leg; cf, cr = l.forward_m * self.cal["scale_fwd"], l.right_m * self.cal["scale_right"]; lc = math.hypot(cf, cr)
        return ((cf / lc, cr / lc) if lc > 1e-9 else (0.0, 0.0)), lc, max(lc - self.cal["coast_m"], 0.0)

    def _along(self):
        """(leg length, measured along-track progress, measured along-track speed) from the EKF integral of this leg."""
        l = self.leg; ln = l.length_m
        if ln < 1e-9: return 0.0, 0.0, 0.0
        u0, u1 = l.forward_m / ln, l.right_m / ln
        return ln, self.dx * u0 + self.dy * u1, self._v[0] * u0 + self._v[1] * u1

    def _unit(self):
        l = self.leg; ln = l.length_m
        return (l.forward_m / ln, l.right_m / ln) if ln > 1e-9 else (0.0, 0.0)

    @property
    def remaining_m(self) -> float:
        if self.closed:
            ln, prog, _v = self._along(); return max(ln - prog, 0.0)
        _u, _lc, ls = self._plan(); return max(ls - self.cmd_dist, 0.0)

    def status_text(self) -> str:
        if self.state == "done": return "Move finished"
        if self.state == "failed": return "Move stopped: " + self.reason
        return f"Move: leg {self.i + 1}/{len(self.legs)}, {self.remaining_m:.2f} m to go (FC speed says {math.hypot(self.dx, self.dy):.2f} m so far)" + (", closed loop" if self.closed else "")

    def _fail(self, why: str):
        self.state = "failed"; self.reason = why; self.prof.v = 0.0; self.prof.a = 0.0

    def cancel(self, why: str) -> None:
        if self.state == "running": self._fail(why)

    # --- one control step
    def step(self, now: float) -> Tuple[float, float]:
        if self.state != "running": return 0.0, 0.0
        dt = 0.02 if self._t_last_step is None else min(max(now - self._t_last_step, 0.005), 0.1); self._t_last_step = now
        if self._t_leg0 is None: self._t_leg0 = now
        if self._t_last_feed is None or now - self._t_last_feed > 0.3:                 # no fresh speed from the FC
            if self._t_last_feed is None or now - self._t_last_feed > self.STALE_S:   # a real loss: ramp the command down (never a jump to 0 and a restart of the ramp), fail if it stays missing
                self._t_stale0 = self._t_stale0 if self._t_stale0 is not None else now
                if now - self._t_stale0 > self.LOST_S: self._fail("no speed data from the FC"); return 0.0, 0.0
                if self._t_last_feed is None: self.prof.v = 0.0; self.prof.a = 0.0; return 0.0, 0.0
                v_ref = self.prof.step(0.0, dt); self.cmd_dist += v_ref * dt; u0, u1 = self._unit()
                return v_ref * u0, v_ref * u1
            v_ref = self.prof.v; self.cmd_dist += v_ref * dt; u0, u1 = self._unit()      # a short gap (0.3-1.0 s): keep the last command, the FC's own speed loop is still running
            return v_ref * u0, v_ref * u1
        self._t_stale0 = None
        u, lc, ls = self._plan(); l = self.leg
        ekf_dist = math.hypot(self.dx, self.dy)
        if ekf_dist > 1.6 * max(lc, 0.5) + 0.4:                                        # watchdog only: the FC reports far more motion than commanded (a runaway, or a bad estimate): stop commanding
            self._fail(f"the FC reports {ekf_dist:.1f} m on a {lc:.1f} m leg"); return 0.0, 0.0
        if self.closed:                                                                # CLOSED LOOP (2026-12-03): the leg ends on the EKF's measured along-track distance
            ln, prog, v_al = self._along()
            if ln > 1e-9: u = (l.forward_m / ln, l.right_m / ln)                      # the uncalibrated leg direction (scale_fwd / scale_right belong to the open-loop mode)
            nrm = (-u[1], u[0]); cross = self.dx * nrm[0] + self.dy * nrm[1]          # measured sideways error from the leg line (+ = on the normal's side)
            vc = 0.0 if abs(cross) <= self.CROSS_DEAD_M else -self.cross_gain * (cross - math.copysign(self.CROSS_DEAD_M, cross))
            vc = min(max(vc, -self.cross_max), self.cross_max)
            if self.cmd_dist > 1.6 * ln + 0.2 and prog < 0.6 * ln:                    # stall guard: commanded far more than the leg and the EKF shows hardly any progress (dead flow, blocked drone)
                self._fail(f"the FC speed shows only {prog:.2f} m after {self.cmd_dist:.2f} m commanded on a {ln:.2f} m leg"); return 0.0, 0.0
            r = ln - prog; left = max(r - max(v_al, 0.0) * self.glide_s, 0.0)         # remaining measured distance minus what the drone will still glide
            limit_s = 3.0 * ln / max(self.speed, 0.05) + 8.0
            done_leg = ln <= 0.02 or (r <= self.TOL_M and abs(v_al) < 0.05) or (now - self._t_leg0 > limit_s)
        else:
            left = ls - self.cmd_dist                                                  # OPEN LOOP (2026-12-02): the leg ends on the COMMANDED distance, never on the FC speed (it read 0.1-0.5 x in flight before v4.9.2)
            limit_s = 3.0 * ls / max(self.speed, 0.05) + 6.0
            done_leg = ls <= 0.02 or left <= 0.03 or (now - self._t_leg0 > limit_s)
            if not done_leg and self.prof.v < 0.015 and self.cmd_dist > 0.1 and left <= 0.15:     # the braking profile stopped just short: that is the end
                self._t_stop0 = self._t_stop0 if getattr(self, "_t_stop0", None) is not None else now
                done_leg = now - self._t_stop0 > 0.4
            elif self.prof.v >= 0.015: self._t_stop0 = None
        if done_leg:                                                                   # leg end: stand still, then the next leg
            self.prof.v = 0.0; self.prof.a = 0.0; self._t_stop0 = None
            if self._t_hold0 is None: self._t_hold0 = now
            if now - self._t_hold0 >= self.HOLD_S:
                self._t_hold0 = None
                if self.i + 1 >= len(self.legs): self.state = "done"; return 0.0, 0.0
                self.i += 1; self.dx = self.dy = 0.0; self.cmd_dist = 0.0; self._t_leg0 = now
            return 0.0, 0.0
        self._t_hold0 = None
        if not self.closed: vc = 0.0; nrm = (0.0, 0.0)
        v_t = min(self.speed, math.sqrt(2.0 * self.accel * max(0.0, left)))            # brake so that the profile reaches zero at the end of the commanded distance
        v_ref = self.prof.step(v_t, dt)
        self.cmd_dist += v_ref * dt
        return v_ref * u[0] + vc * nrm[0], v_ref * u[1] + vc * nrm[1]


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


CAL_DEFAULT = {"scale_fwd": 1.0, "scale_right": 1.0, "coast_m": 0.0, "closed_loop": 1.0, "glide_s": 2.0, "cross_gain": 0.5, "cross_max": 0.06}      # closed_loop 1 = end legs on the measured distance (set 0 in config/moves.json for the open-loop behaviour)


def load_calibration(path: str = DEFAULT_PATH) -> dict:
    """Calibration from config/moves.json (tape-measured, 2026-12-02): scale_fwd / scale_right multiply the commanded leg (real distance = commanded x ratio of real to commanded), coast_m is how far the drone still
    glides after the command ends (the command stops that much early). Defaults 1.0 / 1.0 / 0.0 when missing or invalid."""
    out = dict(CAL_DEFAULT)
    try:
        d = json.load(open(path))
        for k, lo, hi in (("scale_fwd", 0.3, 3.0), ("scale_right", 0.3, 3.0), ("coast_m", 0.0, 0.6), ("closed_loop", 0.0, 1.0), ("glide_s", 0.0, 3.0), ("cross_gain", 0.0, 2.0), ("cross_max", 0.0, 0.1)):
            v = float(d.get(k, out[k]))
            if math.isfinite(v): out[k] = min(max(v, lo), hi)
    except (OSError, ValueError, TypeError):
        pass
    return out


def save_defaults(legs, speed_mps: float, path: str = DEFAULT_PATH) -> None:
    try:
        try: keep = {k: v for k, v in json.load(open(path)).items() if k not in ("speed_mps", "legs")}          # keep the calibration keys
        except (OSError, ValueError): keep = {}
        tmp = path + ".tmp"
        with open(tmp, "w") as f: json.dump({"speed_mps": round(float(speed_mps), 3), "legs": [{"forward_m": round(float(a), 3), "right_m": round(float(b), 3)} for a, b in legs], **keep}, f, indent=2)
        os.replace(tmp, path)
    except OSError:
        pass
