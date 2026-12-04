"""Click on the video -> a point on the floor -> a (forward m, right m) leg for MOVE (2026-12-03). Qt-free, pure maths.
Pixels are in the RECTIFIED pinhole picture (nimbus_core/rectify.py PROFILE: 640x480, fx = fy = 292.2957, centre (320, 240)): a level camera looking straight along the drone's nose.
Camera axes: x right, y down, z forward. The drone's FC attitude (pitch + = nose down, roll + = right side down) tilts the ray; the camera height is the FC range + a small offset (the camera
sits a little above the range sensor). Nimbus assumes a fixed 2 m depth; here the floor point comes from the real height, so the distance is metric: forward = h / tan(depression)."""
from __future__ import annotations

import math
from typing import Optional, Tuple

FX = FY = 292.2957
CX, CY = 320.0, 240.0
CAM_ABOVE_SENSOR_M = 0.04
MIN_DEPRESSION_DEG = 4.0                  # a click closer to the horizon than this is rejected: the floor point would be far and very sensitive to attitude error
MAX_CLICK_M = 3.0                         # the same limit as one MOVE leg


def _rot(ray, pitch_deg: float, roll_deg: float):
    x, y, z = ray; p = math.radians(pitch_deg); r = math.radians(roll_deg)
    x, y = x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)          # roll about the forward axis (right side down: +x ray points down)
    y, z = y * math.cos(p) + z * math.sin(p), -y * math.sin(p) + z * math.cos(p)          # pitch about the right axis (nose down: the straight-ahead ray points down)
    return x, y, z


def ray_to_floor(xn: float, yn: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, cam_offset_m: float = CAM_ABOVE_SENSOR_M) -> Optional[Tuple[float, float]]:
    """(forward m, right m) of the floor point on the ray (xn, yn, 1) (normalised camera coordinates: x right, y down), from the drone; None above / too close to the horizon or on bad inputs."""
    if not all(math.isfinite(a) for a in (xn, yn, range_m, pitch_deg, roll_deg)) or range_m <= 0.05: return None
    h = range_m + cam_offset_m
    x, y, z = _rot((xn, yn, 1.0), pitch_deg, roll_deg); n = math.sqrt(x * x + y * y + z * z)
    if y / n < math.sin(math.radians(MIN_DEPRESSION_DEG)): return None
    t = h / y
    return z * t, x * t


def pixel_to_floor(u: float, v: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, cam_offset_m: float = CAM_ABOVE_SENSOR_M,
                   fx: float = FX, fy: float = FY, cx: float = CX, cy: float = CY) -> Optional[Tuple[float, float]]:
    """(forward m, right m) of the floor point under pixel (u, v) of the RECTIFIED picture from the drone, or None when the ray does not hit the floor (above the horizon / too close to it) or the inputs are bad."""
    if not all(math.isfinite(a) for a in (u, v)): return None
    return ray_to_floor((u - cx) / fx, (v - cy) / fy, range_m, pitch_deg, roll_deg, cam_offset_m)


def floor_to_pixel(forward_m: float, right_m: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, cam_offset_m: float = CAM_ABOVE_SENSOR_M,
                   fx: float = FX, fy: float = FY, cx: float = CX, cy: float = CY) -> Optional[Tuple[float, float]]:
    """The inverse, for drawing the target and the path on the video: pixel of a floor point, or None when it is behind the camera."""
    h = range_m + cam_offset_m; p = math.radians(-pitch_deg); r = math.radians(-roll_deg)
    x, y, z = right_m, h, forward_m                                                       # the floor point in the (attitude-free) camera frame
    y, z = y * math.cos(p) + z * math.sin(p), -y * math.sin(p) + z * math.cos(p)          # undo pitch
    x, y = x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)           # undo roll
    if z <= 1e-6: return None
    return cx + fx * x / z, cy + fy * y / z


def click_to_leg(u: float, v: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0) -> Tuple[Optional[Tuple[float, float]], str]:
    """((forward m, right m), "") for a MOVE leg, or (None, reason) when the click cannot be used."""
    p = pixel_to_floor(u, v, range_m, pitch_deg, roll_deg)
    if p is None: return None, "That point is above or too close to the horizon: click lower on the floor"
    if max(abs(p[0]), abs(p[1])) > MAX_CLICK_M: return None, f"That point is {max(abs(p[0]), abs(p[1])):.1f} m away: at most {MAX_CLICK_M:.0f} m per move"
    return (round(p[0], 3), round(p[1], 3)), ""


# --- the REAL camera (DJI O4 raw stream) -> the same floor model -----------------------------------------------------------------------------------------------------------
import json
import os

CAL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "config", "click_calibration.json")


def load_focal_scale(path: str = CAL_PATH) -> float:
    """The one-number correction of the raw lens's focal length (config/click_calibration.json: {"focal_scale": s}); 1.0 when missing. The O4 calibration is not measured (o4_camera.yaml: calibration null), so the nominal lens is only a first guess."""
    try:
        v = float(json.load(open(path)).get("focal_scale", 1.0))
        return min(max(v, 0.3), 3.0) if math.isfinite(v) else 1.0
    except (OSError, ValueError, TypeError, AttributeError):
        return 1.0


class ClickCamera:
    """Pixel of the raw video frame -> (forward m, right m) on the floor. The lens is the DJI O4 model of nimbus_core/rectify.py (nominal field of view until the checkerboard calibration exists) with a focal-length scale that one
    calibration click (a floor mark at a known distance) sets and saves."""

    def __init__(self, frame_w: int, frame_h: int, focal_scale: Optional[float] = None, path: str = CAL_PATH, rect=None) -> None:
        import numpy as np
        from .rectify import load_o4_rectifier
        self.path = path; self.size = (int(frame_w), int(frame_h)); self.scale = load_focal_scale(path) if focal_scale is None else float(focal_scale)
        r = rect if rect is not None else load_o4_rectifier(self.size[0], self.size[1])
        self._K0 = np.array(r.K, float); self._dist = np.array(r.dist, float); self._fish = bool(r.fisheye)

    def _norm(self, u: float, v: float, scale: Optional[float] = None):
        import cv2
        import numpy as np
        K = self._K0.copy(); sc = self.scale if scale is None else scale; K[0, 0] *= sc; K[1, 1] *= sc
        pts = np.array([[[float(u), float(v)]]], np.float64)
        n = cv2.fisheye.undistortPoints(pts, K, self._dist[:4]) if self._fish else cv2.undistortPoints(pts, K, self._dist)
        return float(n[0, 0, 0]), float(n[0, 0, 1])

    def floor_point(self, u: float, v: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, scale: Optional[float] = None):
        xn, yn = self._norm(u, v, scale)
        return ray_to_floor(xn, yn, range_m, pitch_deg, roll_deg)

    def leg_from_click(self, u: float, v: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0) -> Tuple[Optional[Tuple[float, float]], str]:
        p = self.floor_point(u, v, range_m, pitch_deg, roll_deg)
        if p is None: return None, "That point is above or too close to the horizon: click lower on the floor"
        if max(abs(p[0]), abs(p[1])) > MAX_CLICK_M: return None, f"That point is {max(abs(p[0]), abs(p[1])):.1f} m away: at most {MAX_CLICK_M:.0f} m per move"
        return (round(p[0], 3), round(p[1], 3)), ""

    def calibrate(self, u: float, v: float, range_m: float, known_forward_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, save: bool = True) -> Tuple[Optional[float], str]:
        """Set the focal scale so that the clicked floor mark is known_forward_m ahead of the drone (bisection over 0.4..2.5); saves config/click_calibration.json. (scale, message)."""
        if not (math.isfinite(known_forward_m) and 0.3 <= known_forward_m <= 6.0): return None, "The distance must be between 0.3 and 6 m"
        def err(sc):
            p = self.floor_point(u, v, range_m, pitch_deg, roll_deg, sc)
            return None if p is None else p[0] - known_forward_m
        lo, hi = 0.4, 2.5; elo, ehi = err(lo), err(hi)
        if elo is None or ehi is None or elo * ehi > 0: return None, "Calibration failed: click the mark on the floor (below the horizon) and check the distance"
        for _ in range(50):
            mid = 0.5 * (lo + hi); em = err(mid)
            if em is None: return None, "Calibration failed: the mark is too close to the horizon"
            if elo * em <= 0: hi, ehi = mid, em
            else: lo, elo = mid, em
        self.scale = 0.5 * (lo + hi)
        if save:
            try:
                tmp = self.path + ".tmp"
                with open(tmp, "w") as f: json.dump({"focal_scale": round(self.scale, 4)}, f)
                os.replace(tmp, self.path)
            except OSError:
                return self.scale, f"focal scale {self.scale:.3f} (not saved: cannot write the file)"
        return self.scale, f"Calibrated: focal scale {self.scale:.3f}, saved"
