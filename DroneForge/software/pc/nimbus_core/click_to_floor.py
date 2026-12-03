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


def pixel_to_floor(u: float, v: float, range_m: float, pitch_deg: float = 0.0, roll_deg: float = 0.0, cam_offset_m: float = CAM_ABOVE_SENSOR_M,
                   fx: float = FX, fy: float = FY, cx: float = CX, cy: float = CY) -> Optional[Tuple[float, float]]:
    """(forward m, right m) of the floor point under pixel (u, v) from the drone, or None when the ray does not hit the floor (above the horizon / too close to it) or the inputs are bad."""
    if not all(math.isfinite(a) for a in (u, v, range_m, pitch_deg, roll_deg)) or range_m <= 0.05: return None
    h = range_m + cam_offset_m
    x, y, z = _rot(((u - cx) / fx, (v - cy) / fy, 1.0), pitch_deg, roll_deg); n = math.sqrt(x * x + y * y + z * z)
    if y / n < math.sin(math.radians(MIN_DEPRESSION_DEG)): return None
    t = h / y
    return z * t, x * t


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
