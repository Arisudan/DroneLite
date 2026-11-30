"""Steering input for EXPLORE: the PC autonomy (explorer / roamer, a separate process) sends its stick wishes here and the GCS puts them on the radio.

The same path on the simulation and on the real drone: explorer -> UDP 127.0.0.1:5766 (JSON {"roll", "pitch", "yaw", "seq", "done"?}) -> this listener -> HoverAutonomy.controls() -> CRSF.
Betaflight stick conventions, -1..1: roll + = right, pitch + = forward, yaw + = clockwise (right). The GCS only uses them while the operator has EXPLORE on and the FC holds the height;
take-off, land, SAFE and the height stay with the GCS. Stale input (no packet for STALE_S) = centred sticks, so the FC's own position hold takes over. Localhost only."""
from __future__ import annotations

import json
import socket
import threading
import time
from typing import Optional

PORT = 5766
SENDER_WINDOW_S = 1.0       # a sender that was silent this long no longer counts
STALE_S = 0.3              # older than this: centred sticks (the FC holds the position)
MAX_TILT_STICK = 0.40      # roll / pitch cap: 0.40 = 10.9 deg through the Nimbus angle curve
MAX_YAW_STICK = 0.50
VEL_MAX_MPS = 0.25         # v4.9 velocity mode: the speed cap of an explorer command (stick +-MAX_TILT_STICK maps to +-VEL_MAX_MPS)


def _clip(v, lim: float) -> float:
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    if v != v:                # NaN
        return 0.0
    return max(-lim, min(lim, v))


class SteerLink:
    """Listens on 127.0.0.1:PORT in a thread. latest(now) -> (roll, pitch, yaw) or None when stale/absent."""

    def __init__(self, port: int = PORT, clock=time.monotonic) -> None:
        self.port = port; self.clock = clock
        self._lock = threading.Lock(); self._last = None; self._vel = None; self._t = None; self.done = False; self.packets = 0; self._times: list = []
        self._sock: Optional[socket.socket] = None; self._thread: Optional[threading.Thread] = None; self._stop = threading.Event()
        self.error = ""
        self._src: dict = {}                 # 2026-11-30: source address -> time of its last packet; TWO live senders (a forgotten explorer + a test tool) interleaved their packets and the drone followed neither
        self.done_reason = ""
        self.active = False          # set by the autonomy: True while EXPLORE applies the sticks; every packet is answered with {"explore": active} so the explorer pauses when it is off

    def start(self) -> bool:
        if self._thread is not None:
            return True
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", self.port)); s.settimeout(0.2)
        except OSError as e:
            self.error = f"steering port {self.port} unavailable: {e.strerror or e}"; return False
        self._sock = s; self._stop.clear(); self.error = ""
        self._thread = threading.Thread(target=self._run, name="steer-link", daemon=True); self._thread.start()
        return True

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._sock is not None:
            self._sock.close()
        self._sock = self._thread = None
        with self._lock:
            self._last = self._vel = self._t = None; self.done = False

    @property
    def running(self) -> bool:
        return self._thread is not None

    def feed(self, data: bytes, now: Optional[float] = None, src=None) -> bool:
        """One packet (also used by tests). Returns False for a malformed one. src = the sender's address (None = unknown, counted as one anonymous sender)."""
        try:
            d = json.loads(data.decode("utf-8", "replace"))
            if not isinstance(d, dict):
                return False
        except ValueError:
            return False
        now = self.clock() if now is None else now
        with self._lock:
            self._src[src] = now
            for k in [k for k, t in self._src.items() if now - t > SENDER_WINDOW_S]: del self._src[k]
            if d.get("done"):
                self.done = True; self.done_reason = str(d.get("reason", ""))[:80]; self._last = None; self._vel = None; self._t = None; return True
            self._last = (_clip(d.get("roll", 0.0), MAX_TILT_STICK), _clip(d.get("pitch", 0.0), MAX_TILT_STICK), _clip(d.get("yaw", 0.0), MAX_YAW_STICK))
            if "vf" in d or "vr" in d:                                            # an explicit speed command (m/s): forward, right
                self._vel = (_clip(d.get("vf", 0.0), VEL_MAX_MPS), _clip(d.get("vr", 0.0), VEL_MAX_MPS))
            else:                                                                  # the tilt sticks of the old protocol, read as a speed wish
                self._vel = (self._last[1] / MAX_TILT_STICK * VEL_MAX_MPS, self._last[0] / MAX_TILT_STICK * VEL_MAX_MPS)
            self._t = now; self.packets += 1; self._times = [t for t in self._times if now - t < 1.0] + [now]
        return True

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            self.feed(data, src=addr)
            try:
                self._sock.sendto(json.dumps({"explore": bool(self.active)}).encode(), addr)
            except OSError:
                pass

    def senders(self, now: Optional[float] = None) -> int:
        """How many different programs sent a packet in the last SENDER_WINDOW_S (1 = normal)."""
        now = self.clock() if now is None else now
        with self._lock:
            return len([1 for t in self._src.values() if now - t <= SENDER_WINDOW_S])

    def conflict(self, now: Optional[float] = None) -> bool:
        return self.senders(now) > 1

    def latest(self, now: Optional[float] = None):
        now = self.clock() if now is None else now
        if self.conflict(now): return None                       # two senders: neither is believed, the command is zero (the FC holds)
        with self._lock:
            if self._last is None or self._t is None or now - self._t > STALE_S:
                return None
            return self._last

    def latest_vel(self, now: Optional[float] = None):
        """(forward m/s, right m/s, yaw stick) or None when stale/absent. Speeds are capped at VEL_MAX_MPS."""
        now = self.clock() if now is None else now
        if self.conflict(now): return None
        with self._lock:
            if self._last is None or self._vel is None or self._t is None or now - self._t > STALE_S:
                return None
            return (self._vel[0], self._vel[1], self._last[2])

    def rate_hz(self, now: Optional[float] = None) -> float:
        now = self.clock() if now is None else now
        with self._lock:
            return float(len([t for t in self._times if now - t < 1.0]))
