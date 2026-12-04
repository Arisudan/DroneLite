#!/usr/bin/env python3
"""LIVE PREVIEW of the GCS (2026-12-04): opens a real GCS window on the built-in SIMULATED drone (no radio, no serial port, no video port, nothing is written to config/moves.json) and RELOADS ITSELF whenever a
source file of the GCS changes, so every design change is visible at once. ARM, TAKE OFF, the MOVE card, clicks on the video: all work on the simulated drone.
    python3 tools_scripts/gcs_preview.py                 # 1366x768 window (the size the layout is tuned for)
    python3 tools_scripts/gcs_preview.py --size 1920x1080
Safe next to a real GCS: it never opens the dongle, the FC or UDP 3000. Close the window (or Ctrl+C here) to stop."""
from __future__ import annotations

import argparse
import glob
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PC = os.path.normpath(os.path.join(HERE, "..", "software", "pc"))


def child(size: str) -> int:
    sys.path.insert(0, PC)
    os.chdir(PC)
    from nimbus_gcs import __main__ as M                       # sets the Qt platform (X11 / Wayland) exactly like the real GCS; main() itself is not run
    from PyQt6.QtCore import QTimer
    import nimbus_gcs.fly_page as FP
    from nimbus_core import moves as MV
    FP.load_choice = lambda: {"kind": "none"}                   # no video source: never bind UDP 3000 (a real GCS may own it)
    MV.save_defaults = lambda *a, **k: None                     # the preview never rewrites config/moves.json
    app = M.QApplication(sys.argv[:1]); M.apply_dark(app)
    win = M.MainWindow(); w, h = (int(x) for x in size.lower().split("x"))
    win.resize(w, h); win.setWindowTitle("DroneLite GCS  -  LIVE PREVIEW  (simulated drone: no hardware, auto-reloads on every change)")
    win.show(); QTimer.singleShot(900, lambda: win.model.connect_sim())
    rc = app.exec()
    win.deleteLater(); app.processEvents()
    return rc


def stamp() -> float:
    files = glob.glob(os.path.join(PC, "nimbus_gcs", "**", "*.py"), recursive=True) + glob.glob(os.path.join(PC, "nimbus_core", "*.py"))
    return max((os.path.getmtime(f) for f in files), default=0.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0]); ap.add_argument("--size", default="1366x768"); ap.add_argument("--child", action="store_true")
    a = ap.parse_args()
    if a.child: return child(a.size)
    print(f"preview window: {a.size}, reloads when a GCS file changes. Close the window or press Ctrl+C to stop.", flush=True)
    last = stamp()
    while True:
        p = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--child", "--size", a.size])
        while p.poll() is None:
            time.sleep(0.6)
            if stamp() > last + 0.01:
                last = stamp(); time.sleep(0.8); last = stamp()                       # let an edit finish, then reload
                p.terminate()
                try: p.wait(timeout=5)
                except subprocess.TimeoutExpired: p.kill()
                print("change detected: reloading the preview", flush=True); break
        else:
            if p.returncode == 0: return 0                                              # the window was closed by the user
            print(f"the preview crashed (exit {p.returncode}): fix the file; it reopens on the next save", flush=True)
            while stamp() <= last + 0.01: time.sleep(0.6)                               # wait for the next edit, then reopen
            last = stamp(); time.sleep(0.8); last = stamp()
        continue


if __name__ == "__main__":
    try: raise SystemExit(main())
    except KeyboardInterrupt: raise SystemExit(0)
