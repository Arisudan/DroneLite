"""MOVE card of the FLY page (2026-12-01): up to four legs "forward m / right m" and a speed, all editable; RUN MOVE flies them one after the other on the FC velocity mode (nimbus_core/moves.py).
The numbers start from config/moves.json (the last ones that were run), nothing is fixed in code. Negative = backward / left."""
from __future__ import annotations

from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import QDoubleSpinBox, QGridLayout, QLabel, QPushButton, QHBoxLayout

from nimbus_core import moves as MV
from .components.card import Card

ROWS = 4


class MoveCard(Card):
    runRequested = pyqtSignal(list, float)
    stopRequested = pyqtSignal()

    def __init__(self, parent=None) -> None:
        super().__init__("Move", "", parent)
        legs, speed = MV.load_defaults()
        grid = QGridLayout(); grid.setHorizontalSpacing(10); grid.setVerticalSpacing(4); grid.setContentsMargins(0, 0, 0, 0)
        for c, h in enumerate(("Leg", "Forward (m)", "Right (m)")):
            lab = QLabel(h); lab.setObjectName("faint"); grid.addWidget(lab, 0, c)
        self.fwd, self.right = [], []
        for r in range(ROWS):
            a, b = legs[r] if r < len(legs) else (0.0, 0.0)
            f = self._spin(a); g = self._spin(b); self.fwd.append(f); self.right.append(g)
            grid.addWidget(QLabel(str(r + 1)), r + 1, 0); grid.addWidget(f, r + 1, 1); grid.addWidget(g, r + 1, 2)
        self.body.addLayout(grid)
        sp = QHBoxLayout(); sp.setContentsMargins(0, 0, 0, 0); sp.addWidget(QLabel("Speed (m/s)"))
        self.speed_box = QDoubleSpinBox(); self.speed_box.setDecimals(2); self.speed_box.setSingleStep(0.01); self.speed_box.setRange(MV.MIN_SPEED_MPS, MV.MAX_SPEED_MPS); self.speed_box.setValue(speed)
        sp.addWidget(self.speed_box); sp.addStretch(1); self.body.addLayout(sp)
        bt = QHBoxLayout(); bt.setContentsMargins(0, 0, 0, 0)
        self.btn_run = QPushButton("RUN MOVE"); self.btn_stop = QPushButton("STOP MOVE"); bt.addWidget(self.btn_run); bt.addWidget(self.btn_stop); self.body.addLayout(bt)
        self.note = QLabel("Empty rows are skipped. Distances are in the drone's axes from where it hovers now; the FC speed estimate is about +-20 % off."); self.note.setObjectName("faint"); self.note.setWordWrap(True)
        self.body.addWidget(self.note)
        self.btn_run.clicked.connect(self._run); self.btn_stop.clicked.connect(self.stopRequested.emit)
        self.set_state(False, False, "")

    @staticmethod
    def _spin(v: float) -> QDoubleSpinBox:
        s = QDoubleSpinBox(); s.setDecimals(2); s.setSingleStep(0.1); s.setRange(-MV.MAX_LEG_M, MV.MAX_LEG_M); s.setValue(v); return s

    def legs(self) -> list:
        return [(self.fwd[i].value(), self.right[i].value()) for i in range(ROWS) if abs(self.fwd[i].value()) > 1e-9 or abs(self.right[i].value()) > 1e-9]

    def speed(self) -> float:
        return float(self.speed_box.value())

    def _run(self) -> None:
        self.runRequested.emit(self.legs(), self.speed())

    def remember(self) -> None:
        """Called after a move was accepted: the next start shows these numbers."""
        MV.save_defaults(self.legs(), self.speed())

    def set_state(self, can_run: bool, running: bool, text: str) -> None:
        self.btn_run.setEnabled(can_run and not running); self.btn_stop.setEnabled(running)
        for w in self.fwd + self.right + [self.speed_box]: w.setEnabled(not running)
        self.set_meta(text) if hasattr(self, "set_meta") else None
