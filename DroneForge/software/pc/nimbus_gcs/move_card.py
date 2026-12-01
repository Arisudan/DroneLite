"""MOVE card of the FLY page (2026-12-01): inline quick-step nudges + up to four editable legs "forward m / right m" and speed.
RUN MOVE flies them one after the other on the FC velocity mode (nimbus_core/moves.py).
The numbers start from config/moves.json (the last ones that were run), nothing is fixed in code. Negative = backward / left."""
from __future__ import annotations

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel, QPushButton, QWidget

from nimbus_core import moves as MV
from . import theme as T
from .components.card import Card

ROWS = 4


class MoveCard(Card):
    runRequested = pyqtSignal(list, float)
    stopRequested = pyqtSignal()

    def __init__(self, parent=None) -> None:
        super().__init__("Move", "", parent)
        legs, speed = MV.load_defaults()
        # --- quick 1-click directional step
        qrow = QHBoxLayout(); qrow.setContentsMargins(0, 0, 0, 0); qrow.setSpacing(4)
        self.step_box = QDoubleSpinBox(); self.step_box.setDecimals(2); self.step_box.setSingleStep(0.1)
        self.step_box.setRange(0.1, MV.MAX_LEG_M); self.step_box.setValue(0.5); self.step_box.setSuffix(" m")
        qrow.addWidget(self.step_box)
        self.quick_btns: list[tuple[QPushButton, float, float]] = []
        for sym, df, dr, tip in (("\u2190", 0.0, -1.0, "Left"), ("\u2191", 1.0, 0.0, "Forward"), ("\u2193", -1.0, 0.0, "Back"), ("\u2192", 0.0, 1.0, "Right")):
            b = QPushButton(sym); b.setFixedSize(30, 26); b.setToolTip(f"Quick move {tip} by Step")
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda _=False, a=df, c=dr: self._run_quick(a, c))
            qrow.addWidget(b); self.quick_btns.append((b, df, dr))
        qrow.addStretch(1); self.body.addLayout(qrow)

        # --- editable multi-leg table (1 row shown by default or saved legs, +/- to expand up to ROWS)
        grid = QGridLayout(); grid.setHorizontalSpacing(6); grid.setVerticalSpacing(3); grid.setContentsMargins(0, 0, 0, 0)
        for c, h in enumerate(("Leg", "Fwd (m)", "Right (m)")):
            lab = QLabel(h); lab.setObjectName("faint"); grid.addWidget(lab, 0, c)
        self.fwd, self.right, self._row_widgets = [], [], []
        for r in range(ROWS):
            a, b = legs[r] if r < len(legs) else (0.0, 0.0)
            lbl = QLabel(str(r + 1)); f = self._spin(a); g = self._spin(b)
            self.fwd.append(f); self.right.append(g)
            self._row_widgets.append((lbl, f, g))
            grid.addWidget(lbl, r + 1, 0); grid.addWidget(f, r + 1, 1); grid.addWidget(g, r + 1, 2)
        self.body.addLayout(grid)
        self._visible_rows = max(1, min(ROWS, len(legs)))
        self._apply_rows()

        # --- speed + add/remove leg row
        sp = QHBoxLayout(); sp.setContentsMargins(0, 0, 0, 0); sp.setSpacing(6)
        sp.addWidget(QLabel("Speed"))
        self.speed_box = QDoubleSpinBox(); self.speed_box.setDecimals(2); self.speed_box.setSingleStep(0.01)
        self.speed_box.setRange(MV.MIN_SPEED_MPS, MV.MAX_SPEED_MPS); self.speed_box.setValue(speed); self.speed_box.setSuffix(" m/s")
        sp.addWidget(self.speed_box); sp.addStretch(1)
        self.btn_add = QPushButton("+"); self.btn_add.setFixedSize(26, 24); self.btn_add.setToolTip("Add leg")
        self.btn_rem = QPushButton("\u2212"); self.btn_rem.setFixedSize(26, 24); self.btn_rem.setToolTip("Remove last leg")
        self.btn_add.clicked.connect(lambda: self._set_rows(self._visible_rows + 1))
        self.btn_rem.clicked.connect(lambda: self._set_rows(self._visible_rows - 1))
        sp.addWidget(self.btn_rem); sp.addWidget(self.btn_add)
        self.body.addLayout(sp)

        # --- run / stop
        bt = QHBoxLayout(); bt.setContentsMargins(0, 0, 0, 0); bt.setSpacing(8)
        self.btn_run = QPushButton("RUN MOVE"); self.btn_stop = QPushButton("STOP MOVE")
        self.btn_run.setMinimumHeight(28); self.btn_stop.setMinimumHeight(28)
        self.btn_run.setCursor(Qt.CursorShape.PointingHandCursor); self.btn_stop.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_run.setFont(T.f_label(10)); self.btn_stop.setFont(T.f_label(10))
        self.btn_run.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.ACC};color:{T.ACC};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.ACC};color:{T.ON_ACC};}} QPushButton:disabled{{color:{T.DISABLED};border:1px dashed {T.HAIR2};background:transparent;}}"
        )
        self.btn_stop.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.RED};color:{T.RED};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.RED};color:#FFFFFF;}} QPushButton:disabled{{color:{T.DISABLED};border:1px dashed {T.HAIR2};background:transparent;}}"
        )
        bt.addWidget(self.btn_run, 1); bt.addWidget(self.btn_stop, 1); self.body.addLayout(bt)
        self.body.addStretch(1)
        self.setStyleSheet(
            f"QDoubleSpinBox{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:4px;padding:2px 6px;}}"
            f"QDoubleSpinBox:focus{{border-color:{T.ACC};}} QDoubleSpinBox:disabled{{color:{T.DISABLED};border-color:{T.HAIR};}}"
        )
        for b in [b for b, _, _ in self.quick_btns] + [self.btn_add, self.btn_rem]:
            b.setFont(T.f_mono(11))
            b.setStyleSheet(
                f"QPushButton{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:4px;padding:0;}}"
                f"QPushButton:hover{{border-color:{T.ACC};color:{T.ACC};}} QPushButton:disabled{{color:{T.DISABLED};border-color:{T.HAIR};}}"
            )
        self.btn_run.clicked.connect(self._run); self.btn_stop.clicked.connect(self.stopRequested.emit)
        self.set_state(False, False, "")

    @staticmethod
    def _spin(v: float) -> QDoubleSpinBox:
        s = QDoubleSpinBox(); s.setDecimals(2); s.setSingleStep(0.1); s.setRange(-MV.MAX_LEG_M, MV.MAX_LEG_M); s.setValue(v); return s

    def _set_rows(self, n: int) -> None:
        n = max(1, min(ROWS, n))
        if n < self._visible_rows:
            for r in range(n, self._visible_rows):
                self.fwd[r].setValue(0.0); self.right[r].setValue(0.0)
        self._visible_rows = n
        self._apply_rows()

    def _apply_rows(self) -> None:
        for r, widgets in enumerate(self._row_widgets):
            vis = r < self._visible_rows
            for w in widgets: w.setVisible(vis)
        if hasattr(self, "btn_add"):
            self.btn_add.setEnabled(self._visible_rows < ROWS)
            self.btn_rem.setEnabled(self._visible_rows > 1)

    def legs(self) -> list:
        return [(self.fwd[i].value(), self.right[i].value()) for i in range(ROWS) if abs(self.fwd[i].value()) > 1e-9 or abs(self.right[i].value()) > 1e-9]

    def speed(self) -> float:
        return float(self.speed_box.value())

    def _run(self) -> None:
        self.runRequested.emit(self.legs(), self.speed())

    def _run_quick(self, df: float, dr: float) -> None:
        d = float(self.step_box.value())
        self.runRequested.emit([(round(df * d, 3), round(dr * d, 3))], self.speed())

    def remember(self) -> None:
        """Called after a move was accepted: the next start shows these numbers."""
        MV.save_defaults(self.legs(), self.speed())

    def set_state(self, can_run: bool, running: bool, text: str) -> None:
        self.btn_run.setEnabled(can_run and not running); self.btn_stop.setEnabled(running)
        for b, _, _ in self.quick_btns: b.setEnabled(can_run and not running)
        self.step_box.setEnabled(not running)
        for w in self.fwd + self.right + [self.speed_box]: w.setEnabled(not running)
        self.btn_add.setEnabled(not running and self._visible_rows < ROWS)
        self.btn_rem.setEnabled(not running and self._visible_rows > 1)
        self.set_meta(text) if hasattr(self, "set_meta") else None
