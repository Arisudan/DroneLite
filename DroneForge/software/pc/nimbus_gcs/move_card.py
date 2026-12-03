"""MOVE card of the FLY page (redesigned 2026-12-02): ONE leg shown at start (forward 0.5 m, right 0 m), "+ Add leg" for more (up to four), FORWARD and RIGHT separated by a vertical line.
Distances are typed freely ("0.5", ".5", "1", "-0.25" - no forced 0.00 format; the field shows what you typed, tidied: 0.5, 1, -0.25) and clamped to +-3 m. Negative = back / left.
RUN MOVE flies the legs one after the other on the FC velocity mode (nimbus_core/moves.py). Speed and the calibration come from config/moves.json."""
from __future__ import annotations

from PyQt6.QtCore import QLocale, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QDoubleValidator
from PyQt6.QtWidgets import QFrame, QGridLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSizePolicy

from nimbus_core import moves as MV
from . import theme as T
from .components.card import Card

ROWS = 4
START_LEG = (0.5, 0.0)            # what the card shows at start: forward 0.5 m, right 0 m


def _fmt(v: float) -> str:
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


class NumField(QLineEdit):
    """A number box you can simply type into: 0.5 stays 0.5 (not 0.50). value() / setValue() like a spin box; clamps to [lo, hi]; selects all on focus."""
    def __init__(self, value: float = 0.0, lo: float = -MV.MAX_LEG_M, hi: float = MV.MAX_LEG_M, parent=None) -> None:
        super().__init__(parent)
        self.lo, self.hi = float(lo), float(hi)
        v = QDoubleValidator(self.lo, self.hi, 3, self); v.setNotation(QDoubleValidator.Notation.StandardNotation); v.setLocale(QLocale(QLocale.Language.C)); self.setValidator(v)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter); self.setPlaceholderText("0"); self.setMaxLength(8)
        self.setValue(value); self.editingFinished.connect(self._tidy)

    def value(self) -> float:
        try: v = float(self.text().strip().replace(",", "."))
        except ValueError: v = 0.0                                              # empty, "-" or "." count as 0
        return min(max(v, self.lo), self.hi)

    def setValue(self, v: float) -> None:
        self.setText(_fmt(min(max(float(v), self.lo), self.hi)))

    def _tidy(self) -> None:
        self.setValue(self.value())

    def focusInEvent(self, e) -> None:
        super().focusInEvent(e); QTimer.singleShot(0, self.selectAll)


class MoveCard(Card):
    runRequested = pyqtSignal(list, float)
    stopRequested = pyqtSignal()

    def __init__(self, parent=None) -> None:
        super().__init__("Move", "", parent)
        _legs, speed = MV.load_defaults()                                       # only the speed is restored: the legs always start as 0.5 forward / 0 right
        grid = QGridLayout(); grid.setHorizontalSpacing(8); grid.setVerticalSpacing(6); grid.setContentsMargins(0, 0, 0, 0)
        grid.setColumnStretch(1, 1); grid.setColumnStretch(3, 1); grid.setColumnMinimumWidth(0, 14); grid.setColumnMinimumWidth(4, 24)
        h1 = QLabel("↑  FORWARD  m"); h2 = QLabel("→  RIGHT  m")
        for h in (h1, h2): h.setAlignment(Qt.AlignmentFlag.AlignCenter); h.setObjectName("faint"); h.setFont(T.f_label(9))
        grid.addWidget(h1, 0, 1); grid.addWidget(h2, 0, 3)
        self.vline = QFrame(); self.vline.setFrameShape(QFrame.Shape.VLine); self.vline.setFixedWidth(1)             # one continuous line between FORWARD and RIGHT, over every visible row
        self.vline.setStyleSheet(f"QFrame{{background:{T.HAIR2};border:none;}}"); self.vline.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
        grid.addWidget(self.vline, 0, 2, ROWS + 1, 1)
        self.fwd, self.right, self.rem_btns, self._row_widgets = [], [], [], []
        for r in range(ROWS):
            a, b = START_LEG if r == 0 else (0.0, 0.0)
            lbl = QLabel(str(r + 1)); lbl.setAlignment(Qt.AlignmentFlag.AlignCenter); lbl.setObjectName("faint")
            f = NumField(a); g = NumField(b)
            for w in (f, g): w.setMinimumHeight(34)
            rb = QPushButton("×"); rb.setFixedSize(22, 22); rb.setToolTip(f"Remove leg {r + 1}"); rb.setCursor(Qt.CursorShape.PointingHandCursor)
            rb.clicked.connect(lambda _=False, i=r: self._remove_leg(i))
            self.fwd.append(f); self.right.append(g); self.rem_btns.append(rb); self._row_widgets.append((lbl, f, g, rb))
            grid.addWidget(lbl, r + 1, 0); grid.addWidget(f, r + 1, 1); grid.addWidget(g, r + 1, 3)
            if r > 0: grid.addWidget(rb, r + 1, 4)                             # leg 1 cannot be removed
        self.body.addLayout(grid)
        self._visible_rows = 1; self._apply_rows()

        # --- speed + add leg
        sp = QHBoxLayout(); sp.setContentsMargins(0, 2, 0, 0); sp.setSpacing(6)
        lab = QLabel("Speed"); lab.setObjectName("faint"); sp.addWidget(lab)
        self.speed_box = NumField(speed, MV.MIN_SPEED_MPS, MV.MAX_SPEED_MPS); self.speed_box.setFixedWidth(64); self.speed_box.setMinimumHeight(28); sp.addWidget(self.speed_box)
        u = QLabel("m/s"); u.setObjectName("faint"); sp.addWidget(u)
        self.preset_btns = []
        for name, (pv, pa, pj) in MV.PRESETS.items():                          # Nimbus-style speed presets: one click sets the speed (the acceleration and jerk follow the speed)
            pb = QPushButton(name); pb.setMinimumHeight(28); pb.setCursor(Qt.CursorShape.PointingHandCursor)
            pb.setToolTip(f"{name}: {pv:.2f} m/s, acceleration {pa:g} m/s2, jerk {pj:g} m/s3"); pb.clicked.connect(lambda _=False, v=pv: self.speed_box.setValue(v)); sp.addWidget(pb); self.preset_btns.append(pb)
        sp.addStretch(1)
        self.btn_add = QPushButton("+  Add leg"); self.btn_add.setMinimumHeight(28); self.btn_add.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_add.setToolTip("Add another leg (up to 4): it is flown after the one above"); self.btn_add.clicked.connect(self._add_leg); sp.addWidget(self.btn_add)
        self.body.addLayout(sp)

        # --- run / stop
        bt = QHBoxLayout(); bt.setContentsMargins(0, 4, 0, 0); bt.setSpacing(8)
        self.btn_run = QPushButton("RUN MOVE"); self.btn_stop = QPushButton("STOP MOVE")
        for b in (self.btn_run, self.btn_stop): b.setMinimumHeight(34); b.setCursor(Qt.CursorShape.PointingHandCursor); b.setFont(T.f_label(10))
        self.btn_run.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.ACC};color:{T.ACC};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.ACC};color:{T.ON_ACC};}} QPushButton:disabled{{color:{T.DISABLED};border:1px dashed {T.HAIR2};background:transparent;}}")
        self.btn_stop.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.RED};color:{T.RED};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.RED};color:#FFFFFF;}} QPushButton:disabled{{color:{T.DISABLED};border:1px dashed {T.HAIR2};background:transparent;}}")
        bt.addWidget(self.btn_run, 1); bt.addWidget(self.btn_stop, 1); self.body.addLayout(bt)

        # --- quick 1-click step
        sep = QFrame(); sep.setFrameShape(QFrame.Shape.HLine); sep.setFixedHeight(1); sep.setStyleSheet(f"QFrame{{background:{T.HAIR};border:none;}}"); self.body.addWidget(sep)
        qrow = QHBoxLayout(); qrow.setContentsMargins(0, 0, 0, 0); qrow.setSpacing(4)
        ql = QLabel("Quick step"); ql.setObjectName("faint"); qrow.addWidget(ql)
        self.step_box = NumField(0.5, 0.1, MV.MAX_LEG_M); self.step_box.setFixedWidth(56); self.step_box.setMinimumHeight(26); qrow.addWidget(self.step_box)
        qrow.addWidget(QLabel("m")); qrow.addStretch(1)
        self.quick_btns: list = []
        for sym, df, dr, tip in (("←", 0.0, -1.0, "Left"), ("↑", 1.0, 0.0, "Forward"), ("↓", -1.0, 0.0, "Back"), ("→", 0.0, 1.0, "Right")):
            b = QPushButton(sym); b.setFixedSize(30, 26); b.setToolTip(f"Quick move {tip} by the step"); b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda _=False, a=df, c=dr: self._run_quick(a, c)); qrow.addWidget(b); self.quick_btns.append((b, df, dr))
        self.body.addLayout(qrow)
        self.note = QLabel("Minus = back / left. From where the drone hovers now, in its own axes."); self.note.setObjectName("faint"); self.note.setWordWrap(True); self.note.setFont(T.f_body(9))
        self.body.addWidget(self.note)
        self.body.addStretch(1)

        self.setStyleSheet(
            f"QLineEdit{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:5px;padding:2px 6px;selection-background-color:{T.ACC};selection-color:{T.ON_ACC};}}"
            f"QLineEdit:focus{{border:1px solid {T.ACC};}} QLineEdit:disabled{{color:{T.DISABLED};border-color:{T.HAIR};}}")
        for f in self.fwd + self.right: f.setFont(T.f_mono(14))
        for f in (self.speed_box, self.step_box): f.setFont(T.f_mono(11))
        small = (f"QPushButton{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:4px;padding:0 8px;}}"
                 f"QPushButton:hover{{border-color:{T.ACC};color:{T.ACC};}} QPushButton:disabled{{color:{T.DISABLED};border-color:{T.HAIR};}}")
        for b in [b for b, _, _ in self.quick_btns] + [self.btn_add] + self.rem_btns + self.preset_btns: b.setFont(T.f_mono(11)); b.setStyleSheet(small)
        self.btn_run.clicked.connect(self._run); self.btn_stop.clicked.connect(self.stopRequested.emit)
        self.set_state(False, False, "")

    # --- legs
    def _add_leg(self) -> None:
        if self._visible_rows < ROWS:
            r = self._visible_rows; self.fwd[r].setValue(0.0); self.right[r].setValue(0.0)
            self._visible_rows += 1; self._apply_rows(); self.fwd[r].setFocus()

    def _remove_leg(self, i: int) -> None:
        if i <= 0 or i >= self._visible_rows: return
        for r in range(i, self._visible_rows - 1):                                  # the legs below move up
            self.fwd[r].setValue(self.fwd[r + 1].value()); self.right[r].setValue(self.right[r + 1].value())
        last = self._visible_rows - 1; self.fwd[last].setValue(0.0); self.right[last].setValue(0.0)
        self._visible_rows -= 1; self._apply_rows()

    def _apply_rows(self) -> None:
        for r, widgets in enumerate(self._row_widgets):
            for w in widgets: w.setVisible(r < self._visible_rows)
        self.rem_btns[0].setVisible(False)
        if hasattr(self, "btn_add"): self.btn_add.setEnabled(self._visible_rows < ROWS)

    def legs(self) -> list:
        """The visible legs that are not (0, 0)."""
        return [(self.fwd[i].value(), self.right[i].value()) for i in range(self._visible_rows) if abs(self.fwd[i].value()) > 1e-9 or abs(self.right[i].value()) > 1e-9]

    def speed(self) -> float:
        return float(self.speed_box.value())

    def _run(self) -> None:
        self.runRequested.emit(self.legs(), self.speed())

    def _run_quick(self, df: float, dr: float) -> None:
        d = float(self.step_box.value())
        self.runRequested.emit([(round(df * d, 3), round(dr * d, 3))], self.speed())

    def remember(self) -> None:
        """Called after a move was accepted: the speed (and the last legs) are saved in config/moves.json; the calibration keys stay."""
        MV.save_defaults(self.legs(), self.speed())

    def set_state(self, can_run: bool, running: bool, text: str) -> None:
        self.btn_run.setEnabled(can_run and not running); self.btn_stop.setEnabled(running)
        for b, _, _ in self.quick_btns: b.setEnabled(can_run and not running)
        for w in self.fwd + self.right + [self.speed_box, self.step_box] + self.preset_btns: w.setEnabled(not running)
        self.btn_add.setEnabled(not running and self._visible_rows < ROWS)
        for b in self.rem_btns: b.setEnabled(not running)
        self.set_meta(text) if hasattr(self, "set_meta") else None
