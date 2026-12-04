"""MOVE card of the FLY page (redesigned 2026-12-02): ONE leg shown at start (forward 0.5 m, right 0 m), "+ Add leg" for more (up to four), FORWARD and RIGHT separated by a vertical line.
Distances are typed freely ("0.5", ".5", "1", "-0.25" - no forced 0.00 format; the field shows what you typed, tidied: 0.5, 1, -0.25) and clamped to +-3 m. Negative = back / left.
RUN MOVE flies the legs one after the other on the FC velocity mode (nimbus_core/moves.py). Speed and the calibration come from config/moves.json."""
from __future__ import annotations

from PyQt6.QtCore import QLocale, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QDoubleValidator
from PyQt6.QtWidgets import QFrame, QGridLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSizePolicy, QVBoxLayout, QWidget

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
    """Layout (2026-12-04, concept 1): everything that can grow (speed, target readout, legs, quick step, click switch) sits in a SCROLL AREA, so a small window scrolls instead of overlapping;
    RUN MOVE and STOP MOVE are pinned under it and always visible."""
    runRequested = pyqtSignal(list, float)
    stopRequested = pyqtSignal()

    def __init__(self, parent=None) -> None:
        super().__init__("Move", "", parent)
        _legs, speed = MV.load_defaults()                                       # only the speed is restored: the legs always start as 0.5 forward / 0 right
        self.layout().setContentsMargins(12, 8, 12, 10); self.layout().setSpacing(6); self.set_title("")            # the MOVE tab above already names it
        v = QVBoxLayout(); v.setContentsMargins(0, 0, 0, 0); v.setSpacing(10); self.body.addLayout(v, 1)             # no scroll area (the FLY page has none): the number of leg rows follows the card height
        ttl = QLabel("MOVE"); ttl.setFont(T.f_label(13)); ttl.setStyleSheet(f"color:{T.TXT};"); v.addWidget(ttl)           # plain title

        # --- 1 click-on-video switch (top), 2 target read-out right under it
        self.chk_click_go = QPushButton("CLICK ON VIDEO = GO  (off)"); self.chk_click_go.setCheckable(True); self.chk_click_go.setChecked(False); self.chk_click_go.setFixedHeight(36); self.chk_click_go.setCursor(Qt.CursorShape.PointingHandCursor)
        self.chk_click_go.setToolTip("Off: a click on the video only sets the target (marker + distance) and fills the legs: press RUN MOVE. On: the click starts the move (Nimbus style).")
        self.chk_click_go.toggled.connect(lambda on: self.chk_click_go.setText("CLICK ON VIDEO = GO  (ON: a click starts the move)" if on else "CLICK ON VIDEO = GO  (off)")); v.addWidget(self.chk_click_go)
        self.target_box = QFrame(); self.target_box.setObjectName("moveTarget"); self.target_box.setFixedHeight(34); tb = QHBoxLayout(self.target_box); tb.setContentsMargins(12, 0, 12, 0); tb.setSpacing(10)
        self.target_title = QLabel("TARGET"); self.target_title.setObjectName("faint"); self.target_title.setFont(T.f_label(9))
        self.target_lbl = QLabel("click the floor on the video"); self.target_lbl.setFont(T.f_body(11)); self.target_lbl.setMinimumHeight(18)
        tb.addWidget(self.target_title); tb.addWidget(self.target_lbl, 1); v.addWidget(self.target_box)

        # --- 3 speed: SLOW | NORMAL | FAST (names only); the chosen speed in m/s is on the right
        _legs0, speed = _legs, speed
        sp = QHBoxLayout(); sp.setContentsMargins(0, 0, 0, 0); sp.setSpacing(6)
        self.speed_box = NumField(speed, MV.MIN_SPEED_MPS, MV.MAX_SPEED_MPS); self.speed_box.setFixedWidth(64); self.speed_box.setFixedHeight(36)
        self.preset_btns = []
        for name, (pv, pa, pj) in MV.PRESETS.items():                          # Nimbus-style speed presets: the acceleration and jerk follow the speed
            pb = QPushButton(name); pb.setCheckable(True); pb.setFixedHeight(36); pb.setMinimumWidth(60); pb.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed); pb.setCursor(Qt.CursorShape.PointingHandCursor)
            pb.setToolTip(f"{name}: {pv:.2f} m/s, acceleration {pa:g} m/s2, jerk {pj:g} m/s3"); pb.clicked.connect(lambda _=False, x=pv: self.speed_box.setValue(x)); sp.addWidget(pb, 1); self.preset_btns.append((pb, pv))
        sp.addSpacing(6); sp.addWidget(self.speed_box); u = QLabel("m/s"); u.setObjectName("faint"); sp.addWidget(u); v.addLayout(sp)
        self.speed_box.textChanged.connect(self._sync_presets)

        # --- 4 legs: FORWARD | RIGHT, equal columns, a vertical line exactly between, equal gaps; one row to start, "+ Add leg" for more (up to four)
        grid = QGridLayout(); grid.setHorizontalSpacing(12); grid.setVerticalSpacing(10); grid.setContentsMargins(0, 0, 0, 0)
        grid.setColumnStretch(1, 1); grid.setColumnStretch(3, 1); grid.setColumnMinimumWidth(0, 22); grid.setColumnMinimumWidth(4, 22)
        h1 = QLabel("\u2191  FORWARD  m"); h2 = QLabel("\u2192  RIGHT  m")
        for h in (h1, h2): h.setAlignment(Qt.AlignmentFlag.AlignCenter); h.setObjectName("faint"); h.setFont(T.f_label(9)); h.setFixedHeight(18)
        grid.addWidget(h1, 0, 1); grid.addWidget(h2, 0, 3)
        self.vline = QFrame(); self.vline.setFrameShape(QFrame.Shape.VLine); self.vline.setFixedWidth(1)
        self.vline.setStyleSheet(f"QFrame{{background:{T.HAIR2};border:none;}}"); self.vline.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)
        grid.addWidget(self.vline, 0, 2, ROWS + 1, 1)
        self.fwd, self.right, self.rem_btns, self._row_widgets = [], [], [], []
        for r in range(ROWS):
            a, b = START_LEG if r == 0 else (0.0, 0.0)
            lbl = QLabel(str(r + 1)); lbl.setAlignment(Qt.AlignmentFlag.AlignCenter); lbl.setObjectName("faint")
            f = NumField(a); g = NumField(b)
            for w in (f, g): w.setFixedHeight(38)
            rb = QPushButton("\u00d7"); rb.setFixedSize(22, 22); rb.setToolTip(f"Remove leg {r + 1}"); rb.setCursor(Qt.CursorShape.PointingHandCursor)
            rb.clicked.connect(lambda _=False, i=r: self._remove_leg(i))
            self.fwd.append(f); self.right.append(g); self.rem_btns.append(rb); self._row_widgets.append((lbl, f, g, rb))
            grid.addWidget(lbl, r + 1, 0); grid.addWidget(f, r + 1, 1); grid.addWidget(g, r + 1, 3)
            if r > 0: grid.addWidget(rb, r + 1, 4)                             # leg 1 cannot be removed
        v.addLayout(grid)
        self._visible_rows = 1
        v.addSpacing(8)                                                         # air above the Add leg button
        ar = QHBoxLayout(); ar.setContentsMargins(0, 0, 0, 0); ar.setSpacing(10)
        self.btn_add = QPushButton("+  Add leg"); self.btn_add.setFixedHeight(30); self.btn_add.setMinimumWidth(116); self.btn_add.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_add.setToolTip("Add another leg (up to 4): it is flown after the one above"); self.btn_add.clicked.connect(self._add_leg)
        self.leg_count = QLabel("leg 1 of 4"); self.leg_count.setObjectName("faint"); ar.addWidget(self.btn_add); ar.addWidget(self.leg_count); ar.addStretch(1); v.addLayout(ar)
        self._apply_rows()
        v.addSpacing(6)

        # --- 5 quick step: a controller-style cross of four 3D keys on a rounded plate, the step size (m) beside it
        qrow = QHBoxLayout(); qrow.setContentsMargins(0, 0, 0, 0); qrow.setSpacing(24); self.quick_btns: list = []
        plate = QFrame(); plate.setObjectName("dpadPlate"); pg = QGridLayout(plate); pg.setContentsMargins(12, 9, 12, 9); pg.setSpacing(7)
        pos = {"Left": (1, 0), "Forward": (0, 1), "Back": (2, 1), "Right": (1, 2)}
        for sym, df, dr, tip in (("\u2190", 0.0, -1.0, "Left"), ("\u2191", 1.0, 0.0, "Forward"), ("\u2193", -1.0, 0.0, "Back"), ("\u2192", 0.0, 1.0, "Right")):
            b = QPushButton(sym); b.setObjectName("pad"); b.setFixedSize(58, 42); b.setToolTip(f"Quick move {tip} by the step"); b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.clicked.connect(lambda _=False, a=df, c=dr: self._run_quick(a, c)); pg.addWidget(b, *pos[tip]); self.quick_btns.append((b, df, dr))
        hub = QLabel(); hub.setObjectName("padHub"); hub.setFixedSize(26, 26); pg.addWidget(hub, 1, 1, Qt.AlignmentFlag.AlignCenter)
        qrow.addStretch(1); qrow.addWidget(plate)
        stp = QVBoxLayout(); stp.setSpacing(4); stp.setContentsMargins(0, 0, 0, 0)
        sl_ = QLabel("STEP"); sl_.setObjectName("faint"); sl_.setFont(T.f_label(9)); sl_.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.step_box = NumField(0.5, 0.1, MV.MAX_LEG_M); self.step_box.setFixedSize(66, 34)
        ml = QLabel("m"); ml.setObjectName("faint"); ml.setAlignment(Qt.AlignmentFlag.AlignCenter)
        stp.addStretch(1); stp.addWidget(sl_); stp.addWidget(self.step_box); stp.addWidget(ml); stp.addStretch(1); qrow.addLayout(stp); qrow.addStretch(1); v.addLayout(qrow)

        v.addStretch(1)

        # --- pinned at the bottom: RUN MOVE / STOP MOVE (always visible; disabled = a solid dim box, not dashed)
        bt = QHBoxLayout(); bt.setContentsMargins(0, 2, 0, 0); bt.setSpacing(8)
        self.btn_run = QPushButton("RUN MOVE"); self.btn_stop = QPushButton("STOP MOVE")
        for b in (self.btn_run, self.btn_stop): b.setFixedHeight(42); b.setCursor(Qt.CursorShape.PointingHandCursor); b.setFont(T.f_label(11))
        off = f"QPushButton:disabled{{color:{T.DISABLED};border:1px solid {T.HAIR2};background:{T.BG};}}"
        self.btn_run.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.ACC};color:{T.ACC};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.OK};border-color:{T.OK};color:{T.ON_ACC};}}" + off)
        self.btn_stop.setStyleSheet(
            f"QPushButton{{background:{T.PANEL};border:1px solid {T.RED};color:{T.RED};border-radius:6px;font-weight:700;padding:0 10px;}}"
            f"QPushButton:hover{{background:{T.RED};border-color:{T.RED};color:{T.ON_ACC};}}" + off)
        bt.addWidget(self.btn_run, 1); bt.addWidget(self.btn_stop, 1); self.body.addLayout(bt)

        self.setStyleSheet(
            f"QLineEdit{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:5px;padding:2px 6px;selection-background-color:{T.ACC};selection-color:{T.ON_ACC};}}"
            f"QLineEdit:focus{{border:1px solid {T.ACC};}} QLineEdit:disabled{{color:{T.DISABLED};border-color:{T.HAIR};}}"
            f"#moveTarget{{background:{T.BG};border:1px solid {T.HAIR2};border-radius:6px;}}"
            f"#dpadPlate{{background:{T.BG};border:1px solid {T.HAIR};border-radius:16px;}}"
            f"#padHub{{border-radius:13px;border:1px solid {T.HAIR2};background:qlineargradient(x1:0,y1:0,x2:0,y2:1,stop:0 #0B0E13,stop:1 #222B38);}}"
            f"QPushButton#pad{{background:qlineargradient(x1:0,y1:0,x2:0,y2:1,stop:0 #35405A,stop:1 #1D2535);color:{T.TXT};border:1px solid {T.HAIR2};border-bottom:4px solid #070A0F;border-radius:9px;font-size:26px;padding:0;}}"
            f"QPushButton#pad:hover{{border-color:{T.ACC};color:{T.ACC};}}"
            f"QPushButton#pad:pressed{{background:#161C29;border-bottom:1px solid #070A0F;padding-top:3px;}}"
            f"QPushButton#pad:disabled{{color:{T.DISABLED};background:{T.PANEL};border:1px solid {T.HAIR};border-bottom:4px solid #0A0D12;}}")
        for f in self.fwd + self.right: f.setFont(T.f_mono(14))
        for f in (self.speed_box, self.step_box): f.setFont(T.f_mono(12))
        small = (f"QPushButton{{background:{T.BG};color:{T.TXT};border:1px solid {T.HAIR2};border-radius:5px;padding:0 8px;}}"
                 f"QPushButton:hover{{border-color:{T.ACC};color:{T.ACC};}} QPushButton:disabled{{color:{T.DISABLED};border:1px solid {T.HAIR};background:{T.BG};}}"
                 f"QPushButton:checked{{background:{T.ACC};color:{T.ON_ACC};border-color:{T.ACC};font-weight:700;}}")
        for b in [self.btn_add, self.chk_click_go] + self.rem_btns: b.setFont(T.f_mono(11)); b.setStyleSheet(small)
        for (b, _pv), hot in zip(self.preset_btns, (T.RED, T.OK, "#FF8A1F")):          # chosen speed lights up: Slow red, Normal green, Fast orange
            b.setFont(T.f_mono(11)); b.setStyleSheet(small.replace(f"QPushButton:checked{{background:{T.ACC};color:{T.ON_ACC};border-color:{T.ACC};font-weight:700;}}",
                                                      f"QPushButton:checked{{background:{hot};color:{T.ON_ACC};border-color:{hot};font-weight:700;}}"))
        for b, _, _ in self.quick_btns: b.setFont(T.f_body(26))
        self.btn_run.clicked.connect(self._run); self.btn_stop.clicked.connect(self.stopRequested.emit)
        self._sync_presets(); self.set_state(False, False, "")

    def _sync_presets(self) -> None:
        v = self.speed_box.value()
        for b, pv in self.preset_btns: b.setChecked(abs(v - pv) < 0.004)

    # --- legs
    def _max_rows(self) -> int:
        """Leg rows that fit at the card's current height (about 512 px with one row, 48 px per extra row): 1 to ROWS."""
        return max(1, min(ROWS, 1 + (self.height() - 512) // 48)) if (self.height() > 50 and self.isVisible()) else ROWS

    def resizeEvent(self, e) -> None:
        super().resizeEvent(e); self._apply_rows()

    def _add_leg(self) -> None:
        if self._visible_rows < self._max_rows():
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
        if hasattr(self, "btn_add"): self.btn_add.setEnabled(self._visible_rows < self._max_rows())
        if hasattr(self, "leg_count"): self.leg_count.setText(f"leg {self._visible_rows} of {ROWS}")

    def legs(self) -> list:
        """The visible legs that are not (0, 0)."""
        return [(self.fwd[i].value(), self.right[i].value()) for i in range(self._visible_rows) if abs(self.fwd[i].value()) > 1e-9 or abs(self.right[i].value()) > 1e-9]

    def speed(self) -> float:
        return float(self.speed_box.value())

    def set_click_leg(self, forward_m: float, right_m: float) -> None:
        """A click on the video sets ONE leg (the other rows are cleared): the target the operator then sends with RUN MOVE (or at once when 'Click = GO' is ticked)."""
        for i in range(len(self.fwd)):
            self.fwd[i].setValue(forward_m if i == 0 else 0.0); self.right[i].setValue(right_m if i == 0 else 0.0)
        self._visible_rows = 1; self._apply_rows()
        self.target_lbl.setText(f"{forward_m:+.2f} m fwd   {right_m:+.2f} m right"); self.target_title.setStyleSheet(f"color:{T.ACC};")

    def click_go(self) -> bool:
        return bool(self.chk_click_go.isChecked())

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
        for w in self.fwd + self.right + [self.speed_box, self.step_box] + [b for b, _ in self.preset_btns]: w.setEnabled(not running)
        self.btn_add.setEnabled(not running and self._visible_rows < self._max_rows())
        for b in self.rem_btns: b.setEnabled(not running)
        self.set_meta(text) if hasattr(self, "set_meta") else None
