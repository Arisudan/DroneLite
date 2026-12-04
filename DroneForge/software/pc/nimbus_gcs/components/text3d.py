"""3D-looking text (2026-12-04): an extruded, bevel-lit face made of a few offset dark copies under a vertical gradient fill. Used by the MOVE card title and the MOVE drawer handle. Paint only."""
from __future__ import annotations

from PyQt6.QtCore import QPointF, QRectF, QSize, Qt
from PyQt6.QtGui import QBrush, QColor, QFont, QLinearGradient, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import QPushButton, QWidget

from .. import theme as T


def draw_text3d(p: QPainter, cx: float, cy: float, text: str, font: QFont, depth: int = 4) -> None:
    """Draw `text` centred on (cx, cy): `depth` px of extrusion down-right, then a light-to-accent gradient face with a thin highlight edge."""
    path = QPainterPath(); path.addText(QPointF(0, 0), font, text)
    br = path.boundingRect(); path.translate(cx - br.center().x(), cy - br.center().y()); br = path.boundingRect()
    p.save(); p.setRenderHint(QPainter.RenderHint.Antialiasing)
    for i in range(depth, 0, -1):                                   # extrusion: darkest at the far end
        p.save(); p.translate(i * 0.85, i * 0.85); p.fillPath(path, QColor(T.ACC_DEEP).darker(150 + 18 * i)); p.restore()
    g = QLinearGradient(0, br.top(), 0, br.bottom()); g.setColorAt(0.0, QColor("#FFFFFF")); g.setColorAt(0.5, QColor(T.ACC)); g.setColorAt(1.0, QColor(T.ACC_DEEP))
    p.fillPath(path, QBrush(g)); p.setPen(QPen(QColor(255, 255, 255, 110), 0.7)); p.drawPath(path)
    p.restore()


class Text3DLabel(QWidget):
    def __init__(self, text: str, px: int = 22, parent=None) -> None:
        super().__init__(parent)
        self._text = text; self._font = T.f_body(px); self._font.setWeight(QFont.Weight.Black); self._font.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 5)
        self.setFixedHeight(px + 12); self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)

    def sizeHint(self) -> QSize:
        return QSize(150, self.height())

    def paintEvent(self, _e) -> None:
        p = QPainter(self); w = p.fontMetrics().horizontalAdvance(self._text)
        path = QPainterPath(); path.addText(QPointF(0, 0), self._font, self._text); tw = path.boundingRect().width()
        draw_text3d(p, tw / 2 + 2, self.height() / 2 - 1, self._text, self._font, 4); p.end()


class DrawerHandle(QPushButton):
    """The slim checkable handle of the MOVE drawer: one arrow, centred (points left to close the drawer, right to open it)."""
    def paintEvent(self, e) -> None:
        super().paintEvent(e)
        p = QPainter(self); p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setFont(T.f_body(20)); p.setPen(QColor(T.ACC if self.isChecked() else T.TXT))
        p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "\u25c2" if self.isChecked() else "\u25b8"); p.end()
