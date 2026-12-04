"""Click on the live video (SceneView) and the MOVE card legs it fills (2026-12-04)."""
import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PyQt6.QtCore import QPointF, Qt
from PyQt6.QtGui import QImage
from PyQt6.QtTest import QTest
from PyQt6.QtWidgets import QApplication

from nimbus_gcs.move_card import MoveCard
from nimbus_gcs.viz.scene_view import SceneView

_app = QApplication.instance() or QApplication([])


class TestClickVideo(unittest.TestCase):
    def test_click_maps_the_widget_point_to_the_frame_pixel_with_letterboxing(self):
        sv = SceneView(); sv.resize(800, 600); img = QImage(1280, 720, QImage.Format.Format_BGR888); img.fill(0); sv.set_frame(img); got = []
        sv.video_clicked.connect(lambda u, v, w, h, sh: got.append((u, v, w, h, sh)))
        x0, y0, s = sv._video_rect(); self.assertAlmostEqual(s, 800 / 1280, places=6)
        QTest.mouseClick(sv, Qt.MouseButton.LeftButton, pos=QPointF(x0 + 640 * s, y0 + 360 * s).toPoint())
        self.assertEqual(len(got), 1); u, v, w, h, sh = got[0]; self.assertAlmostEqual(u, 640, delta=2); self.assertAlmostEqual(v, 360, delta=2); self.assertEqual((w, h, sh), (1280, 720, False))
        QTest.mouseClick(sv, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.ShiftModifier, pos=QPointF(x0 + 100 * s, y0 + 100 * s).toPoint()); self.assertTrue(got[-1][4])

    def test_click_outside_the_picture_or_without_a_frame_is_ignored(self):
        sv = SceneView(); sv.resize(800, 800); got = []; sv.video_clicked.connect(lambda *a: got.append(a))
        QTest.mouseClick(sv, Qt.MouseButton.LeftButton, pos=QPointF(100, 100).toPoint()); self.assertEqual(got, [])             # no frame
        img = QImage(1280, 720, QImage.Format.Format_BGR888); img.fill(0); sv.set_frame(img)
        QTest.mouseClick(sv, Qt.MouseButton.LeftButton, pos=QPointF(100, 5).toPoint()); self.assertEqual(got, [])                  # in the black bar above the picture

    def test_marker_draws_and_clears(self):
        sv = SceneView(); sv.resize(800, 600); img = QImage(1280, 720, QImage.Format.Format_BGR888); img.fill(0); sv.set_frame(img)
        sv.set_click_marker(640, 500, "+1.20 m fwd, +0.30 m right"); sv.grab(); self.assertIsNotNone(sv._mark); sv.clear_click_marker(); self.assertIsNone(sv._mark)

    def test_move_card_takes_one_leg_from_a_click_and_click_go_is_off_by_default(self):
        mc = MoveCard(); mc.set_click_leg(1.23, -0.4); self.assertEqual(mc.legs()[0], (1.23, -0.4)); self.assertEqual(len(mc.legs()), 1); self.assertFalse(mc.click_go())
        mc.chk_click_go.setChecked(True); self.assertTrue(mc.click_go())


if __name__ == "__main__":
    unittest.main()
