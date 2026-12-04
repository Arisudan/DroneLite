"""Click-to-floor geometry for a level, forward-facing camera (nimbus_core/click_to_floor.py)."""
import math
import os
import unittest

from nimbus_core import click_to_floor as C


class TestClickToFloor(unittest.TestCase):
    def test_bottom_centre_of_the_picture_is_the_nearest_floor_point(self):
        f, r = C.pixel_to_floor(320, 480, 0.46)                                      # camera height 0.46 + 0.04 = 0.5 m
        self.assertAlmostEqual(f, 0.5 * 292.2957 / 240.0, places=3); self.assertAlmostEqual(r, 0.0, places=6)

    def test_known_rows_give_metric_distances(self):
        for v, want in ((400, 0.5 * 292.2957 / 160.0), (300, 0.5 * 292.2957 / 60.0)):
            f, _r = C.pixel_to_floor(320, v, 0.46); self.assertAlmostEqual(f, want, places=3)

    def test_right_and_left_of_centre(self):
        f, r = C.pixel_to_floor(320 + 146.15, 400, 0.46); self.assertAlmostEqual(r, f * 0.5, places=3)     # 146.15 px = half the focal length
        f2, r2 = C.pixel_to_floor(320 - 146.15, 400, 0.46); self.assertAlmostEqual(r2, -r, places=6); self.assertAlmostEqual(f2, f, places=6)

    def test_horizon_and_above_are_rejected(self):
        for v in (240, 200, 0, 250, 258): self.assertIsNone(C.pixel_to_floor(320, v, 0.46), v)               # within about 4 degrees of the horizon or above
        self.assertIsNone(C.pixel_to_floor(320, 400, 0.0)); self.assertIsNone(C.pixel_to_floor(float("nan"), 400, 0.46))

    def test_pitch_nose_down_brings_the_floor_point_closer_nose_up_pushes_it_away(self):
        f0, _ = C.pixel_to_floor(320, 350, 0.46); fd, _ = C.pixel_to_floor(320, 350, 0.46, pitch_deg=2.0); fu, _ = C.pixel_to_floor(320, 350, 0.46, pitch_deg=-2.0)
        self.assertLess(fd, f0); self.assertGreater(fu, f0)

    def test_roll_moves_the_point_sideways_consistently_with_the_inverse(self):
        for pitch, roll in ((0.0, 0.0), (1.5, -1.0), (-1.0, 2.0)):
            for fwd, right in ((1.0, 0.0), (1.5, 0.5), (2.2, -0.8)):
                px = C.floor_to_pixel(fwd, right, 0.46, pitch, roll); self.assertIsNotNone(px)
                back = C.pixel_to_floor(px[0], px[1], 0.46, pitch, roll); self.assertIsNotNone(back, (pitch, roll, fwd, right))
                self.assertAlmostEqual(back[0], fwd, places=4); self.assertAlmostEqual(back[1], right, places=4)

    def test_a_half_degree_attitude_error_is_a_few_percent_at_three_metres(self):
        px = C.floor_to_pixel(3.0, 0.0, 0.46); f, _ = C.pixel_to_floor(px[0], px[1], 0.46, pitch_deg=0.5)
        self.assertLess(abs(f - 3.0) / 3.0, 0.08)

    def test_click_to_leg_limits(self):
        leg, why = C.click_to_leg(320, 400, 0.46); self.assertEqual(why, ""); self.assertEqual(len(leg), 2)
        leg, why = C.click_to_leg(320, 255, 0.46); self.assertIsNone(leg); self.assertTrue(why)               # too near the horizon
        far = C.floor_to_pixel(3.6, 0.0, 0.46); leg, why = C.click_to_leg(far[0], far[1], 0.46); self.assertIsNone(leg); self.assertIn("at most", why)


class TestClickCamera(unittest.TestCase):
    def _cam(self, scale=None):
        import tempfile
        return C.ClickCamera(1280, 720, focal_scale=scale, path=os.path.join(tempfile.mkdtemp(), "cal.json"))

    def test_centre_column_is_straight_ahead_and_left_right_are_symmetric(self):
        cam = self._cam(1.0); f, r = cam.floor_point(640, 560, 0.46); self.assertGreater(f, 0.5); self.assertAlmostEqual(r, 0.0, places=6)
        fa, ra = cam.floor_point(640 + 200, 560, 0.46); fb, rb = cam.floor_point(640 - 200, 560, 0.46); self.assertAlmostEqual(fa, fb, places=6); self.assertAlmostEqual(ra, -rb, places=6); self.assertGreater(ra, 0.0)

    def test_lower_in_the_picture_is_nearer(self):
        cam = self._cam(1.0); d = [cam.floor_point(640, v, 0.46)[0] for v in (700, 600, 500)]; self.assertTrue(d[0] < d[1] < d[2], d)

    def test_calibration_click_sets_the_scale_that_gives_the_known_distance_and_is_saved(self):
        cam = self._cam(1.0); f0, _ = cam.floor_point(640, 560, 0.46)
        for known in (f0 * 0.7, f0 * 1.3):
            sc, msg = cam.calibrate(640, 560, 0.46, known); self.assertIsNotNone(sc, msg); f1, _ = cam.floor_point(640, 560, 0.46); self.assertAlmostEqual(f1, known, delta=0.01 * known)
        self.assertAlmostEqual(C.load_focal_scale(cam.path), cam.scale, places=3)

    def test_calibration_refuses_nonsense(self):
        cam = self._cam(1.0); sc, msg = cam.calibrate(640, 200, 0.46, 1.5); self.assertIsNone(sc); self.assertTrue(msg)               # above the horizon
        sc, msg = cam.calibrate(640, 560, 0.46, 20.0); self.assertIsNone(sc)

    def test_leg_from_click_limits(self):
        cam = self._cam(1.0); leg, why = cam.leg_from_click(640, 600, 0.46); self.assertEqual(why, ""); self.assertEqual(len(leg), 2)
        leg, why = cam.leg_from_click(640, 300, 0.46); self.assertIsNone(leg); self.assertTrue(why)


if __name__ == "__main__":
    unittest.main()
