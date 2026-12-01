import os
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt6.QtWidgets import QApplication, QCheckBox, QMessageBox  # noqa: E402

from nimbus_gcs.main_window import MainWindow, apply_dark          # noqa: E402
from nimbus_gcs.components.sidebar_nav import SidebarNav, SectionStack  # noqa: E402
from nimbus_gcs.system_page import SetupPage                       # noqa: E402
from nimbus_gcs.settings_page import SettingsPage                  # noqa: E402

_app = QApplication.instance() or QApplication([])
apply_dark(_app)
SHOTS = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "docs", "gcs_screens", "build_v5")


class TestSidebarNav(unittest.TestCase):
    def test_entries_state_text_and_search(self):
        n = SidebarNav()
        for k, t, s in (("a", "Sensors", "ok"), ("b", "Calibration", "caution"), ("c", "Radio", "setup")):
            n.add_entry(k, t, s)
        self.assertEqual([n.state_text(k) for k in "abc"], ["OK", "CAUTION", "NEEDS SETUP"])
        self.assertEqual(n.current(), "a")
        got = []; n.selected.connect(got.append); n.select("c"); self.assertEqual(got, ["c"])
        n.search.setText("cali"); self.assertEqual(n.visible_keys(), ["b"])
        n.search.setText("needs"); self.assertEqual(n.visible_keys(), ["c"])
        n.set_state("c", "ok"); self.assertEqual(n.state_text("c"), "OK")


class TestPagesB(unittest.TestCase):
    def setUp(self):
        for nm in ("question", "information", "warning", "critical"):
            setattr(QMessageBox, nm, staticmethod(lambda *a, **k: (_ for _ in ()).throw(AssertionError("dialog"))))

    def test_setup_page_sections_no_checkbox_and_arming_warning(self):
        w = MainWindow()
        try:
            p = SetupPage(w); p.refresh()
            self.assertEqual(p.hub.nav.keys(), ["sensors", "motors", "calibration", "radio"])      # Motor test restored 2026-11-23 (owner)
            warn = [l.text() for l in p.sections["motors"].findChildren(__import__("PyQt6.QtWidgets", fromlist=["QLabel"]).QLabel) if l.text().startswith("THIS ARMS THE DRONE")]
            self.assertTrue(warn)                                                                   # the arming warning is on the page
            self.assertEqual(p.findChildren(QCheckBox), [])
            p.hub.nav.select("calibration"); self.assertIs(p.hub.stack.currentWidget().widget(), p.sections["calibration"])
        finally:
            w.close()

    def test_settings_uses_sidebar_and_schema_groups(self):
        from nimbus_core import settings as S
        w = MainWindow()
        try:
            p = SettingsPage(w)
            self.assertEqual(p.nav.keys(), [g["group"] for g in S.SCHEMA])
            self.assertEqual(p.stack.count(), len(S.SCHEMA)); self.assertEqual(p.findChildren(QCheckBox), [])
        finally:
            w.close()

    def test_screenshots(self):
        os.makedirs(SHOTS, exist_ok=True)
        w = MainWindow(); w.resize(1920, 1080); w.show()
        try:
            for name, page in (("setup", SetupPage(w)), ("settings", SettingsPage(w))):
                page.resize(1920, 1080); page.show(); _app.processEvents()
                page.grab().save(os.path.join(SHOTS, name + ".png"))
        finally:
            w.close()


if __name__ == "__main__":
    unittest.main()


def test_move_window_edits_and_runs_through_the_director(tmp_path):
    """MOVE card: legs and speed are editable fields that start from config/moves.json (nothing fixed in code); RUN sends exactly what is shown; accepted numbers are remembered."""
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt6.QtWidgets import QApplication
    from nimbus_core import moves as MV
    from nimbus_gcs import move_card as MC
    app = QApplication.instance() or QApplication([])
    f = tmp_path / "moves.json"; MV.save_defaults([(0.8, 0.0), (0.0, -0.3)], 0.12, str(f))
    old = MV.DEFAULT_PATH; MV.DEFAULT_PATH = str(f)
    try:
        MV.load_defaults.__defaults__ = (str(f),); MV.save_defaults.__defaults__ = (str(f),)
        c = MC.MoveCard(); assert c.legs() == [(0.8, 0.0), (0.0, -0.3)] and abs(c.speed() - 0.12) < 1e-9          # shows the saved numbers, not fixed ones
        c.fwd[0].setValue(1.0); c.right[1].setValue(0.5); c.fwd[2].setValue(-0.4); c.speed_box.setValue(0.2)
        got = []; c.runRequested.connect(lambda legs, sp: got.append((legs, sp))); c.btn_run.setEnabled(True); c.btn_run.click()
        assert got == [([(1.0, 0.0), (0.0, 0.5), (-0.4, 0.0)], 0.2)]
        c.remember(); assert MV.load_defaults(str(f)) == ([(1.0, 0.0), (0.0, 0.5), (-0.4, 0.0)], 0.2)
        # quick-step directional button + expandable leg rows
        c.step_box.setValue(0.6); c.set_state(True, False, "")
        c.quick_btns[1][0].click()                                          # ↑ Forward
        assert got[-1] == ([(0.6, 0.0)], 0.2)
        c.btn_add.click(); assert c._visible_rows == 3
        c.btn_rem.click(); assert c._visible_rows == 2
        c.set_state(True, True, "Move: leg 1/3"); assert not c.btn_run.isEnabled() and c.btn_stop.isEnabled() and not c.fwd[0].isEnabled()    # locked while running
        c.set_state(False, False, ""); assert not c.btn_run.isEnabled()
    finally:
        MV.load_defaults.__defaults__ = (old,); MV.save_defaults.__defaults__ = (old,); MV.DEFAULT_PATH = old
