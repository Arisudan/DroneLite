import os
import sys
import unittest

TOOLS = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "tools_scripts"))
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)

import hold_report as HR  # noqa: E402
import hover_fit as HF    # noqa: E402


class TestHoldReportCritic(unittest.TestCase):
    def test_critic_coherence_and_flatline(self):
        rows = []
        for i in range(15):
            rows.append({
                "sent_arm": "1", "phase": "holding",
                "range_m": "0.52", "range_age_s": "0.03",
                "sent_vel_fwd_mps": "0.15", "fc_vfwd_mps": "0.05",
                "sent_vel_right_mps": "0.0", "fc_vright_mps": "0.0",
            })
        c = HR.critic(rows)
        self.assertEqual(c["flatline_max_run"], 15)
        self.assertAlmostEqual(c["vel_fwd"]["ratio"], 0.05 / 0.15, delta=0.01)
        self.assertIsNone(c["vel_right"])
        txt = "\n".join(HR.format_critic(c))
        self.assertIn("EKF under-reading", txt)
        self.assertIn("WARN optrange flatline: 15", txt)


class TestHoverFit(unittest.TestCase):
    def test_fit_missing_file_raises_or_returns_none(self):
        with self.assertRaises(OSError):
            HF.fit_bfl("/nonexistent/path/missing.BFL")


if __name__ == "__main__":
    unittest.main()
