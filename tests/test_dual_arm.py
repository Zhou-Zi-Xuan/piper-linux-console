"""Offline tests for dual-arm unified console and per-arm isolation."""
import os
from pathlib import Path
import sys
import time
import unittest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))

from PyQt5.QtWidgets import QApplication
from piperx_controller import Controller
from piperx_transport import DemoTransport
from piper_dual_panel import DualArmControlPanel


class DualArmConsoleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(['test_dual_arm'])

    def _pump(self, seconds=0.25):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.01)

    def test_dual_arm_independent_models_payloads_tabs_and_global_hold(self):
        left_backend = DemoTransport(arm_type='piper_x', can_port='can_left')
        right_backend = DemoTransport(arm_type='piper', can_port='can_right')
        panel = DualArmControlPanel(
            Controller(left_backend), Controller(right_backend),
            demo=True, left_ns='left_arm', right_ns='right_arm')
        panel.show()
        self._pump(0.25)

        try:
            # Distinct per-namespace payload files prevent overwriting each other.
            self.assertEqual(panel.left_panel._payload_file().name, '.piper_payload_left_arm.json')
            self.assertEqual(panel.right_panel._payload_file().name, '.piper_payload_right_arm.json')

            # Distinct PiPER series models load distinct limits in each tab.
            self.assertEqual(panel.left_panel.active_arm_type, 'piper_x')
            self.assertEqual(panel.right_panel.active_arm_type, 'piper')
            self.assertEqual(panel.left_panel.sliders['joint4'].hi, 89.0)
            self.assertEqual(panel.right_panel.sliders['joint4'].hi, 100.0)
            self.assertEqual(panel.right_panel.sliders['joint5'].hi, 70.0)

            # Tab switching updates active stack index cleanly.
            self.assertEqual(panel.stack.currentIndex(), 0)
            panel.select_arm(1)
            self.assertEqual(panel.stack.currentIndex(), 1)
            self.assertTrue(panel.right_tab.isChecked())
            self.assertIn('can_left', panel.left_tab.text())
            self.assertIn('can_right', panel.right_tab.text())

            # Unlock both arms independently, then verify global hold_all locks both.
            panel.left_panel.controller.unlock()
            panel.right_panel.controller.unlock()
            self._pump(0.4)
            self.assertEqual(panel.left_panel.controller.snapshot()['state'], 'READY')
            self.assertEqual(panel.right_panel.controller.snapshot()['state'], 'READY')
            panel._refresh_header()
            self.assertTrue(panel.dual_home_button.isEnabled())

            panel.hold_all()
            self._pump(0.35)
            self.assertEqual(panel.left_panel.controller.snapshot()['state'], 'LOCKED')
            self.assertEqual(panel.right_panel.controller.snapshot()['state'], 'LOCKED')
            self.assertTrue(panel.left_panel.controller.snapshot()['can_close'])
            self.assertTrue(panel.right_panel.controller.snapshot()['can_close'])
        finally:
            panel.close()
            self._pump(0.2)


if __name__ == '__main__':
    unittest.main()
