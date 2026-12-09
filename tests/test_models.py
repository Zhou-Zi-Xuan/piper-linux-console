"""Multi-model PiPER series limits, validation, and dynamic switching tests."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piper_models import (
    ARM_JOINTS, JOINTS, SUPPORTED_ARM_TYPES, arm_brand, arm_label,
    limits_for_arm, normalize_arm_type,
)
from piperx_controller import Controller, readiness_error
from piperx_transport import DemoTransport, validate_positions


class PiperSeriesModelTests(unittest.TestCase):
    def test_all_four_piper_models_have_expected_joint_limits(self):
        self.assertEqual(SUPPORTED_ARM_TYPES, ('piper', 'piper_h', 'piper_l', 'piper_x'))
        self.assertEqual(limits_for_arm('piper')['joint4'], (-100., 100.))
        self.assertEqual(limits_for_arm('piper')['joint5'], (-70., 70.))
        self.assertEqual(limits_for_arm('piper_h')['joint4'], (-135., 135.))
        self.assertEqual(limits_for_arm('piper_h')['joint5'], (-89.5, 89.5))
        self.assertEqual(limits_for_arm('piper_l')['joint4'], (-127., 127.))
        self.assertEqual(limits_for_arm('piper_l')['joint5'], (-89.5, 89.5))
        self.assertEqual(limits_for_arm('piper_x')['joint4'], (-89., 89.))
        self.assertEqual(limits_for_arm('piper_x')['joint5'], (-89., 89.))
        for model in SUPPORTED_ARM_TYPES:
            self.assertEqual(set(limits_for_arm(model)), set(JOINTS))
            self.assertTrue(arm_label(model).startswith('PiPER'))
            self.assertTrue(arm_brand(model).startswith('PiPER'))

    def test_unknown_arm_type_rejected(self):
        with self.assertRaises(ValueError):
            normalize_arm_type('nero')
        self.assertEqual(normalize_arm_type('auto', allow_auto=True), 'auto')

    def test_validate_positions_respects_model_specific_j4_j5_limits(self):
        base = {j: 0.0 for j in ARM_JOINTS}
        # J4 = 120 deg is valid for piper_h and piper_l, invalid for piper and piper_x.
        j4_120 = dict(base, joint4=120.0)
        validate_positions(j4_120, arm_type='piper_h')
        validate_positions(j4_120, arm_type='piper_l')
        with self.assertRaises(ValueError):
            validate_positions(j4_120, arm_type='piper')
        with self.assertRaises(ValueError):
            validate_positions(j4_120, arm_type='piper_x')

        # J5 = 80 deg is valid for piper_x / piper_h / piper_l, invalid for piper (±70 deg).
        j5_80 = dict(base, joint5=80.0)
        validate_positions(j5_80, arm_type='piper_x')
        with self.assertRaises(ValueError):
            validate_positions(j5_80, arm_type='piper')

    def test_controller_and_demo_transport_work_for_every_piper_model(self):
        for model in SUPPORTED_ARM_TYPES:
            with self.subTest(model=model):
                backend = DemoTransport(arm_type=model)
                now = backend._last_poll
                ctrl = Controller(backend, clock=lambda: now)
                ctrl.tick(now)
                snap = ctrl.snapshot()
                self.assertEqual(snap['arm_type'], model)
                self.assertEqual(snap['limits'], limits_for_arm(model))
                self.assertEqual(snap['manual_start_error'], '')
                self.assertTrue(snap['manual_start_ready'])

                # Verify readiness_error enforces this model's J5 limit.
                s = backend.snapshot()
                s['positions']['joint5'] = 75.0
                err = readiness_error(s, now, require_enabled=False)
                if model == 'piper':
                    self.assertIn('J5', err)
                else:
                    self.assertEqual(err, '')


if __name__ == '__main__':
    unittest.main()
