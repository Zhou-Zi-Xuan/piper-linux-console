"""Unit tests for PiPER series FK/IK solver and Controller.move_joints()."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))

from piper_models import ARM_JOINTS, SUPPORTED_ARM_TYPES, limits_for_arm  # noqa: E402
from piperx_controller import Controller  # noqa: E402
from piperx_ik import forward_kinematics, solve_ik  # noqa: E402
from piperx_transport import DemoTransport  # noqa: E402


class IKTests(unittest.TestCase):
    def test_fk_matches_real_piperx_firmware_pose(self):
        q_deg = [np.degrees(v) for v in (0.150186, 2.270569, -0.559308, -1.555961, -1.297687, -0.112713)]
        x, y, z, rx, ry, rz = forward_kinematics(q_deg, arm_type='piper_x')
        self.assertAlmostEqual(x, 0.294342, delta=0.0005)
        self.assertAlmostEqual(y, 0.078883, delta=0.0005)
        self.assertAlmostEqual(z, 0.034910, delta=0.0005)
        self.assertAlmostEqual(rx, np.degrees(-1.589192), delta=0.1)
        self.assertAlmostEqual(ry, np.degrees(-0.047002), delta=0.1)
        self.assertAlmostEqual(rz, np.degrees(-0.121423), delta=0.1)

    def test_ik_solves_reachable_poses_for_all_piper_models(self):
        rng = np.random.default_rng(7)
        for model in SUPPORTED_ARM_TYPES:
            limits = limits_for_arm(model)
            for _ in range(5):
                q_true = [float(rng.uniform(limits[j][0] + 8, limits[j][1] - 8)) for j in ARM_JOINTS]
                pose = forward_kinematics(q_true, arm_type=model)
                seed = [v + float(rng.uniform(-10, 10)) for v in q_true]
                res = solve_ik(pose[:3], pose[3:], seed_deg=seed, arm_type=model)
                self.assertTrue(res.ok, f'{model}: {res.message}')
                self.assertLessEqual(res.pos_err_mm, 1.0)
                self.assertLessEqual(res.rot_err_deg, 1.0)
                for j in ARM_JOINTS:
                    lo, hi = limits[j]
                    self.assertGreaterEqual(res.joints_deg[j], lo - 1e-6)
                    self.assertLessEqual(res.joints_deg[j], hi + 1e-6)

    def test_ik_rejects_unreachable_pose(self):
        res = solve_ik((1.8, 0.0, 0.5), (0.0, 0.0, 0.0), arm_type='piper_x')
        self.assertFalse(res.ok)
        self.assertGreater(res.pos_err_mm, 500.0)

    def test_controller_move_joints_reaches_target_and_holds_on_release(self):
        t = [100.0]

        def clock():
            return t[0]

        backend = DemoTransport()
        backend._state['positions'].update(
            joint1=0.0, joint2=30.0, joint3=-30.0, joint4=0.0, joint5=0.0, joint6=0.0, gripper=0.0
        )
        backend._target.update(backend._state['positions'])
        backend._state['arm']['ctrl_mode'] = '1'
        ctrl = Controller(backend, clock=clock)

        def step(n=1):
            for _ in range(n):
                t[0] += 0.02
                ctrl.heartbeat()
                ctrl.tick(t[0])

        ctrl.unlock()
        step(15)
        self.assertEqual(ctrl.snapshot()['state'], 'READY')

        target = dict(joint1=12.0, joint2=40.0, joint3=-35.0, joint4=10.0, joint5=-10.0, joint6=5.0)
        ctrl.move_joints(target)
        step(2)
        self.assertEqual(ctrl.snapshot()['state'], 'MOVING')

        ctrl.end_drag()
        step(2)
        self.assertEqual(ctrl.snapshot()['state'], 'READY')

        ctrl.move_joints(target)
        step(200)
        self.assertEqual(ctrl.snapshot()['state'], 'READY')
        for j, val in target.items():
            self.assertAlmostEqual(backend._state['positions'][j], val, delta=0.25)
        backend.close()


if __name__ == '__main__':
    unittest.main()
