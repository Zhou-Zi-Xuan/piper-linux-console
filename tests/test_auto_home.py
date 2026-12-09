"""Offline deterministic tests for startup auto-home; never touches ROS or CAN."""
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
import piperx_auto_home as auto_home
from piperx_controller import ARM_JOINTS, Controller, JOINTS, PERIOD
from piperx_transport import DemoTransport


class FakeClock:
    def __init__(self, start=100.0):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, dt=PERIOD):
        self.now += dt
        return self.now


class AutoHomeTests(unittest.TestCase):
    def _make_harness(self, *, ctrl_mode='0', positions=None, enabled=False):
        clock = FakeClock()
        backend = DemoTransport()
        backend._last_poll = clock.now
        backend._state['arm']['ctrl_mode'] = ctrl_mode
        if positions is not None:
            backend._state['positions'].update(positions)
            backend._target.update(positions)
        backend._enabled = enabled
        backend.poll(clock.now)
        controller = Controller(backend, clock=clock)
        controller.tick(clock.now)

        def step():
            clock.advance(PERIOD)
            controller.tick(clock.now)

        return clock, backend, controller, step

    def test_standby_nonzero_switches_to_can_enables_homes_and_closes_gate(self):
        clock, backend, controller, step = self._make_harness(
            ctrl_mode='0',
            positions=dict(joint1=12.0, joint2=15.0, joint3=-18.0,
                           joint4=0.0, joint5=6.0, joint6=-9.0, gripper=25.0),
            enabled=False,
        )
        logs = []
        ok, message = auto_home.run_auto_home(
            controller, clock=clock, sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertTrue(ok, f'Expected success, got: {message}; logs={logs}')
        self.assertIn('回零完成', message)
        self.assertEqual(backend._state['arm']['ctrl_mode'], '1')
        self.assertTrue(backend._enabled)
        self.assertFalse(backend._gate, 'Control gate must be closed after homing')
        self.assertTrue(backend._closed, 'Backend must be closed cleanly')
        for joint in ARM_JOINTS:
            self.assertAlmostEqual(backend._state['positions'][joint], 0.0, delta=0.2)
        self.assertAlmostEqual(backend._state['positions']['gripper'], 0.0, delta=0.5)

    def test_already_can_nonzero_skips_mode_switch_and_homes(self):
        clock, backend, controller, step = self._make_harness(
            ctrl_mode='1',
            positions=dict(joint1=0.0, joint2=9.0, joint3=-9.0,
                           joint4=0.0, joint5=0.0, joint6=0.0, gripper=10.0),
            enabled=False,
        )
        logs = []
        with patch.object(backend, 'switch_mode', wraps=backend.switch_mode) as switch_mode:
            ok, message = auto_home.run_auto_home(
                controller, clock=clock, sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertTrue(ok, f'Expected success, got: {message}; logs={logs}')
        switch_mode.assert_not_called()
        self.assertFalse(backend._gate)
        self.assertTrue(backend._closed)
        for joint in JOINTS:
            self.assertAlmostEqual(backend._state['positions'][joint], 0.0, delta=0.5)

    def test_already_at_zero_exits_cleanly_without_enabling_or_moving(self):
        clock, backend, controller, step = self._make_harness(
            ctrl_mode='0',
            positions=dict.fromkeys(JOINTS, 0.0),
            enabled=False,
        )
        logs = []
        with patch.object(backend, 'set_enabled', wraps=backend.set_enabled) as set_enabled, \
                patch.object(backend, 'publish', wraps=backend.publish) as publish:
            ok, message = auto_home.run_auto_home(
                controller, clock=clock, sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertTrue(ok, f'Expected success, got: {message}')
        self.assertIn('已在零位', message)
        set_enabled.assert_not_called()
        publish.assert_not_called()
        self.assertTrue(backend._closed)

    def test_active_teaching_blocks_auto_home_without_touching_hardware(self):
        clock, backend, controller, step = self._make_harness(
            ctrl_mode='2',
            positions=dict(joint1=10.0, joint2=10.0, joint3=-10.0,
                           joint4=0.0, joint5=0.0, joint6=0.0, gripper=20.0),
            enabled=False,
        )
        backend._state['arm']['teach_status'] = '1'
        backend._state['arm']['arm_status'] = '11'
        logs = []
        with patch.object(backend, 'set_enabled') as set_enabled, \
                patch.object(backend, 'switch_mode') as switch_mode, \
                patch.object(backend, 'publish') as publish:
            ok, message = auto_home.run_auto_home(
                controller, blocker_grace=0.5, clock=clock,
                sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertFalse(ok)
        self.assertIn('示教', message)
        set_enabled.assert_not_called()
        switch_mode.assert_not_called()
        publish.assert_not_called()
        self.assertTrue(backend._closed)

    def test_stop_signal_mid_homing_halts_and_closes_gate(self):
        clock, backend, controller, base_step = self._make_harness(
            ctrl_mode='1',
            positions=dict(joint1=0.0, joint2=30.0, joint3=-30.0,
                           joint4=0.0, joint5=0.0, joint6=0.0, gripper=40.0),
            enabled=False,
        )
        stop_event = threading.Event()
        returning_ticks = {'count': 0}

        def step():
            base_step()
            if controller.snapshot()['state'] == 'RETURNING':
                returning_ticks['count'] += 1
                if returning_ticks['count'] == 5:
                    stop_event.set()

        logs = []
        ok, message = auto_home.run_auto_home(
            controller, stop_event=stop_event, clock=clock,
            sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertFalse(ok)
        self.assertIn('中断', message)
        self.assertGreaterEqual(returning_ticks['count'], 5)
        self.assertFalse(backend._gate)
        self.assertTrue(backend._closed)

    def test_driver_pid_exit_aborts_immediately(self):
        clock, backend, controller, step = self._make_harness(ctrl_mode='1')
        logs = []
        with patch.object(auto_home, '_pid_alive', return_value=False):
            ok, message = auto_home.run_auto_home(
                controller, driver_pid=999999, clock=clock,
                sleep=lambda _dt: None, step=step, log=logs.append)
        self.assertFalse(ok)
        self.assertIn('驱动进程已退出', message)
        self.assertTrue(backend._closed)


if __name__ == '__main__':
    unittest.main()
