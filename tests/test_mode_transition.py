"""Mode state transitions against a fake CAN arm and virtual clock only."""
from copy import deepcopy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piperx_transport import ModeFeedbackBuffer, transition_mode, sdk_switch_mode


class Clock:
    def __init__(self):
        self.now = 100.

    def wall(self):
        return 1000. + self.now

    def sleep(self, duration):
        self.now += duration


class FakeArm:
    """The only possible writes are mode packets and an explicit end-record packet."""
    def __init__(self, clock, *, ctrl=2, teach=2, status=0, motion=6, error=0, replies=None):
        self.clock = clock
        self.value = dict(ctrl_mode=ctrl, teach_status=teach, arm_status=status,
                          mode_feedback=motion, err_code=error)
        self.stamp = clock.wall()
        self._msg_mode = SimpleNamespace(ctrl_mode=0, move_mode=0, move_spd_rate_ctrl=0, mit_mode=0)
        self.writes = []
        self.replies = list(replies) if replies is not None else None
        self.pending = None
        self.before_read = None
        self.reads = 0

    def get_arm_status(self):
        self.reads += 1
        if self.before_read:
            self.before_read(self)
        if self.pending and self.clock.now >= self.pending[0]:
            _due, update = self.pending
            self.pending = None
            self.stamp = update.pop('timestamp', self.clock.wall())
            self.value.update(update)
        return SimpleNamespace(timestamp=self.stamp, msg=SimpleNamespace(**self.value))

    def queue_reply(self, update):
        if self.replies is not None:
            update = self.replies.pop(0) if self.replies else None
        if update is not None:
            self.pending = (self.clock.now + .02, deepcopy(update))

    def _set_mode(self):
        self.writes.append(('mode', self._msg_mode.ctrl_mode))
        self.queue_reply(dict(ctrl_mode=self._msg_mode.ctrl_mode, mode_feedback=1))

    def end_recording(self):
        self.writes.append(('end_recording',))
        self.queue_reply(dict(teach_status=2, arm_status=0))


class ModeTransitionTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()

    def run_mode(self, arm, target=1, *, end=False, firmware='v189'):
        return transition_mode(arm, target, firmware, end_teaching=end,
                               send_end_teaching=arm.end_recording,
                               clock=lambda: self.clock.now, wall_clock=self.clock.wall,
                               sleep=self.clock.sleep, timeout=.12)

    def test_ended_teaching_confirms_standby_then_can_without_pose_or_enable(self):
        for firmware in ('v188', 'v189'):
            arm = FakeArm(self.clock)
            self.assertIn('CAN', self.run_mode(arm, firmware=firmware))
            self.assertEqual(arm.writes, [('mode', 0), ('mode', 1)])
            self.assertEqual(vars(arm._msg_mode), dict(ctrl_mode=1, move_mode=1,
                                                      move_spd_rate_ctrl=10, mit_mode=0))

    def test_ended_teaching_to_standby_sends_one_packet(self):
        arm = FakeArm(self.clock)
        self.run_mode(arm, 0)
        self.assertEqual(arm.writes, [('mode', 0)])

    def test_normal_can_and_standby_switch_in_one_step(self):
        for current, target in ((0, 1), (1, 0)):
            arm = FakeArm(self.clock, ctrl=current, teach=0, motion=1)
            self.run_mode(arm, target)
            self.assertEqual(arm.writes, [('mode', target)])

    def test_same_mode_has_no_writes(self):
        for target in (0, 1):
            arm = FakeArm(self.clock, ctrl=target, teach=0, motion=1)
            self.run_mode(arm, target)
            self.assertEqual(arm.writes, [])

    def test_recording_requires_separate_end_teaching_action(self):
        for status in (0, 11):
            arm = FakeArm(self.clock, teach=1, status=status)
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [])
            self.run_mode(arm, end=True)
            self.assertEqual(arm.writes, [('end_recording',), ('mode', 0), ('mode', 1)])

    def test_end_recording_that_auto_enters_standby_only_needs_can_packet(self):
        arm = FakeArm(self.clock, teach=1, status=11,
                      replies=[dict(teach_status=2, arm_status=0, ctrl_mode=0), dict(ctrl_mode=1, mode_feedback=1)])
        self.run_mode(arm, end=True)
        self.assertEqual(arm.writes, [('end_recording',), ('mode', 1)])

    def test_no_standby_confirmation_never_sends_can(self):
        arm = FakeArm(self.clock, replies=[None])
        with self.assertRaisesRegex(RuntimeError, '待机'):
            self.run_mode(arm)
        self.assertEqual(arm.writes, [('mode', 0)])

    def test_cached_or_pre_command_ack_does_not_confirm_standby(self):
        for stamp in (self.clock.wall(), self.clock.wall() - .5):
            arm = FakeArm(self.clock, replies=[dict(ctrl_mode=0, timestamp=stamp)])
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [('mode', 0)])

    def test_missing_can_ack_reports_failure_after_exact_steps(self):
        arm = FakeArm(self.clock, replies=[dict(ctrl_mode=0), None])
        with self.assertRaisesRegex(RuntimeError, 'CAN 控制'):
            self.run_mode(arm)
        self.assertEqual(arm.writes, [('mode', 0), ('mode', 1)])

    def test_end_recording_must_confirm_teach2_and_normal_before_mode(self):
        for reply in (None, dict(teach_status=1, arm_status=0), dict(teach_status=2, arm_status=11),
                      dict(teach_status=0, arm_status=0), dict(teach_status=2, arm_status=0, ctrl_mode=1)):
            arm = FakeArm(self.clock, teach=1, status=11, replies=[reply])
            with self.assertRaises(RuntimeError):
                self.run_mode(arm, end=True)
            self.assertEqual(arm.writes, [('end_recording',)])

    def test_active_replay_paused_and_unknown_states_send_nothing(self):
        for teach in (0, 3, 4, 5, 6, 7, 255):
            for end in (False, True):
                arm = FakeArm(self.clock, teach=teach)
                with self.assertRaises(RuntimeError):
                    self.run_mode(arm, end=end)
                self.assertEqual(arm.writes, [])

    def test_end_action_refuses_ended_or_non_teaching_arm(self):
        for ctrl, teach in ((2, 2), (0, 0), (1, 0), (3, 1)):
            arm = FakeArm(self.clock, ctrl=ctrl, teach=teach, motion=1)
            with self.assertRaises(RuntimeError):
                self.run_mode(arm, end=True)
            self.assertEqual(arm.writes, [])

    def test_fault_or_unknown_feedback_send_nothing(self):
        for changes in (dict(status=7), dict(error=1), dict(ctrl=6), dict(motion=255), dict(motion=4)):
            arm = FakeArm(self.clock, **changes)
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [])

    def test_mit_cannot_be_taken_over_outside_teaching_recovery(self):
        for ctrl in (0, 1):
            arm = FakeArm(self.clock, ctrl=ctrl, teach=0, motion=6)
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [])

    def test_no_fresh_initial_feedback_sends_nothing(self):
        for age in (2., float('inf'), float('nan'), -1.):
            arm = FakeArm(self.clock)
            arm.stamp = self.clock.wall() - age
            with self.assertRaisesRegex(RuntimeError, '新鲜'):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [])

    def test_unknown_error_field_is_not_assumed_healthy(self):
        arm = FakeArm(self.clock)
        del arm.value['err_code']
        with self.assertRaises(RuntimeError):
            self.run_mode(arm)
        self.assertEqual(arm.writes, [])

    def test_fault_or_restart_during_standby_wait_prevents_next_packet(self):
        for reply in (dict(ctrl_mode=0, err_code=1), dict(ctrl_mode=2, teach_status=1),
                      dict(ctrl_mode=3), dict(ctrl_mode=0, arm_status=12)):
            arm = FakeArm(self.clock, replies=[reply])
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [('mode', 0)])

    def test_recheck_between_steps_catches_race_before_can_write(self):
        for change in (dict(err_code=1), dict(teach_status=1), dict(ctrl_mode=3)):
            arm = FakeArm(self.clock)
            def change_after_ack(arm):
                if arm.value['ctrl_mode'] == 0:
                    arm.value.update(change)
            arm.before_read = change_after_ack
            with self.assertRaises(RuntimeError):
                self.run_mode(arm)
            self.assertEqual(arm.writes, [('mode', 0)])

    def test_invalid_targets_and_profiles_rejected_before_read(self):
        for target, firmware in ((True, 'v189'), (2, 'v189'), (1, 'auto'), (1, 'v185')):
            arm = FakeArm(self.clock)
            with self.assertRaises(ValueError):
                self.run_mode(arm, target, firmware=firmware)
            self.assertEqual(arm.reads, 0)
            self.assertEqual(arm.writes, [])

    def test_sdk_wrapper_uses_only_exact_end_record_packet_and_disconnects(self):
        # Fake imports prevent opening a CAN interface even if the real SDK is installed.
        arm = FakeArm(self.clock, teach=1)
        arm.connect, arm.disconnect, arm._send_msg = Mock(), Mock(), Mock()
        context = Mock()
        arm.get_context = Mock(return_value=context)
        factory = SimpleNamespace(create_arm=Mock(return_value=arm))
        sdk = SimpleNamespace(AgxArmFactory=factory, ArmModel=SimpleNamespace(PIPER_X='piper_x'),
                              create_agx_arm_config=lambda **kw: kw)
        packet = Mock(return_value=SimpleNamespace(emergency_stop=0, track_ctrl=0, grag_teach_ctrl=2))
        module = 'pyAgxArm.protocols.can_protocol.msgs.piper.default.transmit'
        def fake_transition(robot, target, firmware, **kw):
            self.assertTrue(kw['end_teaching'])
            self.assertIsNone(kw['read_status']())
            callback = context.register_parser_packet_fun.call_args.args[0]
            callback(SimpleNamespace(arbitration_id=0x2A1, timestamp=1100.,
                                     data=bytes([2, 11, 6, 1, 0, 0, 0, 0])))
            self.assertEqual(kw['read_status']().msg.teach_status, 1)
            kw['send_end_teaching']()
            return 'confirmed'
        with patch.dict(sys.modules, {'pyAgxArm': sdk, module: SimpleNamespace(ArmMsgMotionCtrl=packet)}):
            with patch('piperx_transport.transition_mode', side_effect=fake_transition):
                self.assertEqual(sdk_switch_mode(1, 'test_can', 'v189', end_teaching=True), 'confirmed')
        packet.assert_called_once_with(grag_teach_ctrl=2)
        arm._send_msg.assert_called_once_with(packet.return_value)
        arm.connect.assert_called_once_with()
        arm.disconnect.assert_called_once_with()
        self.assertEqual(factory.create_arm.call_args.args[0]['channel'], 'test_can')

    def test_buffer_retains_one_complete_frame_and_its_source_timestamp(self):
        buffer = ModeFeedbackBuffer()
        data = bytearray([2, 11, 6, 1, 0, 0, 1, 2])
        buffer.receive(SimpleNamespace(arbitration_id=0x2A1, timestamp=1100., data=data))
        data[0] = 1
        first = buffer.snapshot()
        self.assertEqual(first.msg.ctrl_mode, 2)
        self.assertEqual(first.msg.err_code, 0x102)
        first.msg.teach_status = 2
        buffer.receive(SimpleNamespace(arbitration_id=0x2A1, timestamp=1101.,
                                       data=bytes([0, 0, 1, 2, 0, 0, 0, 0])))
        second = buffer.snapshot()
        self.assertEqual(second.timestamp, 1101.)
        self.assertEqual(vars(second.msg), dict(ctrl_mode=0, arm_status=0, mode_feedback=1,
                                               teach_status=2, err_code=0))
        self.assertEqual(first.timestamp, 1100.)

    def test_buffer_never_refreshes_from_other_or_invalid_frames(self):
        buffer = ModeFeedbackBuffer()
        for changes in (dict(arbitration_id=0x2A2), dict(data=b''), dict(is_extended_id=True),
                        dict(is_error_frame=True), dict(is_remote_frame=True)):
            frame = dict(arbitration_id=0x2A1, timestamp=1100., data=bytes(8))
            frame.update(changes)
            buffer.receive(SimpleNamespace(**frame))
            self.assertIsNone(buffer.snapshot())


if __name__ == '__main__':
    unittest.main()
