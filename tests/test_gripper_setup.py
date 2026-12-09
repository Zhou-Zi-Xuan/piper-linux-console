"""Offline gripper setup checks; no ROS nodes, SDK instances, or CAN interfaces."""
from copy import deepcopy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piperx_transport import FAULTS, GripperFeedbackBuffer, sdk_setup_gripper, setup_gripper


class Scenario:
    def __init__(self, *, enabled=False):
        self.now = 100.
        self.arm = SimpleNamespace(timestamp=self.wall(), msg=SimpleNamespace(
            ctrl_mode=1, arm_status=0, err_code=0, mode_feedback=1))
        self.grip = SimpleNamespace(timestamp=self.wall(), msg=SimpleNamespace(
            value=.0986, mode='width', foc_status=SimpleNamespace(
                **dict.fromkeys(FAULTS, False), driver_enable_status=enabled,
                homing_status=False)))
        self.ack = None
        self.events = []
        self.writes = []
        self.reply = None

    def wall(self):
        return 1000. + self.now

    def sleep(self, duration):
        self.now += duration
        ready = [item for item in self.events if item[0] <= self.now]
        self.events = [item for item in self.events if item[0] > self.now]
        for _, callback in ready:
            callback()

    def later(self, callback, delay=.02):
        self.events.append((self.now + delay, callback))

    def receive(self, *, enabled=False, homed=True, value=0., stamp=None, ack=True):
        self.grip.timestamp = self.wall() if stamp is None else stamp
        self.grip.msg.value = value
        self.grip.msg.foc_status.driver_enable_status = enabled
        self.grip.msg.foc_status.homing_status = homed
        if ack:
            self.ack = SimpleNamespace(timestamp=self.wall(), instruction=0x75, success=1)

    def send(self, command):
        self.writes.append(command)
        if self.reply:
            self.reply()

    def run(self, action='calibrate', *, confirmed_closed=True):
        return setup_gripper(action, read_arm=lambda: deepcopy(self.arm),
                             read_gripper=lambda: deepcopy(self.grip),
                             read_ack=lambda: deepcopy(self.ack),
                             send_release=lambda: self.send('release'),
                             send_zero=lambda: self.send('zero'),
                             confirmed_closed=confirmed_closed, clock=lambda: self.now,
                             wall_clock=self.wall, sleep=self.sleep, timeout=.15)


class GripperSetupTests(unittest.TestCase):
    def test_release_sends_once_and_waits_for_new_disabled_feedback(self):
        sim = Scenario(enabled=True)
        sim.reply = lambda: sim.later(lambda: sim.receive(homed=False, value=.0986, ack=False))
        result = sim.run('release', confirmed_closed=False)
        self.assertIn('已释放', result)
        self.assertEqual(sim.writes, ['release'])
        self.assertGreater(sim.now, 100.)
        self.assertEqual(sim.grip.msg.value, .0986)
        self.assertFalse(sim.grip.msg.foc_status.homing_status)

    def test_already_disabled_release_is_noop(self):
        sim = Scenario()
        self.assertIn('已释放', sim.run('release'))
        self.assertEqual(sim.writes, [])

    def test_release_stale_disabled_feedback_cannot_confirm(self):
        sim = Scenario(enabled=True)
        old_stamp = sim.grip.timestamp
        sim.reply = lambda: sim.later(lambda: sim.receive(stamp=old_stamp, ack=False))
        with self.assertRaisesRegex(RuntimeError, '新反馈未确认'):
            sim.run('release')
        self.assertEqual(sim.writes, ['release'])

    def test_release_without_reply_never_retries_or_activates(self):
        sim = Scenario(enabled=True)
        with self.assertRaisesRegex(RuntimeError, '未执行自动重试或激活'):
            sim.run('release')
        self.assertEqual(sim.writes, ['release'])

    def test_calibrate_requires_literal_physical_confirmation_before_any_read(self):
        for value in (False, None, 1, 'true'):
            with self.subTest(value=value):
                reader, send = Mock(), Mock()
                with self.assertRaises(ValueError):
                    setup_gripper('calibrate', read_arm=reader, read_gripper=reader,
                                  read_ack=reader, send_release=send, send_zero=send,
                                  confirmed_closed=value)
                reader.assert_not_called()
                send.assert_not_called()

    def test_calibrate_refuses_enabled_gripper_before_write(self):
        sim = Scenario(enabled=True)
        with self.assertRaisesRegex(RuntimeError, '先释放夹爪'):
            sim.run()
        self.assertEqual(sim.writes, [])

    def test_calibrate_waits_for_new_ack_and_zeroed_disabled_feedback(self):
        sim = Scenario()
        sim.reply = lambda: sim.later(sim.receive)
        self.assertIn('零位应答及新反馈已确认', sim.run())
        self.assertEqual(sim.writes, ['zero'])
        self.assertFalse(sim.grip.msg.foc_status.driver_enable_status)
        self.assertTrue(sim.grip.msg.foc_status.homing_status)

    def test_calibrate_does_not_infer_physical_closed_from_reported_width(self):
        # The user confirmation is needed because an uncalibrated encoder
        # width cannot establish whether the fingers are physically closed.
        sim = Scenario()
        sim.grip.msg.value = .0986
        sim.reply = lambda: sim.later(sim.receive)
        sim.run(confirmed_closed=True)
        self.assertEqual(sim.writes, ['zero'])

    def test_new_ack_without_new_status_does_not_confirm(self):
        sim = Scenario()
        old_stamp = sim.grip.timestamp
        sim.reply = lambda: sim.later(lambda: sim.receive(stamp=old_stamp))
        with self.assertRaises(RuntimeError):
            sim.run()
        self.assertEqual(sim.writes, ['zero'])

    def test_old_or_wrong_ack_does_not_confirm(self):
        for instruction, success, stamp_kind in ((0x75, 1, 'old'), (0x74, 1, 'new'),
                                                  (0x75, 0, 'new'), (0x75, 2, 'new')):
            with self.subTest(instruction=instruction, success=success, stamp=stamp_kind):
                sim = Scenario()
                old_stamp = sim.wall()
                def reply():
                    sim.receive(ack=False)
                    sim.ack = SimpleNamespace(timestamp=old_stamp if stamp_kind == 'old' else sim.wall(),
                                              instruction=instruction, success=success)
                sim.reply = lambda: sim.later(reply)
                with self.assertRaises(RuntimeError):
                    sim.run()
                self.assertEqual(sim.writes, ['zero'])

    def test_homing_bit_and_near_zero_position_both_required(self):
        for homed, value in ((False, 0.), (True, .0006), (True, -.0006), (True, .0986)):
            with self.subTest(homed=homed, value=value):
                sim = Scenario()
                sim.reply = lambda: sim.later(lambda: sim.receive(homed=homed, value=value))
                with self.assertRaises(RuntimeError):
                    sim.run()
                self.assertEqual(sim.writes, ['zero'])

    def test_reenable_after_zero_aborts_without_retry(self):
        sim = Scenario()
        sim.reply = lambda: sim.later(lambda: sim.receive(enabled=True))
        with self.assertRaisesRegex(RuntimeError, '重新使能'):
            sim.run()
        self.assertEqual(sim.writes, ['zero'])

    def test_new_fault_after_command_aborts_each_action(self):
        for action in ('release', 'calibrate'):
            for field in FAULTS:
                with self.subTest(action=action, fault=field):
                    sim = Scenario(enabled=action == 'release')
                    def fault():
                        sim.receive()
                        setattr(sim.grip.msg.foc_status, field, True)
                    sim.reply = lambda: sim.later(fault)
                    with self.assertRaisesRegex(RuntimeError, '夹爪报告故障'):
                        sim.run(action)
                    self.assertEqual(sim.writes, ['release' if action == 'release' else 'zero'])

    def test_ownership_or_mode_change_during_ack_wait_aborts(self):
        for field, value in (('ctrl_mode', 2), ('ctrl_mode', 3), ('arm_status', 7),
                             ('err_code', 1), ('mode_feedback', 6), ('mode_feedback', 255)):
            with self.subTest(field=field, value=value):
                sim = Scenario()
                def changed():
                    sim.receive()
                    setattr(sim.arm.msg, field, value)
                    sim.arm.timestamp = sim.wall()
                sim.reply = lambda: sim.later(changed)
                with self.assertRaises(RuntimeError):
                    sim.run()
                self.assertEqual(sim.writes, ['zero'])

    def test_invalid_or_stale_initial_state_sends_nothing(self):
        def stale_arm(sim): sim.arm.timestamp -= 2.
        def stale_grip(sim): sim.grip.timestamp -= 2.
        def unknown_mode(sim): sim.grip.msg.mode = 'unknown'
        def angle_mode(sim): sim.grip.msg.mode = 'angle'
        def invalid_width(sim): sim.grip.msg.value = float('nan')
        def unknown_enable(sim): sim.grip.msg.foc_status.driver_enable_status = 'false'
        def unknown_homing(sim): sim.grip.msg.foc_status.homing_status = None
        def fault(sim): sim.grip.msg.foc_status.driver_overcurrent = True
        def ownership(sim): sim.arm.msg.ctrl_mode = 2
        for change in (stale_arm, stale_grip, unknown_mode, angle_mode, invalid_width,
                       unknown_enable, unknown_homing, fault, ownership):
            with self.subTest(case=change.__name__):
                sim = Scenario()
                change(sim)
                with self.assertRaises(RuntimeError):
                    sim.run()
                self.assertEqual(sim.writes, [])

    def test_unknown_action_rejected_without_reads(self):
        reader, send = Mock(), Mock()
        with self.assertRaises(ValueError):
            setup_gripper('home', read_arm=reader, read_gripper=reader, read_ack=reader,
                          send_release=send, send_zero=send)
        reader.assert_not_called()
        send.assert_not_called()


class GripperBufferTests(unittest.TestCase):
    @staticmethod
    def frame(data, *, can_id=0x2A8, stamp=1100., **kwargs):
        return SimpleNamespace(arbitration_id=can_id, timestamp=stamp, data=data, **kwargs)

    def test_bit_seven_is_zeroed_not_fault_and_bit_six_is_enabled(self):
        for flags, enabled, homed in ((0, False, False), (0x40, True, False),
                                      (0x80, False, True), (0xc0, True, True)):
            with self.subTest(flags=flags):
                buffer = GripperFeedbackBuffer()
                data = (98600).to_bytes(4, 'big', signed=True) + bytes([0, 0, flags, 0])
                buffer.receive(self.frame(data))
                state = buffer.status()
                self.assertAlmostEqual(state.msg.value, .0986)
                self.assertEqual(state.msg.mode, 'width')
                self.assertEqual(state.msg.foc_status.driver_enable_status, enabled)
                self.assertEqual(state.msg.foc_status.homing_status, homed)
                self.assertFalse(any(getattr(state.msg.foc_status, key) for key in FAULTS))

    def test_each_fault_flag_and_unknown_mode_remain_explicit(self):
        for bit, key in enumerate(FAULTS):
            buffer = GripperFeedbackBuffer()
            buffer.receive(self.frame(bytes([0, 0, 0, 0, 0, 0, 1 << bit, 255])))
            flags = buffer.status().msg.foc_status
            self.assertEqual([field for field in FAULTS if getattr(flags, field)], [key])
            self.assertEqual(buffer.status().msg.mode, 'unknown')
        buffer.receive(self.frame(bytes([0, 0, 0, 0, 0, 0, 0, 1])))
        self.assertEqual(buffer.status().msg.mode, 'angle')

    def test_raw_frames_and_returned_snapshots_cannot_mutate_buffer(self):
        buffer = GripperFeedbackBuffer()
        data = bytearray([0, 0, 0, 0, 0, 0, 0x80, 0])
        buffer.receive(self.frame(data))
        data[6] = 0
        first = buffer.status()
        self.assertTrue(first.msg.foc_status.homing_status)
        first.msg.foc_status.homing_status = False
        self.assertTrue(buffer.status().msg.foc_status.homing_status)
        self.assertEqual(buffer.status().timestamp, 1100.)

    def test_ack_instruction_success_and_source_time_preserved(self):
        buffer = GripperFeedbackBuffer()
        buffer.receive(self.frame(bytes([0x75, 1, 0, 0, 0, 0, 0, 0]), can_id=0x476, stamp=1101.))
        self.assertEqual(vars(buffer.ack()), dict(timestamp=1101., instruction=0x75, success=1))
        self.assertIsNone(buffer.status())

    def test_other_and_malformed_frames_never_create_feedback(self):
        for change in (dict(can_id=0x2A1), dict(data=b''), dict(is_extended_id=True),
                       dict(is_error_frame=True), dict(is_remote_frame=True)):
            buffer = GripperFeedbackBuffer()
            frame = dict(data=bytes(8))
            frame.update(change)
            buffer.receive(self.frame(**frame))
            self.assertIsNone(buffer.status())
            self.assertIsNone(buffer.ack())


class SdkGripperWrapperTests(unittest.TestCase):
    def fake_sdk(self):
        effector = SimpleNamespace(_send_msg=Mock())
        context = SimpleNamespace(register_parser_packet_fun=Mock())
        arm = SimpleNamespace(get_context=Mock(return_value=context),
                              init_effector=Mock(return_value=effector),
                              OPTIONS=SimpleNamespace(EFFECTOR=SimpleNamespace(AGX_GRIPPER='agx_gripper')),
                              connect=Mock(), disconnect=Mock())
        factory = SimpleNamespace(create_arm=Mock(return_value=arm))
        sdk = SimpleNamespace(AgxArmFactory=factory, ArmModel=SimpleNamespace(PIPER_X='piper_x'),
                              create_agx_arm_config=lambda **kw: kw)
        packet = Mock(side_effect=lambda **kw: SimpleNamespace(**kw))
        return arm, effector, factory, packet, {
            'pyAgxArm': sdk,
            'pyAgxArm.protocols.can_protocol.msgs.effector.agx_gripper.default':
                SimpleNamespace(ArmMsgGripperCtrl=packet),
        }

    def test_only_exact_gripper_packet_is_sent_and_disconnect_runs(self):
        for action in ('release', 'calibrate'):
            with self.subTest(action=action):
                arm, effector, factory, packet, modules = self.fake_sdk()
                def fake_setup(received_action, **kwargs):
                    self.assertEqual(received_action, action)
                    self.assertIsNone(kwargs['read_arm']())
                    self.assertIsNone(kwargs['read_gripper']())
                    self.assertIsNone(kwargs['read_ack']())
                    kwargs['send_release' if action == 'release' else 'send_zero']()
                    return 'confirmed'
                with patch.dict(sys.modules, modules), patch('piperx_transport.setup_gripper', side_effect=fake_setup):
                    self.assertEqual(sdk_setup_gripper(action, 'fake_can', 'v189', confirmed_closed=True), 'confirmed')
                expected = dict(status_code=0)
                if action == 'calibrate':
                    expected['set_zero'] = 0xAE
                packet.assert_called_once_with(**expected)
                self.assertEqual(vars(effector._send_msg.call_args.args[0]), expected)
                effector._send_msg.assert_called_once()
                arm.connect.assert_called_once_with()
                arm.disconnect.assert_called_once_with()
                self.assertEqual(factory.create_arm.call_args.args[0]['channel'], 'fake_can')
                self.assertEqual(arm.get_context().register_parser_packet_fun.call_count, 2)

    def test_failure_still_disconnects_and_does_not_send_followup(self):
        arm, effector, _factory, _packet, modules = self.fake_sdk()
        with patch.dict(sys.modules, modules), patch('piperx_transport.setup_gripper', side_effect=RuntimeError('timeout')):
            with self.assertRaisesRegex(RuntimeError, 'timeout'):
                sdk_setup_gripper('release', 'fake_can', 'v189')
        arm.disconnect.assert_called_once_with()
        effector._send_msg.assert_not_called()

    def test_confirmation_and_firmware_guards_precede_sdk_creation(self):
        for action, firmware, confirmed in (('calibrate', 'v189', False), ('calibrate', 'v188', 1),
                                           ('release', 'auto', False), ('home', 'v189', True)):
            with self.subTest(action=action, firmware=firmware, confirmed=confirmed):
                arm, effector, factory, packet, modules = self.fake_sdk()
                with patch.dict(sys.modules, modules):
                    with self.assertRaises(ValueError):
                        sdk_setup_gripper(action, 'fake_can', firmware, confirmed_closed=confirmed)
                factory.create_arm.assert_not_called()
                arm.connect.assert_not_called()
                arm.disconnect.assert_not_called()
                packet.assert_not_called()
                effector._send_msg.assert_not_called()


if __name__ == '__main__':
    unittest.main()
