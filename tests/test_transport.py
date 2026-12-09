"""Offline transport regressions: never instantiate a real ROS/CAN connection."""
import importlib.util
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piperx_transport import ARM_JOINTS, FEEDBACK_TOPICS, MOTION_TOPICS, PARAMETERS, SERVICES, DemoTransport, RosTransport, empty_snapshot, source_time, validate_positions
from piperx_controller import Controller, diagnostic_level, readiness_error


class TransportTests(unittest.TestCase):
    def test_gravity_service_serializes_payload_and_session_without_unit_changes(self):
        try:
            from agx_arm_msgs.srv import SetGravity
            from rclpy.serialization import serialize_message, deserialize_message
        except ImportError:
            self.skipTest('ROS 2 agx_arm_msgs / rclpy not sourced in this environment')
        transport = RosTransport.__new__(RosTransport)
        transport._SetGravity, transport._gravity_service = SetGravity, object()
        transport._call = Mock()
        transport.start_gravity(dict(mass=.11, com=[.01, -.02, .06], confirmed=True,
                                     manual_gripper=True, damping_scale=[.5, .9, 1., 1.1, 1.5, .8]), 'gravity:test')
        service, request, token = transport._call.call_args.args
        decoded = deserialize_message(serialize_message(request), SetGravity.Request)
        self.assertIs(service, transport._gravity_service)
        self.assertEqual(token, decoded.session_id)
        self.assertEqual(token, 'gravity:test')
        self.assertTrue(decoded.enable and decoded.setup_confirmed)
        self.assertTrue(decoded.manual_gripper)
        self.assertEqual(list(decoded.damping_scale), [.5, .9, 1., 1.1, 1.5, .8])
        self.assertEqual(decoded.payload_mass, .11)
        self.assertEqual(list(decoded.payload_com), [.01, -.02, .06])

    def test_gravity_status_parses_types_and_preserves_source_freshness(self):
        try:
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        except ImportError:
            self.skipTest('ROS 2 diagnostic_msgs not sourced in this environment')
        transport = RosTransport.__new__(RosTransport)
        transport._lock, transport._state, transport._source_stamps = threading.RLock(), empty_snapshot(), {}
        message = DiagnosticArray()
        stamp = time.time() - .1
        message.header.stamp.sec, message.header.stamp.nanosec = int(stamp), int((stamp % 1) * 1e9)
        message.status = [DiagnosticStatus(name='gravity', values=[
            KeyValue(key=key, value=value) for key, value in dict(available='true', state='ACTIVE',
                session_id='gravity:test', lease_id='gravity:test', torque='[1, 2, 3, 0, 0, 0]').items()])]
        transport._gravity_status(message)
        first = transport.snapshot()
        self.assertIs(first['gravity']['available'], True)
        self.assertEqual(first['gravity']['session_id'], 'gravity:test')
        self.assertEqual(first['gravity']['torque'], [1, 2, 3, 0, 0, 0])
        self.assertGreater(first['gravity_time'], 0)
        transport._gravity_status(message)
        self.assertEqual(transport.snapshot()['gravity_time'], first['gravity_time'])

    def test_diagnostic_level_accepts_defined_octets_and_rejects_unknowns(self):
        for value in range(4):
            for encoded in (value, bytes([value]), bytearray([value]), memoryview(bytes([value]))):
                self.assertEqual(diagnostic_level(encoded), value)
        for value in (None, True, False, '', '0', 0., -1, 4, 255, b'', b'\x00\x00', b'0', b'\xff'):
            self.assertEqual(diagnostic_level(value), -1, repr(value))

    def test_partial_arm_and_partial_mixed_messages_rejected(self):
        for positions in ({'joint4': 20}, {}, {'joint4': 20, 'gripper': 5},
                          dict.fromkeys(ARM_JOINTS[:-1] + ('gripper',), 0)):
            with self.assertRaises(ValueError):
                validate_positions(positions)

    def test_limits_and_nonfinite_rejected(self):
        for value in (math.nan, math.inf, -math.inf, 101, -1):
            with self.assertRaises(ValueError):
                validate_positions({'gripper': value})
        self.assertEqual(validate_positions(dict.fromkeys(ARM_JOINTS, 0))['joint4'], 0)

    def test_republished_cached_feedback_does_not_refresh_age(self):
        self.assertAlmostEqual(source_time(999.8, 50., 1000.), 49.8)
        self.assertAlmostEqual(source_time(999.8, 51., 1001.), 49.8)
        for value in ('unknown', math.nan, math.inf, 0, 900, 1001):
            self.assertEqual(source_time(value, 50., 1000.), 0)

    def test_header_duplicates_do_not_reset_monotonic_age(self):
        transport = RosTransport.__new__(RosTransport)
        transport._source_stamps = {}
        stamp = time.time() - .1
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
            sec=int(stamp), nanosec=int((stamp % 1) * 1e9))))
        received = transport._header_time(msg, 'positions')
        self.assertGreater(received, 0)
        self.assertEqual(transport._header_time(msg, 'positions'), received)

    def test_motor_missing_can_timestamp_is_not_fresh(self):
        import threading
        transport = RosTransport.__new__(RosTransport)
        transport._lock = threading.RLock()
        transport._state = empty_snapshot()
        msg = SimpleNamespace(status=[SimpleNamespace(
            name=name, level=0, message='enabled', values=[SimpleNamespace(key='enabled', value='true')])
            for name in ARM_JOINTS])
        transport._motors(msg)
        self.assertEqual(transport.snapshot()['motors_time'], 0)
        for item in msg.status:
            item.values.append(SimpleNamespace(key='source_timestamp', value=str(time.time())))
        msg.status[3].level = 2
        transport._motors(msg)
        state = transport.snapshot()
        self.assertGreater(state['motors_time'], time.monotonic() - 1)
        self.assertTrue(state['motors']['joint4'])
        self.assertEqual(state['motor_details']['joint4']['level'], 2)

    def test_auto_firmware_uses_driver_profile_and_rejects_mismatched_override(self):
        transport = RosTransport.__new__(RosTransport)
        transport.can_channel, transport.firmware = 'can_piper', 'auto'
        config = dict(arm_type='piper_x', can_port='can_piper', fast_mode=False,
                      use_sim_time=False, auto_enable=False, speed_percent=10, fw_version='', resolved_fw_version='v189')
        self.assertEqual(transport._configuration_error(config), '')
        transport.firmware = 'v188'
        self.assertIn('不一致', transport._configuration_error(config))
        transport.firmware = 'auto'
        config['resolved_fw_version'] = None
        self.assertTrue(transport._configuration_error(config))

    def test_automatic_enable_and_unknown_enable_policy_are_rejected(self):
        transport = RosTransport.__new__(RosTransport)
        transport.can_channel, transport.firmware = 'can_piper', 'auto'
        config = dict(arm_type='piper_x', can_port='can_piper', fast_mode=False,
                      use_sim_time=False, speed_percent=10, resolved_fw_version='v189')
        for value in (None, True, 'false', 0):
            config['auto_enable'] = value
            self.assertIn('auto_enable', transport._configuration_error(config))
        config['auto_enable'] = False
        self.assertEqual(transport._configuration_error(config), '')

    def test_publish_keeps_all_other_axes_and_explicit_move_j_shape(self):
        transport = RosTransport.__new__(RosTransport)
        transport._require_config = Mock()
        transport._JointState = lambda: SimpleNamespace(header=SimpleNamespace())
        transport._node = Mock()
        transport._publisher = Mock()
        positions = dict(zip(ARM_JOINTS, (10, 30, -40, 25, 10, -15)))
        transport.publish(positions)
        msg = transport._publisher.publish.call_args.args[0]
        self.assertEqual(msg.name, list(ARM_JOINTS))
        self.assertEqual(msg.position, [math.radians(positions[j]) for j in ARM_JOINTS])
        transport.publish({'gripper': 50})
        msg = transport._publisher.publish.call_args.args[0]
        self.assertEqual(msg.name, ['gripper'])
        self.assertEqual(msg.position, [.05])

    def test_combined_return_uses_one_complete_message_with_aligned_units_and_effort(self):
        transport = RosTransport.__new__(RosTransport)
        transport._require_config = Mock()
        transport._JointState = lambda: SimpleNamespace(header=SimpleNamespace())
        transport._node = Mock()
        transport._publisher = Mock()
        # Deliberately unordered input: names, positions and effort must align.
        positions = dict(gripper=45., joint6=-15., joint3=-40., joint1=10.,
                         joint5=10., joint2=30., joint4=25.)
        transport.publish(positions)
        transport._publisher.publish.assert_called_once()
        msg = transport._publisher.publish.call_args.args[0]
        self.assertEqual(msg.name, list(ARM_JOINTS) + ['gripper'])
        self.assertEqual(msg.position, [math.radians(positions[j]) for j in ARM_JOINTS] + [.045])
        self.assertEqual(msg.effort, [0.] * 6 + [1.])

    def test_demo_starts_readonly_and_moves_only_when_explicitly_unlocked(self):
        transport = DemoTransport()
        self.assertTrue(transport.snapshot()['demo'])
        self.assertTrue(transport.events.empty())
        with self.assertRaises(RuntimeError):
            transport.publish(dict.fromkeys(ARM_JOINTS, 0))
        transport.set_enabled(True, 'enable')
        transport.set_gate(True, 'gate')
        start = transport.snapshot()['positions']['joint1']
        target = {name: transport.snapshot()['positions'][name] for name in ARM_JOINTS}
        target['joint1'] = 5
        transport.publish(target)
        transport.poll(time.monotonic() + .1)
        current = transport.snapshot()['positions']['joint1']
        self.assertGreater(current, start)
        self.assertLess(current, 5)
        transport.stop('stop')
        transport.poll(time.monotonic() + .2)
        self.assertEqual(transport.snapshot()['positions']['joint1'], current)
        self.assertEqual(transport.events.get()[:3], ('result', 'enable', True))
        transport.close()

    def test_gripper_wrapper_preserves_raw_units(self):
        repo = Path(__file__).resolve().parents[1]
        rel = Path('ros2_ws/src/agx_arm_ros/src/agx_arm_ctrl/agx_arm_ctrl/effector/agx_gripper.py')
        candidates = (repo / rel, repo.parents[1] / 'common' / rel)
        path = next((p for p in candidates if p.is_file()), None)
        if path is None:
            self.skipTest('agx_arm_ros driver workspace not installed locally')
        spec = importlib.util.spec_from_file_location('gripper_wrapper_test', path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        wrapper = module.AgxGripperWrapper(None)
        wrapper._initialized = True
        wrapper._effector = Mock()
        status = SimpleNamespace(value=.05, force=1., mode='angle', foc_status=SimpleNamespace(
            voltage_too_low=False, motor_overheating=False, driver_overcurrent=False,
            driver_overheating=False, sensor_status=False, driver_error_status=False,
            driver_enable_status=True, homing_status=True))
        wrapper._effector.get_gripper_status.return_value = SimpleNamespace(msg=status, hz=30, timestamp=100)
        self.assertEqual(wrapper.get_status().mode, 'angle')
        del status.mode
        self.assertEqual(wrapper.get_status().mode, 'unknown')


def configured_offline_transport(**overrides):
    """Construct transport state without ROS imports, nodes, threads or CAN."""
    transport = RosTransport.__new__(RosTransport)
    transport._lock = threading.RLock()
    transport._closing = threading.Event()
    transport._mode_process = None
    transport.events = queue.Queue()
    transport.can_channel, transport.firmware = 'can_piper', 'auto'
    transport.namespace = ''
    transport._driver_identity_generation = 0
    transport._parameter_future = None
    transport._parameter_started = 0.0
    transport.sdk_python = '/offline/python'
    transport._state = empty_snapshot()
    config = dict(arm_type='piper_x', can_port='can_piper', fast_mode=False,
                  use_sim_time=False, auto_enable=False, speed_percent=10,
                  fw_version='', resolved_fw_version='v189')
    config.update(overrides)
    config['error'] = transport._configuration_error(config)
    config['mode_error'] = transport._configuration_error(config, for_mode=True)
    transport._state.update(config=config, config_time=time.monotonic(),
                            driver_identity_ready=True, graph_error='', graph_time=time.monotonic())
    transport._publisher = Mock()
    return transport


class GraphDiagnosticsTests(unittest.TestCase):
    driver = ('agx_arm_ctrl_single_node', '/')
    panel = ('piperx_operator_panel', '/')

    def setUp(self):
        self.transport = configured_offline_transport()
        self.node = Mock()
        self.node.get_name.return_value, self.node.get_namespace.return_value = self.panel
        self.nodes = [self.driver, self.panel]
        self.publishers = {'/' + topic: [self.endpoint(self.driver)] for topic in FEEDBACK_TOPICS}
        self.publishers['/control/move_j'] = [self.endpoint(self.panel)]
        self.subscribers = {'/control/move_j': [self.endpoint(self.driver)]}
        self.parameter_service = '/agx_arm_ctrl_single_node/get_parameters'
        self.services = {self.driver: [('/' + name, ['mock']) for name in SERVICES] +
                                     [(self.parameter_service, ['mock'])]}
        self.node.get_node_names_and_namespaces.side_effect = lambda: self.nodes.copy()
        self.node.get_publishers_info_by_topic.side_effect = lambda name: self.publishers.get(name, [])
        self.node.get_subscriptions_info_by_topic.side_effect = lambda name: self.subscribers.get(name, [])
        self.node.get_service_names_and_types_by_node.side_effect = lambda name, namespace: self.services.get((name, namespace), [])
        self.transport._node = self.node
        self.transport._parameters = Mock()
        self.transport._GetParameters = SimpleNamespace(Request=SimpleNamespace)

    @staticmethod
    def endpoint(identity):
        return SimpleNamespace(node_name=identity[0], node_namespace=identity[1])

    def test_gravity_requires_its_own_unique_feedback_lease_and_service(self):
        self.transport._check_graph()
        self.assertEqual(self.transport.snapshot()['graph_error'], '')
        self.assertTrue(self.transport.snapshot()['gravity_graph_error'])
        self.publishers['/feedback/gravity_status'] = [self.endpoint(self.driver)]
        self.publishers['/control/gravity_heartbeat'] = [self.endpoint(self.panel)]
        self.subscribers['/control/gravity_heartbeat'] = [self.endpoint(self.driver)]
        self.services[self.driver].append(('/gravity_enable', ['mock']))
        self.transport._check_graph()
        self.assertEqual(self.transport.snapshot()['gravity_graph_error'], '')
        other = ('other_controller', '/')
        self.nodes.append(other)
        self.services[other] = [('/gravity_enable', ['mock'])]
        self.transport._check_graph()
        self.assertIn('gravity_enable', self.transport.snapshot()['gravity_graph_error'])
        self.assertEqual(self.transport.snapshot()['graph_error'], '')

    def test_duplicate_gravity_heartbeat_blocks_gravity(self):
        self.publishers['/feedback/gravity_status'] = [self.endpoint(self.driver)]
        self.publishers['/control/gravity_heartbeat'] = [self.endpoint(self.panel), self.endpoint(self.panel)]
        self.subscribers['/control/gravity_heartbeat'] = [self.endpoint(self.driver)]
        self.services[self.driver].append(('/gravity_enable', ['mock']))
        self.transport._check_graph()
        self.assertTrue(self.transport.snapshot()['gravity_graph_error'])

    def duplicate_driver(self):
        self.nodes.append(self.driver)
        for topic in FEEDBACK_TOPICS:
            self.publishers['/' + topic].append(self.endpoint(self.driver))
        self.subscribers['/control/move_j'].append(self.endpoint(self.driver))

    def future(self, speed):
        config = configured_offline_transport(speed_percent=speed).snapshot()['config']
        values = []
        for name in PARAMETERS:
            value = config.get(name)
            kind = 1 if type(value) is bool else 2 if type(value) is int else 4 if isinstance(value, str) else 0
            values.append(SimpleNamespace(type=kind, bool_value=value, integer_value=value,
                                          double_value=value, string_value=value))
        future = Mock()
        future.result.return_value = SimpleNamespace(values=values)
        return future

    def test_single_driver_has_unique_identity_and_exact_endpoint_details(self):
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertEqual(state['graph_error'], '')
        self.assertTrue(state['driver_identity_ready'])
        self.assertEqual(state['graph_details']['driver_count'], 1)
        self.assertEqual(state['graph_details']['expected_driver'], '/agx_arm_ctrl_single_node')
        move = state['graph_details']['topics']['/control/move_j']
        self.assertEqual((move['publisher_count'], move['subscriber_count']), (1, 1))
        self.assertEqual(move['subscribers'], [dict(name=self.driver[0], namespace='/')])
        self.assertEqual(state['graph_details']['issues'], [])
        self.transport._require_config(for_mode=True)

    def test_missing_driver_is_not_described_as_duplicate(self):
        self.nodes = [self.panel]
        self.publishers = {'/control/move_j': [self.endpoint(self.panel)]}
        self.subscribers.clear()
        self.services.clear()
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertIn('未发现目标驱动', state['graph_error'])
        self.assertNotIn('重复', state['graph_error'])
        self.assertEqual(state['graph_details']['driver_count'], 0)
        self.assertFalse(state['driver_identity_ready'])
        self.assertEqual(state['config'], {})
        self.transport._read_parameters()
        self.transport._parameters.call_async.assert_not_called()

    def test_duplicate_drivers_get_one_primary_cause_and_full_counts(self):
        self.duplicate_driver()
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertIn('2 个同名驱动', state['graph_error'])
        self.assertEqual(state['graph_error'], state['graph_details']['issues'][0])
        self.assertNotIn('MOVE J', state['graph_error'])
        self.assertFalse(state['driver_identity_ready'])
        self.assertEqual(state['graph_details']['driver_count'], 2)
        self.assertEqual(state['graph_details']['topics']['/feedback/joint_states']['publisher_count'], 2)
        self.assertEqual(state['graph_details']['topics']['/control/move_j']['subscriber_count'], 2)
        self.assertEqual(self.node.get_service_names_and_types_by_node.call_count, 2)
        self.assertEqual(state['config_time'], 0.)
        self.transport._read_parameters()
        self.transport._parameters.call_async.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, '2 个同名驱动'):
            self.transport._require_config(for_mode=True)

    def test_single_foreign_feedback_endpoint_is_not_treated_as_the_driver(self):
        self.publishers['/feedback/joint_states'] = [self.endpoint(('renamed_driver', '/'))]
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertIn('反馈连接异常', state['graph_error'])
        self.assertTrue(state['driver_identity_ready'])
        details = state['graph_details']['topics']['/feedback/joint_states']
        self.assertEqual(details['publishers'], [dict(name='renamed_driver', namespace='/')])
        with self.assertRaisesRegex(RuntimeError, '反馈连接异常'):
            self.transport._require_config(for_mode=True)

    def test_other_motion_controller_is_identified_by_name(self):
        self.publishers['/control/move_j'].append(self.endpoint(('other_controller', '/')))
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertIn('其他运动控制器', state['graph_error'])
        self.assertIn('/other_controller', state['graph_error'])
        self.assertNotIn('同名控制面板', state['graph_error'])
        with self.assertRaises(RuntimeError):
            self.transport._require_config()

    def test_duplicate_panel_and_missing_panel_have_distinct_causes(self):
        self.publishers['/control/move_j'].append(self.endpoint(self.panel))
        self.transport._check_graph()
        self.assertIn('2 个同名控制面板', self.transport.snapshot()['graph_error'])
        self.publishers['/control/move_j'] = []
        self.transport._check_graph()
        self.assertIn('发布连接尚未发现', self.transport.snapshot()['graph_error'])

    def test_parameter_service_owned_by_another_node_is_ambiguous(self):
        other = ('parameter_proxy', '/')
        self.nodes.append(other)
        self.services[other] = [(self.parameter_service, ['mock'])]
        self.transport._check_graph()
        state = self.transport.snapshot()
        self.assertEqual(state['graph_details']['driver_count'], 1)
        self.assertEqual(state['graph_details']['services'][self.parameter_service]['count'], 2)
        self.assertFalse(state['driver_identity_ready'])
        self.transport._read_parameters()
        self.transport._parameters.call_async.assert_not_called()

    def test_late_parameter_reply_after_conflict_cannot_replace_new_driver_config(self):
        self.transport._check_graph()
        old = self.future(0)
        new = self.future(10)
        self.transport._parameters.call_async.side_effect = [old, new]
        self.transport._read_parameters()
        old_callback = old.add_done_callback.call_args.args[0]
        self.duplicate_driver()
        self.transport._check_graph()
        old.cancel.assert_called_once_with()
        self.assertEqual(self.transport.snapshot()['config'], {})
        # Remove the duplicate; a new request belongs to the new identity epoch.
        self.nodes.pop()
        for topic in FEEDBACK_TOPICS:
            self.publishers['/' + topic].pop()
        self.subscribers['/control/move_j'].pop()
        self.transport._check_graph()
        self.transport._read_parameters()
        old_callback(old)
        self.assertEqual(self.transport.snapshot()['config'], {})
        self.assertIs(self.transport._parameter_future, new)
        new.add_done_callback.call_args.args[0](new)
        self.assertEqual(self.transport.snapshot()['config']['speed_percent'], 10)
        old.result.assert_not_called()

    def test_expired_graph_cannot_start_or_accept_parameter_request(self):
        self.transport._state['graph_time'] = time.monotonic() - 3.
        self.transport._read_parameters()
        self.transport._parameters.call_async.assert_not_called()
        self.transport._check_graph()
        future = self.future(0)
        self.transport._parameters.call_async.return_value = future
        self.transport._read_parameters()
        self.transport._state['graph_time'] = time.monotonic() - 3.
        future.add_done_callback.call_args.args[0](future)
        self.assertEqual(self.transport.snapshot()['config']['speed_percent'], 10)
        future.result.assert_not_called()

    def test_real_mode_requires_explicit_fresh_graph_proof(self):
        for missing in ('identity', 'time', 'error'):
            transport = configured_offline_transport()
            if missing == 'identity':
                transport._state.pop('driver_identity_ready')
            elif missing == 'time':
                transport._state['graph_time'] -= 3.
            else:
                transport._state['graph_error'] = '其他控制器冲突'
            with patch('piperx_transport.threading.Thread') as worker:
                transport.switch_mode(1, 'blocked')
            worker.assert_not_called()
            self.assertEqual(transport.events.get()[:3], ('result', 'blocked', False))


class ModeConfigurationTests(unittest.TestCase):
    def test_bad_motion_speed_does_not_block_verified_mode_configuration(self):
        for speed in (0, -1, 21, None, True, '10', math.nan, math.inf, -math.inf):
            with self.subTest(speed=speed):
                transport = configured_offline_transport(speed_percent=speed)
                self.assertTrue(transport.snapshot()['config']['error'])
                self.assertEqual(transport.snapshot()['config']['mode_error'], '')
                state = transport._require_config(for_mode=True)
                self.assertEqual(state['config']['resolved_fw_version'], 'v189')
                with self.assertRaises(RuntimeError):
                    transport.publish(dict.fromkeys(ARM_JOINTS, 0))
                with self.assertRaises(RuntimeError):
                    transport.publish({'gripper': 50})
                transport._publisher.publish.assert_not_called()

    def test_device_and_safety_configuration_errors_block_modes_and_motion(self):
        for changes in ({'arm_type': 'nero'}, {'can_port': 'can_other'},
                        {'resolved_fw_version': 'v183'}, {'resolved_fw_version': None},
                        {'auto_enable': True}, {'auto_enable': None},
                        {'fast_mode': True}, {'use_sim_time': True}, {'use_sim_time': None}):
            with self.subTest(changes=changes):
                transport = configured_offline_transport(**changes)
                for for_mode in (False, True):
                    with self.assertRaises(RuntimeError):
                        transport._require_config(for_mode=for_mode)
                with self.assertRaises(RuntimeError):
                    transport.publish(dict.fromkeys(ARM_JOINTS, 0))
                transport._publisher.publish.assert_not_called()

    def test_explicit_firmware_mismatch_still_blocks_both_checks(self):
        transport = configured_offline_transport()
        transport.firmware = 'v188'
        config = transport._state['config']
        for for_mode in (False, True):
            self.assertIn('不一致', transport._configuration_error(config, for_mode=for_mode))

    def test_unverified_and_expired_configuration_cannot_start_mode_action(self):
        for invalid in ('missing', 'unknown', 'expired'):
            with self.subTest(invalid=invalid):
                transport = configured_offline_transport()
                if invalid == 'missing':
                    transport._state['config'].pop('mode_error')
                elif invalid == 'unknown':
                    transport._state['config']['mode_error'] = None
                else:
                    transport._state['config_time'] -= 6
                with self.assertRaises(RuntimeError):
                    transport._require_config(for_mode=True)

    def test_parameter_reply_populates_separate_mode_and_motion_results(self):
        transport = configured_offline_transport(speed_percent=0)
        config = transport._state['config']
        values = []
        for name in PARAMETERS:
            value = config.get(name)
            kind = 1 if type(value) is bool else 2 if type(value) is int else 4 if isinstance(value, str) else 0
            values.append(SimpleNamespace(type=kind, bool_value=value, integer_value=value,
                                          double_value=value, string_value=value))
        future = Mock()
        future.result.return_value = SimpleNamespace(values=values)
        future.add_done_callback.side_effect = lambda callback: callback(future)
        transport._parameters = Mock()
        transport._parameters.call_async.return_value = future
        transport._GetParameters = SimpleNamespace(Request=SimpleNamespace)
        transport._parameter_future = None
        transport._state['config'] = {}
        transport._read_parameters()
        self.assertIsNone(transport._parameter_future)
        self.assertTrue(transport.snapshot()['config']['error'])
        self.assertEqual(transport.snapshot()['config']['mode_error'], '')
        transport._require_config(for_mode=True)
        with self.assertRaises(RuntimeError):
            transport._require_config()


class ModeWorkerTests(unittest.TestCase):
    """Run deferred worker functions synchronously with a fake subprocess."""

    def setUp(self):
        self.transport = configured_offline_transport(speed_percent=0)
        self.workers = []
        self.start_error = None
        def fake_thread(*, target, name, daemon):
            def start():
                if self.start_error:
                    raise self.start_error
                self.workers.append(target)
            return SimpleNamespace(start=start)
        self.thread_patch = patch('piperx_transport.threading.Thread', side_effect=fake_thread)
        self.thread_factory = self.thread_patch.start()
        self.addCleanup(self.thread_patch.stop)
        self.process = Mock()
        self.process.returncode = 0
        self.process.poll.return_value = None
        self.process.communicate.return_value = ('confirmed', '')
        self.popen_patch = patch('piperx_transport.subprocess.Popen', return_value=self.process)
        self.popen = self.popen_patch.start()
        self.addCleanup(self.popen_patch.stop)

    def run_worker(self):
        self.workers.pop(0)()

    def result(self):
        event = self.transport.events.get_nowait()
        self.assertTrue(self.transport.events.empty())
        return event

    def test_normal_mode_and_explicit_teaching_exit_have_distinct_arguments(self):
        for action, value in (('mode', 0), ('mode', 1), ('end_teaching', 1)):
            with self.subTest(action=action, value=value):
                token = action + str(value)
                if action == 'mode':
                    self.transport.switch_mode(value, token)
                else:
                    self.transport.end_teaching(token)
                self.assertIsNotNone(self.transport._mode_process)
                self.run_worker()
                command = self.popen.call_args.args[0]
                expected = ['/offline/python', str(Path(__file__).resolve().parents[1] / 'console/piperx_transport.py'),
                            '--sdk-mode', str(value), '--can-channel', 'can_piper', '--firmware', 'v189',
                            '--arm-type', 'piper_x']
                if action == 'end_teaching':
                    expected.append('--end-teaching')
                self.assertEqual(command, expected)
                self.assertEqual(self.result(), ('result', token, True, 'confirmed'))
                self.assertIsNone(self.transport._mode_process)
        self.process.communicate.assert_called_with(timeout=14)
        self.process.terminate.assert_not_called()
        self.process.kill.assert_not_called()
        self.transport._publisher.publish.assert_not_called()

    def gripper_state(self, enabled):
        demo = DemoTransport()
        demo._state['gripper_enabled'] = enabled
        demo._gripper_homed = False
        demo.poll(time.monotonic())
        self.transport._state.update(demo.snapshot())
        config = self.transport._state['config']
        config['speed_percent'] = 0
        config['error'] = self.transport._configuration_error(config)

    def test_gripper_setup_uses_separate_actions_and_explicit_zero_confirmation(self):
        for action, enabled in (('release', True), ('calibrate', False)):
            self.gripper_state(enabled)
            getattr(self.transport, action + '_gripper')('gripper')
            self.run_worker()
            command = self.popen.call_args.args[0]
            self.assertIn('--gripper-action', command)
            self.assertEqual(command[command.index('--gripper-action') + 1], action)
            self.assertEqual('--confirmed-closed' in command, action == 'calibrate')
            self.assertNotIn('--sdk-mode', command)
            self.assertNotIn('--end-teaching', command)
            self.assertEqual(self.result()[:3], ('result', 'gripper', True))
        self.transport._publisher.publish.assert_not_called()

    def test_gripper_reenabled_before_worker_prevents_zero_subprocess(self):
        self.gripper_state(False)
        self.transport.calibrate_gripper('zero')
        self.transport._state['gripper_enabled'] = True
        self.transport._state['gripper_values']['driver_enable_status'] = 'true'
        self.run_worker()
        self.popen.assert_not_called()
        self.assertEqual(self.result()[:3], ('result', 'zero', False))

    def test_gripper_job_cancelled_before_launch_sends_nothing(self):
        self.gripper_state(True)
        self.transport.release_gripper('release')
        self.transport.cancel_mode()
        self.run_worker()
        self.popen.assert_not_called()
        self.assertEqual(self.result()[:3], ('result', 'release', False))

    def test_gripper_setup_rejects_other_effector_before_worker(self):
        self.gripper_state(False)
        self.transport._state['config']['effector_type'] = 'revo2'
        self.transport.calibrate_gripper('zero')
        self.assertEqual(self.workers, [])
        self.popen.assert_not_called()
        self.assertEqual(self.result()[:3], ('result', 'zero', False))

    def test_cancel_before_worker_starts_never_launches_subprocess(self):
        self.transport.end_teaching('exit')
        self.transport.cancel_mode()
        self.run_worker()
        self.popen.assert_not_called()
        event = self.result()
        self.assertEqual(event[:3], ('result', 'exit', False))
        self.assertIn('取消', event[3])
        self.assertIsNone(self.transport._mode_process)

    def test_cancel_during_worker_terminates_process_and_rejects_success(self):
        self.transport.switch_mode(1, 'mode')
        def communicate(**kwargs):
            self.transport.cancel_mode()
            return ('success arrived after cancellation', '')
        self.process.communicate.side_effect = communicate
        self.run_worker()
        self.process.terminate.assert_called_once_with()
        self.process.kill.assert_not_called()
        event = self.result()
        self.assertEqual(event[:3], ('result', 'mode', False))
        self.assertIn('取消', event[3])
        self.assertIsNone(self.transport._mode_process)

    def test_closed_connection_never_queues_or_launches_mode_worker(self):
        self.transport._closing.set()
        self.transport.switch_mode(1, 'mode')
        self.thread_factory.assert_not_called()
        self.popen.assert_not_called()
        self.assertEqual(self.result()[:3], ('result', 'mode', False))
        self.assertIsNone(self.transport._mode_process)

    def test_close_between_scheduling_and_launch_never_starts_process(self):
        self.transport.end_teaching('exit')
        self.transport._closing.set()
        self.run_worker()
        self.popen.assert_not_called()
        self.assertEqual(self.result()[:3], ('result', 'exit', False))
        self.assertIsNone(self.transport._mode_process)

    def test_graph_conflict_after_scheduling_prevents_process_launch(self):
        self.transport.switch_mode(1, 'mode')
        self.transport._state.update(driver_identity_ready=False, graph_error='检测到 2 个同名驱动')
        self.run_worker()
        self.popen.assert_not_called()
        event = self.result()
        self.assertEqual(event[:3], ('result', 'mode', False))
        self.assertIn('2 个同名驱动', event[3])
        self.assertIsNone(self.transport._mode_process)

    def test_timeout_kills_process_reaps_it_and_reports_failure(self):
        self.process.communicate.side_effect = [subprocess.TimeoutExpired('offline', 14), ('', '')]
        self.transport.end_teaching('exit')
        self.run_worker()
        self.process.kill.assert_called_once_with()
        self.assertEqual(self.process.communicate.call_count, 2)
        self.assertEqual(self.process.communicate.call_args.kwargs, {})
        event = self.result()
        self.assertEqual(event[:3], ('result', 'exit', False))
        self.assertIn('超时', event[3])
        self.assertIsNone(self.transport._mode_process)

    def test_busy_mode_job_cannot_be_replaced(self):
        self.transport.switch_mode(0, 'first')
        first_job = self.transport._mode_process
        self.transport.end_teaching('second')
        self.assertIs(self.transport._mode_process, first_job)
        self.assertEqual(len(self.workers), 1)
        self.assertEqual(self.result()[:3], ('result', 'second', False))
        self.run_worker()
        self.assertEqual(self.result()[:3], ('result', 'first', True))

    def test_bad_mode_values_never_create_worker(self):
        for value in (True, False, '1', 1., 2, None):
            with self.subTest(value=value):
                self.transport.switch_mode(value, 'invalid')
                self.assertEqual(self.result()[:3], ('result', 'invalid', False))
                self.assertIsNone(self.transport._mode_process)
        self.thread_factory.assert_not_called()
        self.popen.assert_not_called()

    def test_failed_process_launch_releases_job_for_retry(self):
        self.popen.side_effect = OSError('offline launch failure')
        self.transport.switch_mode(1, 'first')
        self.run_worker()
        self.assertEqual(self.result()[:3], ('result', 'first', False))
        self.assertIsNone(self.transport._mode_process)
        self.popen.side_effect = None
        self.transport.switch_mode(1, 'retry')
        self.run_worker()
        self.assertEqual(self.result()[:3], ('result', 'retry', True))

    def test_failed_thread_start_releases_job_and_reports_failure(self):
        self.start_error = RuntimeError('offline thread startup failure')
        self.transport.switch_mode(1, 'mode')
        self.assertEqual(self.result()[:3], ('result', 'mode', False))
        self.assertIsNone(self.transport._mode_process)
        self.popen.assert_not_called()
        self.start_error = None
        self.transport.switch_mode(1, 'retry')
        self.run_worker()
        self.assertEqual(self.result()[:3], ('result', 'retry', True))


class RosDiagnosticsIntegrationTests(unittest.TestCase):
    """Use real generated ROS classes and CDR serialization, without a ROS node.

    Run after sourcing /opt/ros/jazzy/setup.bash. These caught the wire-type bug
    that integer-only diagnostic mocks missed: ROS 'byte' is Python bytes.
    """

    @classmethod
    def setUpClass(cls):
        try:
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
            from rclpy.serialization import deserialize_message, serialize_message
        except ImportError as exc:
            raise unittest.SkipTest('ROS message integration: source ROS Jazzy first') from exc
        cls.DiagnosticArray = DiagnosticArray
        cls.DiagnosticStatus = DiagnosticStatus
        cls.KeyValue = KeyValue
        cls.serialize = staticmethod(serialize_message)
        cls.deserialize = staticmethod(deserialize_message)

    def setUp(self):
        self.transport = RosTransport.__new__(RosTransport)
        self.transport._lock = threading.RLock()
        self.transport._source_stamps = {}
        self.transport._state = DemoTransport().snapshot()
        self.transport._state['motors'] = dict.fromkeys(ARM_JOINTS, True)
        self.transport._state['gripper_enabled'] = True

    def message(self, statuses):
        msg = self.DiagnosticArray(status=statuses)
        stamp = time.time()
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int((stamp % 1.) * 1e9)
        return self.deserialize(self.serialize(msg), self.DiagnosticArray)

    def status(self, name, level, values):
        return self.DiagnosticStatus(
            name=name, level=bytes([level]), message='enabled',
            values=[self.KeyValue(key=key, value=str(value)) for key, value in values.items()])

    def motors(self, first_level=0, first_fault=None):
        values = dict(enabled='true', source_timestamp=str(time.time()),
                      undervoltage='false', motor_overtemp='false', driver_overcurrent='false',
                      driver_overtemp='false', collision_tripped='false', driver_error='false',
                      stall_tripped='false', motor_temp_deg='22.0', bus_voltage_v='23.0')
        statuses = []
        for index, name in enumerate(ARM_JOINTS):
            fields = dict(values)
            if index == 0 and first_fault:
                fields.update(first_fault)
            statuses.append(self.status(name, first_level if index == 0 else 0, fields))
        return self.message(statuses)

    def gripper(self, level=0, fault=None):
        values = dict(driver_enable_status='true', homing_status='true', mode='width',
                      voltage_too_low='false', motor_overheating='false', driver_overcurrent='false',
                      driver_overheating='false', sensor_status='false', driver_error_status='false')
        if fault:
            values.update(fault)
        return self.message([self.status('gripper', level, values)])

    def test_real_motor_ok_octet_roundtrip_is_ready(self):
        msg = self.motors()
        self.assertEqual(msg.status[0].level, b'\x00')
        self.assertIsInstance(msg.status[0].level, bytes)
        self.transport._motors(msg)
        state = self.transport.snapshot()
        self.assertEqual(state['motor_details']['joint1']['level'], 0)
        self.assertEqual(readiness_error(state, time.monotonic()), '')

    def test_real_ok_diagnostics_allow_manual_session_without_automatic_motion(self):
        self.transport._motors(self.motors())
        self.transport._gripper(self.gripper())
        backend = Mock()
        backend.events = queue.Queue()
        backend.snapshot.side_effect = self.transport.snapshot
        backend.set_gate.side_effect = lambda enabled, token: backend.events.put(
            ('result', token, True, 'offline gate acknowledgement'))
        controller = Controller(backend)
        self.assertEqual(controller.snapshot()['state'], 'LOCKED')
        controller.unlock()
        controller.tick()
        self.assertEqual(controller.snapshot()['state'], 'READY')
        self.assertEqual(backend.set_gate.call_args.args[0], True)
        backend.publish.assert_not_called()
        backend.set_enabled.assert_not_called()
        backend.switch_mode.assert_not_called()

    def test_real_motor_non_ok_and_unknown_octets_remain_blocked(self):
        for level, text in ((1, '警告'), (2, '故障'), (3, '反馈过期'), (4, '未知'), (255, '未知')):
            with self.subTest(level=level):
                self.transport._motors(self.motors(level))
                issue = readiness_error(self.transport.snapshot(), time.monotonic())
                self.assertIn('J1', issue)
                self.assertIn(text, issue)

    def test_real_motor_fault_bit_still_blocks_when_level_is_ok(self):
        self.transport._motors(self.motors(first_fault={'motor_overtemp': 'true'}))
        self.assertIn('J1：电机过温', readiness_error(self.transport.snapshot(), time.monotonic()))

    def test_real_gripper_ok_octet_roundtrip_is_ready(self):
        self.transport._motors(self.motors())
        self.transport._gripper(self.gripper())
        state = self.transport.snapshot()
        self.assertEqual(state['gripper_values']['level'], 0)
        self.assertEqual(readiness_error(state, time.monotonic(), gripper=True), '')

    def test_actual_not_zeroed_flag_does_not_block_normal_gripper_control(self):
        self.transport._motors(self.motors())
        self.transport._gripper(self.gripper(fault={'homing_status': 'false'}))
        state = self.transport.snapshot()
        state['positions']['gripper'] = 98.6
        self.assertTrue(state['gripper_enabled'])
        self.assertEqual(readiness_error(state, time.monotonic()), '')
        self.assertEqual(readiness_error(state, time.monotonic(), gripper=True), '')
        self.transport._state = state
        backend = Mock()
        backend.events = queue.Queue()
        backend.snapshot.side_effect = self.transport.snapshot
        backend.set_gate.side_effect = lambda enabled, token: backend.events.put(
            ('result', token, True, 'offline gate acknowledgement'))
        controller = Controller(backend)
        controller.unlock()
        controller.tick()
        self.assertEqual(controller.snapshot()['state'], 'READY')
        backend.publish.assert_not_called()
        backend.set_enabled.assert_not_called()
        controller.begin_drag('gripper')
        controller.set_target('gripper', 97.6)
        controller.tick()
        target = backend.publish.call_args.args[0]
        self.assertEqual(set(target), {'gripper'})
        self.assertGreaterEqual(target['gripper'], 97.6)
        self.assertLessEqual(target['gripper'], 98.6)
        backend.calibrate_gripper.assert_not_called()
        backend.release_gripper.assert_not_called()

    def test_real_gripper_non_ok_and_unknown_octets_remain_blocked(self):
        self.transport._motors(self.motors())
        for level, text in ((1, '警告'), (2, '故障'), (3, '反馈过期'), (4, '未知'), (255, '未知')):
            with self.subTest(level=level):
                self.transport._gripper(self.gripper(level))
                issue = readiness_error(self.transport.snapshot(), time.monotonic(), gripper=True)
                self.assertIn('夹爪', issue)
                self.assertIn(text, issue)

    def test_real_gripper_fault_bit_still_blocks_when_level_is_ok(self):
        self.transport._motors(self.motors())
        self.transport._gripper(self.gripper(fault={'driver_overcurrent': 'true'}))
        issue = readiness_error(self.transport.snapshot(), time.monotonic(), gripper=True)
        self.assertIn('夹爪：驱动过流', issue)

    def test_arm_status_uses_same_octet_normalization(self):
        self.transport._arm(self.message([self.status('arm', 0, dict(
            ctrl_mode='1', arm_status='0', err_status='0', mode_feedback='1'))]))
        self.assertEqual(self.transport.snapshot()['arm']['level'], 0)
        self.transport._arm(self.message([self.status('arm', 255, {})]))
        self.assertEqual(self.transport.snapshot()['arm']['level'], -1)


if __name__ == '__main__':
    unittest.main()
