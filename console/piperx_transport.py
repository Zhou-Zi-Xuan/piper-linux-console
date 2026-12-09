#!/usr/bin/env python3
"""ROS transport and a hardware-free demo for the PiPER-X operator panel.

Importing this module never imports ROS or opens CAN. RosTransport startup only
subscribes, discovers the graph, and reads parameters. All writes are explicit.
The local agx_arm_ctrl source must be rebuilt after its diagnostic additions:
motor diagnostics need source_timestamp; gripper diagnostics need mode.
"""

from copy import deepcopy
import math
import json
import os
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

from piper_models import (
    ARM_JOINTS, DEFAULT_ARM_TYPE, LIMITS, SUPPORTED_ARM_TYPES,
    limits_for_arm, normalize_arm_type,
)
from piperx_controller import diagnostic_level, gripper_setup_error


MOTION_TOPICS = ('control/joint_states', 'control/move_j', 'control/move_js',
                 'control/move_mit', 'control/move_p', 'control/move_l',
                 'control/move_c', 'control/move_cpv')
FEEDBACK_TOPICS = ('feedback/joint_states', 'feedback/arm_status',
                   'feedback/motor_status', 'feedback/gripper_status',
                   'feedback/tcp_pose')
SERVICES = ('control_enable', 'enable_agx_arm', 'emergency_stop')
PARAMETERS = ('arm_type', 'can_port', 'fast_mode', 'speed_percent', 'fw_version', 'auto_enable',
              'effector_type', 'use_sim_time', 'resolved_fw_version',
              'resolved_firmware_version', 'firmware_source')


def _default_sdk_python():
    configured = os.environ.get('PIPERX_SDK_PYTHON', '').strip()
    if configured:
        return configured
    repo_root = Path(__file__).resolve().parent.parent
    for candidate in (repo_root / '.venv/bin/python', repo_root.parent / '.venv/bin/python'):
        if candidate.is_file():
            return str(candidate)
    return sys.executable


def validate_positions(positions, arm_type=DEFAULT_ARM_TYPE):
    """Reject partial arm messages: the official driver fills missing axes with 0."""
    bounds = limits_for_arm(arm_type)
    names = set(positions)
    if names not in (set(ARM_JOINTS), {'gripper'}, set(ARM_JOINTS) | {'gripper'}):
        raise ValueError('运动指令必须包含完整六轴、完整六轴与夹爪，或仅包含夹爪；不允许缺轴')
    result = {}
    for name, value in positions.items():
        value = float(value)
        low, high = bounds[name]
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'{name} 目标必须为有限值且位于 [{low}, {high}]')
        result[name] = value
    return result


def source_time(stamp, now=None, wall_now=None):
    """Convert an actual CAN/ROS wall-clock timestamp to monotonic freshness.

    Invalid/future/expired timestamps return 0; re-publishing an old sample must
    not turn it into a new sample. Only local non-simulation clocks are supported.
    """
    now = time.monotonic() if now is None else now
    wall_now = time.time() if wall_now is None else wall_now
    try:
        stamp = float(stamp)
        age = wall_now - stamp
        if not math.isfinite(stamp) or stamp <= 0 or age < -0.05 or age > 10.0:
            return 0.0
        return max(0.0, now - max(0.0, age))
    except (ValueError, TypeError):
        return 0.0


def empty_snapshot():
    return dict(positions={}, positions_time=0.0, arm={}, arm_time=0.0,
                motors={}, motors_time=0.0, motor_details={},
                gripper_enabled=None, gripper_values={}, gripper_time=0.0,
                tcp=None, tcp_time=0.0, config={}, config_time=0.0,
                graph_error='等待 ROS 驱动与控制通道检查', graph_time=0.0,
                graph_details={}, driver_identity_ready=False,
                readiness_error='等待 ROS 驱动与反馈', demo=False)


class RosTransport:
    """One explicit MOVE J publisher; no MIT, auto-enable, or startup CAN writes."""

    def __init__(self, can_channel='can_piper', namespace='', firmware='auto',
                 arm_type='auto', sdk_python=None):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped
        from rcl_interfaces.srv import GetParameters
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_srvs.srv import Empty, SetBool
        from std_msgs.msg import Header
        from agx_arm_msgs.srv import SetGravity

        self.events = queue.Queue()
        self.can_channel = can_channel
        self.namespace = '/' + namespace.strip('/') if namespace.strip('/') else ''
        self.firmware = firmware
        self.arm_type = normalize_arm_type(arm_type, allow_auto=True)
        self.sdk_python = sdk_python or _default_sdk_python()
        self._rclpy, self._JointState = rclpy, JointState
        self._SetBool, self._Empty, self._GetParameters = SetBool, Empty, GetParameters
        self._Header, self._SetGravity = Header, SetGravity
        self._lock = threading.RLock()
        self._state = empty_snapshot()
        self._source_stamps = {}
        self._closing = threading.Event()
        self._parameter_future = None
        self._parameter_started = 0.0
        self._driver_identity_generation = 0
        self._mode_process = None
        self._context = Context()
        rclpy.init(context=self._context)
        self._node = Node('piperx_operator_panel', namespace=self.namespace or '/', context=self._context)
        self._publisher = self._node.create_publisher(JointState, self._name('control/move_j'), 1)
        self._gravity_lease = self._node.create_publisher(Header, self._name('control/gravity_heartbeat'), 1)
        self._gravity_service = self._node.create_client(SetGravity, self._name('gravity_enable'))
        self._node.create_subscription(DiagnosticArray, self._name('feedback/gravity_status'), self._gravity_status, qos_profile_sensor_data)
        for topic, msg_type, callback in (
            ('feedback/joint_states', JointState, self._positions),
            ('feedback/arm_status', DiagnosticArray, self._arm),
            ('feedback/motor_status', DiagnosticArray, self._motors),
            ('feedback/gripper_status', DiagnosticArray, self._gripper),
            ('feedback/tcp_pose', PoseStamped, self._tcp),
        ):
            self._node.create_subscription(msg_type, self._name(topic), callback, qos_profile_sensor_data)
        self._gate = self._node.create_client(SetBool, self._name('control_enable'))
        self._enable = self._node.create_client(SetBool, self._name('enable_agx_arm'))
        self._stop = self._node.create_client(Empty, self._name('emergency_stop'))
        self._parameter_name = self._name('agx_arm_ctrl_single_node/get_parameters')
        self._parameters = self._node.create_client(GetParameters, self._parameter_name)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._run, name='piperx-ros', daemon=True)
        self._thread.start()

    def _name(self, suffix):
        return self.namespace + '/' + suffix.lstrip('/')

    def _gravity_status(self, msg):
        for status in msg.status:
            if status.name != 'gravity':
                continue
            values = {}
            for item in status.values:
                try:
                    values[item.key] = json.loads(item.value)
                except (ValueError, TypeError):
                    values[item.key] = item.value
            with self._lock:
                self._state.update(gravity=values, gravity_time=self._header_time(msg, 'gravity'))

    def gravity_heartbeat(self, token):
        message = self._Header()
        message.frame_id = token
        message.stamp = self._node.get_clock().now().to_msg()
        self._gravity_lease.publish(message)

    def start_gravity(self, config, token):
        # The controller sends several heartbeat frames before this service.
        request = self._SetGravity.Request()
        request.enable, request.session_id = True, token
        request.damping_scale = list(config.get('damping_scale', (1.,) * 6))
        request.manual_gripper = config.get('manual_gripper') is True
        request.payload_mass = float(config['mass'])
        request.payload_com = [float(v) for v in config['com']]
        request.setup_confirmed = config.get('confirmed') is True
        self._call(self._gravity_service, request, token)

    def snapshot(self):
        with self._lock:
            return deepcopy(self._state)

    def _header_time(self, msg, key):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        now, wall = time.monotonic(), time.time()
        converted = source_time(stamp, now, wall)
        previous = self._source_stamps.get(key)
        if previous is not None and stamp <= previous[0]:
            # Preserve the original monotonic receipt time of cached samples.
            return previous[1] if stamp == previous[0] and converted else 0.0
        self._source_stamps[key] = (stamp, converted)
        return converted

    def _positions(self, msg):
        data = dict(zip(msg.name, msg.position))
        if len(msg.name) != len(set(msg.name)) or not all(
                name in data and math.isfinite(data[name]) for name in ARM_JOINTS):
            return
        converted = {name: math.degrees(data[name]) for name in ARM_JOINTS}
        if 'gripper' in data and math.isfinite(data['gripper']):
            converted['gripper'] = data['gripper'] * 1000.0
        with self._lock:
            self._state.update(positions=converted, positions_time=self._header_time(msg, 'positions'))

    def _arm(self, msg):
        for status in msg.status:
            if status.name == 'arm':
                values = {v.key: v.value for v in status.values}
                values.update(level=diagnostic_level(status.level),
                              level_raw=repr(status.level), message=status.message)
                with self._lock:
                    self._state.update(arm=values, arm_time=self._header_time(msg, 'arm'))
                return

    def _motors(self, msg):
        details, motors, times = {}, {}, []
        for status in msg.status:
            if status.name not in ARM_JOINTS:
                continue
            values = {v.key: v.value for v in status.values}
            values.update(level=diagnostic_level(status.level),
                          level_raw=repr(status.level), message=status.message)
            details[status.name] = values
            # Keep enable feedback truthful, even during faults. The controller
            # checks level separately; a fault must not masquerade as disabled.
            motors[status.name] = values.get('enabled', '').lower() == 'true'
            times.append(source_time(values.get('source_timestamp')))
        with self._lock:
            self._state.update(motors=motors, motor_details=details,
                               motors_time=min(times) if len(details) == 6 else 0.0)

    def _gripper(self, msg):
        for status in msg.status:
            if status.name == 'gripper':
                values = {v.key: v.value for v in status.values}
                values.update(level=diagnostic_level(status.level),
                              level_raw=repr(status.level), message=status.message)
                with self._lock:
                    self._state.update(gripper_values=values,
                                       gripper_enabled=values.get('driver_enable_status', '').lower() == 'true',
                                       gripper_time=self._header_time(msg, 'gripper'))
                return

    def _tcp(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        rpy = (math.atan2(2 * (q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y)),
               math.asin(max(-1., min(1., 2*(q.w*q.y - q.z*q.x)))),
               math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
        values = (p.x, p.y, p.z, *(math.degrees(v) for v in rpy))
        if all(math.isfinite(v) for v in values):
            with self._lock:
                self._state.update(tcp=values, tcp_time=self._header_time(msg, 'tcp'))

    def _configuration_error(self, config, *, for_mode=False):
        arm_type = config.get('arm_type')
        if arm_type not in SUPPORTED_ARM_TYPES:
            supported = ' / '.join(SUPPORTED_ARM_TYPES)
            return f'驱动 arm_type 必须为 PiPER 系列（{supported}）'
        expected_arm = getattr(self, 'arm_type', 'auto')
        if expected_arm != 'auto' and arm_type != expected_arm:
            return f'面板指定型号 {expected_arm} 与驱动配置的 {arm_type} 不一致'
        if config.get('can_port') != self.can_channel:
            return f'驱动 CAN 接口必须为 {self.can_channel}'
        if config.get('fast_mode') is not False:
            return '驱动 fast_mode 必须为 false（普通位置控制）'
        if config.get('auto_enable') is not False:
            return '驱动 auto_enable 必须为 false，禁止启动或断线恢复时自动使能'
        if config.get('use_sim_time') is not False:
            return '真机面板不支持 use_sim_time'
        profile = config.get('resolved_fw_version')
        if profile not in ('v188', 'v189'):
            return '驱动需提供已确认的 v188/v189 固件配置；请构建更新后的驱动并使用其固件识别结果'
        if self.firmware != 'auto' and self.firmware != profile:
            return f'面板指定固件 {self.firmware} 与驱动确认的 {profile} 不一致'
        speed = config.get('speed_percent')
        if not for_mode and (type(speed) not in (float, int) or not 0 < speed <= 20):
            return f'运动速度配置为 {speed!r}；关节运动需设为 1–20（建议 10）。模式切换仍可单独检查'
        return ''

    @staticmethod
    def _identity_is_fresh(state):
        age = time.monotonic() - state.get('graph_time', 0.0)
        return state.get('driver_identity_ready') is True and -.05 <= age <= 2.5

    def _read_parameters(self):
        # Same-named drivers share a parameter service. Reading it while they
        # overlap can alternate between unrelated startup configurations.
        with self._lock:
            if not self._identity_is_fresh(self._state):
                return
            generation = getattr(self, '_driver_identity_generation', 0)
        if self._parameter_future is not None:
            if time.monotonic() - self._parameter_started > 2.0:
                expired = self._parameter_future
                self._parameter_future = None
                expired.cancel()
            else:
                return
        if not self._parameters.service_is_ready():
            return
        request = self._GetParameters.Request()
        request.names = list(PARAMETERS)
        future = self._parameters.call_async(request)
        self._parameter_future = future
        self._parameter_started = time.monotonic()

        def done(result):
            with self._lock:
                if self._parameter_future is not result:
                    return
                self._parameter_future = None
                if (generation != getattr(self, '_driver_identity_generation', 0)
                        or not self._identity_is_fresh(self._state)):
                    return
            try:
                values = result.result().values
                config = {}
                for name, value in zip(PARAMETERS, values):
                    config[name] = {1: value.bool_value, 2: value.integer_value,
                                    3: value.double_value, 4: value.string_value}.get(value.type)
                config['error'] = self._configuration_error(config)
                config['mode_error'] = self._configuration_error(config, for_mode=True)
                with self._lock:
                    if (generation == getattr(self, '_driver_identity_generation', 0)
                            and self._identity_is_fresh(self._state)):
                        self._state.update(config=config, config_time=time.monotonic())
            except Exception as exc:
                with self._lock:
                    self._state['readiness_error'] = '驱动参数读取失败：' + str(exc)
        future.add_done_callback(done)

    def _check_graph(self):
        node = self._node
        expected = ('agx_arm_ctrl_single_node', self.namespace or '/')
        own = (node.get_name(), node.get_namespace())
        nodes = [tuple(identity) for identity in node.get_node_names_and_namespaces()]
        driver_count = nodes.count(expected)
        errors, topic_details = [], {}

        def path(identity):
            name, namespace = identity
            return namespace.rstrip('/') + '/' + name

        def owners(endpoints):
            return [dict(name=info.node_name, namespace=info.node_namespace) for info in endpoints]

        def identity(info):
            return (info.node_name, info.node_namespace)

        if driver_count == 0:
            errors.append('未发现目标驱动 ' + path(expected) + '；请先启动一个驱动并等待连接')
        elif driver_count > 1:
            errors.append(f'检测到 {driver_count} 个同名驱动 {path(expected)}；请停止多余驱动，只保留一个')
        for topic in MOTION_TOPICS:
            name = self._name(topic)
            publishers = node.get_publishers_info_by_topic(name)
            issues = []
            foreign = [info for info in publishers if not (topic == 'control/move_j' and identity(info) == own)]
            if foreign:
                sources = '、'.join(dict.fromkeys(path(identity(info)) for info in foreign))
                issues.append(f'其他运动控制器正在发布 {name}：{sources}')
            details = dict(publishers=owners(publishers), publisher_count=len(publishers), issues=issues)
            if topic == 'control/move_j':
                subscribers = node.get_subscriptions_info_by_topic(name)
                details.update(subscribers=owners(subscribers), subscriber_count=len(subscribers))
                if len(subscribers) != 1 or identity(subscribers[0]) != expected:
                    issues.append(f'MOVE J 驱动连接异常：发现 {len(subscribers)} 个订阅端点，需唯一目标驱动')
                own_count = sum(identity(info) == own for info in publishers)
                if own_count > 1:
                    issues.append(f'检测到 {own_count} 个同名控制面板；请只保留一个面板')
                elif own_count == 0:
                    issues.append('本面板的 MOVE J 发布连接尚未发现')
            topic_details[name] = details
            errors.extend(issues)
        for topic in FEEDBACK_TOPICS:
            name = self._name(topic)
            publishers = node.get_publishers_info_by_topic(name)
            issues = []
            if len(publishers) != 1 or identity(publishers[0]) != expected:
                issues.append(f'反馈连接异常：{name} 有 {len(publishers)} 个发布端点，需唯一目标驱动')
            topic_details[name] = dict(publishers=owners(publishers), publisher_count=len(publishers), issues=issues)
            errors.extend(issues)

        gravity_errors = []
        for topic, kind in (('feedback/gravity_status', 'feedback'), ('control/gravity_heartbeat', 'lease')):
            name = self._name(topic)
            publishers = node.get_publishers_info_by_topic(name)
            expected_owner = expected if kind == 'feedback' else own
            if len(publishers) != 1 or identity(publishers[0]) != expected_owner:
                gravity_errors.append('重力控制通道未就绪或来源不唯一；请重启更新后的驱动')
            if kind == 'lease':
                subscribers = node.get_subscriptions_info_by_topic(name)
                if len(subscribers) != 1 or identity(subscribers[0]) != expected:
                    gravity_errors.append('重力心跳未连接唯一目标驱动')

        parameter_name = self._name('agx_arm_ctrl_single_node/get_parameters')
        servers = {self._name(name): [] for name in SERVICES}
        servers[parameter_name] = []
        gravity_service_name = self._name('gravity_enable')
        servers[gravity_service_name] = []
        # The by-node API is keyed by name+namespace, so repeated node names
        # cannot identify individual service endpoints. Query each key once;
        # driver_count independently rejects duplicate same-named processes.
        for node_name, namespace in dict.fromkeys(nodes):
            for service, _types in node.get_service_names_and_types_by_node(node_name, namespace):
                if service in servers:
                    servers[service].append((node_name, namespace))
        service_details = {}
        for service, service_owners in servers.items():
            issues = []
            if service_owners != [expected]:
                issues.append(f'服务连接异常：{service} 有 {len(service_owners)} 个可见来源，需唯一目标驱动')
            service_details[service] = dict(
                owners=[dict(name=name, namespace=namespace) for name, namespace in service_owners],
                count=len(service_owners), issues=issues)
            if service == gravity_service_name:
                gravity_errors.extend(issues)
            else:
                errors.extend(issues)
        identity_ready = driver_count == 1 and servers[parameter_name] == [expected]
        errors = list(dict.fromkeys(errors))
        details = dict(expected_driver=path(expected), driver_count=driver_count,
                       nodes=[dict(name=name, namespace=namespace, count=nodes.count((name, namespace)))
                              for name, namespace in dict.fromkeys(nodes)],
                       topics=topic_details, services=service_details, issues=errors)
        cancelled = None
        with self._lock:
            error = errors[0] if errors else ''
            self._state.update(graph_error=error, graph_details=details,
                               driver_identity_ready=identity_ready, graph_time=time.monotonic(),
                               gravity_graph_error='；'.join(dict.fromkeys(gravity_errors)))
            if not identity_ready:
                self._driver_identity_generation = getattr(self, '_driver_identity_generation', 0) + 1
                cancelled = getattr(self, '_parameter_future', None)
                self._parameter_future = None
                self._state.update(config={}, config_time=0.0)
            readiness = error or self._state['config'].get('error', '等待驱动参数')
            if not readiness and self._state['motor_details'] and not self._state['motors_time']:
                readiness = '电机源时间戳缺失/过期：请构建并重启更新后的 agx_arm_ctrl 驱动'
            self._state['readiness_error'] = readiness
        if cancelled is not None:
            cancelled.cancel()

    def _run(self):
        last_poll = 0.0
        while not self._closing.is_set() and self._context.ok():
            try:
                self._executor.spin_once(timeout_sec=0.02)
                if time.monotonic() - last_poll >= 1.0:
                    last_poll = time.monotonic()
                    self._check_graph()
                    self._read_parameters()
            except Exception as exc:
                with self._lock:
                    self._state.update(graph_error='ROS 处理异常：' + str(exc), graph_time=0.0)
                self._closing.wait(0.1)

    def _require_config(self, *, for_mode=False):
        snapshot = self.snapshot()
        if not self._identity_is_fresh(snapshot):
            raise RuntimeError(snapshot.get('graph_error') or '驱动身份尚未唯一确认或连接检查已过期')
        if snapshot.get('graph_error') != '':
            raise RuntimeError(snapshot.get('graph_error') or '控制连接检查尚未完成')
        if time.monotonic() - snapshot['config_time'] > 5.0 or not snapshot['config']:
            raise RuntimeError('驱动配置尚未确认或已过期')
        error_key = 'mode_error' if for_mode else 'error'
        if not isinstance(snapshot['config'].get(error_key), str):
            raise RuntimeError('驱动配置检查尚未完成')
        if snapshot['config'][error_key]:
            raise RuntimeError(snapshot['config'][error_key])
        return snapshot

    def publish(self, positions):
        snapshot = self._require_config()
        arm_type = (snapshot['config'].get('arm_type', DEFAULT_ARM_TYPE)
                    if isinstance(snapshot, dict) and isinstance(snapshot.get('config'), dict)
                    else DEFAULT_ARM_TYPE)
        data = validate_positions(positions, arm_type=arm_type)
        msg = self._JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        # A return-to-zero trajectory carries all seven targets in one message.
        # Two immediate publications can replace one another in the depth-1 queue.
        msg.name = [name for name in (*ARM_JOINTS, 'gripper') if name in data]
        msg.position = [data[name] / 1000.0 if name == 'gripper' else math.radians(data[name])
                        for name in msg.name]
        msg.effort = [1.0 if name == 'gripper' else 0.0 for name in msg.name] if 'gripper' in data else []
        self._publisher.publish(msg)

    def _call(self, client, request, token, require_config=True):
        try:
            if self._closing.is_set():
                raise RuntimeError('连接已关闭')
            if require_config:
                self._require_config()
            if not client.service_is_ready():
                raise RuntimeError('服务未就绪：' + client.srv_name)
            future = client.call_async(request)
            def done(result):
                try:
                    reply = result.result()
                    ok = bool(getattr(reply, 'success', True))
                    detail = getattr(reply, 'message', '服务已返回；需以新反馈确认实际状态')
                    self.events.put(('result', token, ok, detail))
                except Exception as exc:
                    self.events.put(('result', token, False, str(exc)))
            future.add_done_callback(done)
        except Exception as exc:
            self.events.put(('result', token, False, str(exc)))

    def set_gate(self, enabled, token):
        request = self._SetBool.Request()
        request.data = bool(enabled)
        self._call(self._gate, request, token, require_config=bool(enabled))

    def set_enabled(self, enabled, token):
        request = self._SetBool.Request()
        request.data = bool(enabled)
        self._call(self._enable, request, token, require_config=bool(enabled))

    def stop(self, token):
        self._call(self._stop, self._Empty.Request(), token, require_config=False)

    def switch_mode(self, mode, token):
        self._start_mode(mode, token)

    def end_teaching(self, token):
        self._start_mode(1, token, end_teaching=True)

    def release_gripper(self, token):
        self._start_mode(1, token, gripper_action='release')

    def calibrate_gripper(self, token):
        self._start_mode(1, token, gripper_action='calibrate')

    def cancel_mode(self):
        """Stop subsequent transition steps; an already sent CAN frame cannot be recalled."""
        with self._lock:
            job = self._mode_process
            if job is not None:
                job['cancel'].set()
                process = job['process']
                if process is not None and process.poll() is None:
                    process.terminate()

    def _start_mode(self, mode, token, *, end_teaching=False, gripper_action=None):
        operation = '夹爪设置' if gripper_action else '模式切换'
        try:
            state = self._require_config(for_mode=True)
            if type(mode) is not int or mode not in (0, 1):
                raise ValueError('仅允许切换 CAN(1) / Standby(0)')
            if gripper_action not in (None, 'release', 'calibrate') or (gripper_action and end_teaching):
                raise ValueError('夹爪设置与模式切换必须分别操作')
            if gripper_action:
                issue = gripper_setup_error(state, time.monotonic(), calibrate=gripper_action == 'calibrate')
                if issue:
                    raise RuntimeError(issue)
            profile = state['config']['resolved_fw_version']
            resolved_arm_type = state['config']['arm_type']
            with self._lock:
                if self._closing.is_set():
                    raise RuntimeError('连接已关闭')
                if self._mode_process is not None:
                    raise RuntimeError('另一项设备操作仍在进行')
                job = dict(cancel=threading.Event(), process=None)
                self._mode_process = job
        except Exception as exc:
            self.events.put(('result', token, False, str(exc)))
            return

        def worker():
            try:
                command = [self.sdk_python, str(Path(__file__).resolve())]
                if gripper_action:
                    command.extend(['--gripper-action', gripper_action])
                    if gripper_action == 'calibrate':
                        command.append('--confirmed-closed')
                else:
                    command.extend(['--sdk-mode', str(mode)])
                command.extend(['--can-channel', self.can_channel, '--firmware', profile,
                                '--arm-type', resolved_arm_type])
                if end_teaching:
                    command.append('--end-teaching')
                with self._lock:
                    current = self._require_config(for_mode=True)
                    if current['config']['resolved_fw_version'] != profile:
                        raise RuntimeError('驱动固件配置发生变化，请重新检查后再操作')
                    if gripper_action:
                        issue = gripper_setup_error(current, time.monotonic(), calibrate=gripper_action == 'calibrate')
                        if issue:
                            raise RuntimeError(issue)
                    if job['cancel'].is_set() or self._closing.is_set():
                        raise RuntimeError(operation + '已取消')
                    process = subprocess.Popen(command, stdout=subprocess.PIPE,
                                               stderr=subprocess.PIPE, text=True)
                    job['process'] = process
                try:
                    stdout, stderr = process.communicate(timeout=14)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.communicate()
                    raise RuntimeError(operation + '超时；已取消后续步骤，请核对实时反馈')
                if job['cancel'].is_set():
                    raise RuntimeError(operation + '已取消；已发送的步骤请以实时反馈为准')
                ok = process.returncode == 0
                detail = (stdout if ok else stderr).strip()[-1200:]
                self.events.put(('result', token, ok, detail or f'模式程序返回 {process.returncode}'))
            except Exception as exc:
                self.events.put(('result', token, False, str(exc)))
            finally:
                with self._lock:
                    if self._mode_process is job:
                        self._mode_process = None
        try:
            threading.Thread(target=worker, name='piperx-mode', daemon=True).start()
        except Exception as exc:
            with self._lock:
                if self._mode_process is job:
                    self._mode_process = None
            self.events.put(('result', token, False, str(exc)))

    def poll(self, now):
        pass

    def close(self):
        """Only release local resources; controller explicitly handles hold/gate first."""
        self._closing.set()
        self.cancel_mode()
        self._thread.join(timeout=2.0)
        self._executor.shutdown(timeout_sec=1.0)
        self._node.destroy_node()
        if self._context.ok():
            self._context.shutdown()


class DemoTransport:
    """Explicitly fake feedback: cannot import ROS, instantiate an SDK, or open CAN."""

    def __init__(self, arm_type=DEFAULT_ARM_TYPE, can_port='can_piper'):
        arm_type = normalize_arm_type(arm_type)
        self.events = queue.Queue()
        self._state = empty_snapshot()
        self._state.update(demo=True, positions=dict(zip(ARM_JOINTS + ('gripper',),
                           (0., 30., -45., 0., 15., 0., 50.))),
                           arm=dict(ctrl_mode='1', arm_status='0', err_status='0',
                                    mode_feedback='1', teach_status='0', motion_status='0'),
                           config=dict(arm_type=arm_type, can_port=can_port, fast_mode=False, auto_enable=False,
                                       speed_percent=10, fw_version='v189', effector_type='agx_gripper',
                                       resolved_fw_version='v189', resolved_firmware_version='DEMO',
                                       firmware_source='demo',
                                       use_sim_time=False, error='', mode_error=''), graph_error='', readiness_error='',
                           driver_identity_ready=True,
                           gripper_enabled=False)
        self._target = dict(self._state['positions'])
        self._enabled, self._gate, self._closed = False, False, False
        self._gripper_homed = True
        self._state['gravity'] = dict(state='IDLE', detail='未开启重力补偿', available=True, error='', session_id='')
        self._state['gravity_graph_error'] = ''
        self._gravity_lease_time = 0.
        self._last_poll = time.monotonic()
        self.poll(self._last_poll)

    def snapshot(self):
        return deepcopy(self._state)

    def _reply(self, token, ok=True, detail='演示操作已完成（未连接真机）'):
        self.events.put(('result', token, ok, detail))

    def poll(self, now):
        if self._closed:
            return
        dt = max(0.0, min(0.1, now - self._last_poll))
        self._last_poll = now
        if self._state.get('gravity', {}).get('state') == 'ACTIVE' and now - self._gravity_lease_time > .35:
            self._state['gravity'].update(state='FAULT', detail='界面心跳中断，已退出重力模式')
            self._state['arm']['mode_feedback'] = '1'
        self._state['gravity_time'] = now
        if self._enabled:
            for name, target in self._target.items():
                current = self._state['positions'][name]
                step = (10. if name == 'gripper' else 5.) * dt
                self._state['positions'][name] = current + max(-step, min(step, target-current))
        for name in ('positions_time', 'arm_time', 'motors_time', 'gripper_time',
                     'tcp_time', 'config_time', 'graph_time'):
            self._state[name] = now
        self._state['motors'] = dict.fromkeys(ARM_JOINTS, self._enabled)
        self._state['motor_details'] = {name: dict(enabled=str(self._enabled).lower(), level=0,
                                                 source_timestamp=str(time.time()), motor_temp_deg='28',
                                                 driver_temp_deg='30', bus_voltage_v='24')
                                        for name in ARM_JOINTS}
        self._state['gripper_values'] = dict(driver_enable_status=str(self._state['gripper_enabled']).lower(),
                                              homing_status=str(self._gripper_homed).lower(), mode='width', level=0)
        self._state['tcp'] = (0.15, 0., 0.25, 0., 90., 0.)

    def publish(self, positions):
        positions = validate_positions(positions, arm_type=self._state['config']['arm_type'])
        if self._closed or not self._gate or not self._enabled or self._state['arm']['ctrl_mode'] != '1':
            raise RuntimeError('演示：尚未使能或打开控制门控')
        self._target.update(positions)
        if 'gripper' in positions:
            self._state['gripper_enabled'] = True

    def set_gate(self, enabled, token):
        if not enabled and self._state['gravity']['state'] == 'ACTIVE':
            self._state['gravity'].update(state='IDLE', detail='已退出重力补偿，保持使能')
            self._state['arm']['mode_feedback'] = '1'
        self._gate = bool(enabled)
        self._reply(token)

    def set_enabled(self, enabled, token):
        self._enabled = bool(enabled)
        self._target = dict(self._state['positions'])
        self._reply(token)

    def stop(self, token):
        self._state['gravity'].update(state='IDLE', detail='已退出重力补偿，保持使能')
        self._state['arm']['mode_feedback'] = '1'
        self._target = dict(self._state['positions'])
        self._reply(token)

    def gravity_heartbeat(self, token):
        self._gravity_lease_time = time.monotonic()
        self._state['gravity']['lease_id'] = token

    def start_gravity(self, config, token):
        self._gate = False
        manual = config.get('manual_gripper') is True
        if manual:
            self._state['gripper_enabled'] = False
        self._state['gravity'].update(state='ACTIVE', detail='重力补偿已开启（离线演示）', session_id=token, manual_gripper=manual)
        self._state['arm']['mode_feedback'] = '6'
        self._reply(token)

    def switch_mode(self, mode, token):
        if mode not in (0, 1):
            self._reply(token, False, '仅支持 CAN / Standby')
            return
        self._state['arm']['ctrl_mode'] = str(mode)
        self._state['arm']['mode_feedback'] = '1'
        self._reply(token)

    def end_teaching(self, token):
        arm = self._state['arm']
        if arm['ctrl_mode'] != '2' or arm['teach_status'] != '1':
            self._reply(token, False, '演示：当前并非正在示教记录')
            return
        arm.update(ctrl_mode='1', teach_status='2', arm_status='0', mode_feedback='1')
        self._reply(token)

    def cancel_mode(self):
        pass  # Demo transitions complete synchronously.

    def release_gripper(self, token):
        self._state['gripper_enabled'] = False
        self._reply(token)

    def calibrate_gripper(self, token):
        if self._state['gripper_enabled']:
            self._reply(token, False, '演示：标定前必须先释放夹爪')
            return
        self._gripper_homed = True
        self._state['positions']['gripper'] = self._target['gripper'] = 0.
        self._reply(token)

    def close(self):
        self._closed = True


class ModeFeedbackBuffer:
    """Capture each complete 0x2A1 frame without reading the SDK's mutable cache."""

    def __init__(self):
        self._lock = threading.Lock()
        self._latest = None

    def receive(self, frame):
        if (frame.arbitration_id != 0x2A1
                or any(getattr(frame, flag, False) for flag in
                       ('is_extended_id', 'is_error_frame', 'is_remote_frame'))):
            return
        data = bytes(frame.data)
        if len(data) != 8:
            return
        sample = SimpleNamespace(timestamp=frame.timestamp, msg=SimpleNamespace(
            ctrl_mode=data[0], arm_status=data[1], mode_feedback=data[2],
            teach_status=data[3], err_code=int.from_bytes(data[6:8], 'big')))
        with self._lock:
            self._latest = sample

    def snapshot(self):
        with self._lock:
            return deepcopy(self._latest)


def transition_mode(arm, mode, firmware, *, end_teaching=False,
                    send_end_teaching=None, clock=time.monotonic,
                    wall_clock=time.time, sleep=time.sleep, timeout=2.5,
                    read_status=None):
    """Confirmed mode packets only; injectable clocks/arm keep tests offline.

    The ROS controller has already closed its gate and validated identity,
    exclusive ownership, joint and motor feedback. Recheck CAN state before
    every step, never recover teaching by resetting or commanding a pose.
    """
    if type(mode) is not int or mode not in (0, 1):
        raise ValueError('仅支持模式 0/1')
    if firmware not in ('v189', 'v188'):
        raise ValueError('本面板仅支持已确认的 v188/v189 固件配置')
    if end_teaching and (mode != 1 or send_end_teaching is None):
        raise ValueError('结束示教必须使用独立确认的结束记录并切换 CAN 操作')
    read_status = read_status or arm.get_arm_status

    def read():
        item = read_status()
        if item is None or item.msg is None:
            return None
        try:
            stamp = float(item.timestamp)
            if not math.isfinite(stamp) or stamp <= 0 or not -.05 <= wall_clock() - stamp <= 1.:
                return None
            msg = item.msg
            return dict(stamp=stamp, ctrl=int(msg.ctrl_mode), status=int(msg.arm_status),
                        teach=int(msg.teach_status), motion=int(msg.mode_feedback),
                        error=int(msg.err_code))
        except (ValueError, TypeError, AttributeError):
            return None

    def healthy(value, *, recording=False, teaching_mit=False):
        recording_now = recording and value['ctrl'] == 2 and value['teach'] == 1
        if value['error'] or (value['status'] != 0 and not (recording_now and value['status'] == 11)):
            raise RuntimeError('CAN 反馈出现故障或轨迹执行状态，已中止模式切换')
        allowed = (0, 1, 2, 3, 5, 6) if teaching_mit else (0, 1, 2, 3, 5)
        if value['motion'] not in allowed:
            raise RuntimeError('当前运动方式不可接管，请先按原流程退出 MIT 或未知模式')
        if value['ctrl'] not in (0, 1, 2):
            raise RuntimeError('控制来源已改变，已中止模式切换')
        if value['teach'] not in ((0, 1, 2) if recording else (0, 2)):
            raise RuntimeError('正在示教记录或播放，请先退出原流程；记录请使用“结束示教记录并切换 CAN”')

    def wait_for(predicate, *, after=0., recording=False, teaching_mit=False,
                 allowed_controls=(0, 1, 2), detail='模式'):
        deadline = clock() + timeout
        while clock() < deadline:
            value = read()
            if value is not None and value['stamp'] > after:
                healthy(value, recording=recording, teaching_mit=teaching_mit)
                if value['ctrl'] not in allowed_controls:
                    raise RuntimeError('切换期间控制来源改变，已中止后续步骤')
                if predicate(value):
                    return value
            sleep(.03)
        raise RuntimeError(f'未收到新鲜的{detail}反馈确认，已停止后续切换；请核对实际状态')

    initial = wait_for(lambda _v: True, recording=end_teaching, teaching_mit=True,
                       detail='CAN 状态')
    recovering = initial['ctrl'] == 2
    healthy(initial, recording=end_teaching, teaching_mit=recovering)
    if end_teaching:
        if initial['ctrl'] != 2 or initial['teach'] != 1 or initial['status'] not in (0, 11):
            raise RuntimeError('当前不是正在记录的拖动示教，未发送结束记录指令')
        after = max(initial['stamp'], wall_clock())
        send_end_teaching()
        initial = wait_for(lambda v: v['teach'] == 2 and v['status'] == 0 and v['ctrl'] in (0, 2),
                           after=after, recording=True, teaching_mit=True,
                           allowed_controls=(0, 2), detail='示教记录已结束')
    elif initial['ctrl'] == 2 and initial['teach'] != 2:
        raise RuntimeError('示教尚未结束；请使用“结束示教记录并切换 CAN”或先退出原流程')
    if initial['ctrl'] == mode:
        return '已收到当前模式反馈，无需重复切换'

    steps = [0, 1] if initial['ctrl'] == 2 and mode == 1 else [mode]
    previous = initial
    for target in steps:
        # Re-read immediately before the next write. A new fault, ownership
        # change, or restarted teaching must prevent the next packet.
        current = read()
        if current is None or current['stamp'] < previous['stamp']:
            raise RuntimeError('切换前反馈失效，已取消后续步骤')
        healthy(current, teaching_mit=recovering)
        if current['ctrl'] != previous['ctrl'] or current['teach'] != previous['teach']:
            raise RuntimeError('切换前控制来源或示教状态改变，已取消后续步骤')
        after = max(current['stamp'], wall_clock())
        arm._msg_mode.ctrl_mode = target
        arm._msg_mode.move_mode = 1
        arm._msg_mode.move_spd_rate_ctrl = 10
        arm._msg_mode.mit_mode = 0
        arm._set_mode()
        previous = wait_for(lambda v: v['ctrl'] == target, after=after,
                            teaching_mit=recovering, allowed_controls=(current['ctrl'], target),
                            detail='待机' if target == 0 else 'CAN 控制')
    return 'CAN 新反馈已确认控制来源：' + ('CAN 控制；位置控制就绪情况请看关节页' if mode else 'Standby')


def _sdk_arm_model(arm_model_enum, arm_type):
    key = normalize_arm_type(arm_type)
    attr = {
        'piper': 'PIPER',
        'piper_h': 'PIPER_H',
        'piper_l': 'PIPER_L',
        'piper_x': 'PIPER_X',
    }[key]
    return getattr(arm_model_enum, attr)


def sdk_switch_mode(mode, channel, firmware, *, end_teaching=False, arm_type=DEFAULT_ARM_TYPE):
    """Explicit subprocess entry; connect alone never enables or moves the arm."""
    if type(mode) is not int or mode not in (0, 1):
        raise ValueError('仅支持模式 0/1')
    if firmware not in ('v189', 'v188'):
        raise ValueError('本面板仅支持已确认的 v188/v189 固件配置')
    arm_type = normalize_arm_type(arm_type)
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config
    from pyAgxArm.protocols.can_protocol.msgs.piper.default.transmit import ArmMsgMotionCtrl
    arm = AgxArmFactory.create_arm(create_agx_arm_config(
        robot=_sdk_arm_model(ArmModel, arm_type), firmeware_version=firmware,
        interface='socketcan', channel=channel))
    try:
        feedback = ModeFeedbackBuffer()
        arm.get_context().register_parser_packet_fun(feedback.receive)
        arm.connect()
        return transition_mode(arm, mode, firmware, end_teaching=end_teaching,
                               read_status=feedback.snapshot,
                               send_end_teaching=lambda: arm._send_msg(ArmMsgMotionCtrl(grag_teach_ctrl=2)))
    finally:
        arm.disconnect()


FAULTS = ('voltage_too_low', 'motor_overheating', 'driver_overcurrent',
          'driver_overheating', 'sensor_status', 'driver_error_status')


class GripperFeedbackBuffer:
    """Whole-frame snapshots, retaining original CAN receive timestamps."""
    def __init__(self):
        self._lock = threading.Lock()
        self._status = self._ack = None

    def receive(self, frame):
        if frame.arbitration_id not in (0x2A8, 0x476) or any(
                getattr(frame, key, False) for key in ('is_extended_id', 'is_error_frame', 'is_remote_frame')):
            return
        data = bytes(frame.data)
        if len(data) != 8:
            return
        with self._lock:
            if frame.arbitration_id == 0x476:
                self._ack = SimpleNamespace(timestamp=frame.timestamp,
                                            instruction=data[0], success=data[1])
            else:
                flags = {key: bool(data[6] & (1 << bit)) for bit, key in enumerate(FAULTS)}
                flags.update(driver_enable_status=bool(data[6] & 64), homing_status=bool(data[6] & 128))
                self._status = SimpleNamespace(timestamp=frame.timestamp, msg=SimpleNamespace(
                    value=int.from_bytes(data[:4], 'big', signed=True) * 1e-6,
                    mode={0: 'width', 1: 'angle'}.get(data[7], 'unknown'),
                    foc_status=SimpleNamespace(**flags)))

    def status(self):
        with self._lock:
            return deepcopy(self._status)

    def ack(self):
        with self._lock:
            return deepcopy(self._ack)


def setup_gripper(action, *, read_arm, read_gripper, read_ack, send_release, send_zero,
                  confirmed_closed=False, clock=time.monotonic, wall_clock=time.time,
                  sleep=time.sleep, timeout=3.):
    """One explicit 0x159 command, followed by fresh confirmation, never arm motion.

    Calibration defines the CURRENT physical position as zero. The UI must get
    a separate confirmation that the disabled gripper was manually closed and
    hands removed. A numerical pre-calibration width cannot prove that position.
    """
    if action not in ('release', 'calibrate'):
        raise ValueError('未知夹爪设置操作')
    if action == 'calibrate' and confirmed_closed is not True:
        raise ValueError('必须明确确认：夹爪已人工完全合拢至机械零位并移开手指')

    def fresh(sample, after=0.):
        if sample is None:
            return False
        stamp = sample.timestamp
        return (isinstance(stamp, (float, int)) and math.isfinite(stamp) and stamp > after
                and -.05 <= wall_clock() - stamp <= 1.)

    def current():
        arm, grip = read_arm(), read_gripper()
        if not fresh(arm) or not fresh(grip):
            return None
        a, g = arm.msg, grip.msg
        if int(a.ctrl_mode) not in (0, 1) or int(a.arm_status) != 0 or int(a.err_code) != 0:
            raise RuntimeError('机械臂状态或控制来源不允许设置夹爪零位')
        if int(a.mode_feedback) not in (0, 1, 2, 3, 5):
            raise RuntimeError('请先返回普通位置控制，再设置夹爪零位')
        if g.mode != 'width' or not math.isfinite(g.value):
            raise RuntimeError('夹爪宽度模式或位置反馈无效')
        if any(getattr(g.foc_status, key, True) for key in FAULTS):
            raise RuntimeError('夹爪报告故障，已停止零位设置')
        if type(g.foc_status.driver_enable_status) is not bool or type(g.foc_status.homing_status) is not bool:
            raise RuntimeError('夹爪使能或零位反馈未知')
        return grip

    deadline = clock() + timeout
    initial = None
    while clock() < deadline:
        initial = current()
        if initial is not None:
            break
        sleep(.03)
    if initial is None:
        raise RuntimeError('未收到新鲜的夹爪及机械臂状态，未发送设置指令')
    if action == 'calibrate' and initial.msg.foc_status.driver_enable_status:
        raise RuntimeError('夹爪仍处于使能状态；请先释放夹爪，再人工合拢并确认零位')
    if action == 'release' and not initial.msg.foc_status.driver_enable_status:
        return '新反馈确认夹爪驱动已释放；六轴状态未改变'
    after = max(initial.timestamp, wall_clock())
    if action == 'release':
        send_release()
    else:
        send_zero()
    deadline = clock() + timeout
    while clock() < deadline:
        grip = current()
        if grip is not None and fresh(grip, after):
            flags = grip.msg.foc_status
            if action == 'release' and not flags.driver_enable_status:
                return '新反馈确认夹爪驱动已释放；请人工合拢到机械零位'
            if action == 'calibrate':
                if flags.driver_enable_status:
                    raise RuntimeError('零位设置期间夹爪被重新使能，请核对实际状态')
                ack = read_ack()
                if (fresh(ack, after) and ack.instruction == 0x75 and ack.success == 1
                        and flags.homing_status and abs(grip.msg.value) <= .0005):
                    return '零位应答及新反馈已确认；夹爪保持释放，需单独激活后才能操作'
        sleep(.03)
    raise RuntimeError('夹爪设置指令已发送，但新反馈未确认；未执行自动重试或激活，请核对实际状态')


def sdk_setup_gripper(action, channel, firmware, *, confirmed_closed=False, arm_type=DEFAULT_ARM_TYPE):
    """User-confirmed gripper-only release or set-zero; never enable or move."""
    if action not in ('release', 'calibrate') or firmware not in ('v188', 'v189'):
        raise ValueError('夹爪设置需要明确操作及已确认的 v188/v189 固件')
    if action == 'calibrate' and confirmed_closed is not True:
        raise ValueError('标定前必须明确确认人工合拢并移开手指')
    arm_type = normalize_arm_type(arm_type)
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config
    from pyAgxArm.protocols.can_protocol.msgs.effector.agx_gripper.default import ArmMsgGripperCtrl
    arm = AgxArmFactory.create_arm(create_agx_arm_config(
        robot=_sdk_arm_model(ArmModel, arm_type), firmeware_version=firmware,
        interface='socketcan', channel=channel))
    try:
        arm_feedback, gripper_feedback = ModeFeedbackBuffer(), GripperFeedbackBuffer()
        arm.get_context().register_parser_packet_fun(arm_feedback.receive)
        arm.get_context().register_parser_packet_fun(gripper_feedback.receive)
        effector = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
        arm.connect()
        return setup_gripper(
            action, read_arm=arm_feedback.snapshot, read_gripper=gripper_feedback.status,
            read_ack=gripper_feedback.ack, confirmed_closed=confirmed_closed,
            send_release=lambda: effector._send_msg(ArmMsgGripperCtrl(status_code=0)),
            send_zero=lambda: effector._send_msg(ArmMsgGripperCtrl(status_code=0, set_zero=0xAE)))
    finally:
        arm.disconnect()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='PiPER-X 显式模式切换子进程；GUI 使用者无需直接运行')
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--sdk-mode', type=int, choices=(0, 1))
    action.add_argument('--gripper-action', choices=('release', 'calibrate'))
    parser.add_argument('--confirmed-closed', action='store_true', help='已人工确认夹爪合拢至机械零位且移开手指')
    parser.add_argument('--end-teaching', action='store_true', help='显式结束当前示教记录后返回 CAN')
    parser.add_argument('--can-channel', default='can_piper')
    parser.add_argument('--firmware', default='v189')
    parser.add_argument('--arm-type', default=DEFAULT_ARM_TYPE, choices=SUPPORTED_ARM_TYPES)
    args = parser.parse_args()
    try:
        if args.gripper_action:
            if args.end_teaching:
                raise ValueError('夹爪设置不能同时退出示教')
            print(sdk_setup_gripper(args.gripper_action, args.can_channel, args.firmware,
                                    confirmed_closed=args.confirmed_closed, arm_type=args.arm_type))
        else:
            print(sdk_switch_mode(args.sdk_mode, args.can_channel, args.firmware,
                                  end_teaching=args.end_teaching, arm_type=args.arm_type))
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
