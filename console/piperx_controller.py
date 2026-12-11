"""ROS/UI-independent manual-control state machine. No hardware work at import.

All motion comes from the worker, never from GUI callbacks. Software monitoring
is best-effort; the driver and robot must provide their own failure handling.
"""
from __future__ import annotations

import copy
import math
import queue
import threading
import time
import uuid

from piper_models import (
    ARM_JOINTS, DEFAULT_ARM_TYPE, JOINTS, LIMITS, SUPPORTED_ARM_TYPES, limits_for_arm,
)
PERIOD = 0.02
ARM_FEEDBACK_TOLERANCE_DEG = .2
JOINT_ZERO_STOP_REST_TOLERANCE_DEG = 5.0
GRIPPER_LOWER_REST_TOLERANCE_MM = 5.0
DEFAULT_JOINT_RATE_DEG_S = 15.0
DEFAULT_GRIPPER_RATE_MM_S = 20.0
MAX_JOINT_RATE_DEG_S = 25.0
MAX_GRIPPER_RATE_MM_S = 40.0
GUI_TIMEOUT = 0.35
POSITION_TIMEOUT = 0.5
STATUS_TIMEOUT = 1.0
SERVICE_TIMEOUT = 3.0

DIAGNOSTIC_LABELS = {0: '正常', 1: '警告', 2: '故障', 3: '反馈过期'}
FAULT_LABELS = {
    'undervoltage': '电压过低', 'voltage_too_low': '电压过低',
    'overheating': '电机过温', 'motor_overtemp': '电机过温',
    'motor_overheating': '电机过温',
    'overcurrent': '驱动过流', 'driver_overcurrent': '驱动过流',
    'driver_overheating': '驱动过温', 'driver_overtemp': '驱动过温',
    'collision_tripped': '碰撞保护触发', 'stall_tripped': '堵转保护触发',
    'sensor_error': '传感器故障', 'sensor_status': '传感器故障',
    'driver_error': '驱动故障', 'driver_error_status': '驱动故障',
}


def diagnostic_level(value):
    """Normalize ROS octet levels, accepting only the four defined values.

    Jazzy represents DiagnosticStatus.level and its constants as one-byte bytes,
    including after CDR serialization. Converting their string representation
    to int misclassifies b'\\x00' (OK). Keep unknown/malformed values invalid.
    """
    if isinstance(value, (bytes, bytearray, memoryview)):
        if len(value) != 1:
            return -1
        value = bytes(value)[0]
    return value if type(value) is int and value in DIAGNOSTIC_LABELS else -1


def diagnostic_issue(values, label):
    """Human-readable blocking reason; an empty string means diagnostic OK."""
    faults = list(dict.fromkeys(text for key, text in FAULT_LABELS.items()
                               if _true(values.get(key))))
    if faults:
        return f'{label}：' + '、'.join(faults)
    level = diagnostic_level(values.get('level'))
    if level == 0:
        return ''
    if level < 0:
        raw = values.get('level_raw', repr(values.get('level')))
        return f'{label}：诊断等级未知（{raw}），等待有效反馈'
    detail = str(values.get('message', '')).strip().replace('\n', ' ')[:160]
    detail = {
        'low-speed feedback unavailable': '尚未收到电机状态',
        'low-speed feedback timestamp invalid or expired': '电机状态时间戳无效或过期',
    }.get(detail, detail)
    if detail in ('enabled', 'disabled'):
        detail = ''
    return f'{label}：诊断{DIAGNOSTIC_LABELS[level]}（等级 {level}）' + (f' · {detail}' if detail else '')


def _integer(value):
    try:
        return int(str(value), 0)
    except (ValueError, TypeError):
        return -1


def _true(value):
    return value is True or str(value).lower() == 'true'


def _fresh(s, key, now, timeout):
    stamp = s.get(key, 0.)
    # ROS callbacks may update the snapshot a few milliseconds after tick(now)
    # sampled its clock. Large future timestamps remain invalid.
    return isinstance(stamp, (int, float)) and math.isfinite(stamp) and -.05 <= now - stamp <= timeout


def _connection_error(s, now):
    if not _fresh(s, 'graph_time', now, 2.5):
        return '控制连接检查超时'
    if 'graph_error' not in s or s.get('graph_error'):
        return str(s.get('graph_error') or '控制连接尚未确认')
    return ''


def _configuration_error(s, now, *, mode_action=False):
    config = s.get('config', {})
    if not _fresh(s, 'config_time', now, 10.):
        return '驱动配置未确认或已超时'
    error_key = 'mode_error' if mode_action else 'error'
    if mode_action and not isinstance(config.get(error_key), str):
        return '模式切换配置尚未确认'
    if config.get(error_key):
        return str(config[error_key])
    if config.get('arm_type') not in SUPPORTED_ARM_TYPES or config.get('fast_mode') is not False:
        supported = ' / '.join(SUPPORTED_ARM_TYPES)
        return f'驱动必须配置为 PiPER 系列（{supported}）且 fast_mode=false'
    if config.get('auto_enable') is not False:
        return '驱动必须配置 auto_enable=false，防止通信恢复后自动使能'
    if config.get('use_sim_time', False):
        return '真机控制不允许 use_sim_time=true'
    if mode_action and config.get('resolved_fw_version') not in ('v188', 'v189'):
        return '模式切换需要已确认的 v188/v189 固件配置'
    return ''


def _arm_type_from_snapshot(s):
    arm_type = s.get('config', {}).get('arm_type')
    return arm_type if arm_type in SUPPORTED_ARM_TYPES else DEFAULT_ARM_TYPE


def _arm_limits(s):
    return limits_for_arm(_arm_type_from_snapshot(s))


def _position_error(positions, joint, *, check_range=True, gravity=False, limits=None):
    value = positions.get(joint)
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return f'{joint} 位置缺失或无效'
    lo, hi = (limits or LIMITS)[joint]
    tolerance = .1 if joint == 'gripper' else ARM_FEEDBACK_TOLERANCE_DEG
    if joint == 'joint2':
        minimum = lo - (1. if gravity else JOINT_ZERO_STOP_REST_TOLERANCE_DEG)
    elif joint == 'gripper':
        minimum = lo - GRIPPER_LOWER_REST_TOLERANCE_MM
    else:
        minimum = lo - tolerance
    if joint == 'joint3':
        maximum = hi + (1. if gravity else JOINT_ZERO_STOP_REST_TOLERANCE_DEG)
    elif joint == 'gripper':
        maximum = hi + .5
    else:
        maximum = hi + tolerance
    if check_range and not minimum <= value <= maximum:
        if gravity:
            return f'J{joint[-1]} 实测 {value:+.3f}° 超出补偿反馈范围 [{minimum:g}°, {maximum:g}°]'
        axis = 'J' + joint.removeprefix('joint')
        return (f'{axis} 实测 {value:+.1f}° 超出软件限位，目标范围 [{lo:g}°, {hi:g}°]；'
                '请先在原示教流程回到范围内，再开始关节控制')
    return ''


def _arm_targets_from_feedback(positions, limits=None):
    """Readiness already checked the readings. Only targets snap to the SDK bounds."""
    bounds = limits or LIMITS
    return {j: max(bounds[j][0], min(bounds[j][1], positions[j])) for j in ARM_JOINTS}


def _gripper_target_from_feedback(positions, limits=None):
    """Clamp slight negative closed-stop gripper feedback to valid SDK width [0, 100] mm."""
    lo, hi = (limits or LIMITS)['gripper']
    return max(lo, min(hi, positions['gripper']))


def readiness_error(s, now, *, require_enabled=True, require_can=True,
                    gripper=False, allow_disabled_gripper=False,
                    _mode_switch=False, _teaching_exit=False,
                    _transition_kind=None, _gravity=False, _gravity_entry=False,
                    position_timeout=POSITION_TIMEOUT, status_timeout=STATUS_TIMEOUT):
    """Fail closed on unavailable, stale or ambiguous state; units are deg/mm."""
    mode_action = _mode_switch or _teaching_exit or _transition_kind is not None
    # Conflicting drivers can return inconsistent parameter replies. Surface
    # the connection ambiguity before a speed value from one of those replies.
    issue = _connection_error(s, now) or _configuration_error(s, now, mode_action=mode_action)
    if issue:
        return issue
    if not _fresh(s, 'positions_time', now, position_timeout):
        return '关节位置反馈超时'
    positions = s.get('positions', {})
    limits = _arm_limits(s)
    for joint in ARM_JOINTS:
        # Mode operations never publish joint targets. A measured position
        # outside a target limit must not trap the arm in teaching mode.
        issue = _position_error(positions, joint, check_range=not mode_action,
                                gravity=_gravity or _gravity_entry, limits=limits)
        if issue:
            return issue
    if not _fresh(s, 'arm_time', now, status_timeout):
        return '机械臂模式反馈超时'
    arm = s.get('arm', {})
    mode = _integer(arm.get('ctrl_mode'))
    teach = _integer(arm.get('teach_status'))
    arm_status = _integer(arm.get('arm_status'))
    active_teaching = mode == 2 and teach == 1
    ending_teaching = _teaching_exit or _transition_kind == 'end_teaching'
    if mode_action and arm_status in (12, 13) and _integer(arm.get('err_status')) == 0:
        return '当前处于轨迹播放或暂停；请先在原流程结束播放，再切换模式'
    if (_integer(arm.get('err_status')) != 0
            or (arm_status != 0 and not (ending_teaching and active_teaching and arm_status == 11))):
        if _mode_switch and active_teaching and arm_status == 11 and _integer(arm.get('err_status')) == 0:
            return '当前示教尚未结束；请使用“结束示教记录并切换 CAN”'
        return '机械臂报告故障，请先检查诊断'
    if _transition_kind is not None:
        if mode not in (0, 1, 2):
            return '模式切换时控制来源发生变化，请先在原流程退出'
        if mode == 2 and not (teach == 2 or (ending_teaching and teach == 1)):
            return '模式切换时示教状态发生变化，已取消后续切换'
    elif _teaching_exit:
        if not active_teaching:
            return '仅在正在拖动示教时可结束示教；已结束时请直接切换 CAN'
    elif _mode_switch:
        if mode == 2 and teach != 2:
            if active_teaching:
                return '当前示教尚未结束；请使用“结束示教记录并切换 CAN”'
            return '当前示教尚未结束；请先结束示教，再切换 CAN 控制'
        if mode not in (0, 1, 2):
            return f'当前控制来源（{mode}）不能由本面板接管，请先在原流程退出'
    elif require_can and mode != 1:
        return '请先切换到 CAN 控制'
    elif not require_can and mode not in (0, 1):
        return '当前控制模式不支持本面板切换，请先在原流程退出'
    motion_mode = _integer(arm.get('mode_feedback'))
    # Teaching on v188/v189 may report MIT (6). Permit only the explicit
    # end-recording or ended-teaching recovery actions in that state;
    # neither action authorizes a position command.
    teaching_mit = (motion_mode == 6
                    and ((mode == 2 and ((_mode_switch and teach == 2)
                                        or (_teaching_exit and teach == 1)))
                         or _transition_kind is not None))
    gravity_mit = _gravity and motion_mode == 6
    if motion_mode in (4, 6) and not teaching_mit and not gravity_mit:
        return '检测到 MIT 力矩模式，请先按官方流程返回位置控制'
    if motion_mode not in (0, 1, 2, 3, 5) and not teaching_mit and not gravity_mit:
        return '运动模式反馈未知，禁止控制'
    if not _fresh(s, 'motors_time', now, status_timeout):
        return str(s.get('readiness_error') or '六轴电机状态反馈超时')
    motors = s.get('motors', {})
    if any(j not in motors for j in ARM_JOINTS):
        return '六轴电机状态不完整'
    details = s.get('motor_details', {})
    for joint in ARM_JOINTS:
        motor = details.get(joint, {})
        issue = diagnostic_issue(motor, 'J' + joint.removeprefix('joint'))
        if issue:
            return issue
    if require_enabled and not all(motors[j] is True for j in ARM_JOINTS):
        return '六轴电机未全部使能'
    if gripper:
        if not _fresh(s, 'gripper_time', now, status_timeout):
            return '夹爪反馈超时'
        value = positions.get('gripper')
        if (not isinstance(value, (int, float)) or not math.isfinite(value)
                or not -GRIPPER_LOWER_REST_TOLERANCE_MM <= value <= 100.5):
            return '夹爪开口反馈无效'
        values = s.get('gripper_values', {})
        issue = diagnostic_issue(values, '夹爪')
        if issue:
            return issue
        if str(values.get('mode', values.get('position_mode', ''))).lower() != 'width':
            return '夹爪宽度模式未确认，禁止按毫米控制'
        # The official width-control API does not require the optional set-zero
        # status bit. Keep its raw value in diagnostics, not as a motion gate.
        if type(s.get('gripper_enabled')) is not bool:
            return '夹爪使能状态未知，等待有效反馈'
        raw_enable = values.get('driver_enable_status')
        if raw_enable is not None and _boolean(raw_enable) is not s['gripper_enabled']:
            return '夹爪使能状态不一致，等待有效反馈'
        if not allow_disabled_gripper and s.get('gripper_enabled') is not True:
            return '请先激活夹爪'
    return ''


def configured_gripper(s):
    return s.get('config', {}).get('effector_type') == 'agx_gripper'


def manual_start_error(s, now, *, enable_in_flight=False):
    """One explicit start may enable healthy devices at their measured pose."""
    timeout_kwargs = (dict(position_timeout=SERVICE_TIMEOUT, status_timeout=SERVICE_TIMEOUT)
                      if enable_in_flight else {})
    issue = readiness_error(s, now, require_enabled=False,
                            gripper=configured_gripper(s), allow_disabled_gripper=True,
                            **timeout_kwargs)
    if issue:
        return issue
    if any(type(s.get('motors', {}).get(j)) is not bool for j in ARM_JOINTS):
        return '六轴使能状态未知，等待有效反馈'
    if configured_gripper(s):
        enabled = _boolean(s.get('gripper_values', {}).get('driver_enable_status'))
        if enabled is None or enabled is not s.get('gripper_enabled'):
            return '夹爪使能状态未知或不一致，等待有效反馈'
    return ''


def mode_readiness_error(s, now):
    """Validate a mode-only action independently of movement speed settings.

    A driver speed configuration that blocks MOVE J must not also prevent the
    explicitly requested return to CAN/Standby. Identity, firmware, current
    control ownership, source freshness and faults remain mandatory checks.
    """
    return readiness_error(s, now, require_enabled=False, require_can=False,
                           _mode_switch=True)


def gravity_readiness_error(s, now, *, active=False, manual_gripper=False):
    issue = readiness_error(s, now, gripper=True, _gravity=active, _gravity_entry=not active,
                            allow_disabled_gripper=manual_gripper)
    if issue:
        return issue
    if s.get('config', {}).get('resolved_fw_version') not in ('v188', 'v189'):
        return '重力模式需要 V188 / V189 协议'
    if s.get('config', {}).get('effector_type') != 'agx_gripper':
        return '重力模型需要原装夹爪'
    if s.get('gravity_graph_error', '重力驱动通道尚未确认'):
        return s.get('gravity_graph_error', '重力驱动通道尚未确认')
    if not _fresh(s, 'gravity_time', now, .3):
        return '重力状态未收到或已过期，请重启更新后的驱动'
    if s.get('gravity', {}).get('available') is not True:
        return '重力模型不可用：' + str(s.get('gravity', {}).get('error', '等待驱动'))
    return ''


def teaching_exit_error(s, now):
    """Check an explicit end-recording request independently of normal motion."""
    return readiness_error(s, now, require_enabled=False, require_can=False,
                           _teaching_exit=True)


def mode_transition_error(s, now, *, end_teaching=False):
    """Keep safety checks active while expected teaching/Standby/CAN fields change."""
    return readiness_error(s, now, require_enabled=False, require_can=False,
                           _transition_kind='end_teaching' if end_teaching else 'mode')


def _boolean(value):
    if type(value) is bool:
        return value
    if isinstance(value, str) and value.lower() in ('true', 'false'):
        return value.lower() == 'true'
    return None


def gripper_setup_error(s, now, *, calibrate=False, transition=False):
    """Validate gripper-only release/zero setup without authorizing arm motion.

    Calibration writes the present mechanical position as zero. Its physical
    precondition is a separate, explicit operator confirmation; the current
    uncalibrated width cannot prove that the jaws are closed.
    """
    issue = readiness_error(s, now, require_enabled=False, require_can=False,
                            _mode_switch=True)
    if issue:
        return issue
    if s.get('driver_identity_ready') is not True:
        return '驱动身份尚未唯一确认，不能设置夹爪'
    if s.get('config', {}).get('effector_type') != 'agx_gripper':
        return '驱动末端类型必须为 agx_gripper'
    if _integer(s.get('arm', {}).get('ctrl_mode')) not in (0, 1):
        return '请先退出示教，进入 CAN 或待机后设置夹爪'
    if not _fresh(s, 'gripper_time', now, STATUS_TIMEOUT):
        return '夹爪反馈超时'
    values = s.get('gripper_values', {})
    issue = diagnostic_issue(values, '夹爪')
    if issue:
        return issue
    if str(values.get('mode', '')).lower() != 'width':
        return '夹爪宽度模式未确认，不能设置零位'
    width = s.get('positions', {}).get('gripper')
    if type(width) not in (float, int) or not math.isfinite(width):
        return '夹爪开口反馈缺失或无效'
    enabled = _boolean(values.get('driver_enable_status'))
    if enabled is None or type(s.get('gripper_enabled')) is not bool or enabled is not s['gripper_enabled']:
        return '夹爪使能状态未知或不一致，等待有效反馈'
    if calibrate:
        if enabled:
            return '请先释放夹爪驱动，确认已失能后再人工合拢设置零位'
        if _boolean(values.get('homing_status')) is None:
            return '夹爪零位状态未知，等待有效反馈'
    return ''


def control_blockers(s, now):
    """Explain independent manual-arm blockers; never use this list to authorize writes.

    A first-error gate is useful for control, but hides simultaneous problems
    from an operator. Only report values as current when their feedback is fresh.
    """
    issues = []

    def add(key, title, detail):
        if detail:
            issues.append(dict(key=key, title=title, detail=str(detail)))

    add('connection', '控制连接', _connection_error(s, now))
    add('configuration', '驱动配置', _configuration_error(s, now))
    if not _fresh(s, 'positions_time', now, POSITION_TIMEOUT):
        add('positions_feedback', '关节反馈', '关节位置反馈超时，等待新反馈')
    else:
        limits = _arm_limits(s)
        for joint in ARM_JOINTS:
            add('position_' + joint, '关节位置', _position_error(s.get('positions', {}), joint, limits=limits))

    if not _fresh(s, 'arm_time', now, STATUS_TIMEOUT):
        add('arm_feedback', '模式反馈', '机械臂模式反馈超时，等待新反馈')
    else:
        arm = s.get('arm', {})
        mode, teach = _integer(arm.get('ctrl_mode')), _integer(arm.get('teach_status'))
        if mode == 2:
            if teach == 1:
                detail = '当前正在示教记录；请到“模式管理”结束记录并切换 CAN'
            elif teach == 2:
                detail = '当前为示教，记录已结束；请到“模式管理”切换 CAN 控制'
            else:
                detail = '当前为示教；请到“模式管理”查看示教状态与退出条件'
            add('control_mode', '控制来源', detail)
        elif mode != 1:
            add('control_mode', '控制来源', '请先切换到 CAN 控制' if mode == 0 else
                f'当前控制来源为 {mode}，请先在原流程退出，再切换 CAN 控制')
        status, error = _integer(arm.get('arm_status')), _integer(arm.get('err_status'))
        if error != 0:
            add('arm_fault', '机械臂状态', f'机械臂故障码为 {error}，请检查设备诊断')
        if status != 0:
            detail = {11: '正在记录示教，尚不能进行关节控制',
                      12: '正在播放示教轨迹，请先在原流程结束播放',
                      13: '示教轨迹处于暂停状态，请先在原流程结束播放'}.get(
                          status, f'机械臂状态为 {status}，请检查设备诊断')
            add('arm_status', '机械臂状态', detail)
        motion = _integer(arm.get('mode_feedback'))
        if motion in (4, 6):
            add('motion_mode', '运动方式', '当前反馈为 MIT；完成示教退出后需确认返回位置控制')
        elif motion not in (0, 1, 2, 3, 5):
            add('motion_mode', '运动方式', f'运动方式反馈未知（{motion}），等待有效反馈')

    if not _fresh(s, 'motors_time', now, STATUS_TIMEOUT):
        add('motors_feedback', '电机反馈', '六轴电机状态反馈超时，等待新反馈')
    else:
        motors = s.get('motors', {})
        missing = [j.replace('joint', 'J') for j in ARM_JOINTS if j not in motors]
        if missing:
            add('motors_missing', '电机反馈', '电机状态缺失：' + '、'.join(missing))
        for joint in ARM_JOINTS:
            if joint in motors:
                add('motor_' + joint, '电机诊断', diagnostic_issue(
                    s.get('motor_details', {}).get(joint, {}), joint.replace('joint', 'J')))
    return issues


class Controller:
    """Thread-safe commands, deterministic tick() and a separate 50 Hz worker."""
    def __init__(self, backend, clock=time.monotonic):
        self.backend = backend
        self.clock = clock
        self.logs = queue.Queue()
        self._commands = queue.Queue()
        self._mutex = threading.RLock()
        self._shutdown = threading.Event()
        self._thread = None
        self._last_heartbeat = clock()
        self._last_tick = None
        self._state = 'LOCKED'
        self._detail = '仅监视；选择 CAN 后点击“开始手动控制”，机械臂与夹爪一起就绪'
        self._targets = {}
        self._command = {}
        self._active = None
        self._motion_kind = None
        self._velocity = 0.
        self._motion_start = 0.
        self._return_joints = ()
        self._return_velocities = {}
        self._return_rates = {}
        self._return_progress = 0.
        self._return_status = ''
        self._return_duration = 0.
        self._return_deadline = 0.
        self._return_best = {}
        self._return_initial = {}
        self._return_progress_times = {}
        self._return_settled_samples = 0
        self._return_settled_stamp = None
        self._return_settled_since = 0.
        self._move_targets = {}
        self._move_velocities = {}
        self._move_settled_samples = 0
        self._last_activity = clock()
        self._rate_joint = DEFAULT_JOINT_RATE_DEG_S
        self._rate_gripper = DEFAULT_GRIPPER_RATE_MM_S
        self._gate_closed = False  # Unknown until acknowledged; startup is passive.
        self._ever_opened = False
        self._pending = {}
        self._open_tokens = set()
        # A timed-out RPC/subprocess may still execute on the driver. Keep these
        # until its actual completion; timeouts are not cancellation acknowledgements.
        self._hardware_tokens = set()
        self._counter = 0
        self._epoch = 0
        self._operation = None
        self._feedback_wait = None
        self._last_backend = backend.snapshot()
        self._gravity_token = None
        self._gravity_phase = None
        self._gravity_manual_gripper = False
        self._gravity_exiting = False

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name='piperx-control', daemon=True)
            self._thread.start()
        return self

    def _run(self):
        while not self._shutdown.is_set():
            started = self.clock()
            try:
                self.tick(started)
            except Exception as exc:
                with self._mutex:
                    if self._state != 'FAULT':
                        self._halt('控制循环异常：' + str(exc), self.clock(), fault=True)
            self._shutdown.wait(max(0., PERIOD - (self.clock() - started)))

    def heartbeat(self):
        with self._mutex:
            self._last_heartbeat = self.clock()

    def _enqueue(self, name, *args):
        self._commands.put((name, args))

    def unlock(self): self._enqueue('unlock')
    def lock(self, reason='结束手动控制'): self._enqueue('lock', reason)
    def hold(self): self._enqueue('hold')
    def return_zero(self): self._enqueue('return_zero')
    def move_joints(self, targets): self._enqueue('move_joints', dict(targets))
    def start_gravity(self, config): self._enqueue('gravity', copy.deepcopy(config))
    def enable(self, value): self._enqueue('enable', bool(value))
    def mode(self, value): self._enqueue('mode', value)
    def end_teaching(self): self._enqueue('end_teaching')
    def activate_gripper(self): self._enqueue('gripper')
    def release_gripper(self): self._enqueue('release_gripper')
    def calibrate_gripper(self, confirmed_closed=False): self._enqueue('calibrate_gripper', confirmed_closed)
    def begin_drag(self, joint): self._enqueue('begin', joint)
    def set_target(self, joint, value): self._enqueue('target', joint, value)
    def end_drag(self): self._enqueue('end')
    def jog(self, joint, delta): self._enqueue('jog', joint, delta)
    def set_rates(self, joint_deg_s, gripper_mm_s): self._enqueue('rates', joint_deg_s, gripper_mm_s)

    def snapshot(self):
        with self._mutex:
            now = self.clock()
            mode_error = mode_readiness_error(self._last_backend, now)
            teaching_error = teaching_exit_error(self._last_backend, now)
            gripper_release_error = gripper_setup_error(self._last_backend, now)
            gripper_calibration_error = gripper_setup_error(self._last_backend, now, calibrate=True)
            idle = (self._state in ('LOCKED', 'FAULT') and self._operation is None
                    and not self._pending and not self._open_tokens and not self._hardware_tokens
                    and not self._gravity_exiting)
            start_error = manual_start_error(self._last_backend, now)
            gravity_error = gravity_readiness_error(self._last_backend, now, manual_gripper=True)
            zero_error = self._return_zero_error(now)
            at_zero = self._is_at_zero(now)
            zero_status = ('正在回零' if self._state == 'RETURNING' else
                           '回零完成' if at_zero and self._return_status == '回零完成' else
                           '已在零位' if at_zero else
                           '零位状态待确认' if at_zero is None else
                           self._return_status if self._return_status == '回零已停止' else '未在零位')
            mode_wait = ''
            if self._hardware_tokens or self._open_tokens:
                mode_wait = '正在等待驱动回复上一条控制请求'
            elif self._gravity_exiting:
                mode_wait = '正在等待重力驱动退出及机械臂控制来源的新反馈'
            return dict(state=self._state, detail=self._detail,
                        arm_type=_arm_type_from_snapshot(self._last_backend),
                        limits=_arm_limits(self._last_backend),
                        commands_pending=not self._commands.empty(),
                        targets=self._targets.copy(), command=self._command.copy(),
                        active_joint=self._active, backend=copy.deepcopy(self._last_backend),
                        rate_joint=self._rate_joint, rate_gripper=self._rate_gripper,
                        gate_closed=self._gate_closed, can_close=self._can_close(),
                        readiness_error=readiness_error(self._last_backend, now),
                        manual_start_error=start_error, manual_start_ready=idle and not start_error,
                        manual_starting=self._operation == ('unlock', None),
                        gravity_error=gravity_error, gravity_ready=idle and not self._gravity_exiting and not gravity_error,
                        return_zero_error=zero_error,
                        return_zero_progress=self._return_progress,
                        return_zero_status=zero_status, is_at_zero=at_zero,
                        blockers=control_blockers(self._last_backend, now),
                        mode_error=mode_error, mode_wait=mode_wait, mode_switch_ready=idle and not mode_error,
                        teaching_exit_error=teaching_error,
                        teaching_exit_ready=idle and not teaching_error,
                        gripper_release_error=gripper_release_error,
                        gripper_release_ready=idle and not gripper_release_error,
                        gripper_calibration_error=gripper_calibration_error,
                        gripper_calibration_ready=idle and not gripper_calibration_error)

    def _can_close(self):
        return (self._state in ('LOCKED', 'FAULT') and self._operation is None
                and not self._gravity_exiting
                and not self._pending and not self._open_tokens and not self._hardware_tokens
                and (self._gate_closed or not self._ever_opened))

    def close(self):
        """Return False while shutdown needs gate/operation confirmation."""
        with self._mutex:
            if not self._can_close():
                self.lock('关闭窗口前锁定控制')
                return False
            self._shutdown.set()
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.)
        self.backend.close()
        return True

    def _note(self, detail):
        self._detail = detail
        self.logs.put(detail)

    def _request(self, kind, now, value=None):
        self._counter += 1
        token = f'{kind}:{self._counter}'
        if kind == 'gravity':
            token = self._gravity_token
        timeout = 15. if kind in ('mode', 'end_teaching', 'release_gripper', 'calibrate_gripper') else 10. if kind in ('enable', 'start_enable') else SERVICE_TIMEOUT
        self._pending[token] = dict(kind=kind, epoch=self._epoch,
                                    deadline=now + timeout,
                                    value=value)
        if kind in ('enable', 'start_enable', 'mode', 'end_teaching', 'release_gripper', 'calibrate_gripper', 'stop', 'gravity'):
            self._hardware_tokens.add(token)
        try:
            if kind in ('open', 'gripper_open'):
                self._ever_opened = True
                self._gate_closed = False
                self._open_tokens.add(token)
                self.backend.set_gate(True, token)
            elif kind in ('close', 'action_close', 'gripper_close', 'start_close'):
                self._gate_closed = False
                self.backend.set_gate(False, token)
            elif kind in ('enable', 'start_enable'):
                self.backend.set_enabled(value, token)
            elif kind == 'mode':
                self.backend.switch_mode(value, token)
            elif kind == 'end_teaching':
                self.backend.end_teaching(token)
            elif kind == 'release_gripper':
                self.backend.release_gripper(token)
            elif kind == 'calibrate_gripper':
                self.backend.calibrate_gripper(token)
            elif kind == 'stop':
                self.backend.stop(token)
            elif kind == 'gravity':
                self.backend.start_gravity(value, token)
        except Exception as exc:
            self.backend.events.put(('result', token, False, str(exc)))
        return token

    def _ensure_close(self, now):
        if not any(p['kind'] == 'close' and p['epoch'] == self._epoch for p in self._pending.values()):
            self._request('close', now)

    def _limits(self):
        return _arm_limits(self._last_backend)

    def _manual_ready(self, now):
        self._operation = None
        self._feedback_wait = None
        self._targets = self._last_backend['positions'].copy()
        self._command = _arm_targets_from_feedback(self._targets, limits=self._limits())
        self._targets.update(self._command)
        self._last_activity = now
        self._state = 'READY'
        self._note('机械臂与夹爪控制已就绪：按住滑块移动，松手保持')

    def _publish_hold(self, now, joint=None):
        s = self._last_backend
        if readiness_error(s, now, gripper=(joint == 'gripper')):
            return False
        if joint == 'gripper':
            values = {'gripper': _gripper_target_from_feedback(s['positions'], limits=self._limits())}
        else:
            values = _arm_targets_from_feedback(s['positions'], limits=self._limits())
            if joint == 'all' and configured_gripper(s) and not readiness_error(s, now, gripper=True):
                values['gripper'] = _gripper_target_from_feedback(s['positions'], limits=self._limits())
        self.backend.publish(values)
        self._command = values.copy()
        self._targets.update(values)
        return True

    def _halt(self, detail, now, fault=False, explicit_hold=False):
        was_gravity = self._state in ('GRAVITY_STARTING', 'GRAVITY') or self._gravity_token is not None or self._gravity_exiting
        if was_gravity:
            self._gravity_exiting = True
            self._gravity_exit_after = now
        self._gravity_token, self._gravity_phase = None, None
        was_returning = self._state == 'RETURNING'
        was_moving = self._state == 'MOVING'
        was_controlling = (self._state in ('READY', 'DRAGGING', 'RETURNING', 'MOVING')
                           or self._active is not None or explicit_hold or was_gravity)
        joint = 'all' if (was_returning or was_moving) else self._active
        if was_returning:
            self._return_status = '回零已停止'
        self._return_joints = ()
        self._return_velocities = {}
        self._move_targets = {}
        self._move_velocities = {}
        self._move_settled_samples = 0
        subprocess_actions = ('mode', 'end_teaching', 'release_gripper', 'calibrate_gripper')
        mode_pending = ((self._operation and self._operation[0] in subprocess_actions)
                        or any(p['kind'] in subprocess_actions for p in self._pending.values()))
        cancel_mode = getattr(self.backend, 'cancel_mode', None)
        if mode_pending and callable(cancel_mode):
            try:
                cancel_mode()
            except Exception as exc:
                self.logs.put('后台设置操作取消未确认：' + str(exc))
        self._epoch += 1  # Invalidates all continuations, including service opens.
        self._operation = None
        self._feedback_wait = None
        self._active = None
        self._motion_kind = None
        self._velocity = 0.
        self._state = 'FAULT' if fault else 'LOCKED'
        if was_controlling:
            try:
                self._publish_hold(now, joint)
            except Exception as exc:
                self.logs.put('保持指令未发送：' + str(exc))
            # A topic publish can race the gate service. The driver stop service
            # bypasses the gate and must enforce its own source freshness checks.
            if (_fresh(self._last_backend, 'arm_time', now, STATUS_TIMEOUT)
                    and _integer(self._last_backend.get('arm', {}).get('ctrl_mode')) == 1):
                self._request('stop', now)
            else:
                self.logs.put('无法确认当前 CAN 控制权，未发送会抢占模式的停止指令')
        self._ensure_close(now)
        self._note(detail + '；正在关闭控制入口，电机不会自动失能')

    def _validate_target(self, joint, value):
        bounds = self._limits()
        if joint not in bounds:
            raise ValueError('未知关节')
        value = float(value)
        if not math.isfinite(value) or not bounds[joint][0] <= value <= bounds[joint][1]:
            raise ValueError('目标无效或超出软件限位')
        return value

    def _begin_motion(self, joint, now, kind='drag'):
        if self._state != 'READY':
            raise ValueError('请先开始手动控制，等待控制入口就绪')
        if joint not in JOINTS:
            raise ValueError('未知关节')
        error = readiness_error(self._last_backend, now, gripper=joint == 'gripper')
        if error:
            raise ValueError(error)
        positions = self._last_backend['positions']
        self._command = ({'gripper': _gripper_target_from_feedback(positions, limits=self._limits())} if joint == 'gripper'
                         else _arm_targets_from_feedback(positions, limits=self._limits()))
        self._targets.update(self._command)
        self._active = joint
        self._motion_kind = kind
        self._return_status = ''
        self._return_progress = 0.
        self._motion_start = now
        self._last_activity = now
        self._velocity = 0.
        self._state = 'DRAGGING'
        self._note(f'正在控制 {joint}；松开滑块即请求保持实测位置')

    def _return_zero_error(self, now):
        if self._state != 'READY':
            return '正在回零，可随时停止' if self._state == 'RETURNING' else '请先开始控制并等待就绪'
        return readiness_error(self._last_backend, now,
                               gripper=configured_gripper(self._last_backend))

    def _is_at_zero(self, now):
        s = self._last_backend
        if not _fresh(s, 'positions_time', now, POSITION_TIMEOUT):
            return None
        joints = ARM_JOINTS
        if configured_gripper(s):
            if (not _fresh(s, 'gripper_time', now, STATUS_TIMEOUT)
                    or str(s.get('gripper_values', {}).get('mode', '')).lower() != 'width'):
                return None
            joints = JOINTS
        positions = s.get('positions', {})
        limits = _arm_limits(s)
        if any(_position_error(positions, j, limits=limits) for j in joints):
            return None
        return all(abs(positions[j]) <= (.5 if j == 'gripper' else .2) for j in joints)

    def _begin_return_zero(self, now):
        error = self._return_zero_error(now)
        if error:
            raise ValueError(error)
        joints = JOINTS if configured_gripper(self._last_backend) else ARM_JOINTS
        positions = self._last_backend['positions']
        command = _arm_targets_from_feedback(positions, limits=self._limits())
        if 'gripper' in joints:
            command['gripper'] = self._validate_target('gripper', _gripper_target_from_feedback(positions, limits=self._limits()))
        self._return_joints = joints
        self._return_velocities = dict.fromkeys(joints, 0.)
        self._return_rates = {j: self._rate_gripper if j == 'gripper'
                              else self._rate_joint for j in joints}
        self._return_duration = max(abs(positions[j]) / self._return_rates[j] for j in joints)
        self._return_deadline = now + self._return_duration + 30.
        self._return_best = {j: abs(positions[j]) for j in joints}
        self._return_initial = self._return_best.copy()
        self._return_progress_times = dict.fromkeys(joints, now)
        self._return_settled_samples = 0
        self._return_settled_stamp = None
        self._return_settled_since = now
        self._return_progress = 0.
        self._return_status = '正在回零'
        self._command = command
        self._targets.update(dict.fromkeys(joints, 0.))
        self._active = None
        self._motion_kind = 'return_zero'
        self._motion_start = self._last_activity = now
        self._state = 'RETURNING'
        if (all(abs(value) < 1e-8 for value in command.values())
                and all(abs(positions[j]) <= (.5 if j == 'gripper' else .2) for j in joints)):
            self._return_joints = ()
            self._return_progress = 1.
            self._return_status = '回零完成'
            self._motion_kind = None
            self._state = 'READY'
            self._note('当前已在零位，保持使能')
            return
        self._note('正在缓慢回零：六轴回到 0°' + ('、夹爪闭合' if 'gripper' in joints else '') + '；可随时停止')

    def _begin_move_joints(self, targets, now):
        if self._state != 'READY':
            raise ValueError('请先开始手动控制，等待控制入口就绪')
        error = readiness_error(self._last_backend, now)
        if error:
            raise ValueError(error)
        validated = {j: self._validate_target(j, targets[j]) for j in ARM_JOINTS}
        positions = self._last_backend['positions']
        self._command = _arm_targets_from_feedback(positions, limits=self._limits())
        self._targets.update(validated)
        self._move_targets = validated
        self._move_velocities = dict.fromkeys(ARM_JOINTS, 0.)
        self._move_settled_samples = 0
        self._active = None
        self._motion_kind = 'move_joints'
        self._motion_start = self._last_activity = now
        self._state = 'MOVING'
        self._note('正在按 IK 解算结果平稳前往目标位姿；松手即停')

    def _end_motion(self, now):
        if self._state == 'MOVING':
            if not self._publish_hold(now, 'all'):
                self._halt('无法确认保持位置', now, fault=True)
                return
            self._move_targets = {}
            self._move_velocities = {}
            self._move_settled_samples = 0
            self._motion_kind = None
            self._state = 'READY'
            self._last_activity = now
            self._note('已松手停止前往目标位姿；保持当前实测位置')
            return
        if self._active is None:
            return
        joint = self._active
        if not self._publish_hold(now, joint):
            self._halt('无法确认保持位置', now, fault=True)
            return
        self._active = None
        self._motion_kind = None
        self._velocity = 0.
        self._state = 'READY'
        self._last_activity = now
        self._note('已发送实测位置保持指令；手动控制仍就绪')

    def _handle_command(self, name, args, now):
        if name == 'hold':
            error = readiness_error(self._last_backend, now, _gravity=self._gravity_token is not None or self._gravity_exiting)
            self._halt(('无法确认保持条件：' + error) if error else '已请求停止并保持使能',
                       now, fault=bool(error), explicit_hold=not error)
            return
        if name == 'lock':
            self._halt(args[0], now)
            return
        if name == 'return_zero':
            self._begin_return_zero(now)
            return
        if name == 'move_joints':
            self._begin_move_joints(args[0], now)
            return
        if name == 'gravity':
            if not self._can_close() or self._commands.qsize() > 20:
                raise ValueError('请先结束位置控制并等待当前操作完成')
            config = args[0]
            error = gravity_readiness_error(self._last_backend, now, manual_gripper=config.get('manual_gripper') is True)
            if error:
                raise ValueError(error)
            mass, com = float(config['mass']), [float(v) for v in config['com']]
            if (config.get('confirmed') is not True or not math.isfinite(mass) or not 0 <= mass <= .5
                    or len(com) != 3 or not all(math.isfinite(v) and abs(v) <= .3 for v in com)
                    or (mass > 0 and sum(v*v for v in com) < .000001)):
                raise ValueError('请核对负载质量并填写实际质心偏移')
            self._epoch += 1
            self._gravity_manual_gripper = config.get('manual_gripper') is True
            self._gravity_token = 'gravity:' + uuid.uuid4().hex
            self._gravity_phase, self._gravity_deadline = 'close', now + 5.
            self._gravity_after = now
            self._operation = ('gravity', config)
            self._state = 'GRAVITY_STARTING'
            self._request('action_close', now)
            self._note('正在准备重力补偿，关闭位置控制入口…')
            return
        if name == 'rates':
            joint, gripper = map(float, args)
            if not (math.isfinite(joint) and math.isfinite(gripper)
                    and .2 <= joint <= MAX_JOINT_RATE_DEG_S and .2 <= gripper <= MAX_GRIPPER_RATE_MM_S):
                raise ValueError(f'关节速率需为 0.2–{MAX_JOINT_RATE_DEG_S:g} °/s，夹爪速率需为 0.2–{MAX_GRIPPER_RATE_MM_S:g} mm/s')
            self._rate_joint, self._rate_gripper = joint, gripper
            return
        if name == 'target':
            joint, raw = args
            value = self._validate_target(joint, raw)
            if self._active != joint:
                raise ValueError('只有按住当前滑块时才能发送跟随目标')
            self._targets[joint] = value
            self._last_activity = now
            return
        if name == 'end':
            self._end_motion(now)
            return
        if name == 'begin':
            self._begin_motion(args[0], now)
            return
        if name == 'jog':
            joint, delta = args
            delta = float(delta)
            if not math.isfinite(delta) or abs(delta) > (10 if joint == 'gripper' else 5) or delta == 0:
                raise ValueError('单次步进限制为关节 5° / 夹爪 10 mm')
            target = self._validate_target(joint, self._last_backend['positions'].get(joint, math.nan) + delta)
            self._begin_motion(joint, now, 'jog')
            self._targets[joint] = target
            return
        if name in ('unlock', 'enable', 'mode', 'end_teaching', 'gripper', 'release_gripper', 'calibrate_gripper'):
            if (self._state not in ('LOCKED', 'FAULT') or self._operation or self._pending
                    or self._open_tokens or self._hardware_tokens or self._gravity_exiting):
                raise ValueError('请先结束手动控制并等待当前操作完成')
            require_enabled = name == 'gripper'
            if name == 'calibrate_gripper' and args[0] is not True:
                raise ValueError('请明确确认夹爪已在正确机械零位完全合拢，且手指已移开')
            if name == 'unlock':
                error = manual_start_error(self._last_backend, now)
            elif name in ('release_gripper', 'calibrate_gripper'):
                error = gripper_setup_error(self._last_backend, now, calibrate=name == 'calibrate_gripper')
            elif name == 'end_teaching':
                error = teaching_exit_error(self._last_backend, now)
            elif name == 'mode':
                error = mode_readiness_error(self._last_backend, now)
            else:
                error = readiness_error(self._last_backend, now,
                                        require_enabled=require_enabled,
                                        require_can=name in ('unlock', 'gripper'),
                                        gripper=name == 'gripper', allow_disabled_gripper=True)
            if error:
                raise ValueError(error)
            self._epoch += 1
            if name == 'unlock':
                self._operation = ('unlock', None)
                if all(self._last_backend['motors'][j] is True for j in ARM_JOINTS):
                    self._state = 'OPENING'
                    self._note('正在打开机械臂与夹爪控制…')
                    self._request('open', now)
                else:
                    self._state = 'BUSY'
                    self._note('正在准备机械臂与夹爪，先关闭控制入口…')
                    self._request('start_close', now)
            elif name == 'gripper':
                self._state = 'BUSY'
                self._operation = ('gripper', None)
                self._request('gripper_open', now)
                self._note('正在激活夹爪并保持当前开口…')
            else:
                value = (None if name == 'release_gripper' else
                         1 if name == 'end_teaching' else args[0])
                if name == 'mode' and (isinstance(value, bool) or value not in (0, 1)):
                    raise ValueError('仅允许切换 CAN(1) / Standby(0)')
                self._state = 'BUSY'
                self._operation = (name, value)
                self._request('action_close', now)
                self._note('先关闭控制入口，再执行明确请求的操作…')
            return
        raise ValueError('未知操作')

    def _handle_result(self, event, now):
        if len(event) != 4 or event[0] != 'result':
            self.logs.put(str(event))
            return
        _, token, ok, detail = event
        was_open = token in self._open_tokens
        was_hardware = token in self._hardware_tokens
        self._open_tokens.discard(token)
        self._hardware_tokens.discard(token)
        pending = self._pending.pop(token, None)
        if pending is None or pending['epoch'] != self._epoch:
            if was_hardware and str(token).startswith('gravity:'):
                self._request('stop', now)
                self._ensure_close(now)
                self._gravity_exiting = True
                self._gravity_exit_after = now
                self.logs.put('已取消的重力请求迟到，已再次请求停止')
            if was_open and ok:
                self._gate_closed = False
                # Always send a NEW close. A pending close might already have
                # executed before this delayed open; response order is not proof.
                self._request('close', now)
                self.logs.put('收到已取消的开启应答，已再次请求关闭入口')
            elif was_hardware:
                self._state = 'FAULT'
                self._note('收到已取消操作的应答；请核对最新真实状态')
            return
        kind = pending['kind']
        if not ok:
            if kind == 'gravity' or self._gravity_token is not None:
                self._halt('重力模式开启失败：' + str(detail), now, fault=True)
                return
            if kind in ('close', 'action_close', 'gripper_close', 'start_close'):
                self._gate_closed = False
            self._operation = None
            self._feedback_wait = None
            self._state = 'FAULT'
            self._active = None
            self._note(f'操作失败：{detail or kind}；请核对真实状态')
            if kind not in ('close', 'action_close', 'gripper_close', 'start_close', 'stop'):
                self._ensure_close(now)
            return
        if kind in ('close', 'action_close', 'gripper_close', 'start_close'):
            self._gate_closed = True
            if kind == 'start_close' and self._operation == ('unlock', None):
                error = manual_start_error(self._last_backend, now)
                if error:
                    self._halt('开始前状态改变：' + error, now, fault=True)
                    return
                if all(self._last_backend['motors'][j] is True for j in ARM_JOINTS):
                    self._state = 'OPENING'
                    self._request('open', now)
                else:
                    self._request('start_enable', now, True)
                    self._note('正在使能机械臂，等待新的六轴反馈…')
            elif kind == 'action_close' and self._operation:
                action, value = self._operation
                if action == 'gravity':
                    error = gravity_readiness_error(self._last_backend, now, manual_gripper=self._gravity_manual_gripper)
                    if error:
                        self._halt(error, now, fault=True)
                    else:
                        self._gravity_phase = 'lease'
                        self._note('正在确认重力控制心跳…')
                    return
                if action == 'end_teaching':
                    error = teaching_exit_error(self._last_backend, now)
                elif action in ('release_gripper', 'calibrate_gripper'):
                    error = gripper_setup_error(self._last_backend, now, calibrate=action == 'calibrate_gripper')
                elif action == 'mode':
                    error = mode_readiness_error(self._last_backend, now)
                else:
                    error = readiness_error(self._last_backend, now, require_enabled=False, require_can=False)
                if error:
                    self._operation = None
                    self._state = 'FAULT'
                    self._note('执行前状态改变：' + error)
                    return
                self._request(action, now, value)
            elif kind == 'gripper_close':
                self._operation = None
                self._feedback_wait = None
                self._state = 'LOCKED'
                self._note('夹爪反馈已确认，控制入口已关闭')
            elif kind == 'close':
                if self._state != 'FAULT':
                    self._state = 'LOCKED'
                self._note('控制入口已关闭；保持/故障状态请以实时反馈为准')
        elif kind == 'open':
            error = (manual_start_error(self._last_backend, now)
                     or readiness_error(self._last_backend, now))
            if error:
                self._halt('开启时状态改变：' + error, now, fault=True)
                return
            if configured_gripper(self._last_backend) and self._last_backend['gripper_enabled'] is False:
                self.backend.publish({'gripper': _gripper_target_from_feedback(self._last_backend['positions'], limits=self._limits())})
                self._feedback_wait = dict(kind='start_gripper', value=True, after=now, deadline=now + 3.)
                self._note('按当前开口激活夹爪，等待新的反馈…')
            else:
                self._manual_ready(now)
        elif kind in ('enable', 'start_enable', 'mode', 'end_teaching', 'release_gripper', 'calibrate_gripper'):
            self._feedback_wait = dict(kind=kind, value=pending['value'], after=now, deadline=now + 8.)
            self._note('服务已返回，等待新的真实反馈确认…')
        elif kind == 'gripper_open':
            error = readiness_error(self._last_backend, now, gripper=True, allow_disabled_gripper=True)
            if error:
                self._halt('夹爪激活条件改变：' + error, now, fault=True)
                return
            self.backend.publish({'gripper': _gripper_target_from_feedback(self._last_backend['positions'], limits=self._limits())})
            self._feedback_wait = dict(kind='gripper', value=True, after=now, deadline=now + 3.)
        elif kind == 'stop':
            self.logs.put('停止服务已返回；此应答不等于确认机械臂已停止')
        elif kind == 'gravity':
            self._gravity_phase, self._gravity_after = 'feedback', now
            self._gravity_deadline = now + 3.
            self._note('重力请求已接受，等待力矩模式反馈…')

    def _tick_gravity(self, now):
        s = self._last_backend
        status = s.get('gravity', {})
        if self._gravity_exiting:
            arm = s.get('arm', {})
            if (s.get('gravity_time', 0.) > self._gravity_exit_after and s.get('arm_time', 0.) > self._gravity_exit_after
                    and _fresh(s, 'gravity_time', now, .3) and status.get('state') in ('IDLE', 'FAULT')
                    and _fresh(s, 'arm_time', now, STATUS_TIMEOUT)):
                if _integer(arm.get('ctrl_mode')) == 2 and _integer(arm.get('teach_status')) == 2:
                    # Teaching can retain MIT after the gravity driver relinquishes
                    # the arm. MOVE J can only be confirmed after the mode switch.
                    if (self._gate_closed and not self._pending and not self._open_tokens and not self._hardware_tokens
                            and status.get('lease_id') == '' and s.get('gravity_graph_error') == ''
                            and not mode_readiness_error(s, now)):
                        self._gravity_exiting = False
                        self._note('示教记录已结束，可以切换到 CAN 控制')
                    return
                if _integer(arm.get('ctrl_mode')) != 1 or _integer(arm.get('mode_feedback')) != 1:
                    return
                self._gravity_exiting = False
                if status.get('hold_confirmed') is True:
                    self._note('驱动已确认返回 CAN 位置模式')
                elif status.get('state') == 'FAULT':
                    self._state = 'FAULT'
                    self._note('位置保持未确认，请支撑机械臂。' + status.get('detail', ''))
                else:
                    self._note('当前反馈为 CAN 位置模式')
            return
        if self._state not in ('GRAVITY_STARTING', 'GRAVITY'):
            return
        try:
            issue = gravity_readiness_error(s, now, active=True, manual_gripper=self._gravity_manual_gripper)
            if issue:
                raise ValueError(issue)
            if status.get('state') in ('STARTING', 'ACTIVE', 'STOPPING') and status.get('session_id') != self._gravity_token:
                raise ValueError('重力控制会话不匹配')
            if self._state == 'GRAVITY' and status.get('state') != 'ACTIVE':
                raise ValueError(status.get('detail', '重力控制已退出'))
            if self._state == 'GRAVITY_STARTING' and now > self._gravity_deadline:
                raise ValueError('重力模式开启超时')
            if self._gravity_phase == 'close':
                return
            self.backend.gravity_heartbeat(self._gravity_token)
            if self._gravity_phase == 'lease' and status.get('lease_id') == self._gravity_token:
                self._gravity_phase = 'request'
                self._request('gravity', now, self._operation[1])
            if self._gravity_phase == 'feedback':
                if (s.get('gravity_time', 0) > self._gravity_after and status.get('session_id') == self._gravity_token
                        and status.get('state') == 'ACTIVE' and (not self._gravity_manual_gripper or
                             (status.get('manual_gripper') is True and s.get('gripper_enabled') is False))
                        and _integer(s.get('arm', {}).get('mode_feedback')) == 6):
                    self._state, self._operation = 'GRAVITY', None
                    self._note('重力补偿已开启，可缓慢手推；停止后返回当前位置保持')
                elif status.get('state') == 'FAULT' and status.get('session_id') == self._gravity_token:
                    raise ValueError(status.get('detail', '重力控制失败'))
        except Exception as exc:
            self._halt('重力模式已停止：' + str(exc), now, fault=True)

    def _check_feedback_wait(self, now):
        wait = self._feedback_wait
        if not wait:
            return
        s = self._last_backend
        kind, value = wait['kind'], wait['value']
        if kind in ('enable', 'start_enable'):
            verified = (s.get('motors_time', 0) > wait['after']
                        and _fresh(s, 'motors_time', now, STATUS_TIMEOUT)
                        and all(s.get('motors', {}).get(j) is value for j in ARM_JOINTS))
        elif kind in ('mode', 'end_teaching'):
            verified = (s.get('arm_time', 0) > wait['after']
                        and _fresh(s, 'arm_time', now, STATUS_TIMEOUT)
                        and _integer(s.get('arm', {}).get('ctrl_mode')) == value)
        elif kind in ('release_gripper', 'calibrate_gripper'):
            verified = (s.get('gripper_time', 0) > wait['after']
                        and _fresh(s, 'gripper_time', now, STATUS_TIMEOUT)
                        and not gripper_setup_error(s, now, calibrate=kind == 'calibrate_gripper', transition=True)
                        and s.get('gripper_enabled') is False)
            if kind == 'calibrate_gripper':
                width = s.get('positions', {}).get('gripper')
                verified = (verified and _boolean(s.get('gripper_values', {}).get('homing_status')) is True
                            and s.get('positions_time', 0) > wait['after']
                            and _fresh(s, 'positions_time', now, POSITION_TIMEOUT)
                            and type(width) in (float, int) and math.isfinite(width)
                            and 0. <= width <= .5)
        elif kind == 'start_gripper':
            verified = (s.get('gripper_time', 0) > wait['after']
                        and not manual_start_error(s, now)
                        and not readiness_error(s, now, gripper=True))
        else:
            verified = (s.get('gripper_time', 0) > wait['after']
                        and _fresh(s, 'gripper_time', now, STATUS_TIMEOUT)
                        and s.get('gripper_enabled') is True)
        if verified:
            self._feedback_wait = None
            if kind == 'start_enable':
                error = manual_start_error(s, now)
                if error:
                    self._halt('使能后状态改变：' + error, now, fault=True)
                    return
                self._state = 'OPENING'
                self._request('open', now)
            elif kind == 'start_gripper':
                self._manual_ready(now)
            elif kind == 'gripper':
                self._request('gripper_close', now)
            else:
                self._operation = None
                self._state = 'LOCKED'
                self._targets = s.get('positions', {}).copy()
                self._note('已由新反馈确认操作完成；控制保持锁定')
                if kind == 'release_gripper':
                    self._note('夹爪已确认失能；人工移到正确机械零位后，再明确确认设置零位')
                elif kind == 'calibrate_gripper':
                    self._note('夹爪零位已由新反馈确认；点击“开始手动控制”即可一起准备机械臂与夹爪')
        elif now > wait['deadline']:
            self._halt('操作后真实反馈确认超时', now, fault=True)

    @staticmethod
    def _bounded_step(joint, actual, target, previous, previous_velocity, rate, dt, limits=None):
        """One bounded step shared by manual following and the zero trajectory."""
        acceleration = 40. if joint == 'gripper' else 20.
        lead = 4. if joint == 'gripper' else 2.
        difference = target - previous
        if abs(difference) < 1e-8:
            velocity = 0.
        else:
            # Include one discrete step in the braking distance. The usual
            # sqrt(2*a*d) continuous bound can overshoot on the final sampled
            # step, forcing an abrupt clip to the target.
            braking_rate = math.sqrt((acceleration * dt) ** 2 + 2 * acceleration * abs(difference)) - acceleration * dt
            desired_velocity = math.copysign(min(rate, braking_rate), difference)
            velocity = max(previous_velocity - acceleration * dt,
                           min(previous_velocity + acceleration * dt, desired_velocity))
        step = velocity * dt
        if difference * step > 0 and abs(step) > abs(difference):
            step = difference
            velocity = 0.
        # Do not reverse into a joint limit when the user's target reverses.
        lo, hi = (limits or LIMITS)[joint]
        bounded = max(lo, min(hi, previous + step))
        lower = min(hi, max(lo, actual - lead))
        upper = max(lo, min(hi, actual + lead))
        if previous < lower - 1e-6 or previous > upper + 1e-6:
            raise ValueError('指令与反馈偏差过大')
        bounded = max(lower, min(upper, bounded))
        return bounded, (bounded - previous) / dt if dt > 0 else 0.

    def _follow(self, now, dt):
        joint = self._active
        actual = self._last_backend['positions'][joint]
        target = self._targets[joint]
        rate = self._rate_gripper if joint == 'gripper' else self._rate_joint
        bounded, self._velocity = self._bounded_step(
            joint, actual, target, self._command[joint], self._velocity, rate, dt,
            limits=self._limits())
        self._command[joint] = bounded
        if joint != 'gripper' and any(
                abs(self._command[j] - self._last_backend['positions'][j]) > 2. + 1e-6
                for j in ARM_JOINTS):
            self._halt('六轴保持目标与反馈偏差过大', now, fault=True)
            return
        self.backend.publish(self._command.copy())
        if self._motion_kind == 'jog' and abs(target - bounded) < .005 and abs(actual - target) < (.15 if joint == 'gripper' else .08):
            self._end_motion(now)

    def _follow_move_joints(self, now, dt):
        positions = self._last_backend['positions']
        limits = self._limits()
        command, velocities = {}, {}
        for joint in ARM_JOINTS:
            command[joint], velocities[joint] = self._bounded_step(
                joint, positions[joint], self._move_targets[joint],
                self._command[joint], self._move_velocities[joint], self._rate_joint, dt, limits=limits)
        settled = (all(abs(command[j] - self._move_targets[j]) < .005 for j in ARM_JOINTS)
                   and all(abs(positions[j] - self._move_targets[j]) <= .2 for j in ARM_JOINTS))
        self._move_settled_samples = self._move_settled_samples + 1 if settled else 0
        if settled and self._move_settled_samples >= 3:
            if not self._publish_hold(now, 'all'):
                self._halt('到达目标位姿时无法确认保持位置', now, fault=True)
                return
            self._move_targets = {}
            self._move_velocities = {}
            self._move_settled_samples = 0
            self._motion_kind = None
            self._state = 'READY'
            self._last_activity = now
            self._note('已到达目标位姿，保持使能')
            return
        self.backend.publish(command)
        self._command = command
        self._move_velocities = velocities
        self._last_activity = now

    def _follow_return_zero(self, now, dt):
        positions = self._last_backend['positions']
        joints = self._return_joints
        rates = {j: self._rate_gripper if j == 'gripper'
                 else self._rate_joint for j in joints}
        if rates != self._return_rates:
            # A lower rate during a trajectory must also be honored. Extend
            # its deadline once for that change, never on each control tick.
            self._return_deadline = max(self._return_deadline,
                                        now + max(abs(positions[j]) / rates[j] for j in joints) + 30.)
            self._return_rates = rates
        if now > self._return_deadline:
            self._halt('回零超时，已停止', now, fault=True)
            return
        for joint in joints:
            tolerance = .5 if joint == 'gripper' else .2
            improvement = .05 if joint == 'gripper' else .02
            remaining = abs(positions[joint])
            if remaining < self._return_best[joint] - improvement:
                self._return_best[joint] = remaining
                self._return_progress_times[joint] = now
            if remaining > tolerance and now - self._return_progress_times[joint] > 5.:
                self._halt(f'{joint} 回零反馈连续 5 秒未接近零位，已停止', now, fault=True)
                return
        # Validate every axis before publishing one complete arm+gripper frame.
        # Mixed partial frames are never sent, even if a later axis fails.
        command, velocities = {}, {}
        bounds = self._limits()
        for joint in joints:
            command[joint], velocities[joint] = self._bounded_step(
                joint, positions[joint], 0., self._command[joint],
                self._return_velocities[joint], self._return_rates[joint], dt,
                limits=bounds)
        remaining_fraction = max((abs(positions[j]) / self._return_initial[j] for j in joints
                                  if self._return_initial[j] > 0), default=0.)
        self._return_progress = max(0., min(.999, 1. - remaining_fraction))
        settled = (all(abs(command[j]) < .005 for j in joints)
                   and all(abs(positions[j]) <= (.5 if j == 'gripper' else .2) for j in joints))
        if settled:
            stamps = (self._last_backend['positions_time'],)
            if 'gripper' in joints:
                # JointState's header reflects the arm packets; its gripper
                # width may still be cached. Count a new settled observation
                # only after both independent sources have advanced.
                stamps += (self._last_backend['gripper_time'],)
            if self._return_settled_samples == 0:
                self._return_settled_since = now
            if (self._return_settled_stamp is None or
                    all(stamp > old for stamp, old in zip(stamps, self._return_settled_stamp))):
                self._return_settled_samples += 1
                self._return_settled_stamp = stamps
        else:
            self._return_settled_samples = 0
            self._return_settled_stamp = None
        if settled and self._return_settled_samples >= 3 and now - self._return_settled_since >= .1:
            if not self._publish_hold(now, 'all'):
                self._halt('回零完成时无法确认保持位置', now, fault=True)
                return
            self._return_joints = ()
            self._return_velocities = {}
            self._return_progress = 1.
            self._return_status = '回零完成'
            self._motion_kind = None
            self._state = 'READY'
            self._last_activity = now
            self._note('回零完成，已按实测位置保持使能')
            return
        self.backend.publish(command)
        self._command = command
        self._return_velocities = velocities

    def tick(self, now=None):
        """One deterministic worker step. Tests call this without starting threads."""
        now = self.clock() if now is None else now
        with self._mutex:
            self.backend.poll(now)
            self._last_backend = self.backend.snapshot()
            elapsed = PERIOD if self._last_tick is None else now - self._last_tick
            self._last_tick = now
            # Process stop/release requests before any service completion or motion.
            for _ in range(250):
                try:
                    name, args = self._commands.get_nowait()
                except queue.Empty:
                    break
                try:
                    self._handle_command(name, args, now)
                except (ValueError, TypeError, KeyError) as exc:
                    self.logs.put('操作未执行：' + str(exc))
                    self._detail = str(exc)
                    if name in ('target', 'rates') and (self._active or self._state == 'RETURNING'):
                        self._halt('输入无效：' + str(exc), now, fault=True)
            # Cancel before handling a delayed close result that could otherwise
            # continue an enable/mode operation after the GUI has stopped responding.
            if self._state in ('READY', 'DRAGGING', 'RETURNING', 'MOVING', 'OPENING', 'BUSY', 'GRAVITY_STARTING', 'GRAVITY'):
                reason = ''
                if now - self._last_heartbeat > GUI_TIMEOUT:
                    reason = '界面心跳超时'
                if elapsed > .2 or elapsed < 0:
                    reason = '控制循环延迟过大'
                enabling_arm = (
                    self._state == 'BUSY'
                    and self._operation == ('unlock', None)
                    and (any(p['kind'] == 'start_enable' for p in self._pending.values())
                         or (self._feedback_wait is not None and self._feedback_wait['kind'] == 'start_enable'))
                )
                if not reason and self._operation == ('unlock', None):
                    reason = manual_start_error(self._last_backend, now, enable_in_flight=enabling_arm)
                if (not reason and self._state == 'BUSY' and self._operation
                        and self._operation[0] in ('mode', 'end_teaching')):
                    reason = mode_transition_error(
                        self._last_backend, now, end_teaching=self._operation[0] == 'end_teaching')
                if (not reason and self._state == 'BUSY' and self._operation
                        and self._operation[0] in ('release_gripper', 'calibrate_gripper')):
                    reason = gripper_setup_error(
                        self._last_backend, now, calibrate=self._operation[0] == 'calibrate_gripper',
                        transition=True)
                if reason:
                    self._halt(reason, now, fault=True)
            for _ in range(100):
                try:
                    event = self.backend.events.get_nowait()
                except queue.Empty:
                    break
                self._handle_result(event, now)
            for token, pending in list(self._pending.items()):
                if now > pending['deadline']:
                    self._pending.pop(token, None)
                    if pending['epoch'] != self._epoch:
                        continue
                    if pending['kind'] in ('close', 'action_close', 'gripper_close', 'start_close'):
                        self._gate_closed = False
                        self._operation = None
                        self._state = 'FAULT'
                        self._note('关闭控制入口超时；请检查驱动与真实状态')
                    elif pending['kind'] == 'stop':
                        self._state = 'FAULT'
                        self._note('停止服务超时；请检查真实机械臂状态')
                    else:
                        self._halt('操作服务超时', now, fault=True)
            self._check_feedback_wait(now)
            self._tick_gravity(now)
            if self._state in ('READY', 'DRAGGING', 'RETURNING', 'MOVING', 'OPENING'):
                reason = (readiness_error(self._last_backend, now,
                                          gripper=configured_gripper(self._last_backend),
                                          allow_disabled_gripper=True)
                          if self._operation == ('unlock', None)
                          else readiness_error(self._last_backend, now,
                                               gripper=(self._active == 'gripper' or
                                                        self._state == 'RETURNING' and
                                                        'gripper' in self._return_joints)))
                if now - self._last_heartbeat > GUI_TIMEOUT:
                    reason = '界面心跳超时'
                if elapsed > .2 or elapsed < 0:
                    reason = '控制循环延迟过大'
                if (self._active or self._state == 'MOVING') and now - self._motion_start > 90:
                    reason = '本次持续操作超过 90 秒，请松开后重试'
                if self._state == 'READY' and now - self._last_activity > 60:
                    reason = '手动控制空闲超过 60 秒'
                if reason:
                    self._halt(reason, now, fault=True)
            if self._state == 'DRAGGING' and self._active:
                try:
                    self._follow(now, max(.001, min(PERIOD * 2, elapsed)))
                except Exception as exc:
                    self._halt('运动发送失败：' + str(exc), now, fault=True)
            elif self._state == 'MOVING':
                try:
                    self._follow_move_joints(now, max(.001, min(PERIOD * 2, elapsed)))
                except Exception as exc:
                    self._halt('目标位姿运动失败：' + str(exc), now, fault=True)
            elif self._state == 'RETURNING':
                try:
                    self._follow_return_zero(now, max(.001, min(PERIOD * 2, elapsed)))
                except Exception as exc:
                    self._halt('回零运动失败：' + str(exc), now, fault=True)
