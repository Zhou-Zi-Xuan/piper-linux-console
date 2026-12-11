"""Offline behavioural tests; no ROS, CAN or physical robot required."""
import copy
import math
from pathlib import Path
import queue
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piperx_controller import ARM_JOINTS, Controller, gripper_setup_error, mode_readiness_error, readiness_error, teaching_exit_error


class FakeClock:
    def __init__(self): self.now = 100.
    def __call__(self): return self.now


class FakeBackend:
    def __init__(self, clock, auto_reply=True):
        self.clock = clock
        self.auto_reply = auto_reply
        self.events = queue.Queue()
        self.calls = []
        self.published = []
        self.refresh = True
        self.track = True
        self.s = dict(positions=dict(zip(ARM_JOINTS, (10., 25., -40., 20., 5., -10.)), gripper=50.),
                      arm={'ctrl_mode': '1', 'arm_status': '0', 'err_status': '0', 'mode_feedback': '1'},
                      motors=dict.fromkeys(ARM_JOINTS, True),
                      motor_details={j: {'level': 0} for j in ARM_JOINTS},
                      gripper_enabled=True, gripper_values={'mode': 'width', 'homing_status': 'true', 'level': 0},
                      tcp=None, tcp_time=clock(),
                      config={'arm_type': 'piper_x', 'fast_mode': False, 'auto_enable': False,
                              'mode_error': '', 'resolved_fw_version': 'v189'}, graph_error='')
        self.poll(clock())

    def poll(self, now):
        if self.refresh:
            for key in ('positions_time', 'arm_time', 'motors_time', 'gripper_time', 'config_time', 'graph_time'):
                self.s[key] = now

    def snapshot(self): return copy.deepcopy(self.s)

    def _call(self, action, value, token):
        self.calls.append((action, value, token))
        if self.auto_reply:
            self.events.put(('result', token, True, 'ok'))

    def set_gate(self, value, token): self._call('gate', value, token)
    def set_enabled(self, value, token): self._call('enable', value, token)
    def switch_mode(self, value, token): self._call('mode', value, token)
    def end_teaching(self, token): self._call('end_teaching', None, token)
    def release_gripper(self, token): self._call('release_gripper', None, token)
    def calibrate_gripper(self, token): self._call('calibrate_gripper', None, token)
    def stop(self, token): self._call('stop', None, token)
    def close(self): self.calls.append(('close_backend', None, None))

    def publish(self, positions):
        assert set(positions) in (set(ARM_JOINTS), {'gripper'}, set(ARM_JOINTS) | {'gripper'})
        assert all(math.isfinite(p) for p in positions.values())
        self.published.append(positions.copy())
        if self.track:
            self.s['positions'].update(positions)


@pytest.fixture
def rig():
    clock = FakeClock()
    backend = FakeBackend(clock)
    control = Controller(backend, clock)
    return clock, backend, control


def step(rig, n=1, heartbeat=True):
    clock, backend, control = rig
    for _ in range(n):
        clock.now += .02
        if heartbeat: control.heartbeat()
        control.tick()


def ready(rig):
    control = rig[2]
    control.unlock()
    step(rig)
    assert control.snapshot()['state'] == 'READY'


def test_startup_is_passive_and_can_close(rig):
    step(rig, 4)
    assert rig[1].calls == []
    assert rig[1].published == []
    assert rig[2].snapshot()['can_close']


def test_snapshot_distinguishes_queued_request_from_completed_idle(rig):
    control = rig[2]
    assert control.snapshot()['commands_pending'] is False
    control.unlock()
    assert control.snapshot()['state'] == 'LOCKED'
    assert control.snapshot()['commands_pending'] is True
    assert rig[1].calls == []
    step(rig)
    assert control.snapshot()['state'] == 'READY'
    assert control.snapshot()['commands_pending'] is False
    control.lock()
    assert control.snapshot()['commands_pending'] is True
    step(rig)
    assert control.snapshot()['state'] == 'LOCKED'
    assert control.snapshot()['commands_pending'] is False


def test_full_six_joint_target_preserves_nonselected_axes(rig):
    ready(rig)
    before = rig[1].s['positions'].copy()
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 60.)
    step(rig, 100)
    messages = rig[1].published
    assert len(messages) == 100
    assert set(messages[-1]) == set(ARM_JOINTS)
    for joint in ARM_JOINTS:
        if joint != 'joint4':
            assert all(m[joint] == before[joint] for m in messages)
    assert 35 < messages[-1]['joint4'] < 55
    velocities = [(b['joint4'] - a['joint4']) / .02 for a, b in zip(messages, messages[1:])]
    from piperx_controller import DEFAULT_JOINT_RATE_DEG_S
    assert max(velocities) <= DEFAULT_JOINT_RATE_DEG_S + 1e-8
    assert max(abs(b - a) / .02 for a, b in zip(velocities, velocities[1:])) <= 20. + 1e-6


def test_release_holds_latest_actual_and_does_not_rebound(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 50.)
    step(rig, 20)
    actual = rig[1].s['positions'].copy()
    rig[2].end_drag()
    step(rig)
    assert rig[1].published[-1] == {j: actual[j] for j in ARM_JOINTS}
    count = len(rig[1].published)
    step(rig, 10)
    assert len(rig[1].published) == count
    assert rig[2].snapshot()['state'] == 'READY'
    assert rig[2].snapshot()['targets']['joint4'] == actual['joint4']


def test_feedback_loss_closes_gate_never_disables(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 50.)
    step(rig, 5)
    rig[1].refresh = False
    step(rig, 30)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert any(c[:2] == ('gate', False) for c in rig[1].calls)
    assert any(c[0] == 'stop' for c in rig[1].calls)
    assert not any(c[0] == 'enable' for c in rig[1].calls)


def test_gui_freeze_is_detected_by_independent_worker(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 50.)
    step(rig, 2)
    step(rig, 20, heartbeat=False)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert any(c[:2] == ('gate', False) for c in rig[1].calls)


def test_worker_stall_never_replays_old_target(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 50.)
    step(rig, 2)
    rig[0].now += .3
    rig[2].heartbeat()
    rig[2].tick()
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert rig[1].published[-1]['joint4'] == rig[1].s['positions']['joint4']


def test_cancelled_late_open_is_closed_again(rig):
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    open_token = rig[1].calls[-1][2]
    rig[2].lock('取消')
    step(rig)
    first_close = rig[1].calls[-1][2]
    rig[1].events.put(('result', first_close, True, ''))
    step(rig)
    rig[1].events.put(('result', open_token, True, ''))
    step(rig)
    assert rig[1].calls[-1][0:2] == ('gate', False)
    assert rig[1].calls[-1][2] != first_close
    assert rig[2].snapshot()['state'] != 'READY'
    assert not rig[1].published


def test_cancelled_gate_close_never_continues_enable(rig):
    rig[1].auto_reply = False
    rig[2].enable(False)
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[2].hold()
    step(rig)
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert not any(c[0] == 'enable' for c in rig[1].calls)


def test_enable_waits_for_actual_new_feedback(rig):
    rig[2].enable(False)
    step(rig)
    assert any(c[:2] == ('enable', False) for c in rig[1].calls)
    assert rig[2].snapshot()['state'] == 'BUSY'
    step(rig, 3)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['motors'] = dict.fromkeys(ARM_JOINTS, False)
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert rig[2].snapshot()['can_close']


def test_busy_action_does_not_allow_mode_or_motion(rig):
    rig[1].auto_reply = False
    rig[2].enable(False)
    rig[2].mode(0)
    rig[2].begin_drag('joint4')
    step(rig)
    assert len(rig[1].calls) == 1
    assert not rig[1].published


@pytest.mark.parametrize('target', [float('nan'), float('inf'), -1000, 1000])
def test_invalid_targets_are_not_published(rig, target):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', target)
    step(rig)
    assert all(p['joint4'] == 20 for p in rig[1].published)


def test_conflicting_publisher_stops_session(rig):
    ready(rig)
    rig[1].s['graph_error'] = '另一个控制器正在发布'
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published


def test_gripper_only_command_and_mode_guard(rig):
    ready(rig)
    rig[2].begin_drag('gripper')
    rig[2].set_target('gripper', 70.)
    step(rig, 3)
    assert all(set(p) == {'gripper'} for p in rig[1].published)
    rig[1].s['gripper_values']['mode'] = 'angle'
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'


def test_stationary_feedback_never_accumulates_unbounded_lead(rig):
    rig[1].track = False
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 80.)
    step(rig, 250)
    assert max(p['joint4'] for p in rig[1].published) <= 22. + 1e-8


def test_mit_mode_is_not_accepted_as_manual_ready(rig):
    rig[1].s['arm']['mode_feedback'] = '6'
    rig[2].unlock()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].calls


def test_exit_does_not_disable_motors(rig):
    ready(rig)
    assert not rig[2].close()
    step(rig, 2)
    assert rig[2].close()
    assert not any(c[0] == 'enable' for c in rig[1].calls)


def test_late_open_sends_new_close_even_when_previous_close_pending(rig):
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    open_token = rig[1].calls[-1][2]
    rig[2].lock('取消')
    step(rig)
    first_close = rig[1].calls[-1][2]
    rig[1].events.put(('result', open_token, True, ''))
    step(rig)
    assert rig[1].calls[-1][:2] == ('gate', False)
    assert rig[1].calls[-1][2] != first_close


def test_explicit_hold_in_monitor_only_requests_hold_without_enable(rig):
    rig[2].hold()
    step(rig)
    assert any(c[0] == 'stop' for c in rig[1].calls)
    assert any(c[:2] == ('gate', False) for c in rig[1].calls)
    assert not any(c[0] == 'enable' for c in rig[1].calls)
    assert rig[1].published[-1] == {j: rig[1].s['positions'][j] for j in ARM_JOINTS}


def test_hold_does_not_seize_non_can_control(rig):
    rig[1].s['arm']['ctrl_mode'] = '2'
    rig[2].hold()
    step(rig)
    assert not any(c[0] == 'stop' for c in rig[1].calls)
    assert not rig[1].published


def test_unselected_joint_drift_halts_all_joint_stream(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 50.)
    step(rig, 4)
    rig[1].s['positions']['joint1'] += 4.
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'


@pytest.mark.parametrize('fault', [{'level': 2}, {'level': 0, 'collision_tripped': 'true'}])
def test_per_motor_fault_blocks_ready(rig, fault):
    rig[1].s['motor_details']['joint4'] = fault
    rig[2].unlock()
    step(rig)
    assert not rig[1].calls
    assert rig[2].snapshot()['state'] == 'LOCKED'


def test_unknown_motion_mode_blocks_ready(rig):
    rig[1].s['arm']['mode_feedback'] = '255'
    rig[2].unlock()
    step(rig)
    assert not rig[1].calls


def test_invalid_input_during_motion_stops_old_target(rig):
    ready(rig)
    rig[2].begin_drag('joint4')
    rig[2].set_target('joint4', 70.)
    step(rig, 5)
    rig[2].set_target('joint4', float('nan'))
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    count = len(rig[1].published)
    step(rig, 5)
    assert len(rig[1].published) == count


def test_gui_timeout_cancels_pending_enable_before_close_ack(rig):
    rig[1].auto_reply = False
    rig[2].enable(False)
    step(rig)
    action_close = rig[1].calls[-1][2]
    step(rig, 20, heartbeat=False)
    rig[1].events.put(('result', action_close, True, ''))
    step(rig)
    assert not any(c[0] == 'enable' for c in rig[1].calls)
    assert rig[2].snapshot()['state'] == 'FAULT'


def test_timed_out_enable_blocks_close_and_new_operations_until_real_reply(rig):
    rig[1].auto_reply = False
    rig[2].enable(False)
    step(rig)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    action_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][:2] == ('enable', False)
    step(rig, 505)
    # Acknowledge the remedial gate close after timeout.
    close_token = rig[1].calls[-1][2]
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert not rig[2].snapshot()['can_close']
    before = len(rig[1].calls)
    rig[2].enable(True)
    rig[2].mode(0)
    step(rig)
    assert len(rig[1].calls) == before
    rig[1].events.put(('result', action_token, True, 'late completion'))
    step(rig)
    assert rig[2].snapshot()['can_close']
    assert rig[2].snapshot()['state'] == 'FAULT'


@pytest.mark.parametrize('auto_enable', [True, None])
def test_driver_auto_enable_must_be_explicitly_false(rig, auto_enable):
    rig[1].s['config']['auto_enable'] = auto_enable
    rig[2].unlock()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].calls


def configure_ended_teaching_with_unset_speed(rig):
    rig[1].s['config'].update(speed_percent=0, error='驱动速度尚未设置', mode_error='')
    rig[1].s['arm'].update(ctrl_mode='2', teach_status='2')


def test_mode_switch_is_not_blocked_by_movement_speed_setting(rig):
    configure_ended_teaching_with_unset_speed(rig)
    assert readiness_error(rig[1].s, rig[0]()) == '驱动速度尚未设置'
    assert mode_readiness_error(rig[1].s, rig[0]()) == ''
    assert rig[2].snapshot()['mode_switch_ready']
    rig[2].mode(1)
    step(rig)
    assert [call[:2] for call in rig[1].calls] == [('gate', False), ('mode', 1)]
    assert not rig[1].published
    assert rig[2].snapshot()['state'] == 'BUSY'
    assert not rig[2].snapshot()['mode_switch_ready']
    # Service completion alone never establishes the new controller mode.
    step(rig, 3)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['arm']['ctrl_mode'] = '1'
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].published
    # Movement remains blocked until its own speed prerequisite is corrected.
    before = len(rig[1].calls)
    rig[2].unlock()
    step(rig)
    assert len(rig[1].calls) == before
    assert rig[2].snapshot()['readiness_error'] == '驱动速度尚未设置'


@pytest.mark.parametrize('current,target', [(0, 1), (1, 0), (2, 0)])
def test_mode_only_routes_never_publish_positions_or_change_enable(rig, current, target):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['arm']['ctrl_mode'] = str(current)
    rig[2].mode(target)
    step(rig)
    assert [call[:2] for call in rig[1].calls] == [('gate', False), ('mode', target)]
    assert not rig[1].published


@pytest.mark.parametrize('firmware', ['v188', 'v189'])
def test_ended_teaching_mit_feedback_allows_mode_recovery_only(rig, firmware):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['config'].update(error='', resolved_fw_version=firmware)
    rig[1].s['arm']['mode_feedback'] = '6'
    assert mode_readiness_error(rig[1].s, rig[0]()) == ''
    rig[2].mode(1)
    step(rig)
    assert [call[:2] for call in rig[1].calls] == [('gate', False), ('mode', 1)]
    assert not rig[1].published
    rig[1].s['arm']['ctrl_mode'] = '1'
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert 'MIT' in rig[2].snapshot()['readiness_error']
    before = len(rig[1].calls)
    rig[2].unlock()
    step(rig)
    assert len(rig[1].calls) == before
    assert not rig[1].published


@pytest.mark.parametrize('control,motion', [(0, 6), (1, 6), (2, 4)])
def test_mit_recovery_exception_does_not_apply_outside_ended_v2_teaching(rig, control, motion):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['arm'].update(ctrl_mode=str(control), mode_feedback=str(motion))
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert 'MIT' in rig[2].snapshot()['mode_error']


@pytest.mark.parametrize('teach', [None, '0', '1', '3', '4', '5', '6', '7', '255'])
def test_active_or_unconfirmed_teaching_cannot_be_taken_over(rig, teach):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['arm']['teach_status'] = teach
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert not rig[1].published
    assert '结束示教' in rig[2].snapshot()['mode_error']
    assert not rig[2].snapshot()['mode_switch_ready']


@pytest.mark.parametrize('mode', ['3', '4', '5', '6', '7', '255'])
def test_mode_switch_cannot_take_over_other_control_sources(rig, mode):
    rig[1].s['arm']['ctrl_mode'] = mode
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert '不能由本面板接管' in rig[2].snapshot()['mode_error']


@pytest.mark.parametrize('key,value', [('mode_error', '驱动 CAN 接口不一致'),
                                      ('resolved_fw_version', 'v183'),
                                      ('auto_enable', True), ('fast_mode', True),
                                      ('arm_type', 'nero'), ('use_sim_time', True)])
def test_mode_switch_keeps_identity_and_safety_configuration_guards(rig, key, value):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['config'][key] = value
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert rig[2].snapshot()['mode_error']


def test_mode_configuration_must_be_explicitly_verified(rig):
    rig[1].s['config'].pop('mode_error')
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert '尚未确认' in rig[2].snapshot()['mode_error']


def test_mode_switch_retains_motor_fault_and_source_freshness_guards(rig):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['motor_details']['joint3'] = {'level': 2}
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert 'J3' in rig[2].snapshot()['mode_error']
    rig[1].s['motor_details']['joint3'] = {'level': 0}
    rig[1].refresh = False
    step(rig, 30)
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls
    assert '超时' in rig[2].snapshot()['mode_error']


def test_teaching_restarts_while_closing_gate_cancels_mode_action(rig):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].auto_reply = False
    rig[2].mode(1)
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[1].s['arm']['teach_status'] = '1'
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert all(call[:2] == ('gate', False) for call in rig[1].calls)
    assert not rig[1].published
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert '示教状态发生变化' in rig[2].snapshot()['detail']


def test_cancelled_mode_gate_reply_never_switches_mode(rig):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].auto_reply = False
    rig[2].mode(1)
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[2].lock('窗口失焦')
    step(rig)
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert not any(call[0] in ('mode', 'enable', 'stop') for call in rig[1].calls)
    assert not rig[1].published


def configure_active_teaching(rig, *, arm_status='11', motion='6', firmware='v189'):
    rig[1].s['config'].update(speed_percent=0, error='驱动速度尚未设置',
                             mode_error='', resolved_fw_version=firmware)
    rig[1].s['arm'].update(ctrl_mode='2', teach_status='1',
                          arm_status=arm_status, mode_feedback=motion)


@pytest.mark.parametrize('arm_status,motion,firmware', [('0', '1', 'v188'), ('11', '6', 'v189')])
def test_explicit_teaching_exit_closes_gate_and_waits_for_new_can_feedback(rig, arm_status, motion, firmware):
    configure_active_teaching(rig, arm_status=arm_status, motion=motion, firmware=firmware)
    step(rig)
    assert rig[2].snapshot()['teaching_exit_ready']
    assert not rig[2].snapshot()['mode_switch_ready']
    rig[2].end_teaching()
    step(rig)
    assert [call[:2] for call in rig[1].calls] == [('gate', False), ('end_teaching', None)]
    assert not rig[2].snapshot()['teaching_exit_ready']
    assert rig[2].snapshot()['state'] == 'BUSY'
    assert not rig[1].published
    # Neither RPC completion nor an intermediate ended-teach/Standby report
    # proves the requested final CAN state.
    step(rig, 2)
    rig[1].s['arm'].update(teach_status='2', arm_status='0', ctrl_mode='0')
    step(rig)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['arm']['ctrl_mode'] = '1'
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].published
    assert rig[2].snapshot()['readiness_error'] == '驱动速度尚未设置'
    if motion == '6':
        rig[1].s['config']['error'] = ''
        step(rig)
        assert 'MIT' in rig[2].snapshot()['readiness_error']
    before = len(rig[1].calls)
    rig[2].unlock()
    step(rig)
    assert len(rig[1].calls) == before


@pytest.mark.parametrize('change', [
    {'ctrl_mode': '0'}, {'ctrl_mode': '1'}, {'teach_status': '0'},
    {'teach_status': '2'}, {'teach_status': '3'}, {'teach_status': '4'},
    {'arm_status': '1'}, {'arm_status': '12'}, {'err_status': '1'},
    {'mode_feedback': '4'}, {'mode_feedback': '255'},
])
def test_teaching_exit_cannot_run_for_playback_other_owners_or_faults(rig, change):
    configure_active_teaching(rig)
    rig[1].s['arm'].update(change)
    assert teaching_exit_error(rig[1].s, rig[0]())
    rig[2].end_teaching()
    step(rig)
    assert not rig[1].calls
    assert not rig[1].published
    assert not rig[2].snapshot()['teaching_exit_ready']


@pytest.mark.parametrize('issue', ['motor', 'stale', 'graph', 'identity'])
def test_teaching_exit_retains_feedback_and_identity_guards(rig, issue):
    configure_active_teaching(rig)
    if issue == 'motor':
        rig[1].s['motor_details']['joint2'] = {'level': 2}
    elif issue == 'stale':
        rig[1].refresh = False
        rig[1].s['positions_time'] -= 1.
    elif issue == 'graph':
        rig[1].s['graph_error'] = '另一个控制器正在发布'
    else:
        rig[1].s['config']['mode_error'] = '驱动 CAN 接口不一致'
    rig[2].end_teaching()
    step(rig)
    assert not rig[1].calls
    assert not rig[1].published


def test_teaching_exit_revalidates_recording_state_after_gate_closes(rig):
    configure_active_teaching(rig)
    rig[1].auto_reply = False
    rig[2].end_teaching()
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[1].s['arm'].update(teach_status='3', arm_status='0')
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert all(call[:2] == ('gate', False) for call in rig[1].calls)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published


def test_cancelled_teaching_exit_never_follows_late_gate_reply(rig):
    configure_active_teaching(rig)
    rig[1].auto_reply = False
    rig[2].end_teaching()
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[2].lock('窗口失焦')
    step(rig)
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert all(call[0] == 'gate' for call in rig[1].calls)
    assert not rig[1].published


def test_teaching_exit_timeout_keeps_hardware_operation_pending_until_real_reply(rig):
    configure_active_teaching(rig)
    rig[1].auto_reply = False
    rig[2].end_teaching()
    step(rig)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    action_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][:2] == ('end_teaching', None)
    step(rig, 755)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    assert not rig[2].snapshot()['can_close']
    assert not rig[2].snapshot()['teaching_exit_ready']
    before = len(rig[1].calls)
    rig[2].end_teaching()
    step(rig)
    assert len(rig[1].calls) == before
    rig[1].events.put(('result', action_token, True, 'late completion'))
    step(rig)
    assert rig[2].snapshot()['can_close']
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
@pytest.mark.parametrize('reason', ['lock', 'heartbeat', 'timeout'])
def test_mode_cancellation_signals_worker_and_never_continues_from_late_result(rig, action, reason):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
    rig[1].auto_reply = False
    cancellations = []
    rig[1].cancel_mode = lambda: cancellations.append('cancelled')
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    action_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][0] == action
    if reason == 'lock':
        rig[2].lock('窗口失焦')
        step(rig)
    elif reason == 'heartbeat':
        step(rig, 20, heartbeat=False)
    else:
        step(rig, 755)
    assert cancellations == ['cancelled']
    count = len(rig[1].calls)
    rig[1].events.put(('result', action_token, True, 'late completion'))
    step(rig)
    assert len(rig[1].calls) == count
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
def test_cancel_before_gate_ack_signals_worker_without_starting_mode_action(rig, action):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
    rig[1].auto_reply = False
    cancellations = []
    rig[1].cancel_mode = lambda: cancellations.append('cancelled')
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[2].lock('取消模式操作')
    step(rig)
    rig[1].events.put(('result', close_token, True, ''))
    step(rig)
    assert cancellations == ['cancelled']
    assert all(call[0] == 'gate' for call in rig[1].calls)
    assert not rig[1].published


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
@pytest.mark.parametrize('failure', ['graph_stale', 'motor_stale', 'positions_stale', 'arm_stale',
                                    'config_stale', 'competitor', 'motor_fault', 'arm_fault',
                                    'wrong_identity', 'foreign_owner', 'playback'])
def test_mode_transition_safety_changes_cancel_the_running_worker(rig, action, failure):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
    rig[1].auto_reply = False
    cancellations = []
    rig[1].cancel_mode = lambda: cancellations.append('cancelled')
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][0] == action
    before = len(rig[1].calls)
    stale_fields = {'graph_stale': ('graph_time', 3), 'motor_stale': ('motors_time', 2),
                    'positions_stale': ('positions_time', 1), 'arm_stale': ('arm_time', 2),
                    'config_stale': ('config_time', 11)}
    if failure in stale_fields:
        rig[1].refresh = False
        field, age = stale_fields[failure]
        rig[1].s[field] -= age
    elif failure == 'competitor':
        rig[1].s['graph_error'] = '另一个控制器正在发布'
    elif failure == 'motor_fault':
        rig[1].s['motor_details']['joint4'] = {'level': 2}
    elif failure == 'arm_fault':
        rig[1].s['arm']['err_status'] = '1'
    elif failure == 'wrong_identity':
        rig[1].s['config']['arm_type'] = 'nero'
    elif failure == 'foreign_owner':
        rig[1].s['arm'].update(ctrl_mode='3', arm_status='0')
    else:
        rig[1].s['arm'].update(arm_status='12', teach_status='3')
    step(rig)
    assert cancellations == ['cancelled']
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert all(call[:2] == ('gate', False) for call in rig[1].calls[before:])
    # A late successful return never continues the cancelled operation.
    count = len(rig[1].calls)
    rig[1].events.put(('result', token, True, 'late completion'))
    step(rig)
    assert len(rig[1].calls) == count
    assert not rig[1].published


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
def test_mode_transition_allows_expected_intermediate_states_without_motion(rig, action):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
        rig[1].s['arm']['mode_feedback'] = '6'
    rig[1].auto_reply = False
    cancellations = []
    rig[1].cancel_mode = lambda: cancellations.append('cancelled')
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    rig[1].events.put(('result', rig[1].calls[-1][2], True, ''))
    step(rig)
    token = rig[1].calls[-1][2]
    for source, teaching, status, motion in [('2', '2', '0', '6'), ('0', '2', '0', '6'),
                                            ('1', '2', '0', '6'), ('1', '2', '0', '1')]:
        rig[1].s['arm'].update(ctrl_mode=source, teach_status=teaching,
                              arm_status=status, mode_feedback=motion)
        step(rig)
        assert rig[2].snapshot()['state'] == 'BUSY'
        assert not cancellations
        assert not rig[1].published
    rig[1].events.put(('result', token, True, 'confirmed'))
    step(rig, 2)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert rig[2].snapshot()['readiness_error'] == '驱动速度尚未设置'
    assert not cancellations
    assert not rig[1].published


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
def test_screenshot_joint3_pose_allows_mode_recovery_without_joint_targets(rig, action):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
        rig[1].s['arm']['mode_feedback'] = '6'
    rig[1].s['positions'].update(joint1=-2., joint2=2.1, joint3=6.0,
                                joint4=36., joint5=-1.2, joint6=6.6)
    step(rig)
    snapshot = rig[2].snapshot()
    assert '速度' in snapshot['readiness_error']
    assert snapshot['teaching_exit_ready' if action == 'end_teaching' else 'mode_switch_ready']
    blockers = {issue['key']: issue for issue in snapshot['blockers']}
    assert {'configuration', 'control_mode', 'position_joint3', 'motion_mode'} <= blockers.keys()
    assert '+6.0°' in blockers['position_joint3']['detail']
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    expected = ('mode', 1) if action == 'mode' else ('end_teaching', None)
    assert [call[:2] for call in rig[1].calls] == [('gate', False), expected]
    rig[1].s['arm'].update(ctrl_mode='0', teach_status='2', arm_status='0')
    step(rig)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['arm'].update(ctrl_mode='1', mode_feedback='1')
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].published
    assert not any(call[0] in ('enable', 'stop') for call in rig[1].calls)


def test_zero_residual_allows_control_hold_and_return_with_valid_targets(rig):
    _, backend, control = rig
    backend.track = False
    backend.s['positions'].update(joint3=.14, joint2=-.14)
    ready(rig)
    control.begin_drag('joint1')
    control.set_target('joint1', 11.)
    step(rig, 3)
    control.end_drag()
    step(rig)
    assert control.snapshot()['state'] == 'READY'
    control.return_zero()
    step(rig, 3)
    assert control.snapshot()['state'] == 'RETURNING'
    assert backend.published
    assert all(frame['joint2'] == frame['joint3'] == 0 for frame in backend.published)
    assert control.snapshot()['backend']['positions']['joint3'] == .14


def test_outside_target_range_still_blocks_motion_with_actionable_value(rig):
    rig[1].s['positions']['joint3'] = 6.0
    step(rig)
    issue = rig[2].snapshot()['readiness_error']
    assert 'J3 实测 +6.0°' in issue
    assert '[-170°, 0°]' in issue
    assert '原示教流程' in issue
    rig[2].unlock()
    rig[2].begin_drag('joint1')
    rig[2].set_target('joint1', 20.)
    step(rig)
    assert rig[1].calls == []
    assert rig[1].published == []


@pytest.mark.parametrize('action', ['mode', 'end_teaching'])
@pytest.mark.parametrize('failure', ['nan', 'missing', 'stale', 'arm_fault', 'motor_fault'])
def test_mode_range_exception_retains_real_feedback_and_fault_guards(rig, action, failure):
    if action == 'end_teaching':
        configure_active_teaching(rig)
    else:
        configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['positions']['joint3'] = .9
    if failure == 'nan':
        rig[1].s['positions']['joint2'] = math.nan
    elif failure == 'missing':
        del rig[1].s['positions']['joint2']
    elif failure == 'stale':
        rig[1].refresh = False
        rig[1].s['positions_time'] -= 1.
    elif failure == 'arm_fault':
        rig[1].s['arm']['err_status'] = '1'
    else:
        rig[1].s['motor_details']['joint2']['level'] = 2
    if action == 'mode':
        rig[2].mode(1)
    else:
        rig[2].end_teaching()
    step(rig)
    assert rig[1].calls == []
    assert rig[1].published == []
    assert not rig[2].snapshot()['teaching_exit_ready' if action == 'end_teaching' else 'mode_switch_ready']


def test_connection_conflict_takes_priority_over_driver_speed_setting(rig):
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['graph_error'] = '检测到 2 个驱动，请只保留一个'
    step(rig)
    snapshot = rig[2].snapshot()
    assert snapshot['readiness_error'] == rig[1].s['graph_error']
    assert snapshot['mode_error'] == rig[1].s['graph_error']
    blockers = {issue['key']: issue for issue in snapshot['blockers']}
    assert '2 个驱动' in blockers['connection']['detail']
    assert '速度' in blockers['configuration']['detail']
    rig[2].mode(1)
    step(rig)
    assert not rig[1].calls


def test_configuration_is_still_checked_after_connection_conflict_clears(rig):
    rig[1].s['graph_error'] = '重复驱动'
    rig[1].s['config']['arm_type'] = 'piper'
    assert readiness_error(rig[1].s, rig[0]()) == '重复驱动'
    rig[1].s['graph_error'] = ''
    assert 'piper_x' in readiness_error(rig[1].s, rig[0]())
    rig[1].s['config']['arm_type'] = 'piper_x'
    rig[1].s['config_time'] -= 11
    assert '驱动配置' in readiness_error(rig[1].s, rig[0]())


def test_blockers_list_reports_simultaneous_issues_without_mutating_authorization(rig):
    from piperx_controller import control_blockers
    configure_ended_teaching_with_unset_speed(rig)
    rig[1].s['graph_error'] = '两个驱动'
    rig[1].s['positions']['joint3'] = 6.0
    rig[1].s['motors']['joint5'] = False
    rig[1].s['motor_details']['joint2']['level'] = 2
    before = copy.deepcopy(rig[1].s)
    expected_gate = readiness_error(rig[1].s, rig[0]())
    blockers = control_blockers(rig[1].s, rig[0]())
    assert {'connection', 'configuration', 'control_mode', 'position_joint3',
            'motor_joint2'} <= {item['key'] for item in blockers}
    assert len({item['key'] for item in blockers}) == len(blockers)
    assert all(set(item) == {'key', 'title', 'detail'} for item in blockers)
    assert rig[1].s == before
    assert readiness_error(rig[1].s, rig[0]()) == expected_gate
    assert not rig[1].calls and not rig[1].published


def test_blockers_do_not_present_stale_pose_or_mode_as_current(rig):
    from piperx_controller import control_blockers
    rig[1].s['positions']['joint3'] = .9
    rig[1].s['positions_time'] -= 1.
    rig[1].s['arm']['ctrl_mode'] = '2'
    rig[1].s['arm_time'] -= 2.
    rig[1].s['motors']['joint5'] = False
    rig[1].s['motors_time'] -= 2.
    blockers = {item['key']: item for item in control_blockers(rig[1].s, rig[0]())}
    assert {'positions_feedback', 'arm_feedback', 'motors_feedback'} <= blockers.keys()
    assert not {'position_joint3', 'control_mode', 'motors_enabled'} & blockers.keys()


def test_healthy_manual_control_has_no_display_blockers(rig):
    from piperx_controller import control_blockers
    assert readiness_error(rig[1].s, rig[0]()) == ''
    assert control_blockers(rig[1].s, rig[0]()) == []


def setup_unzeroed_gripper(rig, *, disabled=False):
    backend = rig[1]
    backend.s['driver_identity_ready'] = True
    backend.s['config'].update(effector_type='agx_gripper', speed_percent=0, error='速度配置为0')
    backend.s['arm'].update(ctrl_mode='0', teach_status='2')
    backend.s['positions'].update(gripper=98.6, joint3=.9)
    backend.s['gripper_enabled'] = not disabled
    backend.s['gripper_values'].update(driver_enable_status=str(not disabled).lower(), homing_status='false')
    step(rig)


def setup_gripper_request(rig, action):
    if action == 'release_gripper':
        rig[2].release_gripper()
    else:
        rig[2].calibrate_gripper(confirmed_closed=True)


def assert_only_gripper_setup(rig):
    assert not rig[1].published
    assert all(call[0] in ('gate', 'release_gripper', 'calibrate_gripper') for call in rig[1].calls)
    assert all(call[1] is False for call in rig[1].calls if call[0] == 'gate')


def test_gripper_release_closes_gate_and_waits_for_disabled_feedback(rig):
    setup_unzeroed_gripper(rig)
    assert rig[2].snapshot()['gripper_release_ready']
    assert not rig[2].snapshot()['gripper_calibration_ready']
    before_arm = {j: rig[1].s['positions'][j] for j in ARM_JOINTS}
    rig[2].release_gripper()
    step(rig)
    assert [c[:2] for c in rig[1].calls] == [('gate', False), ('release_gripper', None)]
    assert rig[2].snapshot()['state'] == 'BUSY'
    step(rig, 3)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['gripper_enabled'] = False
    rig[1].s['gripper_values']['driver_enable_status'] = 'false'
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert rig[2].snapshot()['can_close']
    assert rig[2].snapshot()['gripper_calibration_ready']
    assert rig[1].s['gripper_values']['homing_status'] == 'false'
    assert {j: rig[1].s['positions'][j] for j in ARM_JOINTS} == before_arm
    assert_only_gripper_setup(rig)


@pytest.mark.parametrize('confirmation', [False, None, 0, 1, 'true', [], {}])
def test_calibration_requires_exact_physical_zero_confirmation(rig, confirmation):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[2].calibrate_gripper(confirmed_closed=confirmation)
    step(rig)
    assert rig[1].calls == []
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert '明确确认' in rig[2].snapshot()['detail']


def test_calibration_default_has_no_confirmation(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[2].calibrate_gripper()
    step(rig)
    assert rig[1].calls == []


def test_calibration_never_silently_releases_an_enabled_gripper(rig):
    setup_unzeroed_gripper(rig)
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    assert rig[1].calls == []
    assert '先释放' in rig[2].snapshot()['detail']


def test_calibration_waits_for_new_zero_width_and_homing_without_enabling(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    assert rig[2].snapshot()['gripper_calibration_ready']
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    assert [c[:2] for c in rig[1].calls] == [('gate', False), ('calibrate_gripper', None)]
    assert rig[2].snapshot()['state'] == 'BUSY'
    # ACK/homing alone must not turn the former 98.6mm reading into success.
    rig[1].s['gripper_values']['homing_status'] = 'true'
    step(rig)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['positions']['gripper'] = .2
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert rig[2].snapshot()['can_close']
    assert rig[1].s['gripper_enabled'] is False
    assert '开始手动控制' in rig[2].snapshot()['detail']
    assert_only_gripper_setup(rig)


def test_zero_width_without_homing_does_not_confirm_calibration(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    rig[1].s['positions']['gripper'] = 0.
    step(rig, 3)
    assert rig[2].snapshot()['state'] == 'BUSY'
    assert_only_gripper_setup(rig)


def test_cached_gripper_feedback_cannot_confirm_calibration(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    rig[1].refresh = False
    rig[1].s['gripper_values']['homing_status'] = 'true'
    rig[1].s['positions']['gripper'] = 0.
    step(rig)
    assert rig[2].snapshot()['state'] == 'BUSY'
    rig[1].s['gripper_time'] = rig[0]()
    step(rig)
    assert rig[2].snapshot()['state'] == 'BUSY', 'cached width must not confirm'
    rig[1].s['positions_time'] = rig[0]()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert_only_gripper_setup(rig)


@pytest.mark.parametrize('action', ['release_gripper', 'calibrate_gripper'])
@pytest.mark.parametrize('failure', ['identity', 'effector', 'mode', 'fault', 'enabled_unknown',
                                     'raw_enable_unknown', 'raw_enable_mismatch', 'width_nan',
                                     'gripper_stale', 'position_missing', 'arm_fault', 'motor_fault'])
def test_gripper_setup_preconditions_prevent_writes(rig, action, failure):
    setup_unzeroed_gripper(rig, disabled=action == 'calibrate_gripper')
    s = rig[1].s
    if failure == 'identity': s['driver_identity_ready'] = False
    elif failure == 'effector': s['config']['effector_type'] = 'other'
    elif failure == 'mode': s['gripper_values']['mode'] = 'angle'
    elif failure == 'fault': s['gripper_values']['motor_overheating'] = 'true'
    elif failure == 'enabled_unknown': s['gripper_enabled'] = None
    elif failure == 'raw_enable_unknown': s['gripper_values'].pop('driver_enable_status')
    elif failure == 'raw_enable_mismatch': s['gripper_values']['driver_enable_status'] = str(not s['gripper_enabled']).lower()
    elif failure == 'width_nan': s['positions']['gripper'] = math.nan
    elif failure == 'gripper_stale':
        rig[1].refresh = False
        s['gripper_time'] = rig[0]() - 2.
    elif failure == 'position_missing': s['positions'].pop('joint1')
    elif failure == 'arm_fault': s['arm']['err_status'] = '1'
    elif failure == 'motor_fault': s['motor_details']['joint2']['level'] = 2
    setup_gripper_request(rig, action)
    step(rig)
    assert rig[1].calls == []
    assert not rig[2].snapshot()['gripper_calibration_ready' if action == 'calibrate_gripper' else 'gripper_release_ready']


@pytest.mark.parametrize('action', ['release_gripper', 'calibrate_gripper'])
def test_gripper_setup_revalidates_after_gate_close(rig, action):
    setup_unzeroed_gripper(rig, disabled=action == 'calibrate_gripper')
    rig[1].auto_reply = False
    setup_gripper_request(rig, action)
    step(rig)
    token = rig[1].calls[-1][2]
    rig[1].s['gripper_values']['driver_error_status'] = 'true'
    rig[1].events.put(('result', token, True, 'closed'))
    step(rig)
    assert not any(c[0] == action for c in rig[1].calls)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert_only_gripper_setup(rig)


@pytest.mark.parametrize('action', ['release_gripper', 'calibrate_gripper'])
@pytest.mark.parametrize('cancel', ['lock', 'heartbeat', 'stale', 'graph_conflict', 'timeout'])
def test_gripper_setup_cancels_running_subprocess_and_ignores_late_reply(rig, action, cancel):
    setup_unzeroed_gripper(rig, disabled=action == 'calibrate_gripper')
    rig[1].auto_reply = False
    cancellations = []
    rig[1].cancel_mode = lambda: cancellations.append(True)
    setup_gripper_request(rig, action)
    step(rig)
    gate_token = rig[1].calls[-1][2]
    rig[1].events.put(('result', gate_token, True, 'closed'))
    step(rig)
    hardware_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][0] == action
    if cancel == 'lock':
        rig[2].lock('取消设置')
        step(rig)
    elif cancel == 'heartbeat': step(rig, 20, heartbeat=False)
    elif cancel == 'stale':
        rig[1].refresh = False
        rig[1].s['gripper_time'] = rig[0]() - 2.
        step(rig)
    elif cancel == 'graph_conflict':
        rig[1].s['graph_error'] = '其他控制器'
        step(rig)
    else: step(rig, 751)
    assert cancellations
    assert not rig[2].snapshot()['can_close'], 'in-flight hardware response must remain tracked'
    rig[1].s['gripper_enabled'] = False
    rig[1].s['gripper_values'].update(driver_enable_status='false', homing_status='true')
    rig[1].s['positions']['gripper'] = 0.
    rig[1].events.put(('result', hardware_token, True, 'late'))
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert_only_gripper_setup(rig)


def test_gripper_calibration_rejects_missing_homing_status(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[1].s['gripper_values'].pop('homing_status')
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    assert rig[1].calls == []
    assert '零位状态未知' in rig[2].snapshot()['detail']


def test_setup_helpers_require_no_arm_enable_and_no_precalibration_width_limit(rig):
    setup_unzeroed_gripper(rig, disabled=True)
    rig[1].s['motors'] = dict.fromkeys(ARM_JOINTS, False)
    rig[1].s['positions']['gripper'] = -12.3
    step(rig)
    assert gripper_setup_error(rig[1].s, rig[0](), calibrate=True) == ''
    rig[2].calibrate_gripper(confirmed_closed=True)
    step(rig)
    assert any(c[0] == 'calibrate_gripper' for c in rig[1].calls)
    assert_only_gripper_setup(rig)


def combined_rig(rig, *, arm_enabled=True, gripper_enabled=True):
    backend = rig[1]
    backend.s['config']['effector_type'] = 'agx_gripper'
    backend.s['motors'] = dict.fromkeys(ARM_JOINTS, arm_enabled)
    backend.s['gripper_enabled'] = gripper_enabled
    backend.s['gripper_values'].update(driver_enable_status=str(gripper_enabled).lower(),
                                      homing_status='false')
    backend.s['positions']['gripper'] = 98.6
    step(rig)


def test_combined_start_already_enabled_accepts_unset_zero_without_targets(rig):
    combined_rig(rig)
    assert rig[2].snapshot()['manual_start_ready']
    assert not readiness_error(rig[1].s, rig[0](), gripper=True)
    rig[2].unlock()
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    assert [c[:2] for c in rig[1].calls] == [('gate', True)]
    assert rig[1].published == []
    assert rig[1].s['gripper_values']['homing_status'] == 'false'
    rig[2].begin_drag('gripper')
    rig[2].set_target('gripper', 90.)
    step(rig, 5)
    assert rig[1].published and all(set(command) == {'gripper'} for command in rig[1].published)
    assert all(90. <= command['gripper'] <= 98.6 for command in rig[1].published)
    assert not any(call[0] in ('enable', 'release_gripper', 'calibrate_gripper') for call in rig[1].calls)


def test_combined_start_activates_gripper_at_latest_measured_width_only(rig):
    combined_rig(rig, gripper_enabled=False)
    rig[1].auto_reply = False
    before_arm = {j: rig[1].s['positions'][j] for j in ARM_JOINTS}
    rig[2].unlock()
    step(rig)
    assert rig[2].snapshot()['manual_starting']
    assert rig[1].published == []
    token = rig[1].calls[-1][2]
    rig[1].s['positions']['gripper'] = 96.2
    rig[1].events.put(('result', token, True, 'gate open'))
    step(rig)
    assert rig[1].published == [{'gripper': 96.2}]
    assert rig[2].snapshot()['state'] == 'OPENING'
    assert rig[2].snapshot()['manual_starting']
    step(rig, 2)
    assert rig[2].snapshot()['state'] == 'OPENING'
    rig[1].s['gripper_enabled'] = True
    rig[1].s['gripper_values']['driver_enable_status'] = 'true'
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    assert not rig[2].snapshot()['manual_starting']
    assert {j: rig[1].s['positions'][j] for j in ARM_JOINTS} == before_arm
    assert rig[1].published == [{'gripper': 96.2}]
    assert not any(call[0] == 'enable' for call in rig[1].calls)


def test_combined_start_enables_arm_then_gripper_with_independent_fresh_confirmations(rig):
    combined_rig(rig, arm_enabled=False, gripper_enabled=False)
    assert rig[2].snapshot()['manual_start_ready']
    assert rig[2].snapshot()['readiness_error'] == '六轴电机未全部使能'
    assert not any(b['key'] == 'motors_enabled' for b in rig[2].snapshot()['blockers'])
    rig[2].unlock()
    step(rig)
    assert [c[:2] for c in rig[1].calls] == [('gate', False), ('enable', True)]
    assert rig[2].snapshot()['state'] == 'BUSY'
    assert rig[2].snapshot()['manual_starting']
    assert not rig[1].published
    step(rig, 3)
    assert rig[2].snapshot()['state'] == 'BUSY', 'Service success cannot replace motor feedback'
    rig[1].s['motors'] = dict.fromkeys(ARM_JOINTS, True)
    step(rig, 2)
    assert [c[:2] for c in rig[1].calls] == [('gate', False), ('enable', True), ('gate', True)]
    assert rig[1].published == [{'gripper': 98.6}]
    assert rig[2].snapshot()['state'] == 'OPENING'
    rig[1].s['gripper_enabled'] = True
    rig[1].s['gripper_values']['driver_enable_status'] = 'true'
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    assert not any(call[0] in ('release_gripper', 'calibrate_gripper', 'mode', 'stop') for call in rig[1].calls)


@pytest.mark.parametrize('change', [
    lambda s: s['gripper_values'].update(mode='angle'),
    lambda s: s['gripper_values'].update(level=2),
    lambda s: s['gripper_values'].update(driver_overcurrent='true'),
    lambda s: s['positions'].update(gripper=101.),
    lambda s: s['positions'].update(gripper=math.nan),
    lambda s: s.update(gripper_enabled=None),
    lambda s: s['gripper_values'].pop('driver_enable_status'),
    lambda s: s['gripper_values'].update(driver_enable_status='unknown'),
    lambda s: s['motors'].update(joint2=None),
])
def test_combined_start_does_not_enable_devices_with_invalid_feedback(rig, change):
    combined_rig(rig, arm_enabled=False, gripper_enabled=False)
    change(rig[1].s)
    step(rig)
    assert not rig[2].snapshot()['manual_start_ready']
    rig[2].unlock()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].calls and not rig[1].published


def test_combined_start_unconfigured_gripper_does_not_require_gripper_feedback(rig):
    rig[1].s['config']['effector_type'] = ''
    rig[1].s['gripper_enabled'] = None
    rig[1].s['gripper_values'] = {}
    rig[1].s['positions'].pop('gripper')
    ready(rig)
    assert not rig[1].published


def test_combined_start_missing_fresh_gripper_confirmation_never_becomes_ready(rig):
    combined_rig(rig, gripper_enabled=False)
    rig[2].unlock()
    step(rig)
    assert rig[1].published == [{'gripper': 98.6}]
    rig[1].refresh = False
    rig[1].s['gripper_enabled'] = True
    rig[1].s['gripper_values']['driver_enable_status'] = 'true'
    step(rig)
    assert rig[2].snapshot()['state'] == 'OPENING'
    step(rig, 30)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert rig[1].published == [{'gripper': 98.6}]
    assert rig[1].calls[-1][:2] == ('gate', False)


def test_combined_cancel_during_arm_enable_never_opens_gate_after_late_result(rig):
    combined_rig(rig, arm_enabled=False, gripper_enabled=False)
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[1].events.put(('result', close_token, True, 'closed'))
    step(rig)
    enable_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][:2] == ('enable', True)
    rig[2].lock('用户取消开始')
    step(rig)
    rig[1].s['motors'] = dict.fromkeys(ARM_JOINTS, True)
    rig[1].events.put(('result', enable_token, True, 'late enable'))
    step(rig)
    assert not any(call[:2] == ('gate', True) for call in rig[1].calls)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published


def test_combined_cancel_before_close_ack_never_enables_arm(rig):
    combined_rig(rig, arm_enabled=False, gripper_enabled=False)
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    token = rig[1].calls[-1][2]
    rig[2].lock('用户取消开始')
    step(rig)
    rig[1].events.put(('result', token, True, 'late gate close'))
    step(rig)
    assert not any(call[0] == 'enable' for call in rig[1].calls)
    assert not rig[1].published


def test_combined_start_revalidates_gripper_before_activation_publish(rig):
    combined_rig(rig, gripper_enabled=False)
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    token = rig[1].calls[-1][2]
    rig[1].s['gripper_values']['driver_overcurrent'] = 'true'
    rig[1].events.put(('result', token, True, 'late gate open'))
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert not rig[1].published
    assert rig[1].calls[-1][:2] == ('gate', False)


def test_idle_gripper_fault_after_start_keeps_arm_available_but_blocks_gripper(rig):
    combined_rig(rig)
    ready(rig)
    rig[1].s['gripper_values']['level'] = 2
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    rig[2].begin_drag('gripper')
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    assert not rig[1].published
    rig[2].begin_drag('joint1')
    rig[2].set_target('joint1', 11.)
    step(rig)
    assert rig[2].snapshot()['state'] == 'DRAGGING'
    assert set(rig[1].published[-1]) == set(ARM_JOINTS)


@pytest.mark.parametrize('failure', ['service', 'heartbeat', 'gripper_state', 'motor_fault'])
def test_combined_failed_arm_enable_never_continues_to_open(rig, failure):
    combined_rig(rig, arm_enabled=False, gripper_enabled=False)
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    close_token = rig[1].calls[-1][2]
    rig[1].events.put(('result', close_token, True, 'closed'))
    step(rig)
    enable_token = rig[1].calls[-1][2]
    assert rig[1].calls[-1][:2] == ('enable', True)
    if failure == 'service':
        rig[1].events.put(('result', enable_token, False, 'driver rejected enable'))
    elif failure == 'heartbeat':
        step(rig, 20, heartbeat=False)
    elif failure == 'gripper_state':
        rig[1].s['gripper_values'].pop('driver_enable_status')
    else:
        rig[1].s['motor_details']['joint4']['level'] = 2
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    rig[1].s['motors'] = dict.fromkeys(ARM_JOINTS, True)
    rig[1].s['gripper_values']['driver_enable_status'] = 'false'
    rig[1].s['motor_details']['joint4']['level'] = 0
    rig[1].events.put(('result', enable_token, True, 'late enable'))
    step(rig, 3)
    assert not any(call[:2] == ('gate', True) for call in rig[1].calls)
    assert not rig[1].published


@pytest.mark.parametrize('phase', ['gate_open', 'activation_feedback'])
def test_combined_gripper_raw_enable_must_remain_known_until_ready(rig, phase):
    combined_rig(rig, gripper_enabled=False)
    rig[1].auto_reply = False
    rig[2].unlock()
    step(rig)
    token = rig[1].calls[-1][2]
    if phase == 'activation_feedback':
        rig[1].events.put(('result', token, True, 'gate open'))
        step(rig)
        assert rig[1].published == [{'gripper': 98.6}]
        rig[1].s['gripper_enabled'] = True
    rig[1].s['gripper_values'].pop('driver_enable_status')
    if phase == 'gate_open':
        rig[1].events.put(('result', token, True, 'gate open'))
    step(rig)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert rig[1].calls[-1][:2] == ('gate', False)
    assert len(rig[1].published) == (1 if phase == 'activation_feedback' else 0)


def start_return_zero(rig, *, short=False):
    combined_rig(rig)
    if short:
        rig[1].s['positions'] = dict(zip(ARM_JOINTS, (1., 1., -1., 1., -1., 1.)), gripper=1.)
    ready(rig)
    rig[1].calls.clear()
    rig[1].published.clear()
    rig[2].return_zero()
    step(rig)
    assert rig[2].snapshot()['state'] == 'RETURNING'


def test_return_zero_moves_arm_and_gripper_slowly_in_complete_frames(rig):
    start_return_zero(rig)
    start = rig[1].published[0]
    # Releasing the button is not cancellation for this one-click operation.
    rig[2].end_drag()
    step(rig, 100)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    assert .01 < rig[2].snapshot()['return_zero_progress'] < 1.
    assert rig[1].s['gripper_values']['homing_status'] == 'false'
    for joint in (*ARM_JOINTS, 'gripper'):
        values = [p[joint] for p in rig[1].published]
        assert all(set(p) == set(ARM_JOINTS) | {'gripper'} for p in rig[1].published)
        assert abs(values[-1]) < abs(start[joint])
        velocities = [(b - a) / .02 for a, b in zip(values, values[1:])]
        from piperx_controller import DEFAULT_GRIPPER_RATE_MM_S, DEFAULT_JOINT_RATE_DEG_S
        assert max(map(abs, velocities)) <= (DEFAULT_GRIPPER_RATE_MM_S if joint == 'gripper' else DEFAULT_JOINT_RATE_DEG_S) + 1e-8
        # Early acceleration follows the same bounded path as manual sliders.
        accelerations = [abs(b - a) / .02 for a, b in zip(velocities[:30], velocities[1:30])]
        assert max(accelerations) <= (40. if joint == 'gripper' else 20.) + 1e-6
    assert not rig[1].calls, '回零 must not enable, change mode, or calibrate'


def test_return_zero_completes_from_measured_pose_and_keeps_control_ready(rig):
    start_return_zero(rig, short=True)
    step(rig, 150)
    snapshot = rig[2].snapshot()
    assert snapshot['state'] == 'READY'
    assert snapshot['is_at_zero'] is True
    assert snapshot['return_zero_progress'] == 1.
    assert snapshot['return_zero_status'] == '回零完成'
    assert all(abs(rig[1].s['positions'][j]) <= (.5 if j == 'gripper' else .2)
               for j in (*ARM_JOINTS, 'gripper'))
    assert all(rig[1].s['motors'].values()) and rig[1].s['gripper_enabled']
    # Deceleration near zero is bounded too, with no final target snap.
    for joint in (*ARM_JOINTS, 'gripper'):
        values = [p[joint] for p in rig[1].published]
        velocities = [(b - a) / .02 for a, b in zip(values, values[1:])]
        assert max(abs(b - a) / .02 for a, b in zip(velocities, velocities[1:])) <= (
            40. if joint == 'gripper' else 20.) + 1e-6
    count = len(rig[1].published)
    step(rig, 20)
    assert len(rig[1].published) == count
    assert rig[1].calls == []


@pytest.mark.parametrize('action', ['hold', 'lock'])
def test_return_zero_cancel_holds_both_and_never_restarts(rig, action):
    start_return_zero(rig)
    step(rig, 10)
    measured = rig[1].s['positions'].copy()
    getattr(rig[2], action)()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert rig[2].snapshot()['return_zero_status'] == '回零已停止'
    assert rig[1].published[-1] == measured
    assert any(call[0] == 'stop' for call in rig[1].calls)
    assert ('gate', False) in [call[:2] for call in rig[1].calls]
    count = len(rig[1].published)
    step(rig, 50)
    assert len(rig[1].published) == count
    assert not any(call[0] == 'enable' for call in rig[1].calls)


@pytest.mark.parametrize('fault', ['heartbeat', 'feedback', 'motor', 'gripper',
                                  'gripper_disabled', 'gripper_unknown', 'gripper_mode', 'ownership'])
def test_return_zero_retains_fault_and_watchdog_protection(rig, fault):
    start_return_zero(rig)
    if fault == 'feedback':
        rig[1].refresh = False
    elif fault == 'motor':
        rig[1].s['motor_details']['joint3']['level'] = 2
    elif fault == 'gripper':
        rig[1].s['gripper_values']['overheating'] = 'true'
    elif fault == 'gripper_disabled':
        rig[1].s['gripper_enabled'] = False
    elif fault == 'gripper_unknown':
        rig[1].s['gripper_enabled'] = None
    elif fault == 'gripper_mode':
        rig[1].s['gripper_values']['mode'] = 'angle'
    elif fault == 'ownership':
        rig[1].s['graph_error'] = '另一个控制器正在发布'
    step(rig, 35, heartbeat=fault != 'heartbeat')
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert any(call[:2] == ('gate', False) for call in rig[1].calls)
    assert not any(call[0] in ('enable', 'calibrate_gripper', 'release_gripper') for call in rig[1].calls)


def test_return_zero_stalled_feedback_stops_instead_of_pushing_forever(rig):
    start_return_zero(rig)
    rig[1].track = False
    measured = rig[1].s['positions'].copy()
    step(rig, 270)
    assert rig[2].snapshot()['state'] == 'FAULT'
    assert any('5 秒未接近零位' in item for item in list(rig[2].logs.queue))
    for message in rig[1].published:
        for joint, value in message.items():
            assert abs(value - measured[joint]) <= (4. if joint == 'gripper' else 2.) + .02


def test_return_zero_low_rate_can_run_beyond_manual_90_second_limit(rig):
    combined_rig(rig)
    rig[1].s['positions'].update(dict.fromkeys(ARM_JOINTS, 0.))
    rig[1].s['positions']['joint2'] = 30.
    rig[1].s['positions']['gripper'] = 0.
    ready(rig)
    rig[2].set_rates(.2, .2)
    rig[2].return_zero()
    step(rig, 4600)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    assert 10. < rig[1].s['positions']['joint2'] < 13.


def test_return_zero_rate_reduction_is_respected(rig):
    start_return_zero(rig)
    step(rig, 50)
    rig[2].set_rates(.2, .2)
    step(rig, 50)
    last = rig[1].published[-5:]
    for joint in (*ARM_JOINTS, 'gripper'):
        assert max(abs(b[joint] - a[joint]) / .02 for a, b in zip(last, last[1:])) <= .2 + 1e-8
    assert rig[2].snapshot()['state'] == 'RETURNING'


def test_return_zero_rejects_motion_hijack_and_requires_ready(rig):
    rig[2].return_zero()
    step(rig)
    assert rig[2].snapshot()['state'] == 'LOCKED'
    assert not rig[1].published and not rig[1].calls
    start_return_zero(rig)
    rig[2].begin_drag('joint4')
    rig[2].jog('joint1', .5)
    step(rig)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    assert rig[2].snapshot()['targets'] == dict.fromkeys((*ARM_JOINTS, 'gripper'), 0.)


def test_return_zero_at_exact_zero_is_passive(rig):
    combined_rig(rig)
    rig[1].s['positions'] = dict.fromkeys((*ARM_JOINTS, 'gripper'), 0.)
    ready(rig)
    rig[1].calls.clear()
    rig[2].return_zero()
    step(rig)
    assert rig[2].snapshot()['state'] == 'READY'
    assert rig[2].snapshot()['is_at_zero'] is True
    assert not rig[1].published and not rig[1].calls


def test_return_zero_waits_for_stable_new_feedback_before_completion(rig):
    start_return_zero(rig, short=True)
    # A command reaching zero cannot alone establish real arrival.
    rig[1].track = False
    rig[1].s['positions'] = dict.fromkeys((*ARM_JOINTS, 'gripper'), .1)
    rig[1].s['positions']['joint3'] = -.1
    step(rig, 20)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    # Refreshing the same cached near-zero positions must not count as new
    # measured samples even while that timestamp is still within its TTL.
    rig[1].refresh = False
    step(rig, 10)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    rig[1].refresh = True
    step(rig, 20)
    assert rig[2].snapshot()['state'] == 'READY'


def test_return_zero_cached_gripper_cannot_count_as_new_settled_feedback(rig):
    start_return_zero(rig, short=True)
    for _ in range(100):
        if all(abs(value) < .005 for value in rig[1].published[-1].values()):
            break
        step(rig)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    saved_poll = rig[1].poll
    gripper_stamp = rig[1].s['gripper_time']

    def fresh_arm_cached_gripper(now):
        saved_poll(now)
        rig[1].s['gripper_time'] = gripper_stamp

    rig[1].poll = fresh_arm_cached_gripper
    step(rig, 15)
    assert rig[2].snapshot()['state'] == 'RETURNING'
    assert rig[2].snapshot()['backend']['positions_time'] > gripper_stamp
    rig[1].poll = saved_poll
    step(rig, 10)
    assert rig[2].snapshot()['state'] == 'READY'
