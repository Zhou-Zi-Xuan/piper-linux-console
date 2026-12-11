"""Gravity orchestration checks using an in-memory driver only."""
import pytest
from test_controller import FakeBackend, FakeClock, step
from piperx_controller import Controller


CONFIG = dict(mass=.11, com=[0., 0., .06], confirmed=True)


class GravityBackend(FakeBackend):
    def __init__(self, clock):
        super().__init__(clock)
        self.s['config']['effector_type'] = 'agx_gripper'
        self.s['gripper_values']['driver_enable_status'] = 'true'
        self.s.update(gravity=dict(state='IDLE', available=True, detail='', session_id='', lease_id=''),
                      gravity_time=clock(), gravity_graph_error='')

    def poll(self, now):
        super().poll(now)
        if self.refresh:
            self.s['gravity_time'] = now

    def gravity_heartbeat(self, token):
        self.s['gravity']['lease_id'] = token

    def start_gravity(self, config, token):
        self._call('gravity', config, token)
        if self.auto_reply:
            self.s['gravity'].update(state='ACTIVE', session_id=token)
            self.s['arm']['mode_feedback'] = '6'

    def stop(self, token):
        super().stop(token)
        self.s['gravity']['state'] = 'IDLE'
        self.s['arm']['mode_feedback'] = '1'


@pytest.fixture
def gravity_rig():
    clock = FakeClock()
    backend = GravityBackend(clock)
    return clock, backend, Controller(backend, clock)


def start(rig):
    rig[2].start_gravity(CONFIG)
    step(rig, 6)
    assert rig[2].snapshot()['state'] == 'GRAVITY'


def test_start_closes_position_gate_then_confirms_gravity_feedback(gravity_rig):
    start(gravity_rig)
    backend, control = gravity_rig[1:]
    assert [call[0] for call in backend.calls] == ['gate', 'gravity']
    assert backend.calls[0][1] is False
    assert backend.calls[1][1] == CONFIG
    assert not backend.published
    assert not control.snapshot()['manual_start_ready']
    assert not control.snapshot()['can_close']
    control.return_zero()
    control.begin_drag('joint1')
    step(gravity_rig)
    assert control.snapshot()['state'] == 'GRAVITY'
    assert not backend.published


def test_stop_waits_for_position_mode_and_allows_normal_control(gravity_rig):
    start(gravity_rig)
    gravity_rig[2].hold()
    step(gravity_rig, 3)
    snapshot = gravity_rig[2].snapshot()
    assert snapshot['state'] == 'LOCKED' and snapshot['can_close']
    assert snapshot['manual_start_ready']
    assert any(call[0] == 'stop' for call in gravity_rig[1].calls)
    assert not any(call[0] == 'enable' for call in gravity_rig[1].calls)


@pytest.mark.parametrize('problem', ['heartbeat', 'stale_feedback', 'driver_fault', 'wrong_session', 'graph'])
def test_gravity_faults_cancel_lease_and_request_hold(gravity_rig, problem):
    start(gravity_rig)
    backend = gravity_rig[1]
    if problem == 'stale_feedback':
        backend.refresh = False
    elif problem == 'driver_fault':
        backend.s['gravity'].update(state='FAULT', detail='力矩上限')
    elif problem == 'wrong_session':
        backend.s['gravity']['session_id'] = 'another-session'
    elif problem == 'graph':
        backend.s['gravity_graph_error'] = '多个重力控制来源'
    step(gravity_rig, 25, heartbeat=problem != 'heartbeat')
    assert gravity_rig[2].snapshot()['state'] == 'FAULT'
    assert any(call[0] == 'stop' for call in backend.calls)


def test_cancelled_start_response_cannot_resume_gravity(gravity_rig):
    backend, control = gravity_rig[1:]
    control.start_gravity(CONFIG)
    step(gravity_rig)  # Gate close completed; lease is now published.
    backend.auto_reply = False
    step(gravity_rig)
    token = backend.calls[-1][2]
    assert backend.calls[-1][0] == 'gravity'
    control.hold()
    step(gravity_rig)
    backend.s['gravity'].update(state='ACTIVE', session_id=token)
    backend.s['arm']['mode_feedback'] = '6'
    backend.events.put(('result', token, True, 'late'))
    step(gravity_rig)
    assert control.snapshot()['state'] == 'FAULT'
    assert sum(call[0] == 'stop' for call in backend.calls) >= 2
    assert not control.snapshot()['can_close']


def test_requires_measured_payload_offset_and_live_driver(gravity_rig):
    control = gravity_rig[2]
    control.start_gravity(dict(CONFIG, com=[0., 0., 0.]))
    step(gravity_rig)
    assert not gravity_rig[1].calls
    gravity_rig[1].s['gravity_graph_error'] = '旧驱动没有重力服务'
    control.start_gravity(CONFIG)
    step(gravity_rig)
    assert not gravity_rig[1].calls


def test_start_does_not_send_service_until_lease_acknowledged(gravity_rig):
    gravity_rig[1].gravity_heartbeat = lambda token: None
    gravity_rig[2].start_gravity(CONFIG)
    step(gravity_rig, 100)
    assert not any(call[0] == 'gravity' for call in gravity_rig[1].calls)
    assert gravity_rig[2].snapshot()['state'] == 'GRAVITY_STARTING'


def test_failed_gate_close_clears_gravity_start_and_heartbeat(gravity_rig):
    backend, control = gravity_rig[1:]
    backend.auto_reply = False
    control.start_gravity(CONFIG)
    step(gravity_rig)
    token = backend.calls[-1][2]
    backend.events.put(('result', token, False, 'close rejected'))
    step(gravity_rig)
    assert control.snapshot()['state'] == 'FAULT'
    assert control._gravity_token is None
    assert not any(call[0] == 'gravity' for call in backend.calls)


def test_home_residual_accepted_through_panel_start_and_hand_drag(gravity_rig):
    backend = gravity_rig[1]
    backend.s['positions'].update(joint2=-.8, joint3=.9)
    start(gravity_rig)
    backend.s['positions']['joint3'] = 1.01
    step(gravity_rig)
    assert gravity_rig[2].snapshot()['state'] == 'FAULT'


def test_fault_in_position_mode_does_not_claim_confirmed_hold(gravity_rig):
    start(gravity_rig)
    backend, control = gravity_rig[1:]
    backend.s['gravity'].update(state='FAULT', detail='J2 越界', hold_confirmed=False)
    backend.s['arm']['mode_feedback'] = '1'
    backend.stop = lambda token: backend._call('stop', None, token)
    step(gravity_rig, 4)
    assert '位置保持未确认' in control.snapshot()['detail']
    assert 'J2 越界' in control.snapshot()['detail']


def test_ended_external_teaching_releases_gravity_exit_for_can_switch(gravity_rig):
    start(gravity_rig)
    backend, control = gravity_rig[1:]
    backend.calls.clear()
    backend.s['positions']['joint3'] = 6.0
    backend.s['arm'].update(ctrl_mode='2', mode_feedback='6', teach_status='2')
    backend.s['gravity'].update(state='FAULT', lease_id='', hold_confirmed=False)
    step(gravity_rig, 4)
    snapshot = control.snapshot()
    assert snapshot['mode_switch_ready'] and not snapshot['manual_start_ready']
    assert not backend.published and not any(call[0] != 'gate' for call in backend.calls)
    control.mode(1)
    step(gravity_rig)
    assert backend.calls[-1][:2] == ('mode', 1)
    backend.s['arm'].update(ctrl_mode='1', mode_feedback='1')
    step(gravity_rig)
    assert control.snapshot()['can_close'] and not control.snapshot()['manual_start_ready']
    assert not backend.published


@pytest.mark.parametrize('problem', ['stopping', 'lease', 'graph', 'playback', 'stale'])
def test_external_teaching_must_confirm_gravity_is_done(gravity_rig, problem):
    start(gravity_rig)
    backend, control = gravity_rig[1:]
    backend.s['arm'].update(ctrl_mode='2', mode_feedback='6', teach_status='2')
    backend.s['gravity'].update(state='FAULT', lease_id='')
    if problem == 'stopping':
        backend.s['gravity']['state'] = 'STOPPING'
    elif problem == 'lease':
        backend.s['gravity']['lease_id'] = 'still-leased'
    elif problem == 'graph':
        backend.s['gravity_graph_error'] = '多个驱动'
    elif problem == 'playback':
        backend.s['arm'].update(teach_status='3', arm_status='12')
    else:
        backend.refresh = False
    step(gravity_rig, 5)
    assert not control.snapshot()['mode_switch_ready']
    control.mode(1)
    step(gravity_rig)
    assert not any(call[0] == 'mode' for call in backend.calls)
