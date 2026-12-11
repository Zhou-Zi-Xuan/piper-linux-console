#!/usr/bin/env python3
"""One-shot safe auto-home helper triggered after PiPER-X driver startup.

Reuses Controller and RosTransport safety checks (unique driver identity,
firmware/config validation, diagnostic checks, slow velocity-limited return to
zero, and clean gate closure) so the arm never bypasses safety invariants.
"""
from __future__ import annotations

import argparse
import os
import signal
import sys
import threading
import time

from piper_models import DEFAULT_ARM_TYPE, SUPPORTED_ARM_TYPES
from piperx_controller import (
    Controller,
    DEFAULT_GRIPPER_RATE_MM_S,
    DEFAULT_JOINT_RATE_DEG_S,
    _integer,
)
from piperx_transport import DemoTransport, RosTransport


def _pid_alive(pid):
    if pid is None or pid <= 0:
        return True
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def _default_log(message):
    print(f'[piper-start 自动回零] {message}', flush=True)


def _shutdown_controller(controller, *, reason, timeout, poll_interval,
                         clock, sleep, step, log):
    """Ensure control gate is closed and backend is destroyed cleanly."""
    deadline = clock() + timeout
    lock_requested = False
    while clock() <= deadline:
        controller.heartbeat()
        if step is not None:
            step()
        snap = controller.snapshot()
        if snap.get('can_close'):
            if controller.close():
                return True
        elif not lock_requested:
            controller.lock(reason)
            lock_requested = True
        if step is None:
            sleep(min(poll_interval, 0.02))
    # Fallback: force local shutdown so this helper never hangs if driver died.
    log('关闭控制入口等待超时，强制释放本地 ROS 连接；请核对机械臂真实状态。')
    controller._shutdown.set()
    if controller._thread is not None and controller._thread is not threading.current_thread():
        controller._thread.join(timeout=1.0)
    try:
        controller.backend.close()
    except Exception:
        pass
    return False


def _feedback_ready(snap):
    backend = snap.get('backend', {})
    if backend.get('driver_identity_ready') is not True:
        return False
    if backend.get('graph_error'):
        return False
    config = backend.get('config', {})
    if not config or config.get('error') or config.get('mode_error'):
        return False
    return (backend.get('positions_time', 0.0) > 0.0
            and backend.get('arm_time', 0.0) > 0.0
            and backend.get('motors_time', 0.0) > 0.0)


def run_auto_home(controller, *, driver_pid=None, stop_event=None,
                  joint_rate=DEFAULT_JOINT_RATE_DEG_S, gripper_rate=DEFAULT_GRIPPER_RATE_MM_S,
                  connect_timeout=25.0, blocker_grace=3.0,
                  mode_timeout=25.0, unlock_timeout=25.0, home_timeout=150.0,
                  close_timeout=5.0, poll_interval=0.05,
                  clock=time.monotonic, sleep=time.sleep,
                  step=None, log=None):
    """Drive Controller through safe CAN switch -> enable -> return_zero -> close.

    Returns (ok, message). Never raises on normal operational blocks.
    """
    log = _default_log if log is None else log
    stop_event = threading.Event() if stop_event is None else stop_event

    def advance():
        controller.heartbeat()
        if step is not None:
            step()
        else:
            sleep(poll_interval)
        return controller.snapshot()

    def check_abort():
        if stop_event.is_set():
            return '收到中断信号，已取消自动回零'
        if not _pid_alive(driver_pid):
            return '驱动进程已退出，已取消自动回零'
        return ''

    close_reason = '启动自动回零结束，关闭控制入口'
    try:
        log('等待 PiPER-X 驱动连接与实时反馈…')
        connect_deadline = clock() + connect_timeout
        blocked_since = None
        snap = advance()
        while True:
            aborted = check_abort()
            if aborted:
                close_reason = aborted
                log(aborted)
                return False, aborted
            if snap.get('manual_start_ready') or snap.get('mode_switch_ready'):
                break
            now = clock()
            if _feedback_ready(snap):
                if blocked_since is None:
                    blocked_since = now
                elif now - blocked_since >= blocker_grace:
                    reason = snap.get('mode_error') or snap.get('manual_start_error') or '当前状态不允许自动回零'
                    msg = f'未执行自动回零：{reason}'
                    log(msg)
                    return False, msg
            else:
                blocked_since = None
            if now > connect_deadline:
                reason = (snap.get('backend', {}).get('graph_error')
                          or snap.get('mode_error')
                          or snap.get('manual_start_error')
                          or '等待驱动就绪超时')
                msg = f'未执行自动回零：{reason}'
                log(msg)
                return False, msg
            snap = advance()

        if snap.get('is_at_zero') is True:
            msg = '机械臂与夹爪已在零位，无需移动。'
            log(msg)
            return True, msg

        ctrl_mode = _integer(snap.get('backend', {}).get('arm', {}).get('ctrl_mode'))
        if ctrl_mode != 1:
            if not snap.get('mode_switch_ready'):
                reason = snap.get('mode_error') or '当前状态不能切换到 CAN 控制'
                msg = f'未执行自动回零：{reason}'
                log(msg)
                return False, msg
            log('正在切换到 CAN 控制模式…')
            controller.mode(1)
            mode_deadline = clock() + mode_timeout
            while True:
                snap = advance()
                aborted = check_abort()
                if aborted:
                    close_reason = aborted
                    log(aborted)
                    return False, aborted
                if snap.get('state') == 'FAULT':
                    msg = f"切换 CAN 模式失败：{snap.get('detail', '未知原因')}"
                    log(msg)
                    return False, msg
                if (snap.get('state') == 'LOCKED'
                        and not snap.get('commands_pending')
                        and not snap.get('mode_wait')
                        and _integer(snap.get('backend', {}).get('arm', {}).get('ctrl_mode')) == 1):
                    break
                if clock() > mode_deadline:
                    msg = f"切换 CAN 模式超时：{snap.get('detail') or snap.get('manual_start_error') or '未收到确认'}"
                    log(msg)
                    return False, msg

        if not snap.get('manual_start_ready'):
            reason = snap.get('manual_start_error') or '机械臂尚未满足使能条件'
            msg = f'未执行自动回零：{reason}'
            log(msg)
            return False, msg

        log('正在使能六轴电机并准备夹爪…')
        controller.unlock()
        unlock_deadline = clock() + unlock_timeout
        while True:
            snap = advance()
            aborted = check_abort()
            if aborted:
                close_reason = aborted
                log(aborted)
                return False, aborted
            if snap.get('state') == 'FAULT':
                msg = f"使能失败：{snap.get('detail', '未知原因')}"
                log(msg)
                return False, msg
            if snap.get('state') == 'READY' and not snap.get('commands_pending'):
                break
            if clock() > unlock_deadline:
                msg = f"等待使能就绪超时：{snap.get('detail') or snap.get('readiness_error') or '未就绪'}"
                log(msg)
                return False, msg

        if snap.get('return_zero_error'):
            msg = f"未执行自动回零：{snap['return_zero_error']}"
            log(msg)
            return False, msg

        log(f'正在平稳回零（六轴 0°、夹爪闭合，速率 {joint_rate:g}°/s），按 Ctrl+C 可随时停止…')
        controller.set_rates(joint_rate, gripper_rate)
        controller.return_zero()
        home_deadline = clock() + home_timeout
        last_report_time = clock()
        last_report_pct = -1
        started = False
        while True:
            snap = advance()
            aborted = check_abort()
            if aborted:
                close_reason = aborted
                log(aborted)
                return False, aborted
            state = snap.get('state')
            status = snap.get('return_zero_status')
            if state == 'RETURNING':
                started = True
                pct = int(snap.get('return_zero_progress', 0.0) * 100)
                now = clock()
                if pct >= last_report_pct + 20 or (now - last_report_time >= 4.0 and pct != last_report_pct):
                    log(f'回零进度：{pct}%')
                    last_report_pct = pct
                    last_report_time = now
            elif state == 'READY' and not snap.get('commands_pending'):
                if status == '回零完成' or (started and snap.get('is_at_zero') is True):
                    msg = '回零完成，已保持使能并关闭控制入口。'
                    log(msg)
                    return True, msg
            elif state in ('FAULT', 'LOCKED') and not snap.get('commands_pending'):
                msg = f"回零中止：{snap.get('detail', '请检查机械臂状态')}"
                log(msg)
                return False, msg
            if clock() > home_deadline:
                msg = '回零等待超时，已请求停止。'
                log(msg)
                return False, msg
    finally:
        _shutdown_controller(
            controller, reason=close_reason, timeout=close_timeout,
            poll_interval=poll_interval, clock=clock, sleep=sleep,
            step=step, log=log)


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER-X 驱动启动后自动安全回零')
    parser.add_argument('--can-channel', default='can_piper', help='CAN 接口名（默认 can_piper）')
    parser.add_argument('--namespace', default='', help='ROS 2 命名空间')
    parser.add_argument('--arm-type', default='auto',
                        choices=('auto',) + SUPPORTED_ARM_TYPES,
                        help='机械臂型号（默认 auto 自动识别驱动配置）')
    parser.add_argument('--driver-pid', type=int, default=None, help='驱动进程 PID；若退出则中止回零')
    parser.add_argument('--connect-timeout', type=float, default=25.0, help='等待驱动就绪超时秒数')
    parser.add_argument('--joint-rate', type=float, default=DEFAULT_JOINT_RATE_DEG_S,
                        help=f'回零关节速率（°/s，默认 {DEFAULT_JOINT_RATE_DEG_S:g}）')
    parser.add_argument('--gripper-rate', type=float, default=DEFAULT_GRIPPER_RATE_MM_S,
                        help=f'回零夹爪速率（mm/s，默认 {DEFAULT_GRIPPER_RATE_MM_S:g}）')
    parser.add_argument('--demo', action='store_true', help='使用离线模拟传输测试回零流程')
    args = parser.parse_args(argv)

    stop_event = threading.Event()

    def _on_signal(*_unused):
        stop_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _on_signal)

    if args.demo:
        demo_arm = DEFAULT_ARM_TYPE if args.arm_type == 'auto' else args.arm_type
        backend = DemoTransport(arm_type=demo_arm)
    else:
        backend = RosTransport(can_channel=args.can_channel, namespace=args.namespace,
                               arm_type=args.arm_type)
    controller = Controller(backend).start()
    ok, _msg = run_auto_home(
        controller,
        driver_pid=args.driver_pid,
        stop_event=stop_event,
        joint_rate=args.joint_rate,
        gripper_rate=args.gripper_rate,
        connect_timeout=args.connect_timeout,
    )
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
