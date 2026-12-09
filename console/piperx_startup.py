#!/usr/bin/env python3
"""Start one PiPER single-arm driver per (can_port, namespace); passive on import.

The advisory lock(s) serialize this entry point. A separate /proc scan also
catches launch commands that do not use this helper. Existing processes are
never signalled.

Single-arm mode (no scope specified) keeps strict global single-driver guarding.
Multi-arm / dual-arm mode (with --can-channel and/or --namespace) isolates locks
and conflict checks per CAN channel and ROS namespace, so left_arm (can_left)
and right_arm (can_right) can run simultaneously while still blocking any two
drivers that share either the same CAN bus or the same ROS namespace.
"""
from __future__ import annotations

import argparse
import errno
import fcntl
import os
from pathlib import Path
import re
import stat
import subprocess
import sys


class StartupBlocked(RuntimeError):
    pass


def _python_executable(name):
    return re.fullmatch(r'python(?:\d+(?:\.\d+)*)?', name) is not None


def _normalize_namespace(namespace):
    if not namespace:
        return ''
    return str(namespace).strip().strip('/')


def _safe_token(value, fallback='default'):
    cleaned = re.sub(r'[^A-Za-z0-9._-]+', '_', str(value or '').strip()).strip('._-')
    return cleaned or fallback


def driver_process_kind(argv):
    """Match executable/argument positions, never text embedded in shell commands."""
    if not argv:
        return None
    executable = Path(argv[0]).name
    args = argv[1:]
    if _python_executable(executable):
        if args[:2] == ['-m', 'agx_arm_ctrl.agx_arm_ctrl_single_node']:
            return '机械臂驱动'
        # Installed ROS entry points run as: python3 /.../agx_arm_ctrl_single.
        if not args or args[0].startswith('-'):
            return None
        executable, args = Path(args[0]).name, args[1:]
    if executable in ('agx_arm_ctrl_single', 'agx_arm_ctrl_single_node.py'):
        return '机械臂驱动'
    if executable == 'ros2':
        if args[:3] == ['launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py']:
            return '机械臂启动进程'
        if args[:3] == ['run', 'agx_arm_ctrl', 'agx_arm_ctrl_single']:
            return '机械臂启动进程'
    return None


def extract_driver_scope(argv):
    """Best-effort extraction of (can_port, namespace) from a driver argv."""
    can_port = ''
    namespace = ''
    for token in argv:
        if token.startswith('can_port:='):
            can_port = token.split(':=', 1)[1].strip()
        elif token.startswith('namespace:='):
            namespace = _normalize_namespace(token.split(':=', 1)[1])
        elif token.startswith('__ns:='):
            namespace = _normalize_namespace(token.split(':=', 1)[1])
    return can_port, namespace


def scope_conflicts(proc_can, proc_ns, *, target_can=None, target_ns=None):
    """Return True if a running driver process conflicts with the requested scope."""
    if target_can is None and target_ns is None:
        return True
    want_ns = _normalize_namespace(target_ns)
    want_can = str(target_can or '').strip()
    if proc_ns == want_ns:
        return True
    if proc_can and want_can and proc_can == want_can:
        return True
    return False


def ancestor_pids(pid=None, proc_root=Path('/proc')):
    """Exclude this helper and its parents, without matching shell command text."""
    pid = os.getpid() if pid is None else pid
    ignored = set()
    while pid > 0 and pid not in ignored:
        ignored.add(pid)
        try:
            # comm can contain spaces and parentheses; PPID follows the final ')'.
            fields = (proc_root / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
            pid = int(fields[1])
        except (OSError, ValueError, IndexError):
            break
    return ignored


def active_driver_processes(proc_root=Path('/proc'), *, ignored=None,
                            can_channel=None, namespace=None):
    ignored = ancestor_pids(proc_root=proc_root) if ignored is None else set(ignored)
    found = []
    for directory in proc_root.iterdir():
        if not directory.name.isdigit() or int(directory.name) in ignored:
            continue
        try:
            argv = [part.decode(errors='replace') for part in
                    (directory / 'cmdline').read_bytes().split(b'\0') if part]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue  # A process can exit while /proc is being enumerated.
        kind = driver_process_kind(argv)
        if not kind:
            continue
        proc_can, proc_ns = extract_driver_scope(argv)
        if not scope_conflicts(proc_can, proc_ns, target_can=can_channel, target_ns=namespace):
            continue
        item = dict(pid=int(directory.name), kind=kind)
        if can_channel is not None or namespace is not None:
            item.update(can_port=proc_can, namespace=proc_ns)
        found.append(item)
    return sorted(found, key=lambda process: process['pid'])


def existing_driver_message(processes):
    parts = []
    for item in processes:
        extra = []
        if item.get('namespace'):
            extra.append(f"ns=/{item['namespace']}")
        if item.get('can_port'):
            extra.append(f"can={item['can_port']}")
        suffix = f"（{'，'.join(extra)}）" if extra else ''
        parts.append(f"{item['kind']} PID {item['pid']}{suffix}")
    owners = '、'.join(parts)
    return (f'未启动冲突驱动：已发现 {owners}。'
            '请先确认机械臂静止并可靠支撑，再在原终端结束旧驱动；'
            '双臂同时运行时请使用不同的 CAN 接口与 ROS 命名空间。')


class DriverStartLock:
    """Keep advisory lock(s) across exec into ros2 launch for its lifetime."""

    def __init__(self, path=None, *, can_channel=None, namespace=None):
        uid = os.getuid()
        if path is not None:
            self.paths = [Path(path)]
        elif can_channel is not None or namespace is not None:
            ns_key = _safe_token(_normalize_namespace(namespace), fallback='root')
            paths = [Path('/tmp') / f'piper-driver-{uid}-ns-{ns_key}.lock']
            if can_channel:
                can_key = _safe_token(can_channel, fallback='can')
                paths.append(Path('/tmp') / f'piper-driver-{uid}-can-{can_key}.lock')
            self.paths = paths
        else:
            self.paths = [Path('/tmp') / f'piperx-single-driver-{uid}.lock']
        self.path = self.paths[0]
        self.fds = []
        self.fd = None

    def _acquire_one(self, lock_path):
        flags = os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW
        fd = os.open(lock_path, flags, 0o600)
        try:
            info = os.fstat(fd)
            if info.st_uid != os.getuid() or not stat.S_ISREG(info.st_mode):
                raise StartupBlocked('驱动启动锁的所有者或类型不正确，未启动驱动')
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                if exc.errno not in (errno.EACCES, errno.EAGAIN):
                    raise
                owner = os.read(fd, 64).decode(errors='replace').strip()
                owner = owner if owner.isdigit() else '未知'
                raise StartupBlocked(
                    f'未启动第二个驱动：已有启动进程 PID {owner} 持有启动锁（{lock_path.name}）。'
                    '请在原终端结束旧驱动后再启动，或为双臂指定不同的 CAN 与命名空间。') from exc
            os.ftruncate(fd, 0)
            os.write(fd, str(os.getpid()).encode())
            os.set_inheritable(fd, True)
            return fd
        except BaseException:
            os.close(fd)
            raise

    def __enter__(self):
        acquired = []
        try:
            for lock_path in self.paths:
                acquired.append(self._acquire_one(lock_path))
        except BaseException:
            for fd in acquired:
                os.close(fd)
            raise
        self.fds = acquired
        self.fd = acquired[0]
        return self

    def __exit__(self, *_exc):
        for fd in self.fds:
            os.close(fd)
        self.fds = []
        self.fd = None
        # Do not unlink: replacing the inode would let another launcher bypass it.


def spawn_auto_home(can_channel='can_piper', namespace='', arm_type='auto', driver_pid=None):
    """Launch the one-shot auto-home helper without inheriting the driver lock."""
    script = Path(__file__).resolve().parent / 'piperx_auto_home.py'
    cmd = [sys.executable, str(script),
           '--driver-pid', str(os.getpid() if driver_pid is None else driver_pid),
           '--can-channel', can_channel,
           '--arm-type', arm_type]
    if namespace:
        cmd.extend(['--namespace', namespace])
    return subprocess.Popen(cmd, close_fds=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER 系列单臂/双臂驱动启动检查，不会停止已有进程')
    parser.add_argument('--check', action='store_true', help='只检查启动条件，不启动 ROS 或访问 CAN')
    parser.add_argument('--auto-home', action='store_true', help='驱动启动后在后台执行一次安全自动回零')
    parser.add_argument('--can-channel', default='can_piper', help='CAN 接口名（用于防冲突与自动回零）')
    parser.add_argument('--namespace', default='', help='ROS 2 命名空间（双臂时如 left_arm / right_arm）')
    parser.add_argument('--arm-type', default='auto', help='传给自动回零程序的机械臂型号')
    parser.add_argument('--multi-arm', action='store_true',
                        help='按 (can_channel, namespace) 隔离启动锁与进程检查，允许双臂并行')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not args.check and not command:
        parser.error('缺少启动命令；请使用 start_driver.sh')
    norm_ns = _normalize_namespace(args.namespace)
    scoped = bool(args.multi_arm or norm_ns)
    lock_kwargs = dict(can_channel=args.can_channel, namespace=norm_ns) if scoped else {}
    scan_kwargs = dict(can_channel=args.can_channel, namespace=norm_ns) if scoped else {}
    try:
        with DriverStartLock(**lock_kwargs):
            processes = active_driver_processes(**scan_kwargs)
            if processes:
                raise StartupBlocked(existing_driver_message(processes))
            scope_desc = f'（ns=/{norm_ns}，can={args.can_channel}）' if norm_ns else ''
            if args.check:
                print(f'启动检查通过{scope_desc}：未发现冲突驱动；本次未启动驱动、未访问 CAN。')
                return 0
            helper = None
            if args.auto_home:
                print(f'驱动检查通过{scope_desc}，正在启动 PiPER 驱动并在就绪后自动回零（加 --no-home 可跳过回零）。', flush=True)
                helper = spawn_auto_home(can_channel=args.can_channel, namespace=norm_ns, arm_type=args.arm_type)
            else:
                print(f'驱动检查通过{scope_desc}，正在启动 PiPER 驱动。', flush=True)
            try:
                os.execvp(command[0], command)
            except BaseException:
                if helper is not None and helper.poll() is None:
                    helper.terminate()
                    try:
                        helper.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        helper.kill()
                        helper.wait()
                raise
    except (StartupBlocked, OSError) as exc:
        print(str(exc), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
