"""Single-driver startup tests: only fake processes, never ROS or CAN."""
from pathlib import Path
import selectors
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
import piperx_startup as startup


class StartupTests(unittest.TestCase):
    def test_matches_installed_driver_and_ros_launch_command_positions(self):
        commands = [
            ['/install/agx_arm_ctrl/lib/agx_arm_ctrl/agx_arm_ctrl_single', '--ros-args'],
            ['/usr/bin/python3', '/install/lib/agx_arm_ctrl/agx_arm_ctrl_single', '--ros-args'],
            ['python3.12', '/src/agx_arm_ctrl_single_node.py'],
            ['python3', '-m', 'agx_arm_ctrl.agx_arm_ctrl_single_node'],
            ['/opt/ros/jazzy/bin/ros2', 'launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py'],
            ['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'agx_arm_ctrl',
             'start_single_agx_arm.launch.py', 'can_port:=can_piper'],
            ['ros2', 'run', 'agx_arm_ctrl', 'agx_arm_ctrl_single'],
        ]
        for command in commands:
            with self.subTest(command=command):
                self.assertIsNotNone(startup.driver_process_kind(command))

    def test_does_not_match_viewers_shell_text_or_arbitrary_arguments(self):
        commands = [[], ['rviz2'], ['robot_state_publisher'],
                    ['ros2', 'launch', 'agx_arm_description', 'display.launch.py'],
                    ['ros2', 'topic', 'echo', '/feedback/joint_states'],
                    ['bash', '-c', 'ros2 launch agx_arm_ctrl start_single_agx_arm.launch.py'],
                    ['rg', 'agx_arm_ctrl_single'],
                    ['python3', '/work/piperx_startup.py', '--', 'ros2', 'launch', 'agx_arm_ctrl',
                     'start_single_agx_arm.launch.py'],
                    ['python3', '-c', 'agx_arm_ctrl_single'],
                    ['another_program', 'agx_arm_ctrl_single']]
        for command in commands:
            with self.subTest(command=command):
                self.assertIsNone(startup.driver_process_kind(command))

    def test_scan_reports_exact_pids_and_excludes_own_ancestors(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for pid, argv in ((20, ['ros2', 'launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py']),
                              (30, ['python3', '/install/agx_arm_ctrl_single']),
                              (40, ['rviz2']), (50, ['bash', '-c', 'agx_arm_ctrl_single'])):
                (root / str(pid)).mkdir()
                (root / str(pid) / 'cmdline').write_bytes(b'\0'.join(arg.encode() for arg in argv))
            (root / 'gone').mkdir()
            found = startup.active_driver_processes(root, ignored={20})
            self.assertEqual(found, [dict(pid=30, kind='机械臂驱动')])
            self.assertIn('PID 30', startup.existing_driver_message(found))

    def test_ancestor_detection_handles_spaces_in_command_name(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for pid, parent in ((30, 20), (20, 1), (1, 0)):
                (root / str(pid)).mkdir()
                (root / str(pid) / 'stat').write_text(f'{pid} (process (name) with spaces) S {parent} 0 0')
            self.assertEqual(startup.ancestor_pids(30, root), {30, 20, 1})

    def test_lock_rejects_second_launcher_and_is_reusable_after_exit(self):
        with tempfile.TemporaryDirectory() as temporary:
            lock_path = Path(temporary) / 'driver.lock'
            with startup.DriverStartLock(lock_path) as owner:
                self.assertIsNotNone(owner.fd)
                with self.assertRaisesRegex(startup.StartupBlocked, '未启动第二个驱动'):
                    with startup.DriverStartLock(lock_path):
                        self.fail('Second startup acquired lock')
            self.assertTrue(lock_path.exists(), 'Lock inode must remain stable')
            with startup.DriverStartLock(lock_path):
                pass

    def test_lock_survives_exec_until_fake_launch_process_exits(self):
        with tempfile.TemporaryDirectory() as temporary:
            lock_path = Path(temporary) / 'driver.lock'
            helper_dir = str(Path(startup.__file__).parent)
            code = (
                'import os, sys; sys.path.insert(0, sys.argv[1]); '
                'from piperx_startup import DriverStartLock; '
                'lock=DriverStartLock(sys.argv[2]); lock.__enter__(); '
                'os.execv(sys.executable, [sys.executable, "-c", '
                '"import sys; print(\'ready\', flush=True); sys.stdin.readline()"]);'
            )
            with subprocess.Popen([sys.executable, '-c', code, helper_dir, str(lock_path)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True) as process:
                try:
                    with selectors.DefaultSelector() as selector:
                        selector.register(process.stdout, selectors.EVENT_READ)
                        self.assertTrue(selector.select(timeout=3), 'Fake child did not reach exec')
                    self.assertEqual(process.stdout.readline().strip(), 'ready')
                    with self.assertRaises(startup.StartupBlocked):
                        with startup.DriverStartLock(lock_path):
                            self.fail('Exec lost the inherited lock')
                    process.communicate('\n', timeout=3)
                    self.assertEqual(process.returncode, 0)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.communicate()
            with startup.DriverStartLock(lock_path):
                pass

    def test_existing_driver_blocks_exec_without_killing_it(self):
        with patch.object(startup, 'DriverStartLock') as lock, \
                patch.object(startup, 'active_driver_processes', return_value=[dict(pid=321, kind='机械臂驱动')]), \
                patch.object(startup.os, 'execvp') as execute, patch.object(startup.os, 'kill') as kill:
            self.assertEqual(startup.main(['--', 'ros2', 'launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py']), 1)
            execute.assert_not_called()
            kill.assert_not_called()
            lock.return_value.__exit__.assert_called_once()

    def test_check_only_never_launches_anything(self):
        with patch.object(startup, 'DriverStartLock'), \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup.os, 'execvp') as execute:
            self.assertEqual(startup.main(['--check']), 0)
            execute.assert_not_called()

    def test_success_executes_exact_command_with_arguments(self):
        command = ['ros2', 'launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py', 'speed_percent:=10']
        with patch.object(startup, 'DriverStartLock'), \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup.os, 'execvp', side_effect=SystemExit(0)) as execute:
            with self.assertRaises(SystemExit):
                startup.main(['--', *command])
            execute.assert_called_once_with(command[0], command)

    def test_launch_failure_releases_lock(self):
        with patch.object(startup, 'DriverStartLock') as lock, \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup.os, 'execvp', side_effect=FileNotFoundError('fake missing executable')):
            self.assertEqual(startup.main(['--', 'missing']), 1)
            lock.return_value.__exit__.assert_called_once()

    def test_auto_home_spawns_helper_only_after_checks_and_before_exec(self):
        command = ['ros2', 'launch', 'agx_arm_ctrl', 'start_single_agx_arm.launch.py']
        helper = Mock()
        helper.poll.return_value = None
        with patch.object(startup, 'DriverStartLock'), \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup, 'spawn_auto_home', return_value=helper) as spawn, \
                patch.object(startup.os, 'execvp', side_effect=SystemExit(0)) as execute:
            with self.assertRaises(SystemExit):
                startup.main(['--auto-home', '--can-channel', 'can_custom', '--', *command])
            spawn.assert_called_once_with(can_channel='can_custom', namespace='', arm_type='auto')
            execute.assert_called_once_with(command[0], command)

    def test_check_with_auto_home_never_spawns_helper(self):
        with patch.object(startup, 'DriverStartLock'), \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup, 'spawn_auto_home') as spawn, \
                patch.object(startup.os, 'execvp') as execute:
            self.assertEqual(startup.main(['--check', '--auto-home']), 0)
            spawn.assert_not_called()
            execute.assert_not_called()

    def test_existing_driver_blocks_auto_home_helper(self):
        with patch.object(startup, 'DriverStartLock'), \
                patch.object(startup, 'active_driver_processes', return_value=[dict(pid=123, kind='机械臂驱动')]), \
                patch.object(startup, 'spawn_auto_home') as spawn, \
                patch.object(startup.os, 'execvp') as execute:
            self.assertEqual(startup.main(['--auto-home', '--', 'ros2', 'launch', 'agx_arm_ctrl',
                                           'start_single_agx_arm.launch.py']), 1)
            spawn.assert_not_called()
            execute.assert_not_called()

    def test_exec_failure_terminates_auto_home_helper_and_releases_lock(self):
        helper = Mock()
        helper.poll.return_value = None
        with patch.object(startup, 'DriverStartLock') as lock, \
                patch.object(startup, 'active_driver_processes', return_value=[]), \
                patch.object(startup, 'spawn_auto_home', return_value=helper), \
                patch.object(startup.os, 'execvp', side_effect=FileNotFoundError('missing')):
            self.assertEqual(startup.main(['--auto-home', '--', 'missing']), 1)
            helper.terminate.assert_called_once()
            helper.wait.assert_called_once()
            lock.return_value.__exit__.assert_called_once()

    def test_dual_arm_locks_and_process_scan_allow_distinct_can_and_namespace(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / '101').mkdir()
            (root / '101' / 'cmdline').write_bytes(b'\0'.join([
                b'ros2', b'launch', b'agx_arm_ctrl', b'start_single_agx_arm.launch.py',
                b'can_port:=can_left', b'namespace:=left_arm',
            ]))
            (root / '102').mkdir()
            (root / '102' / 'cmdline').write_bytes(b'\0'.join([
                b'python3', b'/install/agx_arm_ctrl_single',
                b'--ros-args', b'-r', b'__ns:=/left_arm', b'-p', b'can_port:=can_left',
            ]))
            # Right arm on distinct CAN & namespace has zero conflict.
            self.assertEqual(
                startup.active_driver_processes(root, ignored=set(), can_channel='can_right', namespace='right_arm'),
                [],
            )
            # Same namespace conflicts even with different CAN.
            same_ns = startup.active_driver_processes(root, ignored=set(), can_channel='can_right', namespace='left_arm')
            self.assertEqual([p['pid'] for p in same_ns], [101, 102])
            # Same CAN conflicts even with different namespace.
            same_can = startup.active_driver_processes(root, ignored=set(), can_channel='can_left', namespace='right_arm')
            self.assertEqual([p['pid'] for p in same_can], [101, 102])

        # Scoped DriverStartLock allows distinct (can, ns) concurrently and blocks overlap.
        with startup.DriverStartLock(can_channel='can_test_left_ut', namespace='ut_left'):
            with startup.DriverStartLock(can_channel='can_test_right_ut', namespace='ut_right'):
                with self.assertRaises(startup.StartupBlocked):
                    with startup.DriverStartLock(can_channel='can_test_left_ut', namespace='ut_other'):
                        self.fail('Duplicate CAN lock should block')
                with self.assertRaises(startup.StartupBlocked):
                    with startup.DriverStartLock(can_channel='can_test_other_ut', namespace='ut_right'):
                        self.fail('Duplicate namespace lock should block')


if __name__ == '__main__':
    unittest.main()
