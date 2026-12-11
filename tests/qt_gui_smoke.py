"""Qt integration checks using simulated feedback only, never ROS or CAN.

Run: /usr/bin/python3 common/tools/tests/qt_gui_smoke.py
Add --screenshot /absolute/path.png to capture the actual Qt window. The
offscreen Qt platform is the default, so this test does not use the desktop.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PyQt5.QtCore import QEvent, QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QDialog, QVBoxLayout, QLabel, QWidget

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'console'))
from piperx_control_panel import ControlPanel
from piperx_controller import Controller
from piperx_transport import DemoTransport


class RecordingDemo(DemoTransport):
    """Observe writes without changing the production simulation behavior."""
    def __init__(self):
        self.calls = []
        self.gripper_overrides = {}
        self.gripper_stamp_override = None
        super().__init__()

    def poll(self, now):
        super().poll(now)
        self._state['gripper_values'].update(self.gripper_overrides)
        if self.gripper_stamp_override is not None:
            self._state['gripper_time'] = self.gripper_stamp_override

    def publish(self, positions):
        self.calls.append(('publish', dict(positions)))
        return super().publish(positions)

    def set_gate(self, enabled, token):
        self.calls.append(('gate', enabled))
        return super().set_gate(enabled, token)

    def set_enabled(self, enabled, token):
        self.calls.append(('enable', enabled))
        return super().set_enabled(enabled, token)

    def stop(self, token):
        self.calls.append(('stop',))
        return super().stop(token)

    def switch_mode(self, mode, token):
        self.calls.append(('mode', mode))
        return super().switch_mode(mode, token)

    def end_teaching(self, token):
        self.calls.append(('end_teaching',))
        return super().end_teaching(token)

    def start_gravity(self, config, token):
        self.calls.append(('gravity', dict(config)))
        return super().start_gravity(config, token)

    def release_gripper(self, token):
        self.calls.append(('release_gripper',))
        return super().release_gripper(token)

    def calibrate_gripper(self, token):
        self.calls.append(('calibrate_gripper',))
        return super().calibrate_gripper(token)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--screenshot', type=Path)
    args = parser.parse_args()
    app = QApplication.instance() or QApplication([])
    app.setQuitOnLastWindowClosed(False)
    backend = RecordingDemo()
    backend._gripper_homed = False
    backend._state['positions']['gripper'] = backend._target['gripper'] = 98.6
    controller = Controller(backend)
    panel = ControlPanel(controller, demo=True)
    panel.show()
    panel.activateWindow()

    def pump(seconds=.2, until=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            app.processEvents()
            if until and until():
                return
            time.sleep(.005)
        if until:
            assert until(), (controller.snapshot(), panel.state_title.text(), panel.state_detail.text(),
                             panel.log_box.toPlainText()[-1500:])

    def wait_state(state, timeout=3):
        pump(timeout, lambda: controller.snapshot()['state'] == state)
        pump(.1)

    def positions():
        return controller.snapshot()['backend']['positions'].copy()

    def outside_release():
        QTest.mouseRelease(panel, Qt.LeftButton, pos=QPoint(3, 3))
        wait_state('READY')

    try:
        pump(.25)
        assert backend.calls == [], ('GUI startup wrote control commands', backend.calls)
        assert not any(controller.snapshot()['backend']['motors'].values())
        assert not panel.return_zero_button.isEnabled()

        # A locked edit is an intent, never a motion command or a polling casualty.
        panel.entries['joint2'].setText('42.0')
        QTest.keyClick(panel.entries['joint2'], Qt.Key_Return)
        pump(.2)
        assert panel.entries['joint2'].text() == '42.0'
        assert backend.calls == [], backend.calls

        # One explicit start prepares both devices. A normal width-mode
        # gripper does not require a zero-setting procedure before every use.
        before_start = positions()
        assert panel.manual_button.text() == '开始控制'
        assert panel.manual_button.isEnabled()
        assert not hasattr(panel, 'gripper_button')
        assert not hasattr(panel, 'gripper_zero_button')
        QTest.mouseClick(panel.manual_button, Qt.LeftButton)
        wait_state('READY')
        assert all(controller.snapshot()['backend']['motors'].values())
        assert controller.snapshot()['backend']['gripper_enabled'] is True
        assert controller.snapshot()['backend']['gripper_values']['homing_status'] == 'false'
        assert panel.sliders['joint4'].isEnabled() and panel.sliders['gripper'].isEnabled()
        assert panel.return_zero_button.isEnabled()
        assert positions() == before_start
        published = [call[1] for call in backend.calls if call[0] == 'publish']
        assert published == [{'gripper': before_start['gripper']}], backend.calls
        assert ('enable', True) in backend.calls
        assert not any(call[0] in ('release_gripper', 'calibrate_gripper', 'mode') for call in backend.calls)
        QTest.mouseClick(panel.manual_button, Qt.LeftButton)
        wait_state('LOCKED')
        assert all(controller.snapshot()['backend']['motors'].values())
        assert controller.snapshot()['backend']['gripper_enabled'] is True
        backend.calls.clear()
        QTest.mouseClick(panel.manual_button, Qt.LeftButton)
        wait_state('READY')
        assert not any(call[0] in ('publish', 'enable', 'release_gripper', 'calibrate_gripper') for call in backend.calls), backend.calls
        QTest.mouseClick(panel.manual_button, Qt.LeftButton)
        wait_state('LOCKED')

        # Deactivation can beat both the worker and the next rendered snapshot.
        panel.toggle_manual()
        panel._lock_for_inactive('离线测试：开始请求后立即失焦')
        wait_state('LOCKED')
        pump(.2)
        assert controller.snapshot()['state'] == 'LOCKED', 'Queued unlock survived focus loss'
        panel.toggle_manual()
        wait_state('READY')

        stale_view = dict(panel.last_snapshot)
        stale_view['state'] = 'LOCKED'
        panel.last_snapshot = stale_view
        panel._lock_for_inactive('离线测试：显示状态尚未更新时失焦')
        wait_state('LOCKED')
        panel.toggle_manual()
        wait_state('READY')

        # The window owns this dialog: focus within the app must not lock the arm.
        dialog = QDialog(panel)
        dialog.setWindowTitle('离线测试对话框')
        layout = QVBoxLayout(dialog)
        layout.addWidget(QLabel('只测试应用内焦点切换，不发出任何硬件指令。'))
        dialog.setModal(True)
        dialog.show()
        dialog.activateWindow()
        pump(.15)
        assert controller.snapshot()['state'] == 'READY', 'Owned dialog caused spurious lock'
        QApplication.sendEvent(app, QEvent(QEvent.ApplicationDeactivate))
        wait_state('LOCKED')
        dialog.close()
        panel.activateWindow()
        pump(.15)
        assert controller.snapshot()['state'] == 'LOCKED', 'Owned dialog hid real app deactivation'
        panel.toggle_manual()
        wait_state('READY')

        baseline = positions()
        slider = panel.sliders['joint4']
        QTest.mousePress(slider, Qt.LeftButton, pos=QPoint(round(slider.x(20)), slider.height() // 2))
        pump(.55)
        assert positions()['joint4'] > baseline['joint4'] + .02
        for joint in ('joint1', 'joint2', 'joint3', 'joint5', 'joint6'):
            assert positions()[joint] == baseline[joint], (joint, positions(), baseline)
        assert slider.isEnabled(), 'Active slider was disabled while held'
        outside_release()
        held = positions()['joint4']
        pump(.2)
        assert abs(positions()['joint4'] - held) < .02
        assert not slider.pressed

        # Enabled is not the same as gripper-ready. Explain its own blocker
        # visibly while keeping a healthy six-axis manual session available.
        backend.calls.clear()
        backend.gripper_overrides['mode'] = 'angle'
        pump(.3)
        assert controller.snapshot()['state'] == 'READY'
        assert panel.sliders['joint4'].isEnabled()
        assert not panel.sliders['gripper'].isEnabled()
        assert panel.gripper_reason.isVisible()
        assert '宽度模式' in panel.gripper_reason.text()
        assert '未就绪' in panel.metric_labels['gripper'].text()
        assert '角度模式' in panel.gripper_diagnostic.text()
        assert not panel.return_zero_button.isEnabled()
        assert backend.calls == [], ('Displaying gripper blocker wrote commands', backend.calls)

        backend.gripper_overrides.clear()
        backend.gripper_overrides['overheating'] = 'true'
        pump(.3)
        assert controller.snapshot()['state'] == 'READY'
        assert not panel.sliders['gripper'].isEnabled()
        assert '过温' in panel.gripper_reason.text()
        assert '过温' in panel.gripper_diagnostic.text()
        backend.gripper_overrides.clear()
        backend.gripper_stamp_override = time.monotonic() - 2.
        pump(.3)
        assert '超时' in panel.gripper_reason.text()
        assert '状态过期' in panel.gripper_diagnostic.text()
        assert panel.sliders['joint4'].isEnabled()
        assert backend.calls == []

        backend.gripper_stamp_override = None
        pump(.2)
        assert panel.sliders['gripper'].isEnabled()
        assert '已就绪' in panel.gripper_reason.text()
        baseline = positions()
        backend.calls.clear()
        grip_slider = panel.sliders['gripper']
        QTest.mousePress(grip_slider, Qt.LeftButton, pos=QPoint(round(grip_slider.x(45)), grip_slider.height() // 2))
        pump(.4)
        assert positions()['gripper'] < baseline['gripper'] - .02
        outside_release()
        held_gripper = positions()['gripper']
        pump(.2)
        assert abs(positions()['gripper'] - held_gripper) < .02
        for joint in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'):
            assert positions()[joint] == baseline[joint], (joint, positions(), baseline)
        assert backend.calls and all(call[0] == 'publish' and set(call[1]) == {'gripper'} for call in backend.calls), backend.calls

        # Reproduce the live feedback: enabled width-mode gripper, bit7=false.
        # It remains in the same manual session, with no separate activation
        # or calibration dialog and no unsolicited command when status updates.
        backend._gripper_homed = False
        backend.calls.clear()
        pump(.3)
        assert controller.snapshot()['state'] == 'READY'
        assert panel.sliders['gripper'].isEnabled()
        assert panel.sliders['joint4'].isEnabled()
        assert '标定' not in panel.gripper_reason.text()
        assert '零位设置' not in panel.gripper_reason.text()
        assert backend.calls == []
        if args.screenshot:
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            assert panel.grab().save(str(args.screenshot.with_name(args.screenshot.stem + '_combined' + args.screenshot.suffix)))

        # An unrelated top-level window must end the session. Returning focus
        # must leave it locked until another explicit manual-control request.
        other_window = QWidget()
        other_window.setWindowTitle('离线焦点测试')
        other_window.show()
        other_window.activateWindow()
        wait_state('LOCKED')
        other_window.close()
        panel.activateWindow()
        pump(.15)
        assert controller.snapshot()['state'] == 'LOCKED'
        panel.toggle_manual()
        wait_state('READY')

        # Editing and Enter do not move; the hold button is the explicit deadman.
        baseline = positions()
        panel.entries['joint2'].setText('40.0')
        QTest.keyClick(panel.entries['joint2'], Qt.Key_Return)
        pump(.2)
        assert positions() == baseline
        go = panel.row_buttons['joint2'][2]
        QTest.mousePress(go, Qt.LeftButton)
        pump(.3)
        assert positions()['joint2'] > baseline['joint2'] + .02
        assert go.isEnabled(), 'Active hold button was disabled and could lose release'
        outside_release()

        # Changing pages ends a manual session without disabling the motors.
        panel.set_page(1)
        wait_state('LOCKED')
        assert panel.pages.currentIndex() == 1
        assert all(controller.snapshot()['backend']['motors'].values())
        assert panel.raw_details.isHidden(), 'Raw data should not dominate routine diagnostics'
        assert panel.motor_table.rowCount() == 6
        assert not any('false' in (panel.motor_table.item(row, col).text() if panel.motor_table.item(row, col) else '')
                       for row in range(6) for col in range(panel.motor_table.columnCount()))
        panel.set_page(0)
        panel.toggle_manual()
        wait_state('READY')

        # Minimization locks, but restoration never resumes motion automatically.
        panel.showMinimized()
        wait_state('LOCKED')
        assert all(controller.snapshot()['backend']['motors'].values())
        panel.showNormal()
        panel.activateWindow()
        pump(.2)
        assert controller.snapshot()['state'] == 'LOCKED'

        # Minimum size remains navigable; all controls must remain inside their pages.
        panel.resize(panel.minimumWidth(), panel.minimumHeight())
        pump(.15)
        assert panel.manual_button.isVisible()
        assert panel.state_title.isVisible()
        for spin in (panel.rate_joint, panel.rate_gripper, panel.step_joint, panel.step_gripper):
            assert spin.height() >= spin.fontMetrics().height() + 10, ('Number editor vertically clipped', spin.height())
        panel.resize(1320, 880)
        panel.toggle_manual()
        wait_state('READY')
        if args.screenshot:
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            assert panel.grab().save(str(args.screenshot))
            panel.set_page(1)
            wait_state('LOCKED')
            diagnostic_path = args.screenshot.with_name(args.screenshot.stem + '_diagnostics' + args.screenshot.suffix)
            assert panel.grab().save(str(diagnostic_path))
            panel.set_page(0)
            panel.toggle_manual()
            wait_state('READY')

        # One click starts a bounded, continuous arm + gripper return. Ordinary
        # mouse release must not cancel it, and conflicting edits stay locked.
        assert panel.return_zero_button.isEnabled()
        backend.calls.clear()
        QTest.mouseClick(panel.return_zero_button, Qt.LeftButton)
        wait_state('RETURNING')
        assert panel.manual_button.isEnabled() and panel.manual_button.text() == '结束控制'
        assert panel.stop_button.isEnabled()
        assert not any(slider.isEnabled() for slider in panel.sliders.values())
        assert not any(entry.isEnabled() for entry in panel.entries.values())
        assert not panel.return_zero_button.isEnabled()
        assert '回到零位' in panel.state_title.text()
        QTest.mouseRelease(panel, Qt.LeftButton, pos=QPoint(3, 3))
        pump(.4)
        assert controller.snapshot()['state'] == 'RETURNING', 'Mouse release interrupted one-click return'
        assert controller.snapshot()['return_zero_progress'] > 0
        assert any(call[0] == 'publish' and len(call[1]) == 7 for call in backend.calls)
        assert not any(call[0] in ('enable', 'mode', 'release_gripper', 'calibrate_gripper') for call in backend.calls)
        if args.screenshot:
            zero_path = args.screenshot.with_name(args.screenshot.stem + '_returning' + args.screenshot.suffix)
            assert panel.grab().save(str(zero_path))

        # The shared end button interrupts a return without disabling devices.
        QTest.mouseClick(panel.manual_button, Qt.LeftButton)
        wait_state('LOCKED')
        assert all(controller.snapshot()['backend']['motors'].values())
        assert controller.snapshot()['backend']['gripper_enabled'] is True
        held = positions()
        pump(.2)
        assert positions() == held
        assert not panel.return_zero_button.isEnabled()
        panel.toggle_manual()
        wait_state('READY')
        QTest.mouseClick(panel.return_zero_button, Qt.LeftButton)
        wait_state('RETURNING')
        QApplication.sendEvent(app, QEvent(QEvent.ApplicationDeactivate))
        wait_state('LOCKED')
        panel.activateWindow()
        pump(.2)
        assert controller.snapshot()['state'] == 'LOCKED', 'Returning resumed after focus recovery'

        # Place only the offline fixture near zero to check measured completion
        # without waiting for a full-range trajectory or touching the real arm.
        with controller._mutex:
            near_zero = dict(joint1=1., joint2=1., joint3=-1., joint4=1., joint5=-1., joint6=1., gripper=1.)
            backend._state['positions'].update(near_zero)
            backend._target.update(near_zero)
        pump(.15)
        panel.toggle_manual()
        wait_state('READY')
        QTest.mouseClick(panel.return_zero_button, Qt.LeftButton)
        wait_state('RETURNING')
        wait_state('READY', 4)
        assert controller.snapshot()['is_at_zero']
        assert panel.return_zero_status.text() == '回零完成'
        assert panel.return_zero_progress.value() == 100
        assert not panel.return_zero_button.isEnabled()
        assert all(abs(value) <= (.5 if joint == 'gripper' else .2) for joint, value in positions().items())
        assert panel.sliders['joint4'].isEnabled() and panel.sliders['gripper'].isEnabled()
        assert all(controller.snapshot()['backend']['motors'].values())
        assert controller.snapshot()['backend']['gripper_enabled'] is True
        if args.screenshot:
            zero_path = args.screenshot.with_name(args.screenshot.stem + '_zero' + args.screenshot.suffix)
            assert panel.grab().save(str(zero_path))

        panel.hold()
        wait_state('LOCKED')
        assert all(controller.snapshot()['backend']['motors'].values())
        assert not any(call == ('enable', False) for call in backend.calls)
        assert controller.snapshot()['can_close']

        # Gravity is an explicit third mode, with measured payload data and
        # the same stop/focus protections. This transport never opens CAN.
        panel.set_page(2)
        panel.select_mode.setCurrentIndex(2)
        pump(.2)
        assert panel.gravity_settings.isVisible()
        assert panel.gravity_fields['mass_g'].value() == 110.
        assert not panel.mode_button.isEnabled(), 'Unknown camera offset must block start'
        panel.gravity_fields['z_mm'].setValue(60.)  # Offline fixture only, not a user measurement.
        pump(.15)
        assert panel.mode_button.isEnabled(), panel.mode_reason.text()
        original_confirm = panel._confirm
        panel._confirm = lambda *args: False
        backend.calls.clear()
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        pump(.15)
        assert backend.calls == []
        panel._confirm = lambda *args: True
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        wait_state('GRAVITY')
        assert '重力补偿' in panel.state_title.text()
        assert '保持开口' in panel.metric_labels['gripper'].text()
        assert panel.manual_button.text() == '退出重力补偿'
        assert not any(slider.isEnabled() for slider in panel.sliders.values())
        assert not panel.return_zero_button.isEnabled()
        assert not any(field.isEnabled() for field in panel.gravity_fields.values())
        assert not any(call[0] in ('publish', 'enable', 'calibrate_gripper') for call in backend.calls)
        if args.screenshot:
            gravity_path = args.screenshot.with_name(args.screenshot.stem + '_gravity' + args.screenshot.suffix)
            assert panel.grab().save(str(gravity_path))
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        wait_state('LOCKED')
        pump(.2)
        assert controller.snapshot()['can_close']
        assert controller.snapshot()['backend']['arm']['mode_feedback'] == '1'
        panel.manual_gripper.setChecked(True)
        panel.damping_fields[2].setValue(80)
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        wait_state('GRAVITY')
        pump(.2)
        assert '已释放' in panel.metric_labels['gripper'].text()
        assert backend._state['gripper_enabled'] is False
        assert next(call for call in reversed(backend.calls) if call[0] == 'gravity')[1]['damping_scale'][2] == .8
        QApplication.sendEvent(app, QEvent(QEvent.ApplicationDeactivate))
        wait_state('LOCKED')
        panel.activateWindow()
        pump(.2)
        assert controller.snapshot()['state'] == 'LOCKED'
        assert all(controller.snapshot()['backend']['motors'].values())
        panel._confirm = original_confirm
        panel.select_mode.setCurrentIndex(0)

        # Reproduce the screenshot: speed=0 blocks movement, but ended teaching
        # must still expose the mode-only recovery action directly on page 3.
        panel.set_page(2)
        backend._state['config'].update(speed_percent=0, error='运动速度配置为 0；关节运动需设为 1–20', mode_error='')
        backend._state['arm'].update(ctrl_mode='2', teach_status='2', arm_status='0', mode_feedback='6')
        # The real screenshot also has J3 just beyond its command range. This
        # must not prevent a mode-only operation or silently become a move.
        backend._state['positions']['joint3'] = 6.0
        backend._target['joint3'] = 6.0
        pump(.25)
        assert panel.page_title.text() == '模式管理'
        assert panel.mode_button.isVisible() and panel.mode_button.isEnabled()
        assert panel.select_mode.isVisible() and panel.select_mode.isEnabled()
        assert not panel.manual_button.isEnabled()
        assert '记录已结束' in panel.mode_status.text()
        assert '可以切换' in panel.mode_reason.text()
        assert panel.motion_config_notice.isVisible()
        assert 'start_driver.sh' in panel.motion_config_notice.text()
        assert '关节运动' in panel.state_title.text()
        if args.screenshot:
            mode_path = args.screenshot.with_name(args.screenshot.stem + '_modes' + args.screenshot.suffix)
            assert panel.grab().save(str(mode_path))

        confirmations = []
        def confirm(answer):
            def choose(title, text, action):
                confirmations.append((title, text, action))
                return answer
            panel._confirm = choose

        backend.calls.clear()
        confirm(False)
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        pump(.15)
        assert backend.calls == [], ('Cancelling mode confirmation wrote a command', backend.calls)
        assert '先确认待机反馈' in confirmations[-1][1]
        confirm(True)
        QTest.mouseClick(panel.mode_button, Qt.LeftButton)
        pump(3, lambda: ('mode', 1) in backend.calls and controller.snapshot()['can_close'])
        assert backend.calls == [('gate', False), ('mode', 1)], backend.calls
        assert controller.snapshot()['backend']['config']['speed_percent'] == 0
        assert not panel.manual_button.isEnabled()
        # A fast action may complete between GUI frames without displaying
        # BUSY. Completed intent must not later send a spurious page-change lock.
        panel._control_requested = True
        panel.last_state = 'LOCKED'
        panel._render(controller.snapshot())
        assert not panel._control_requested

        # Active recording has its own explicitly confirmed action. Replay and
        # pause stay blocked and must not be presented as an ended recording.
        backend._state['arm'].update(ctrl_mode='2', teach_status='1', arm_status='11', mode_feedback='6')
        pump(.25)
        assert '正在记录' in panel.mode_status.text()
        assert not panel.mode_button.isEnabled()
        assert panel.end_teaching_button.isEnabled()
        backend.calls.clear()
        confirm(False)
        QTest.mouseClick(panel.end_teaching_button, Qt.LeftButton)
        pump(.15)
        assert backend.calls == [], ('Cancelling end-teaching confirmation wrote a command', backend.calls)
        assert '结束本次拖动示教记录' in confirmations[-1][1]
        confirm(True)
        QTest.mouseClick(panel.end_teaching_button, Qt.LeftButton)
        pump(3, lambda: ('end_teaching',) in backend.calls and controller.snapshot()['can_close'])
        assert backend.calls == [('gate', False), ('end_teaching',)], backend.calls
        assert controller.snapshot()['backend']['arm']['ctrl_mode'] == '1'

        for teach, status, expected in (('3', '12', '播放中'), ('4', '13', '已暂停')):
            backend._state['arm'].update(ctrl_mode='2', teach_status=teach, arm_status=status, mode_feedback='6')
            pump(.2)
            assert expected in panel.mode_status.text()
            assert not panel.mode_button.isEnabled()
            assert not panel.end_teaching_button.isEnabled()
            assert '原流程' in panel.mode_reason.text()

        panel.resize(panel.minimumWidth(), panel.minimumHeight())
        pump(.15)
        page = panel.pages.widget(2)
        for widget in (panel.mode_button, panel.select_mode, panel.end_teaching_button, panel.motion_config_notice):
            assert widget.isVisible() and page.rect().contains(widget.geometry()), ('Mode control outside page', widget.geometry(), page.rect())

        # Show independent blockers together, with the connection conflict
        # first, rather than alternating between ambiguous speed replies.
        backend._state['graph_error'] = '检测到 2 个同名驱动 /agx_arm_ctrl_single_node；请停止多余驱动，只保留一个'
        backend._state['arm'].update(ctrl_mode='2', teach_status='2', arm_status='0', mode_feedback='1')
        backend.calls.clear()
        panel.set_page(0)
        pump(.3)
        assert '2 个同名驱动' in panel.state_detail.text()
        assert panel.blockers_button.isVisible()
        QTest.mouseClick(panel.blockers_button, Qt.LeftButton)
        pump(.3)
        assert panel.pages.currentIndex() == 1
        details = panel.blockers_view.toPlainText()
        for detail in ('2 个同名驱动', '速度配置为 0', 'J3', '+6.0', '模式管理'):
            assert detail in details, (detail, details)
        assert not panel.mode_button.isEnabled() and not panel.manual_button.isEnabled()
        assert backend.calls == [], ('Inspecting blockers wrote commands', backend.calls)
        page = panel.pages.widget(1)
        for widget in (panel.blockers_view, panel.motor_table, panel.configuration_text, panel.raw_toggle):
            assert page.rect().contains(widget.geometry()), ('Diagnostics outside minimum page', widget.geometry(), page.rect())
        if args.screenshot:
            panel.resize(1320, 880)
            pump(.1)
            diagnostic_path = args.screenshot.with_name(args.screenshot.stem + '_blockers' + args.screenshot.suffix)
            assert panel.grab().save(str(diagnostic_path))
        print('PASS: passive startup; editable targets; owned/external focus; bounded all-six drag; outside release; numeric hold; diagnostics; page/minimize lock; enabled stop; mode/teaching confirmation and cancellation; speed/range-independent mode actions; combined single-click enable/start; gripper bit7=false drag; independent gripper fault visibility; one-click combined zero return and progress; return stop/focus cancellation and measured completion; gravity payload/confirmation/start/stop/focus; playback blocking; all blockers and connection priority; minimum layouts; safe close')
    finally:
        controller.lock('离线界面测试结束')
        pump(3, lambda: controller.snapshot()['can_close'])
        assert controller.close()
        panel.close()
        app.processEvents()


if __name__ == '__main__':
    main()
