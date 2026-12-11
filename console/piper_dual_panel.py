#!/usr/bin/env python3
"""Standalone Dual-Arm Qt console for the AgileX PiPER series.

Shares the exact same safety state machine (piperx_controller), ROS 2/SDK
transport (piperx_transport), model limits (piper_models), and per-arm view
(ControlPanel) as the single-arm console, while hosting two completely
independent arms (left_arm + right_arm) with global Esc emergency hold and
synchronized dual-arm return-to-zero.
"""
from __future__ import annotations

import argparse
import sys
import time

try:
    from PyQt5.QtCore import QEvent, Qt, QTimer
    from PyQt5.QtGui import QKeySequence
    from PyQt5.QtWidgets import (
        QApplication, QButtonGroup, QFrame, QMainWindow, QMessageBox,
        QShortcut, QStackedWidget, QWidget,
    )
except ImportError as exc:
    raise SystemExit('缺少 Qt 界面依赖。请使用系统 Python；Ubuntu 依赖包为 python3-pyqt5。') from exc

from piper_models import DEFAULT_ARM_TYPE, SUPPORTED_ARM_TYPES, arm_label
from piperx_controller import Controller, JOINTS
from piperx_control_panel import (
    ControlPanel, STYLE, box, button, configure_application, fresh, label,
)

DUAL_STYLE = STYLE + """
QFrame#dualBar { background: #14272F; border-bottom: 1px solid #24404B; }
QLabel#dualBrand { color: #E8F4F0; font-size: 14px; font-weight: 700; letter-spacing: 0.4px; }
QPushButton#dualTab { background: #1C353F; color: #B4CCD0; border: 1px solid #2B4B57; border-radius: 8px; padding: 6px 14px; min-height: 44px; text-align: left; font-weight: 500; }
QPushButton#dualTab:hover { background: #244350; color: #EFF8F5; }
QPushButton#dualTab:checked { background: #285247; color: #A6F0CE; border-color: #45A383; font-weight: 600; }
QPushButton#dualAction { background: #203C46; color: #DDEEE8; border: 1px solid #355D6A; border-radius: 7px; padding: 8px 14px; font-weight: 600; }
QPushButton#dualAction:hover { background: #294B57; }
QPushButton#dualAction:disabled { background: #192E36; color: #6E8790; border-color: #243C46; }
QPushButton#dualStop { background: #C94A42; color: white; border: 1px solid #DC6159; border-radius: 7px; padding: 8px 16px; font-weight: 700; }
QPushButton#dualStop:hover { background: #D7564E; }
"""


class DualArmControlPanel(QMainWindow):
    """Dedicated dual-arm window hosting two independent ControlPanel instances."""

    def __init__(self, left_controller, right_controller, *, demo=False,
                 left_ns='left_arm', right_ns='right_arm'):
        super().__init__()
        app = QApplication.instance()
        configure_application(app)
        app.setStyleSheet(DUAL_STYLE)
        self.demo = demo
        self.left_ns = left_ns.strip().strip('/')
        self.right_ns = right_ns.strip().strip('/')
        self.setWindowTitle('PiPER 双臂控制台' + (' · 离线演示' if demo else ''))
        self.resize(1360, 1000)
        self.setMinimumSize(1160, 780)
        self._closing = False
        self._allow_close = False
        self._close_deadline = 0.

        central = QWidget()
        self.setCentralWidget(central)
        root = box(central, margins=(0, 0, 0, 0), spacing=0)

        bar = QFrame()
        bar.setObjectName('dualBar')
        bar_layout = box(bar, horizontal=True, margins=(18, 10, 18, 10), spacing=12)
        bar_layout.addWidget(label('PiPER 双臂控制台', 'dualBrand'))

        self.tab_group = QButtonGroup(self)
        self.tab_group.setExclusive(True)
        self.left_tab = button(f'左臂 · /{self.left_ns}', lambda: self.select_arm(0), 'dualTab')
        self.right_tab = button(f'右臂 · /{self.right_ns}', lambda: self.select_arm(1), 'dualTab')
        for idx, tab in enumerate((self.left_tab, self.right_tab)):
            tab.setCheckable(True)
            tab.setMinimumWidth(260)
            self.tab_group.addButton(tab, idx)
            bar_layout.addWidget(tab)
        self.left_tab.setChecked(True)

        bar_layout.addStretch(1)
        self.dual_home_button = button('双臂同时回零', self.return_zero_both, 'dualAction')
        self.dual_stop_button = button('双臂急停保持   Esc', self.hold_all, 'dualStop')
        bar_layout.addWidget(self.dual_home_button)
        bar_layout.addWidget(self.dual_stop_button)
        root.addWidget(bar)

        self.stack = QStackedWidget()
        self.left_panel = ControlPanel(left_controller, demo=demo, arm_name='左臂',
                                       namespace=self.left_ns, embedded=True)
        self.right_panel = ControlPanel(right_controller, demo=demo, arm_name='右臂',
                                        namespace=self.right_ns, embedded=True)
        # Re-apply dual stylesheet because ControlPanel.__init__ applies base STYLE.
        app.setStyleSheet(DUAL_STYLE)
        self.panels = (self.left_panel, self.right_panel)
        for panel in self.panels:
            self.stack.addWidget(panel)
        root.addWidget(self.stack, 1)

        self._escape = QShortcut(QKeySequence(Qt.Key_Escape), self)
        self._escape.activated.connect(self.hold_all)
        app.installEventFilter(self)

        self.sync_timer = QTimer(self)
        self.sync_timer.setInterval(100)
        self.sync_timer.timeout.connect(self._refresh_header)
        self.sync_timer.start()
        self._refresh_header()

    def select_arm(self, index):
        current = self.stack.currentIndex()
        if current != index:
            self.panels[current].release()
            self.stack.setCurrentIndex(index)
        self.left_tab.setChecked(index == 0)
        self.right_tab.setChecked(index == 1)

    def hold_all(self):
        for panel in self.panels:
            panel.hold()

    def return_zero_both(self):
        issues = []
        for title, panel in (('左臂', self.left_panel), ('右臂', self.right_panel)):
            snap = panel.last_snapshot
            if snap.get('state') != 'READY':
                issues.append(f'{title}尚未开始控制（当前状态：{snap.get("state", "未知")}）')
            elif snap.get('return_zero_error'):
                issues.append(f'{title}：{snap["return_zero_error"]}')
        if issues:
            QMessageBox.information(self, '双臂回零未就绪',
                                    '请先在左臂与右臂各自点击「开始控制」确认就绪后再执行双臂同时回零：\n\n• '
                                    + '\n• '.join(issues))
            return
        reply = QMessageBox.question(
            self, '确认双臂同时回零',
            '即将同时将左臂与右臂六轴缓慢回到 0° 并闭合两侧夹爪。\n'
            '请确认双臂工作空间互不干涉、路径畅通且两侧夹爪均已取下物体。\n'
            '过程中可随时点击「双臂急停保持」或按 Esc 中止。',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply != QMessageBox.Yes:
            return
        for panel in self.panels:
            panel.release()
            panel.controller.heartbeat()
            panel._control_requested = True
            panel.controller.return_zero()

    @staticmethod
    def _arm_badge(panel, title, ns):
        snap = panel.last_snapshot
        data = snap.get('backend', {})
        state = snap.get('state', 'LOCKED')
        model = arm_label(snap.get('arm_type'))
        can_port = data.get('config', {}).get('can_port') or '--'
        motors = data.get('motors', {})
        enabled = sum(motors.get(j) is True for j in JOINTS[:6])
        if state == 'RETURNING':
            pct = int(snap.get('return_zero_progress', 0.) * 100)
            status = f'回零 {pct}%'
        elif state in ('GRAVITY', 'GRAVITY_STARTING'):
            status = '重力补偿'
        elif state == 'READY':
            status = '已就绪'
        elif state == 'DRAGGING':
            status = '运动中'
        elif state == 'MOVING':
            status = '前往位姿'
        elif state == 'FAULT':
            status = '故障'
        elif not fresh(data, 'positions_time', .5):
            status = '等待连接'
        else:
            status = '待命'
        return f'{title} ({model} · /{ns})\n{can_port} · {status} · 电机 {enabled}/6'

    def _refresh_header(self):
        self.left_tab.setText(self._arm_badge(self.left_panel, '左臂', self.left_ns))
        self.right_tab.setText(self._arm_badge(self.right_panel, '右臂', self.right_ns))
        both_ready = all(
            p.last_snapshot.get('state') == 'READY' and not p.last_snapshot.get('return_zero_error')
            for p in self.panels
        )
        self.dual_home_button.setEnabled(both_ready)
        if self._closing:
            if all(p.controller.snapshot().get('can_close') for p in self.panels):
                self.close()
            elif time.monotonic() > self._close_deadline:
                self._closing = False
                for p in self.panels:
                    p.log('尚未确认双臂控制已全部结束，窗口保持打开；请检查真实机械臂状态。')

    def _lock_all_for_inactive(self, reason):
        for panel in self.panels:
            panel._lock_for_inactive(reason)

    def _check_focus(self):
        active = QApplication.activeWindow()
        modal = QApplication.activeModalWidget()
        def owned(widget):
            while widget is not None:
                if widget is self:
                    return True
                widget = widget.parent()
            return False
        if QApplication.applicationState() == Qt.ApplicationActive:
            if owned(active) or owned(modal):
                return
        self._lock_all_for_inactive('双臂窗口失去焦点，已结束手动控制')

    def eventFilter(self, watched, event):
        if event.type() == QEvent.ApplicationDeactivate:
            self._lock_all_for_inactive('应用已切到后台，已结束手动控制')
        elif watched is self and event.type() == QEvent.WindowDeactivate:
            QTimer.singleShot(40, self._check_focus)
        return super().eventFilter(watched, event)

    def changeEvent(self, event):
        if event.type() == QEvent.WindowStateChange and self.isMinimized():
            self._lock_all_for_inactive('双臂窗口已最小化')
        super().changeEvent(event)

    def closeEvent(self, event):
        if self._allow_close:
            event.accept()
            return
        if all(p.controller.snapshot().get('can_close') for p in self.panels):
            self._allow_close = True
            self.sync_timer.stop()
            QApplication.instance().removeEventFilter(self)
            for panel in self.panels:
                panel.finish_embedded_close()
            event.accept()
        else:
            event.ignore()
            if not self._closing:
                self._closing = True
                self._close_deadline = time.monotonic() + 5.
                self.hold_all()


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER 全系列双臂桌面控制台')
    parser.add_argument('--demo', action='store_true', help='离线演示，不连接 ROS / CAN')
    parser.add_argument('--arm-type', default='auto',
                        choices=('auto',) + SUPPORTED_ARM_TYPES,
                        help='默认双臂型号（默认 auto 自动识别驱动配置）')
    parser.add_argument('--left-arm-type', default='', choices=('', 'auto') + SUPPORTED_ARM_TYPES,
                        help='单独指定左臂型号')
    parser.add_argument('--right-arm-type', default='', choices=('', 'auto') + SUPPORTED_ARM_TYPES,
                        help='单独指定右臂型号')
    parser.add_argument('--left-can', default='can_left', help='左臂 SocketCAN 接口名')
    parser.add_argument('--right-can', default='can_right', help='右臂 SocketCAN 接口名')
    parser.add_argument('--left-ns', default='left_arm', help='左臂 ROS 2 命名空间')
    parser.add_argument('--right-ns', default='right_arm', help='右臂 ROS 2 命名空间')
    parser.add_argument('--firmware', default='auto', help='固件协议版本（默认 auto）')
    parser.add_argument('--smoke-test', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.smoke_test and not args.demo:
        parser.error('--smoke-test 只允许离线演示')
    if args.left_can == args.right_can:
        parser.error('左臂与右臂不能共用同一个 CAN 接口')
    if args.left_ns.strip().strip('/') == args.right_ns.strip().strip('/'):
        parser.error('左臂与右臂不能共用同一个 ROS 命名空间')

    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app = QApplication([sys.argv[0]])
    from piperx_transport import DemoTransport, RosTransport
    left_arm = args.left_arm_type or args.arm_type
    right_arm = args.right_arm_type or args.arm_type
    try:
        if args.demo:
            left_backend = DemoTransport(
                arm_type=DEFAULT_ARM_TYPE if left_arm == 'auto' else left_arm,
                can_port=args.left_can)
            right_backend = DemoTransport(
                arm_type=DEFAULT_ARM_TYPE if right_arm == 'auto' else right_arm,
                can_port=args.right_can)
        else:
            left_backend = RosTransport(can_channel=args.left_can, namespace=args.left_ns,
                                        firmware=args.firmware, arm_type=left_arm)
            right_backend = RosTransport(can_channel=args.right_can, namespace=args.right_ns,
                                         firmware=args.firmware, arm_type=right_arm)
    except ImportError as exc:
        raise SystemExit(f'运行依赖不可用：{exc}\n请使用 scripts/run_dual_panel.sh 启动；离线预览加 --demo。') from exc

    panel = DualArmControlPanel(
        Controller(left_backend), Controller(right_backend),
        demo=args.demo, left_ns=args.left_ns, right_ns=args.right_ns)
    panel.show()
    if args.smoke_test:
        QTimer.singleShot(1000, panel.close)
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
