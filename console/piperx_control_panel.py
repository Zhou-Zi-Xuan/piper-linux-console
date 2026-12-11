#!/usr/bin/env python3
"""PiPER-X Qt console. --demo never imports ROS or connects to CAN.

The independent controller owns motion, limits and watchdogs. Starting this
window observes feedback only; it never enables motors or changes modes.
"""
from __future__ import annotations

import argparse
import html
import json
import math
from pathlib import Path
import queue
import re
import sys
import time

try:
    from PyQt5.QtCore import QEvent, QLocale, QPointF, QRectF, Qt, QTimer, pyqtSignal
    from PyQt5.QtGui import QColor, QDoubleValidator, QFont, QKeySequence, QPainter, QPen
    from PyQt5.QtWidgets import (
        QAbstractItemView, QApplication, QButtonGroup, QCheckBox, QComboBox,
        QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout, QHeaderView, QLabel,
        QLayout, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton,
        QScrollArea, QShortcut, QSizePolicy, QStackedWidget, QTableWidget,
        QTableWidgetItem, QTextBrowser, QVBoxLayout, QWidget,
    )
except ImportError as exc:
    raise SystemExit('缺少 Qt 界面依赖。请使用系统 Python；Ubuntu 依赖包为 python3-pyqt5。') from exc

from piper_models import (
    ARM_JOINTS, DEFAULT_ARM_TYPE, SUPPORTED_ARM_TYPES, arm_brand, arm_label, limits_for_arm,
)
from piperx_controller import (
    Controller,
    DEFAULT_GRIPPER_RATE_MM_S,
    DEFAULT_JOINT_RATE_DEG_S,
    JOINTS,
    LIMITS,
    MAX_GRIPPER_RATE_MM_S,
    MAX_JOINT_RATE_DEG_S,
    diagnostic_issue,
    readiness_error,
)
from piperx_ik import solve_ik

CTRL_MODES = {0: '待机', 1: 'CAN 控制', 2: '示教', 3: '以太网', 4: 'Wi-Fi',
              5: '遥控', 6: '联动示教', 7: '离线轨迹'}
MOTION_MODES = {0: 'MOVE P', 1: 'MOVE J', 2: 'MOVE L', 3: 'MOVE C',
                4: 'MIT', 5: 'CPV', 6: 'MIT'}
TEACH_STATES = {0: '未开启', 1: '正在记录 · 拖动示教', 2: '记录已结束',
                3: '轨迹播放中', 4: '轨迹播放已暂停', 5: '轨迹恢复播放',
                6: '轨迹执行已终止', 7: '正在前往轨迹起点'}
ACTIVE_STATES = ('READY', 'DRAGGING', 'JOGGING', 'RETURNING', 'MOVING', 'OPENING', 'BUSY', 'GRAVITY_STARTING', 'GRAVITY')


STYLE = """
QWidget { color: #263647; font-family: 'Noto Sans CJK SC'; font-size: 13px; }
QMainWindow, QWidget#workspace { background: #F3F6F9; }
QLabel { background: transparent; border: none; }
QLabel#eyebrow { font-size: 10px; color: #83909E; letter-spacing: 1px; }
QLabel#pageTitle { font-size: 25px; font-weight: 700; color: #172B3B; }
QLabel#sectionTitle { font-size: 16px; font-weight: 600; }
QLabel#muted { color: #7D8C9A; font-size: 12px; }
QLabel#caption { color: #8795A2; font-size: 11px; }
QLabel#readout { font-size: 21px; font-weight: 600; color: #243849; }
QLabel#metric { font-size: 15px; font-weight: 600; }
QLabel#axis { font-size: 15px; font-weight: 700; }
QLabel#stateTitle { font-size: 16px; font-weight: 600; color: #176F60; }
QLabel#stateDetail { font-size: 12px; color: #617C76; }
QFrame[card="true"] { background: white; border: 1px solid #E5EBF0; border-radius: 12px; }
QFrame#stateBanner { background: #EAF5F0; border: 1px solid #D3E9DF; border-radius: 10px; }
QFrame#stateBanner[tone="warning"] { background: #FFF6E7; border-color: #F2DFBB; }
QFrame#stateBanner[tone="warning"] QLabel#stateTitle { color: #98631C; }
QFrame#stateBanner[tone="warning"] QLabel#stateDetail { color: #947B57; }
QFrame#stateBanner[tone="neutral"] { background: #EAF0F6; border-color: #DBE4EE; }
QFrame#stateBanner[tone="neutral"] QLabel#stateTitle { color: #4C6580; }
QFrame#stateBanner[tone="neutral"] QLabel#stateDetail { color: #738599; }
QFrame#sidebar { background: #172B35; border: none; }
QLabel#brand { color: #FAFDFC; font-size: 23px; font-weight: 700; letter-spacing: 1px; }
QLabel#sideSub { color: #829B9F; font-size: 11px; }
QLabel#sideInfo { color: #B6CBCB; font-size: 12px; }
QLabel#sideBadge { background: #26423F; color: #88D1B7; border-radius: 5px; padding: 5px 8px; font-size: 11px; }
QPushButton { background: white; border: 1px solid #DBE4EA; border-radius: 7px; padding: 8px 12px; font-weight: 500; }
QPushButton:hover { background: #F0F6F4; border-color: #AFCDC2; }
QPushButton:pressed { background: #E1EEE9; }
QPushButton:disabled { background: #F4F6F8; color: #A4AFB8; border-color: #E9EDF1; }
QPushButton#primary { background: #247C66; color: white; border-color: #247C66; font-weight: 600; padding: 11px 22px; }
QPushButton#primary:hover { background: #1B6B57; }
QPushButton#primary:pressed { background: #145B49; }
QPushButton#primary:disabled { background: #CAD6D2; border-color: #CAD6D2; color: #F8FAF9; }
QPushButton#stop { background: #FFF2F1; color: #AD4F49; border-color: #F0D1CD; padding: 9px 14px; }
QPushButton#stop:hover { background: #FDE4E1; border-color: #E6AAA3; }
QPushButton#danger { color: #A95650; background: #FFF8F7; border-color: #F0DAD7; }
QPushButton#nav { background: transparent; color: #90A8AC; border: none; border-radius: 7px; text-align: left; padding: 12px 15px; }
QPushButton#nav:hover { background: #203A43; color: #DDEBE9; }
QPushButton#nav:checked { background: #28483F; color: #9FE2C4; font-weight: 600; }
QPushButton#small { padding: 3px; border-radius: 5px; font-size: 17px; }
QPushButton#go { background: #F3F8F6; color: #3F7667; border-color: #D8E7E0; font-size: 12px; padding: 8px 9px; }
QPushButton#go:pressed { background: #CBE3D7; }
QPushButton#go:disabled { background: #F5F7F8; color: #AFB8BE; border-color: #E9EDF0; }
QLineEdit, QDoubleSpinBox, QComboBox { background: #F7F9FB; border: 1px solid #E0E7ED; border-radius: 6px; padding: 7px; selection-background-color: #31856E; }
QLineEdit:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #44917B; background: white; }
QLineEdit:disabled { color: #9BA8B2; background: #F5F7F9; }
QDoubleSpinBox::up-button, QDoubleSpinBox::down-button { width: 0px; }
QComboBox::drop-down { border: none; width: 24px; }
QComboBox::down-arrow { width: 0; height: 0; border-left: 4px solid transparent; border-right: 4px solid transparent; border-top: 5px solid #80928D; }
QComboBox QAbstractItemView { background: white; selection-background-color: #E4F2EB; selection-color: #216950; padding: 5px; border: 1px solid #D9E6DE; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: transparent; width: 7px; margin: 3px 0; }
QScrollBar::handle:vertical { background: #CDD9E1; min-height: 26px; border-radius: 3px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
QTableWidget { background: white; border: none; gridline-color: #EFF2F5; alternate-background-color: #F8FAFC; selection-background-color: #EAF4EF; }
QHeaderView::section { background: #F6F8FA; color: #7D8D9C; padding: 10px; border: none; border-bottom: 1px solid #E7EDF2; font-size: 12px; font-weight: 500; }
QTableWidget::item { padding: 8px; border-bottom: 1px solid #EEF2F5; }
QPlainTextEdit, QTextBrowser { background: white; border: 1px solid #E5EBF0; border-radius: 8px; padding: 10px; selection-background-color: #D8EBE1; }
QCheckBox { spacing: 8px; color: #778997; }
QCheckBox::indicator { width: 14px; height: 14px; border: 1px solid #C5D2DC; border-radius: 3px; background: white; }
QCheckBox::indicator:checked { background: #2E846E; border-color: #2E846E; }
QToolTip { background: #253D44; color: white; border: none; padding: 6px; }
QMessageBox { background: #F5F8FA; }
"""


def configure_application(app):
    app.setStyle('Fusion')
    app.setFont(QFont('Noto Sans CJK SC', 10))
    app.setStyleSheet(STYLE)


def label(text='', name=None, wrap=False):
    item = QLabel(text)
    if name:
        item.setObjectName(name)
    item.setWordWrap(wrap)
    return item


class JointSlider(QWidget):
    """Mouse-hold target slider. Painting/keyboard focus alone cannot command."""
    dragStarted = pyqtSignal(float)
    targetChanged = pyqtSignal(float)
    dragReleased = pyqtSignal()

    def __init__(self, lo, hi, parent=None):
        super().__init__(parent)
        self.lo, self.hi = lo, hi
        self.actual = None
        self.target = max(lo, min(hi, 0.0))
        self.pressed = False
        self.setMinimumWidth(140)
        self.setFixedHeight(44)
        self.setCursor(Qt.PointingHandCursor)
        self.setFocusPolicy(Qt.NoFocus)
        self.setToolTip('按住拖动时跟随目标；松手后保持实测位置')

    def set_range(self, lo, hi):
        if (self.lo, self.hi) == (lo, hi):
            return
        self.lo, self.hi = lo, hi
        self.target = max(lo, min(hi, self.target))
        self.update()

    def x(self, value):
        return 12 + (max(self.lo, min(self.hi, value)) - self.lo) / (self.hi-self.lo) * max(1, self.width()-24)

    def value(self, x):
        return round(self.lo + max(0., min(1., (x-12)/max(1, self.width()-24))) * (self.hi-self.lo), 1)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self.isEnabled():
            self.pressed = True
            self.target = self.value(event.x())
            self.dragStarted.emit(self.target)
            self.update()
            event.accept()

    def mouseMoveEvent(self, event):
        if self.pressed and self.isEnabled() and event.buttons() & Qt.LeftButton:
            self.target = self.value(event.x())
            self.targetChanged.emit(self.target)
            self.update()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton and self.pressed:
            self.pressed = False
            self.dragReleased.emit()
            self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        y, start, end = 19., 12., float(self.width()-12)
        painter.setPen(QPen(QColor('#E7EDF1'), 5, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(QPointF(start, y), QPointF(end, y))
        if self.actual is not None:
            actual_x = self.x(self.actual)
            painter.setPen(QPen(QColor('#A8CDBD'), 5, Qt.SolidLine, Qt.RoundCap))
            painter.drawLine(QPointF(start, y), QPointF(actual_x, y))
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor('#C79649'))
            painter.drawEllipse(QPointF(actual_x, 7), 2.5, 2.5)
        color = QColor('#247C66' if self.isEnabled() else '#B0BDC5')
        target_x = self.x(self.target)
        if self.pressed:
            halo = QColor(color)
            halo.setAlpha(28)
            painter.setBrush(halo)
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(QPointF(target_x, y), 12, 12)
        painter.setPen(QPen(color, 2))
        painter.setBrush(QColor('white'))
        painter.drawEllipse(QPointF(target_x, y), 6.5, 6.5)
        painter.setPen(QColor('#9CAAB5'))
        font = painter.font()
        font.setPixelSize(10)
        painter.setFont(font)
        painter.drawText(QRectF(12, 30, 60, 14), Qt.AlignLeft, f'{self.lo:g}')
        painter.drawText(QRectF(self.width()-72, 30, 60, 14), Qt.AlignRight, f'{self.hi:g}')


def integer(value, default=-1):
    try:
        return int(str(value), 0)
    except (TypeError, ValueError):
        return default


def fresh(data, key, limit=1.):
    stamp = data.get(key, 0.)
    return isinstance(stamp, (int, float)) and stamp > 0 and -.05 <= time.monotonic()-stamp <= limit


def card():
    widget = QFrame()
    widget.setProperty('card', True)
    return widget


def box(widget, horizontal=False, margins=(18, 16, 18, 16), spacing=10):
    layout = QHBoxLayout(widget) if horizontal else QVBoxLayout(widget)
    layout.setContentsMargins(*margins)
    layout.setSpacing(spacing)
    return layout


def button(text, callback=None, name=None):
    widget = QPushButton(text)
    widget.setMinimumHeight(34)
    widget.setCursor(Qt.PointingHandCursor)
    if name:
        widget.setObjectName(name)
    if callback:
        widget.clicked.connect(callback)
    return widget


def separator():
    line = QFrame()
    line.setFixedHeight(1)
    line.setStyleSheet('background: #EAF0F3; border: none;')
    return line


class ControlPanel(QMainWindow):
    def __init__(self, controller, demo=False, *, arm_name='', namespace='', embedded=False):
        self.embedded = embedded
        super().__init__()
        configure_application(QApplication.instance())
        self.controller, self.demo = controller, demo
        self.arm_name = arm_name.strip()
        self.namespace = namespace.strip().strip('/')
        if embedded:
            self.setWindowFlags(Qt.Widget)
        self.active_arm_type = None
        self.active_limits = dict(LIMITS)
        ns_suffix = f' ({self.namespace})' if self.namespace else ''
        self.setWindowTitle(f'PiPER{ns_suffix} · 机械臂控制台' + (' · 离线演示' if demo else ''))
        if not embedded:
            self.resize(1320, 880)
            self.setMinimumSize(1120, 740)
        self.entries, self.sliders, self.actual, self.row_buttons, self.validators = {}, {}, {}, {}, {}
        self.active_joint = None
        self.initialized_targets, self.resync_targets = set(), set()
        self.last_state = None
        self.last_snapshot = {}
        self._closing = False
        self._allow_close = False
        self._close_deadline = 0.
        self._tick_count = 0
        self._control_requested = False
        self._last_notice = '界面只读启动；点击开始控制后，机械臂与夹爪一起准备就绪。'
        self._ik_solution = None
        self._build()
        self._escape = None
        if not embedded:
            self._escape = QShortcut(QKeySequence(Qt.Key_Escape), self)
            self._escape.activated.connect(self.hold)
        QApplication.instance().installEventFilter(self)
        self.controller.start()
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.tick()

    def _build(self):
        central = QWidget()
        self.setCentralWidget(central)
        outer = box(central, horizontal=True, margins=(0, 0, 0, 0), spacing=0)
        sidebar = QFrame()
        sidebar.setObjectName('sidebar')
        sidebar.setFixedWidth(164)
        side = box(sidebar, margins=(16, 28, 16, 22), spacing=8)
        self.brand_label = label('PiPER / X', 'brand')
        side.addWidget(self.brand_label)
        side.addWidget(label('机械臂实验控制台', 'sideSub'))
        side.addSpacing(34)
        side.addWidget(label('工作空间', 'sideSub'))
        nav_group = QButtonGroup(self)
        nav_group.setExclusive(True)
        self.nav_buttons = {}
        nav_order = (
            (0, '01   关节控制'),
            (4, '02   位姿 IK'),
            (1, '03   设备诊断'),
            (2, '04   模式管理'),
            (3, '05   操作记录'),
        )
        for page_idx, title in nav_order:
            nav = button(title, name='nav')
            nav.setCheckable(True)
            nav.clicked.connect(lambda _checked=False, n=page_idx: self.set_page(n))
            nav_group.addButton(nav)
            side.addWidget(nav)
            self.nav_buttons[page_idx] = nav
        self.nav_buttons[0].setChecked(True)
        side.addStretch(1)
        side.addWidget(label('离线演示 / 模拟数据' if self.demo else '真机连接 / ROS 2', 'sideBadge'))
        self.side_connection = label('等待驱动反馈', 'sideInfo', True)
        self.side_firmware = label('固件 · 等待确认', 'sideSub', True)
        side.addWidget(self.side_connection)
        side.addWidget(self.side_firmware)
        outer.addWidget(sidebar)

        workspace = QWidget()
        workspace.setObjectName('workspace')
        work = box(workspace, margins=(26, 22, 26, 16), spacing=14)
        head = QHBoxLayout()
        heading = QVBoxLayout()
        heading.setSpacing(2)
        self.eyebrow_label = label('PIPER-X  /  WORKSPACE', 'eyebrow')
        heading.addWidget(self.eyebrow_label)
        self.page_title = label('关节控制', 'pageTitle')
        heading.addWidget(self.page_title)
        head.addLayout(heading)
        head.addStretch(1)
        stop_text = f'停止{self.arm_name}并保持' if (self.embedded and self.arm_name) else '停止并保持使能   Esc'
        self.stop_button = button(stop_text, self.hold, 'stop')
        self.stop_button.setToolTip('请求当前位置保持并锁定控制；不会失能电机。软件停止不是物理急停。')
        head.addWidget(self.stop_button, alignment=Qt.AlignVCenter)
        work.addLayout(head)

        metrics = card()
        metrics_layout = box(metrics, horizontal=True, margins=(18, 12, 18, 12), spacing=22)
        self.metric_labels = {}
        for key, text in (('mode', '控制来源'), ('motors', '六轴电机'), ('gripper', '夹爪'), ('link', '反馈连接')):
            col = QVBoxLayout()
            col.setSpacing(3)
            col.addWidget(label(text, 'caption'))
            value = label('等待反馈', 'metric')
            col.addWidget(value)
            metrics_layout.addLayout(col, 1)
            self.metric_labels[key] = value
        work.addWidget(metrics)

        self.state_banner = QFrame()
        self.state_banner.setObjectName('stateBanner')
        state_layout = box(self.state_banner, horizontal=True, margins=(18, 12, 16, 12), spacing=14)
        state_text = QVBoxLayout()
        state_text.setSpacing(4)
        self.state_title = label('正在检查连接', 'stateTitle')
        self.state_detail = label('启动不会发送运动或使能指令。', 'stateDetail', True)
        state_text.addWidget(self.state_title)
        state_text.addWidget(self.state_detail)
        state_layout.addLayout(state_text, 1)
        self.blockers_button = button('查看全部原因', lambda: self.set_page(1))
        state_layout.addWidget(self.blockers_button)
        self.manual_button = button('开始控制', self.toggle_manual, 'primary')
        self.manual_button.setMinimumWidth(150)
        state_layout.addWidget(self.manual_button)
        work.addWidget(self.state_banner)

        self.pages = QStackedWidget()
        self.pages.addWidget(self._manual_page())
        self.pages.addWidget(self._diagnostics_page())
        self.pages.addWidget(self._help_page())
        self.pages.addWidget(self._logs_page())
        self.pages.addWidget(self._ik_page())
        work.addWidget(self.pages, 1)
        footer = QHBoxLayout()
        self.notice = label('', 'caption')
        self.notice.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        footer.addWidget(self.notice, 1)
        footer.addWidget(label('供电保持 ≠ 断电防坠 · 无避障', 'caption'))
        work.addLayout(footer)
        outer.addWidget(workspace, 1)

    def _manual_page(self):
        page = QWidget()
        outer_layout = box(page, margins=(0, 0, 0, 0), spacing=12)

        settings = card()
        settings_layout = box(settings, horizontal=True, margins=(16, 10, 16, 10), spacing=10)
        settings_layout.addWidget(label('控制设置', 'sectionTitle'))
        settings_layout.addSpacing(4)
        settings_layout.addWidget(label('速度', 'muted'))
        self.rate_joint = self._inline_number(settings_layout, '关节', DEFAULT_JOINT_RATE_DEG_S, .2, MAX_JOINT_RATE_DEG_S, ' °/s', 82)
        self.rate_gripper = self._inline_number(settings_layout, '夹爪', DEFAULT_GRIPPER_RATE_MM_S, .2, MAX_GRIPPER_RATE_MM_S, ' mm/s', 90)
        self.apply_rates_button = button('应用速度', self.apply_rates, 'small')
        self.apply_rates_button.setFixedHeight(32)
        settings_layout.addWidget(self.apply_rates_button)
        vsep = QFrame()
        vsep.setFixedWidth(1)
        vsep.setFixedHeight(22)
        vsep.setStyleSheet('background: #E2EAF0; border: none;')
        settings_layout.addSpacing(4)
        settings_layout.addWidget(vsep)
        settings_layout.addSpacing(4)
        settings_layout.addWidget(label('微调', 'muted'))
        self.step_joint = self._inline_number(settings_layout, '关节', .5, .1, 5., ' °', 68)
        self.step_gripper = self._inline_number(settings_layout, '夹爪', 1., .1, 10., ' mm', 76)
        settings_layout.addStretch(1)
        outer_layout.addWidget(settings)

        layout = QHBoxLayout()
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(14)
        outer_layout.addLayout(layout, 1)

        joint_card = card()
        joints = box(joint_card, margins=(16, 15, 16, 12), spacing=10)
        title = QHBoxLayout()
        title.addWidget(label('关节与夹爪', 'sectionTitle'))
        title.addStretch()
        title.addWidget(label('按住移动 · 松手保持', 'muted'))
        joints.addLayout(title)
        heading = QGridLayout()
        heading.setHorizontalSpacing(8)
        for i, (name, width) in enumerate((('轴', 38), ('实际位置', 80), ('目标滑块', 0), ('目标值', 68), ('微调', 54), ('执行', 78))):
            item = label(name, 'caption')
            if width:
                item.setFixedWidth(width)
            heading.addWidget(item, 0, i)
        heading.setColumnStretch(2, 1)
        joints.addLayout(heading)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        rows = QWidget()
        rows.setObjectName('jointRows')
        rows.setStyleSheet('QWidget#jointRows { background: white; }')
        rows_layout = box(rows, margins=(0, 0, 0, 0), spacing=0)
        for i, joint in enumerate(JOINTS):
            row = QWidget()
            row.setFixedHeight(58)
            grid = QGridLayout(row)
            grid.setContentsMargins(0, 0, 0, 0)
            grid.setHorizontalSpacing(8)
            axis = label('夹爪' if joint == 'gripper' else f'J{i+1}', 'axis')
            axis.setFixedWidth(38)
            grid.addWidget(axis, 0, 0)
            actual = label('--', 'readout')
            actual.setFixedWidth(80)
            grid.addWidget(actual, 0, 1)
            self.actual[joint] = actual
            slider = JointSlider(*LIMITS[joint])
            slider.dragStarted.connect(lambda v, j=joint: self.press(j, v))
            slider.targetChanged.connect(lambda v, j=joint: self.drag(j, v))
            slider.dragReleased.connect(self.release)
            slider.setEnabled(False)
            self.sliders[joint] = slider
            grid.addWidget(slider, 0, 2)
            grid.setColumnStretch(2, 1)
            entry = QLineEdit('0.0')
            entry.setFixedWidth(68)
            entry.setAlignment(Qt.AlignRight)
            entry.setToolTip('单位：毫米' if joint == 'gripper' else '单位：度。输入数值不会自动移动。')
            validator = QDoubleValidator(*LIMITS[joint], 2, entry)
            validator.setLocale(QLocale.c())
            validator.setNotation(QDoubleValidator.StandardNotation)
            entry.setValidator(validator)
            entry.returnPressed.connect(lambda: self.log('目标已编辑；按住“前往”才会移动。'))
            self.validators[joint] = validator
            self.entries[joint] = entry
            grid.addWidget(entry, 0, 3)
            jog = QWidget()
            jog.setFixedWidth(54)
            jog_layout = box(jog, horizontal=True, margins=(0, 0, 0, 0), spacing=4)
            minus = button('−', lambda _checked=False, j=joint: self.jog(j, -1), 'small')
            plus = button('+', lambda _checked=False, j=joint: self.jog(j, 1), 'small')
            for item in (minus, plus):
                item.setFixedSize(25, 31)
                jog_layout.addWidget(item)
            grid.addWidget(jog, 0, 4)
            go = button('按住前往', name='go')
            go.setFixedWidth(78)
            go.pressed.connect(lambda j=joint: self.press_entry(j))
            go.released.connect(self.release)
            grid.addWidget(go, 0, 5)
            self.row_buttons[joint] = (minus, plus, go)
            rows_layout.addWidget(row)
            if i < len(JOINTS)-1:
                rows_layout.addWidget(separator())
        rows_layout.addStretch(1)
        scroll.setWidget(rows)
        joints.addWidget(scroll, 1)
        legend = QHBoxLayout()
        legend.addWidget(label('● 实测标记    ○ 目标位置', 'caption'))
        legend.addStretch()
        legend.addWidget(label('关节 ° / 夹爪 mm', 'caption'))
        joints.addLayout(legend)
        self.gripper_reason = label('夹爪：等待反馈', 'caption', True)
        self.gripper_reason.setTextInteractionFlags(Qt.TextSelectableByMouse)
        joints.addWidget(self.gripper_reason)
        self.tcp_text = label('TCP · 等待反馈', 'caption', True)
        self.tcp_text.setTextInteractionFlags(Qt.TextSelectableByMouse)
        joints.addWidget(self.tcp_text)
        layout.addWidget(joint_card, 1)

        inspector = QWidget()
        inspector.setObjectName('inspector')
        inspector.setStyleSheet('QWidget#inspector { background: #F3F6F9; }')
        right = box(inspector, margins=(0, 0, 0, 0), spacing=12)
        right.setSizeConstraint(QLayout.SetMinimumSize)
        zero = card()
        zero_layout = box(zero, margins=(16, 14, 16, 14), spacing=8)
        zero_layout.addWidget(label('零位', 'sectionTitle'))
        self.return_zero_target = label('六轴 0° · 夹爪闭合', 'muted', True)
        zero_layout.addWidget(self.return_zero_target)
        self.return_zero_button = button('回到零位', self.return_zero)
        self.return_zero_button.setEnabled(False)
        zero_layout.addWidget(self.return_zero_button)
        self.return_zero_progress = QProgressBar()
        self.return_zero_progress.setRange(0, 100)
        self.return_zero_progress.setTextVisible(False)
        self.return_zero_progress.setFixedHeight(5)
        self.return_zero_progress.setStyleSheet(
            'QProgressBar { border: none; background: #EAF0F3; border-radius: 2px; }'
            'QProgressBar::chunk { background: #247C66; border-radius: 2px; }')
        zero_layout.addWidget(self.return_zero_progress)
        self.return_zero_status = label('请先开始控制', 'caption', True)
        zero_layout.addWidget(self.return_zero_status)
        self.return_zero_speed = label(
            f'目标速度 {DEFAULT_JOINT_RATE_DEG_S:g} °/s · {DEFAULT_GRIPPER_RATE_MM_S:g} mm/s', 'caption', True)
        zero_layout.addWidget(self.return_zero_speed)
        zero_layout.addWidget(label('可随时停止 · 保持使能', 'caption', True))
        zero_layout.setSizeConstraint(QLayout.SetMinimumSize)
        right.addWidget(zero)

        pose_card = card()
        pose_layout = box(pose_card, margins=(16, 14, 16, 14), spacing=6)
        pose_layout.addWidget(label('末端位姿', 'sectionTitle'))
        pose_layout.addWidget(label('位置 (m / mm)', 'muted'))
        self.pose_xyz_label = label('等待 TCP 反馈', 'caption', True)
        self.pose_xyz_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        pose_layout.addWidget(self.pose_xyz_label)
        pose_layout.addWidget(separator())
        pose_layout.addWidget(label('姿态 RPY (rad / °)', 'muted'))
        self.pose_rpy_label = label('等待 TCP 反馈', 'caption', True)
        self.pose_rpy_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        pose_layout.addWidget(self.pose_rpy_label)
        self.copy_pose_button = button('复制位姿与关节', self.copy_pose)
        pose_layout.addWidget(self.copy_pose_button)
        pose_layout.setSizeConstraint(QLayout.SetMinimumSize)
        right.addWidget(pose_card)
        right.addStretch(1)
        inspector_scroll = QScrollArea()
        inspector_scroll.setWidgetResizable(True)
        inspector_scroll.setFixedWidth(244)
        inspector_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        inspector_scroll.setWidget(inspector)
        layout.addWidget(inspector_scroll)
        return page

    def _inline_number(self, layout, title, value, low, high, suffix, width):
        layout.addWidget(label(title, 'caption'))
        number = QDoubleSpinBox()
        number.setLocale(QLocale.c())
        number.setRange(low, high)
        number.setDecimals(1)
        number.setSingleStep(.1)
        number.setValue(value)
        number.setSuffix(suffix)
        number.setFixedWidth(width)
        number.setFixedHeight(32)
        number.setAlignment(Qt.AlignRight)
        number.setButtonSymbols(QDoubleSpinBox.NoButtons)
        layout.addWidget(number)
        return number

    def _number(self, layout, title, value, low, high, suffix):
        row = QHBoxLayout()
        row.addWidget(label(title, 'muted'))
        number = QDoubleSpinBox()
        number.setLocale(QLocale.c())
        number.setRange(low, high)
        number.setDecimals(1)
        number.setSingleStep(.1)
        number.setValue(value)
        number.setSuffix(suffix)
        number.setFixedWidth(116)
        number.setMinimumHeight(34)
        number.setAlignment(Qt.AlignRight)
        number.setButtonSymbols(QDoubleSpinBox.NoButtons)
        row.addWidget(number)
        layout.addLayout(row)
        return number

    def _diagnostics_page(self):
        page = card()
        layout = box(page, margins=(20, 18, 20, 18), spacing=14)
        top = QHBoxLayout()
        title = QVBoxLayout()
        title.addWidget(label('设备诊断', 'sectionTitle'))
        title.addWidget(label('故障会显示具体轴与原因；正常项目保持简洁。', 'muted'))
        top.addLayout(title, 1)
        top.addWidget(button('模式管理 →', lambda: self.set_page(2)))
        self.disable_button = button('失能六轴…', lambda: self.enable(False), 'danger')
        top.addWidget(self.disable_button)
        layout.addLayout(top)
        self.blockers_view = QTextBrowser()
        self.blockers_view.setMinimumHeight(95)
        self.blockers_view.setMaximumHeight(160)
        self.blockers_view.setOpenLinks(False)
        self.blockers_view.anchorClicked.connect(lambda _url: self.set_page(2))
        layout.addWidget(self.blockers_view)
        self.motor_table = QTableWidget(6, 5)
        self.motor_table.setHorizontalHeaderLabels(('关节', '电机状态', '电机温度', '母线电压', '诊断结果'))
        self.motor_table.verticalHeader().hide()
        self.motor_table.setShowGrid(False)
        self.motor_table.setAlternatingRowColors(True)
        self.motor_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.motor_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.motor_table.setFocusPolicy(Qt.NoFocus)
        self.motor_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.motor_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Fixed)
        self.motor_table.setColumnWidth(0, 65)
        for row in range(6):
            self.motor_table.setRowHeight(row, 43)
            for col in range(5):
                self.motor_table.setItem(row, col, QTableWidgetItem('--'))
        self.motor_table.setMinimumHeight(180)
        layout.addWidget(self.motor_table, 1)
        self.configuration_text = label('等待连接配置', 'muted', True)
        layout.addWidget(self.configuration_text)
        self.gripper_diagnostic = label('夹爪反馈：等待确认', 'muted', True)
        self.gripper_diagnostic.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.gripper_diagnostic)
        self.diagnostic_reason = label('等待诊断反馈', 'muted', True)
        layout.addWidget(self.diagnostic_reason)
        self.raw_toggle = QCheckBox('展开原始诊断数据')
        self.raw_details = QPlainTextEdit()
        self.raw_details.setReadOnly(True)
        self.raw_details.setMaximumHeight(150)
        self.raw_details.hide()
        self.raw_toggle.toggled.connect(self.raw_details.setVisible)
        layout.addWidget(self.raw_toggle)
        layout.addWidget(self.raw_details)
        return page

    def _help_page(self):
        page = card()
        layout = box(page, margins=(20, 18, 20, 18), spacing=12)
        header = QHBoxLayout()
        header.addWidget(label('模式切换', 'sectionTitle'))
        header.addStretch(1)
        header.addWidget(label('关节测试推荐 CAN 控制', 'muted'))
        layout.addLayout(header)
        self.mode_status = label('等待模式与示教反馈', 'metric', True)
        layout.addWidget(self.mode_status)
        controls = QHBoxLayout()
        self.select_mode = QComboBox()
        self.select_mode.addItems(('CAN 控制 · 关节测试', '待机 Standby', '重力补偿 · 手拖（试验）'))
        self.select_mode.setMinimumWidth(215)
        controls.addWidget(self.select_mode)
        self.mode_button = button('切换控制来源', self.change_mode, 'primary')
        controls.addWidget(self.mode_button)
        controls.addStretch(1)
        layout.addLayout(controls)
        self.mode_reason = label('等待模式检查', 'muted', True)
        layout.addWidget(self.mode_reason)
        self.gravity_settings = QFrame()
        gravity_layout = box(self.gravity_settings, margins=(0, 4, 0, 4), spacing=8)
        gravity_layout.addWidget(label('腕部相机负载 · 水平固定底座 / 原装夹爪', 'sectionTitle'))
        gravity_layout.addWidget(label('相机与支架随最后一轴旋转。偏移从法兰中心量到整体质心；Z+ 朝夹爪，X/Y 按法兰坐标轴填写。', 'muted', True))
        payload_row = QHBoxLayout()
        payload_row.setSpacing(5)
        self.gravity_fields = {}
        saved = {}
        if not self.demo:
            try:
                saved = json.loads(self._payload_file().read_text())
            except (OSError, ValueError):
                pass
        for key, title, default, low, high, suffix in (
                ('mass_g', '额外质量', 110., 0., 500., ' g'),
                ('x_mm', 'X 偏移', 0., -300., 300., ' mm'),
                ('y_mm', 'Y 偏移', 0., -300., 300., ' mm'),
                ('z_mm', 'Z 偏移', 0., -300., 300., ' mm')):
            payload_row.addWidget(label(title, 'caption'))
            field = QDoubleSpinBox()
            field.setRange(low, high)
            field.setDecimals(1)
            field.setSuffix(suffix)
            field.setMinimumHeight(32)
            value = saved.get(key, default)
            field.setValue(value if isinstance(value, (int, float)) and math.isfinite(value) else default)
            self.gravity_fields[key] = field
            payload_row.addWidget(field)
            payload_row.addSpacing(10)
        payload_row.addStretch(1)
        gravity_layout.addLayout(payload_row)
        self.damping_fields = []
        damping_row = QHBoxLayout()
        damping_row.setSpacing(5)
        damping_row.addWidget(label('手拖阻尼', 'caption'))
        damping_row.addSpacing(5)
        for axis in range(1, 7):
            field = QDoubleSpinBox()
            field.setRange(50, 150)
            field.setDecimals(0)
            field.setSingleStep(10)
            field.setSuffix('%')
            field.setValue(100)
            damping_row.addWidget(label(f'J{axis}', 'caption'))
            damping_row.addWidget(field)
            damping_row.addSpacing(10)
            self.damping_fields.append(field)
        damping_row.addStretch(1)
        gravity_layout.addLayout(damping_row)
        self.manual_gripper = QCheckBox('释放夹爪，用手拨动（空爪）')
        gravity_layout.addWidget(self.manual_gripper)
        gravity_layout.addWidget(label('100% 为原阻尼，调低会减小运动时的阻力。设置在下次开启手拖时生效。', 'caption', True))
        self.gravity_status = label('等待重力驱动反馈', 'muted', True)
        gravity_layout.addWidget(self.gravity_status)
        layout.addWidget(self.gravity_settings)
        self.gravity_settings.hide()
        self.manual_gripper.toggled.connect(lambda _: self.render_modes(self.last_snapshot))
        self.select_mode.currentIndexChanged.connect(lambda _index: self.render_modes(self.last_snapshot))
        for field in self.gravity_fields.values():
            field.valueChanged.connect(lambda _value: self.render_modes(self.last_snapshot))
        layout.addWidget(separator())
        teaching = QHBoxLayout()
        self.end_teaching_button = button('结束示教记录并切换 CAN', self.end_teaching)
        teaching.addWidget(self.end_teaching_button)
        self.teaching_reason = label('仅用于正在记录的拖动示教。', 'muted', True)
        teaching.addWidget(self.teaching_reason, 1)
        layout.addLayout(teaching)
        self.motion_config_notice = label('', 'muted', True)
        self.motion_config_notice.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.motion_config_notice)
        browser = QTextBrowser()
        self.mode_help_browser = browser
        browser.setMinimumHeight(100)
        browser.setOpenExternalLinks(True)
        local_doc = (Path(__file__).parent/'README.md').resolve().as_uri()
        browser.setHtml('''<style>body{font-size:13px;color:#334956}h3{color:#247C66;font-size:16px}p{line-height:1.6}td{padding:10px;background:#F5F8FA}th{text-align:left;padding:10px}a{color:#247C66}</style>
+<h3>日常关节测试：CAN 控制 + MOVE J + 开始控制</h3>
+<table width="100%" cellspacing="3"><tr><th>名称</th><th>决定什么</th><th>怎么用</th></tr>
+<tr><td>控制来源</td><td>谁向机械臂发指令</td><td>本界面选择 CAN 控制</td></tr>
+<tr><td>电机使能</td><td>电机能否输出力矩</td><td>点击开始控制时按需使能机械臂与夹爪</td></tr>
+<tr><td>手动控制</td><td>是否接受本面板目标</td><td>机械臂与夹爪共用开关；结束时保留使能</td></tr></table>
+<h3>8 类控制来源 · 6 类运动方式</h3>
+<p>控制来源：待机、CAN、示教、以太网、Wi-Fi、遥控、联动示教、离线轨迹。重力补偿使用 CAN 来源下的 MIT 力矩控制；下拉框可选择 CAN 位置控制、待机或重力补偿。</p>
+<p>运动方式：MOVE P、MOVE J、MOVE L、MOVE C、MIT、CPV。普通滑块使用 MOVE J；重力模式由驱动计算补偿力矩并使用 MIT。</p>
+<h3>暂停和失能是两件事</h3>
+<p>“停止并保持使能”请求保持当前位置，关闭本面板控制。失能会撤掉电机输出，可能立即下落；必须先可靠支撑。Standby 也不是防坠模式。</p>
+<h3>重力补偿仍然需要供电</h3>
+<p>重力补偿依据 PiPER-X、原装夹爪和所填相机负载模型计算支撑力矩，并加入阻尼。它属于试验功能，首次需支撑验证；模型误差可能导致漂移，断电后无法主动支撑。界面失联或反馈异常会请求退出并位置保持。</p>
+<p>软件停止不是物理急停，滑块没有避障功能。服务返回也不代表物理停止已确认。</p>'''.replace('\n+', '\n') + f'<p><a href="{html.escape(local_doc)}">查看控制台使用说明 →</a></p>')
        layout.addWidget(browser, 1)
        self.gravity_spacer = QWidget()
        self.gravity_spacer.hide()
        layout.addWidget(self.gravity_spacer, 1)
        return page

    def _logs_page(self):
        page = card()
        layout = box(page, margins=(20, 18, 20, 18), spacing=12)
        layout.addWidget(label('操作记录', 'sectionTitle'))
        layout.addWidget(label('记录操作请求及反馈；不会把服务应答当作真实停止确认。', 'muted'))
        self.log_box = QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.document().setMaximumBlockCount(1000)
        layout.addWidget(self.log_box, 1)
        return page

    def _ik_page(self):
        page = QWidget()
        layout = box(page, horizontal=True, margins=(0, 0, 0, 0), spacing=14)

        left = card()
        left_layout = box(left, margins=(18, 16, 18, 16), spacing=10)
        left_layout.addWidget(label('目标末端法兰位姿（基座系）', 'sectionTitle'))
        left_layout.addWidget(label('输入目标位置与姿态后点击“IK 解算”预览六轴角度；解算不会移动机械臂。', 'muted', True))

        self.ik_current_pose = label('当前末端位姿：等待 TCP 反馈', 'caption', True)
        self.ik_current_pose.setTextInteractionFlags(Qt.TextSelectableByMouse)
        left_layout.addWidget(self.ik_current_pose)
        left_layout.addWidget(separator())

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        self.ik_inputs = {}
        specs = (
            ('x', 'X (位置)', -600.0, 600.0, 200.0, ' mm'),
            ('y', 'Y (位置)', -600.0, 600.0, 0.0, ' mm'),
            ('z', 'Z (位置)', -200.0, 700.0, 200.0, ' mm'),
            ('rx', 'RX (Roll)', -180.0, 180.0, -90.0, ' °'),
            ('ry', 'RY (Pitch)', -180.0, 180.0, 0.0, ' °'),
            ('rz', 'RZ (Yaw)', -180.0, 180.0, 0.0, ' °'),
        )
        for row_idx, (key, title_txt, lo, hi, default_val, suffix) in enumerate(specs):
            grid.addWidget(label(title_txt, 'muted'), row_idx, 0)
            spin = QDoubleSpinBox()
            spin.setLocale(QLocale.c())
            spin.setRange(lo, hi)
            spin.setDecimals(2)
            spin.setSingleStep(1.0)
            spin.setValue(default_val)
            spin.setSuffix(suffix)
            spin.setFixedHeight(34)
            spin.setAlignment(Qt.AlignRight)
            spin.valueChanged.connect(self._invalidate_ik_solution)
            grid.addWidget(spin, row_idx, 1)
            self.ik_inputs[key] = spin
        grid.setColumnStretch(1, 1)
        left_layout.addLayout(grid)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        self.ik_fill_button = button('填入当前位姿', self.fill_current_pose_to_ik)
        self.ik_solve_button = button('IK 解算', self.run_ik_solve, 'primary')
        btn_row.addWidget(self.ik_fill_button)
        btn_row.addWidget(self.ik_solve_button)
        left_layout.addLayout(btn_row)
        left_layout.addStretch(1)
        layout.addWidget(left, 1)

        right = card()
        right_layout = box(right, margins=(18, 16, 18, 16), spacing=10)
        right_layout.addWidget(label('IK 解算结果与安全执行', 'sectionTitle'))
        self.ik_status_label = label('尚未解算：请填入目标位姿并点击“IK 解算”。', 'muted', True)
        right_layout.addWidget(self.ik_status_label)

        self.ik_table = QTableWidget(6, 4)
        self.ik_table.setHorizontalHeaderLabels(['关节', '当前 (°)', 'IK 目标 (°)', '变化量 Δ'])
        self.ik_table.verticalHeader().setVisible(False)
        self.ik_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.ik_table.setSelectionMode(QAbstractItemView.NoSelection)
        self.ik_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        for i in range(6):
            self.ik_table.setItem(i, 0, QTableWidgetItem(f'J{i+1}'))
            for col in (1, 2, 3):
                item = QTableWidgetItem('--')
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.ik_table.setItem(i, col, item)
        self.ik_table.setFixedHeight(225)
        right_layout.addWidget(self.ik_table)

        self.ik_go_button = button('按住前往目标位姿', name='primary')
        self.ik_go_button.setEnabled(False)
        self.ik_go_button.pressed.connect(self.press_ik_move)
        self.ik_go_button.released.connect(self.release)
        right_layout.addWidget(self.ik_go_button)
        right_layout.addWidget(label('安全提示：按住期间按统一速度六轴平滑插补前往，松手立即停止并保持使能；无自动避障。', 'caption', True))
        right_layout.addStretch(1)
        layout.addWidget(right, 1)
        return page

    def set_page(self, index):
        if index not in (0, 4):
            self._lock_for_inactive('离开控制页，已结束手动控制')
        else:
            self.release()
        self.pages.setCurrentIndex(index)
        self.nav_buttons[index].setChecked(True)
        self.page_title.setText(('关节控制', '设备诊断', '模式管理', '操作记录', '位姿 IK')[index])

    def log(self, text):
        self._last_notice = str(text)
        self.log_box.appendPlainText(time.strftime('%H:%M:%S') + '  ' + str(text))

    def toggle_manual(self):
        if self.last_snapshot.get('state') in ('READY', 'DRAGGING', 'JOGGING', 'RETURNING', 'OPENING', 'GRAVITY_STARTING', 'GRAVITY') or self.last_snapshot.get('manual_starting'):
            self.release()
            self.controller.lock('手动控制已结束')
        else:
            self.set_page(0)
            self.controller.heartbeat()
            self._control_requested = True
            self.controller.unlock()

    def hold(self):
        self._control_requested = False
        self.active_joint = None
        for slider in self.sliders.values():
            slider.pressed = False
            slider.update()
        self.controller.hold()

    def return_zero(self):
        if self.last_snapshot.get('state') != 'READY' or self.last_snapshot.get('return_zero_error'):
            return
        self.release()
        self.controller.heartbeat()
        self._control_requested = True
        self.controller.return_zero()

    def press(self, joint, target):
        if self.last_snapshot.get('state') != 'READY':
            self.sliders[joint].pressed = False
            return
        self.active_joint = joint
        self.entries[joint].setText(f'{target:.1f}')
        self.controller.begin_drag(joint)
        self.controller.set_target(joint, target)

    def drag(self, joint, target):
        if self.active_joint == joint:
            self.entries[joint].setText(f'{target:.1f}')
            self.controller.set_target(joint, target)

    def _payload_file(self):
        root = Path(__file__).resolve().parent.parent
        if self.namespace:
            token = re.sub(r'[^A-Za-z0-9._-]+', '_', self.namespace).strip('._-') or 'arm'
            return root / f'.piper_payload_{token}.json'
        return root / '.piper_payload.json'

    def _sync_arm_model(self, arm_type, limits):
        if not arm_type:
            arm_type = DEFAULT_ARM_TYPE
        if arm_type == self.active_arm_type and limits == self.active_limits:
            return
        self.active_arm_type = arm_type
        self.active_limits = dict(limits or limits_for_arm(arm_type))
        brand = arm_brand(arm_type)
        prefix = f'{self.arm_name} · ' if self.arm_name else ''
        ns_tag = f'  /  /{self.namespace}' if self.namespace else ''
        self.brand_label.setText(brand)
        self.eyebrow_label.setText(f'{prefix}{arm_label(arm_type).upper()}{ns_tag}  /  WORKSPACE')
        ns_suffix = f' ({self.namespace})' if self.namespace else ''
        self.setWindowTitle(f'{arm_label(arm_type)}{ns_suffix} · 机械臂控制台' + (' · 离线演示' if self.demo else ''))
        for joint, (lo, hi) in self.active_limits.items():
            if joint in self.sliders:
                self.sliders[joint].set_range(lo, hi)
            if joint in self.validators:
                self.validators[joint].setRange(lo, hi, 2)

    def press_entry(self, joint):
        try:
            target = float(self.entries[joint].text())
            lo, hi = self.active_limits[joint]
            if not math.isfinite(target) or not lo <= target <= hi:
                raise ValueError(f'目标需在 {lo:g} 至 {hi:g} 之间')
            self.press(joint, target)
            self.sliders[joint].target = target
        except ValueError as exc:
            self.log(str(exc))

    def release(self):
        if self.active_joint is not None:
            self.resync_targets.add(self.active_joint)
            self.controller.end_drag()
            self.active_joint = None
        for slider in self.sliders.values():
            slider.pressed = False
            slider.update()

    def jog(self, joint, direction):
        step = (self.step_gripper if joint == 'gripper' else self.step_joint).value()
        self.controller.jog(joint, direction*step)

    def apply_rates(self):
        self.controller.set_rates(self.rate_joint.value(), self.rate_gripper.value())
        self.log(f'跟随速度已提交：关节 {self.rate_joint.value():g} °/s，夹爪 {self.rate_gripper.value():g} mm/s')

    def _confirm(self, title, text, action):
        dialog = QMessageBox(QMessageBox.Warning, title, text, QMessageBox.NoButton, self)
        accept = dialog.addButton(action, QMessageBox.AcceptRole)
        cancel = dialog.addButton('取消', QMessageBox.RejectRole)
        dialog.setDefaultButton(cancel)
        dialog.exec_()
        return dialog.clickedButton() is accept

    def enable(self, enabled):
        title = '使能六轴' if enabled else '失能前必须可靠支撑'
        text = ('使能会恢复电机输出，可能产生姿态调整。\n确认周围无障碍物且机械臂姿态受控。' if enabled else
                '失能会撤掉电机输出，机械臂可能立即下落。\n确认已用可靠支撑承重。日常暂停请使用“停止并保持使能”。')
        if self._confirm(title, text, '使能六轴' if enabled else '已支撑，失能'):
            self.controller.heartbeat()
            self._control_requested = True
            self.controller.enable(enabled)

    def change_mode(self):
        if self.last_snapshot.get('state') in ('GRAVITY', 'GRAVITY_STARTING'):
            self.hold()
            return
        if self.select_mode.currentIndex() == 2:
            values = {key: field.value() for key, field in self.gravity_fields.items()}
            config = dict(mass=values['mass_g'] / 1000.,
                          com=[values[key] / 1000. for key in ('x_mm', 'y_mm', 'z_mm')], confirmed=True)
            config['damping_scale'] = [field.value() / 100. for field in self.damping_fields]
            config['manual_gripper'] = self.manual_gripper.isChecked()
            grip_action = ('请先取下夹持物。驱动会释放夹爪；确认已释放后，从夹指外侧轻拨。退出后夹爪继续释放。'
                           if config['manual_gripper'] else '夹爪保持当前开口。')
            if config['mass'] > 0 and sum(v*v for v in config['com']) < .000001:
                self.log('请先填写相机与支架整体质心的实际偏移。')
                return
            text = (f'将切换到重力补偿手拖：水平固定底座、原装夹爪，额外负载 {values["mass_g"]:g} g。'
                    f'\n法兰坐标偏移 X/Y/Z：{values["x_mm"]:g} / {values["y_mm"]:g} / {values["z_mm"]:g} mm。'
                    '\n请核对安装数据并支撑机械臂进行首次验证；松手仍可能因模型误差漂移。'
                    f'\n{grip_action} 停止或 Esc 退出六轴手拖。')
            if self._confirm('开启重力补偿（试验）', text, '参数已核对，开启'):
                if not self.demo:
                    try:
                        self._payload_file().write_text(json.dumps(values, indent=2) + '\n')
                    except OSError as exc:
                        self.log('负载设置未能保存：' + str(exc))
                self.controller.heartbeat()
                self._control_requested = True
                self.controller.start_gravity(config)
            return
        mode = 1 if self.select_mode.currentIndex() == 0 else 0
        arm = self.last_snapshot.get('backend', {}).get('arm', {})
        transition = ('\n示教记录已结束：先确认待机反馈，再确认 CAN 控制反馈。'
                      if integer(arm.get('ctrl_mode')) == 2 and mode == 1 else '')
        if self._confirm('切换控制来源', f'将切换为 {CTRL_MODES[mode]}。{transition}\n请确认机械臂已静止且受控。模式切换不能保证原地支撑，待机不是防坠模式。', '确认切换'):
            self.controller.heartbeat()
            self._control_requested = True
            self.controller.mode(mode)

    def end_teaching(self):
        text = ('将结束本次拖动示教记录。\n收到结束记录的新反馈后，依次切换待机、CAN 控制；每一步都等待反馈确认。'
                '\n请先让机械臂静止并可靠支撑。退出示教不能保证原地保持；完成后仍需单独开启手动控制。')
        if self._confirm('结束示教记录并切换 CAN', text, '结束记录并切换'):
            self.controller.heartbeat()
            self._control_requested = True
            self.controller.end_teaching()

    def _lock_for_inactive(self, reason):
        if self._control_requested or self.controller.snapshot().get('state') in ACTIVE_STATES:
            self.release()
            self._control_requested = False
            self.controller.lock(reason)

    def _check_focus(self):
        active = QApplication.activeWindow()
        modal = QApplication.activeModalWidget()
        host = self.window()
        def owned(widget):
            # A parented dialog is still a top-level QWidget, so Qt's
            # isAncestorOf() is false. Follow QObject ownership instead.
            while widget is not None:
                if widget is self or (self.embedded and widget is host):
                    return True
                widget = widget.parent()
            return False
        if QApplication.applicationState() == Qt.ApplicationActive:
            if owned(active):
                return
            if owned(modal):
                return
        self._lock_for_inactive('窗口失去焦点，已结束手动控制')

    def eventFilter(self, watched, event):
        if event.type() == QEvent.MouseButtonRelease and event.button() == Qt.LeftButton:
            self.release()
        elif event.type() == QEvent.ApplicationDeactivate:
            self._lock_for_inactive('应用已切到后台，已结束手动控制')
        elif not self.embedded and watched is self and event.type() == QEvent.WindowDeactivate:
            QTimer.singleShot(40, self._check_focus)
        return super().eventFilter(watched, event)

    def changeEvent(self, event):
        if not getattr(self, 'embedded', False) and event.type() == QEvent.WindowStateChange and self.isMinimized():
            self._lock_for_inactive('窗口已最小化')
        super().changeEvent(event)

    def tick(self):
        self.controller.heartbeat()
        try:
            self._render(self.controller.snapshot())
        except Exception as exc:
            self._lock_for_inactive('界面更新异常，已结束手动控制')
            self.log('界面更新异常：' + str(exc))
        if self._closing:
            if self.controller.snapshot().get('can_close'):
                self.close()
            elif time.monotonic() > self._close_deadline:
                self._closing = False
                self.log('尚未确认控制已结束，窗口保持打开；请检查真实机械臂状态。')

    def _render(self, snapshot):
        self.last_snapshot = snapshot
        self._sync_arm_model(snapshot.get('arm_type'), snapshot.get('limits'))
        state, data = snapshot.get('state', 'LOCKED'), snapshot.get('backend', {})
        if state in ACTIVE_STATES:
            self._control_requested = True
        elif (self.last_state in ACTIVE_STATES
              or (state in ('LOCKED', 'FAULT') and snapshot.get('can_close')
                  and snapshot.get('commands_pending') is False)):
            # A quick request can finish between GUI renders, so last_state
            # alone may never observe BUSY. Keep queued requests protected.
            self._control_requested = False
        idle, ready = state in ('LOCKED', 'FAULT'), state == 'READY'
        issue = snapshot.get('manual_start_error' if idle else 'readiness_error') or ''
        mode = integer(data.get('arm', {}).get('ctrl_mode'))
        motor_fresh = fresh(data, 'motors_time', 1.)
        enabled = sum(data.get('motors', {}).get(j) is True for j in JOINTS[:6])
        grip_fresh = fresh(data, 'gripper_time', 1.)
        grip_enabled = data.get('gripper_enabled') is True and grip_fresh
        in_gravity = state in ('GRAVITY_STARTING', 'GRAVITY')
        manual_grip = in_gravity and self.manual_gripper.isChecked()
        grip_issue = readiness_error(data, time.monotonic(), gripper=True, _gravity=in_gravity,
                                     allow_disabled_gripper=manual_grip)
        self.metric_labels['mode'].setText(('重力补偿 · CAN' if in_gravity else CTRL_MODES.get(mode, f'未知 ({mode})')) if fresh(data, 'arm_time') else '等待反馈')
        self.metric_labels['motors'].setText(f'{enabled} / 6  已使能' if motor_fresh else '反馈过期')
        grip_summary = ('已使能 · 未就绪' if grip_issue else '已使能 · 就绪') if grip_enabled else '未使能'
        confirmed_manual = (manual_grip and state == 'GRAVITY' and not grip_issue and grip_enabled is False
                            and fresh(data, 'gravity_time', .3) and data.get('gravity', {}).get('manual_gripper') is True)
        if confirmed_manual:
            grip_summary = f"已释放 · {data['positions']['gripper']:.1f} mm"
        elif manual_grip:
            grip_summary = '等待读取释放状态'
        elif in_gravity and grip_enabled and not grip_issue:
            grip_summary = '已使能 · 保持开口'
        self.metric_labels['gripper'].setText(grip_summary if grip_fresh else '等待反馈')
        self.metric_labels['gripper'].setToolTip(grip_issue or '夹爪检查通过；开始控制后可拖动')
        if idle and snapshot.get('manual_start_ready') and not grip_enabled:
            grip_detail = '夹爪会随“开始控制”一起激活，使用当前开口作为起始目标。'
        elif confirmed_manual:
            grip_detail = '可从夹指外侧轻拨，开口随实测反馈更新。'
        elif grip_issue:
            grip_detail = '夹爪暂不可操作：' + grip_issue
        elif state in ('GRAVITY_STARTING', 'GRAVITY'):
            grip_detail = '重力补偿只控制机械臂；夹爪保持当前开口。'
        elif state == 'RETURNING':
            grip_detail = '夹爪正随机械臂缓慢回零；可点击停止并保持使能。'
        elif state in ('READY', 'DRAGGING'):
            grip_detail = '夹爪已就绪：按住夹爪滑块移动，松手保持实测开口。'
        else:
            grip_detail = '夹爪已就绪；开启手动控制后可拖动。'
        self.gripper_reason.setText(grip_detail)
        self.gripper_reason.setStyleSheet('color: #98631C;' if grip_issue else 'color: #247C66;')
        age = time.monotonic()-data.get('positions_time', 0.)
        self.metric_labels['link'].setText(('模拟反馈' if self.demo else f'在线 · {max(0, age)*1000:.0f} ms') if fresh(data, 'positions_time', .5) else '等待连接')
        config = data.get('config', {})
        self.side_connection.setText(('离线数据' if self.demo else str(config.get('can_port', '等待连接'))) + ('\nMIT · 重力补偿' if in_gravity else '\nMOVE J · 位置控制'))
        self.side_firmware.setText('固件 · ' + str(config.get('resolved_firmware_version', '等待确认')))
        gravity = data.get('gravity', {})
        if (idle and self.select_mode.currentIndex() == 2 and fresh(data, 'gravity_time', .3)
                and gravity.get('state') == 'FAULT' and gravity.get('hold_confirmed') is False):
            title, detail, tone = '上次手拖退出时位置保持未确认', gravity.get('detail', ''), 'warning'
        elif idle and issue:
            title, detail, tone = '关节运动暂不可用', issue, 'warning'
        elif idle and not snapshot.get('can_close'):
            title, detail, tone = '正在结束控制', snapshot.get('detail', '等待服务确认'), 'neutral'
        elif idle:
            title, detail, tone = '可以开始控制', '开始后一起使能机械臂与夹爪，同步当前位置；按住各自滑块移动。', 'ready'
        elif state == 'READY':
            title, detail, tone = '机械臂与夹爪控制已开启', '按住滑块或“按住前往”进行移动，松手保持实测位置。', 'ready'
        elif state == 'DRAGGING':
            axis = snapshot.get('active_joint', '')
            axis = '夹爪' if axis == 'gripper' else axis.replace('joint', 'J')
            title, detail, tone = f'{axis} 正在跟随', '目标受速度和跟随距离限制；松手即停止跟随。', 'ready'
        elif state == 'GRAVITY_STARTING':
            title, detail, tone = '正在进入重力补偿', snapshot.get('detail', '等待反馈'), 'neutral'
        elif state == 'GRAVITY':
            title, detail, tone = '重力补偿 · 手拖模式', '缓慢手推机械臂；停止 / Esc 返回当前位置保持，电机保持使能。', 'ready'
        elif state == 'RETURNING':
            progress = min(99, max(0, round(float(snapshot.get('return_zero_progress', 0.)) * 100)))
            title, detail, tone = f'正在回到零位 · {progress}%', '六轴与夹爪缓慢回零；点击停止或按 Esc 可中止并保持使能。', 'ready'
        else:
            title, detail, tone = '正在确认操作', snapshot.get('detail', '等待反馈'), 'neutral'
        self.state_title.setText(title)
        self.state_detail.setText(detail)
        blockers = snapshot.get('blockers', [])
        self.blockers_button.setVisible(bool(issue) and idle)
        self.blockers_button.setText(f'查看全部原因（{len(blockers)}）' if blockers else '查看原因')
        if self.state_banner.property('tone') != tone:
            self.state_banner.setProperty('tone', tone)
            self.state_banner.style().unpolish(self.state_banner)
            self.state_banner.style().polish(self.state_banner)
            title_color, detail_color = {'warning': ('#98631C', '#947B57'),
                                         'neutral': ('#4C6580', '#738599'),
                                         'ready': ('#176F60', '#617C76')}[tone]
            self.state_title.setStyleSheet(f'color: {title_color};')
            self.state_detail.setStyleSheet(f'color: {detail_color};')
        active = state in ('READY', 'DRAGGING', 'JOGGING', 'RETURNING', 'OPENING', 'GRAVITY_STARTING', 'GRAVITY') or bool(snapshot.get('manual_starting'))
        self.manual_button.setText('退出重力补偿' if state in ('GRAVITY_STARTING', 'GRAVITY') else '结束控制' if active else '开始控制')
        self.manual_button.setEnabled(active or (idle and bool(snapshot.get('manual_start_ready'))))
        self.manual_button.setToolTip(issue or '机械臂与夹爪按需使能，按当前反馈同步目标；按住滑块才改变目标')
        self.render_return_zero(snapshot)
        self.render_modes(snapshot)
        self.disable_button.setEnabled(idle and motor_fresh and enabled > 0)
        changed = state != self.last_state
        feedback_ok = fresh(data, 'positions_time', .5)
        for joint, slider in self.sliders.items():
            value = data.get('positions', {}).get(joint) if feedback_ok else None
            if value is not None and not math.isfinite(value):
                value = None
            self.actual[joint].setText(f'{value:+.1f}' if value is not None else '--')
            self.actual[joint].setToolTip('毫米' if joint == 'gripper' else '度')
            slider.actual = value
            own_drag = state == 'DRAGGING' and self.active_joint == joint
            row_issue = readiness_error(data, time.monotonic(), gripper=joint == 'gripper')
            slider.setEnabled((ready or own_drag) and not row_issue)
            slider.setToolTip(row_issue or '按住拖动目标，松手保持实测位置')
            if self.active_joint != joint:
                target = snapshot.get('targets', {}).get(joint, value)
                if target is not None:
                    slider.target = target
                    if (changed and not self.entries[joint].hasFocus()) or joint not in self.initialized_targets or joint in self.resync_targets:
                        self.entries[joint].setText(f'{target:.1f}')
                        self.initialized_targets.add(joint)
                        self.resync_targets.discard(joint)
            slider.update()
            minus, plus, go = self.row_buttons[joint]
            minus.setEnabled(ready and not row_issue)
            plus.setEnabled(ready and not row_issue)
            # Keep a held control enabled so release always reaches its handler.
            go.setEnabled((ready or own_drag) and not row_issue)
            go.setToolTip(row_issue or '持续按住期间移动；松手即停止跟随')
            self.entries[joint].setEnabled(idle or ready or own_drag)
        if state not in ('READY', 'DRAGGING', 'JOGGING', 'MOVING'):
            self.active_joint = None
            for slider in self.sliders.values():
                slider.pressed = False
        tcp = data.get('tcp')
        if tcp and fresh(data, 'tcp_time', 1.):
            x, y, z, rx_deg, ry_deg, rz_deg = tcp
            rx_rad, ry_rad, rz_rad = map(math.radians, (rx_deg, ry_deg, rz_deg))
            self.tcp_text.setText(
                f'TCP / 基座   X {x:+.4f} m ({x*1000:+.1f} mm)   Y {y:+.4f} m ({y*1000:+.1f} mm)   '
                f'Z {z:+.4f} m ({z*1000:+.1f} mm)   |   RPY {rx_deg:+.1f}° / {ry_deg:+.1f}° / {rz_deg:+.1f}°'
            )
            self.tcp_text.setToolTip(
                f'RPY [rad] {rx_rad:+.4f} / {ry_rad:+.4f} / {rz_rad:+.4f}'
            )
            self.pose_xyz_label.setText(
                f'X: {x:+.4f} m ({x*1000:+.1f} mm)\n'
                f'Y: {y:+.4f} m ({y*1000:+.1f} mm)\n'
                f'Z: {z:+.4f} m ({z*1000:+.1f} mm)'
            )
            self.pose_rpy_label.setText(
                f'RX: {rx_rad:+.4f} rad ({rx_deg:+.2f}°)\n'
                f'RY: {ry_rad:+.4f} rad ({ry_deg:+.2f}°)\n'
                f'RZ: {rz_rad:+.4f} rad ({rz_deg:+.2f}°)'
            )
            self.ik_current_pose.setText(
                f'当前位姿：X {x*1000:+.1f}  Y {y*1000:+.1f}  Z {z*1000:+.1f} mm  |  '
                f'RPY {rx_deg:+.1f}° / {ry_deg:+.1f}° / {rz_deg:+.1f}°'
            )
        else:
            self.tcp_text.setText('等待 TCP 反馈')
            self.pose_xyz_label.setText('等待 TCP 反馈')
            self.pose_rpy_label.setText('等待 TCP 反馈')
            self.ik_current_pose.setText('当前末端位姿：等待 TCP 反馈')
        self.ik_go_button.setEnabled(bool(self._ik_solution) and state in ('READY', 'MOVING'))
        if fresh(data, 'positions_time', 1.):
            pos_map = data.get('positions', {})
            for i, joint in enumerate(ARM_JOINTS):
                cur = pos_map.get(joint)
                if isinstance(cur, (int, float)) and math.isfinite(cur):
                    self.ik_table.item(i, 1).setText(f'{cur:+.2f}')
                    if self._ik_solution and joint in self._ik_solution:
                        delta = self._ik_solution[joint] - cur
                        self.ik_table.item(i, 3).setText(f'{delta:+.2f}°')
        if self._tick_count % 5 == 0:
            self.render_diagnostics(snapshot, motor_fresh)
        for _ in range(30):
            try:
                self.log(self.controller.logs.get_nowait())
            except queue.Empty:
                break
        self.notice.setText(self.notice.fontMetrics().elidedText(self._last_notice, Qt.ElideRight, max(100, self.notice.width())))
        self.notice.setToolTip(self._last_notice)
        self.last_state = state
        self._tick_count += 1

    def render_return_zero(self, snapshot):
        state = snapshot.get('state')
        returning = state == 'RETURNING'
        for setting in (self.rate_joint, self.rate_gripper, self.apply_rates_button,
                        self.step_joint, self.step_gripper):
            setting.setEnabled(not returning and state not in ('GRAVITY_STARTING', 'GRAVITY'))
        issue = snapshot.get('return_zero_error') or ''
        at_zero = snapshot.get('is_at_zero') is True
        self.return_zero_button.setText('回零中…' if returning else '回到零位')
        self.return_zero_button.setEnabled(state == 'READY' and not issue and not at_zero)
        self.return_zero_button.setToolTip(issue or ('当前位置已在零位' if at_zero else
            '点击后六轴缓慢回到 0°、夹爪闭合至 0 mm；请确认整个运动范围无障碍、夹爪内无物品。'))
        progress = min(1., max(0., float(snapshot.get('return_zero_progress', 0.))))
        self.return_zero_progress.setValue(round(progress * 100) if returning else (100 if at_zero else 0))
        status = snapshot.get('return_zero_status') or ('已在零位' if at_zero else '等待回零')
        if state in ('GRAVITY_STARTING', 'GRAVITY'):
            status = '退出重力模式后可回零'
        elif state == 'READY' and issue:
            status = issue
        elif state != 'READY' and not returning and not at_zero:
            status = status if '中止' in status or '停止' in status else '请先开始控制'
        self.return_zero_status.setText(status)
        self.return_zero_status.setStyleSheet('color: #247C66;' if returning or at_zero else 'color: #738599;')
        joint_rate = snapshot.get('rate_joint', DEFAULT_JOINT_RATE_DEG_S)
        gripper_rate = snapshot.get('rate_gripper', DEFAULT_GRIPPER_RATE_MM_S)
        self.return_zero_speed.setText(f'目标速度 {joint_rate:g} °/s · {gripper_rate:g} mm/s')

    def copy_pose(self):
        snapshot = self.controller.snapshot()
        data = snapshot.get('backend', {})
        tcp = data.get('tcp')
        positions = data.get('positions', {})
        lines = []
        if tcp and fresh(data, 'tcp_time', 1.):
            x, y, z, rx_deg, ry_deg, rz_deg = tcp
            rx_rad, ry_rad, rz_rad = map(math.radians, (rx_deg, ry_deg, rz_deg))
            lines.extend([
                '1. 末端法兰位姿 (Flange Pose)',
                f'  X: {x:.6f} m ({x*1000:.2f} mm)',
                f'  Y: {y:.6f} m ({y*1000:.2f} mm)',
                f'  Z: {z:.6f} m ({z*1000:.2f} mm)',
                f'  RX (Roll):  {rx_rad:.6f} rad ({rx_deg:.3f}°)',
                f'  RY (Pitch): {ry_rad:.6f} rad ({ry_deg:.3f}°)',
                f'  RZ (Yaw):   {rz_rad:.6f} rad ({rz_deg:.3f}°)',
            ])
        else:
            lines.append('1. 末端法兰位姿: 暂无有效反馈')
        if fresh(data, 'positions_time', 1.):
            lines.append('2. 六轴关节角度 (Joint Angles)')
            for i in range(1, 7):
                deg = positions.get(f'joint{i}')
                if isinstance(deg, (int, float)) and math.isfinite(deg):
                    lines.append(f'  Joint {i}: {math.radians(deg):.6f} rad ({deg:.3f}°)')
            grip = positions.get('gripper')
            if isinstance(grip, (int, float)) and math.isfinite(grip):
                lines.append(f'3. 夹爪开合宽度: {grip/1000:.4f} m ({grip:.2f} mm)')
        text = '\n'.join(lines)
        clipboard = QApplication.clipboard()
        if clipboard is not None:
            clipboard.setText(text)
        self._last_notice = '已复制当前末端位姿与关节角度到剪贴板'
        self.log('已复制当前末端位姿与关节角度')

    def _invalidate_ik_solution(self):
        self._ik_solution = None
        self.ik_go_button.setEnabled(False)

    def fill_current_pose_to_ik(self):
        data = self.controller.snapshot().get('backend', {})
        tcp = data.get('tcp')
        if not (tcp and fresh(data, 'tcp_time', 1.)):
            self.log('暂无有效 TCP 反馈，无法填入当前位姿')
            return
        x, y, z, rx_deg, ry_deg, rz_deg = tcp
        vals = dict(x=x * 1000.0, y=y * 1000.0, z=z * 1000.0, rx=rx_deg, ry=ry_deg, rz=rz_deg)
        for key, val in vals.items():
            spin = self.ik_inputs[key]
            spin.blockSignals(True)
            spin.setValue(val)
            spin.blockSignals(False)
        self._invalidate_ik_solution()
        self.ik_status_label.setText('已填入当前位姿，可微调目标后点击“IK 解算”。')
        self.ik_status_label.setStyleSheet('color: #5D6F82;')

    def run_ik_solve(self):
        data = self.controller.snapshot().get('backend', {})
        pos_map = data.get('positions', {})
        seed = {j: pos_map[j] for j in ARM_JOINTS} if all(j in pos_map for j in ARM_JOINTS) else None
        target_xyz = (
            self.ik_inputs['x'].value() / 1000.0,
            self.ik_inputs['y'].value() / 1000.0,
            self.ik_inputs['z'].value() / 1000.0,
        )
        target_rpy = (
            self.ik_inputs['rx'].value(),
            self.ik_inputs['ry'].value(),
            self.ik_inputs['rz'].value(),
        )
        res = solve_ik(target_xyz, target_rpy, seed_deg=seed, arm_type=self.active_arm_type)
        if res.ok:
            self._ik_solution = res.joints_deg
            self.ik_status_label.setText(res.message)
            self.ik_status_label.setStyleSheet('color: #247C66;')
            for i, joint in enumerate(ARM_JOINTS):
                self.ik_table.item(i, 2).setText(f"{res.joints_deg[joint]:+.2f}")
                if seed is not None:
                    self.ik_table.item(i, 3).setText(f"{res.joints_deg[joint] - seed[joint]:+.2f}°")
            self.log(res.message)
        else:
            self._ik_solution = None
            self.ik_status_label.setText(res.message)
            self.ik_status_label.setStyleSheet('color: #C24646;')
            for i in range(6):
                self.ik_table.item(i, 2).setText('--')
                self.ik_table.item(i, 3).setText('--')
            self.log(res.message)
        state = self.controller.snapshot().get('state', 'LOCKED')
        self.ik_go_button.setEnabled(bool(self._ik_solution) and state in ('READY', 'MOVING'))

    def press_ik_move(self):
        if not self._ik_solution:
            return
        self.controller.heartbeat()
        self.controller.move_joints(self._ik_solution)

    def render_modes(self, snapshot):
        data = snapshot.get('backend', {})
        arm = data.get('arm', {})
        mode, teach = integer(arm.get('ctrl_mode')), integer(arm.get('teach_status'))
        if fresh(data, 'arm_time'):
            self.mode_status.setText('当前来源  ' + CTRL_MODES.get(mode, f'未知 ({mode})') +
                                     '     ·     运动方式  ' + MOTION_MODES.get(integer(arm.get('mode_feedback')), '未知') +
                                     '     ·     示教状态  ' + TEACH_STATES.get(teach, f'未知 ({teach})'))
        else:
            self.mode_status.setText('模式与示教反馈已过期；等待新反馈')
        mode_ready = bool(snapshot.get('mode_switch_ready'))
        gravity_active = snapshot.get('state') in ('GRAVITY', 'GRAVITY_STARTING')
        gravity_selected = self.select_mode.currentIndex() == 2
        self.gravity_settings.setVisible(gravity_selected or gravity_active)
        self.mode_help_browser.setVisible(not (gravity_selected or gravity_active))
        self.gravity_spacer.setVisible(gravity_selected or gravity_active)
        self.end_teaching_button.setVisible(not (gravity_selected or gravity_active))
        self.teaching_reason.setVisible(not (gravity_selected or gravity_active))
        for field in (*self.gravity_fields.values(), *self.damping_fields, self.manual_gripper):
            field.setEnabled(not gravity_active and snapshot.get('state') in ('LOCKED', 'FAULT'))
        gravity_info = data.get('gravity', {})
        self.gravity_status.setText('补偿状态：' + (str(gravity_info.get('detail', '')) if fresh(data, 'gravity_time', .3) else '等待更新后的驱动'))
        exit_ready = bool(snapshot.get('teaching_exit_ready'))
        busy = snapshot.get('state') not in ('LOCKED', 'FAULT') or not snapshot.get('can_close')
        can_gravity = bool(snapshot.get('gravity_ready'))
        payload_known = (self.gravity_fields['mass_g'].value() == 0 or
                         sum(self.gravity_fields[key].value() ** 2 for key in ('x_mm', 'y_mm', 'z_mm')) >= 1.)
        needs_gripper = not self.manual_gripper.isChecked() and data.get('gripper_enabled') is False
        can_gravity = can_gravity and payload_known and not needs_gripper
        self.mode_button.setEnabled(gravity_active or (can_gravity if gravity_selected else mode_ready))
        self.mode_button.setText('退出并保持当前位置' if gravity_active else '开启重力补偿' if gravity_selected else '切换控制来源')
        self.select_mode.setEnabled(gravity_active or snapshot.get('state') in ('LOCKED', 'FAULT'))
        self.end_teaching_button.setEnabled(exit_ready)
        mode_issue = snapshot.get('mode_error') or ''
        if gravity_active:
            reason = '重力模式已接管六轴；点击退出会返回 CAN 位置保持。'
        elif gravity_selected:
            reason = (snapshot.get('gravity_error') or ('夹爪已释放，请勾选手拨夹爪，或先开始位置控制以激活夹爪。' if needs_gripper else '') or
                      ('请填写相机与支架整体质心离法兰中心的实际偏移。' if not payload_known else
                       '核对下面的负载数据后开启；首次请支撑机械臂验证。'))
        elif mode_issue:
            reason = '模式切换暂不可用：' + mode_issue
        elif busy:
            reason = snapshot.get('mode_wait') or '等待当前操作完成：' + snapshot.get('detail', '正在确认反馈')
        elif mode == 2 and teach == 2:
            reason = '可以切换：示教记录已结束，将先进入待机，再切换所选来源；每一步均等待新反馈。'
        else:
            reason = '可以切换控制来源。模式切换与关节运动分别检查，完成后需单独开启手动控制。'
        self.mode_reason.setText(reason)
        self.mode_reason.setStyleSheet('color: #247C66;' if mode_ready or gravity_active or (gravity_selected and can_gravity) else 'color: #98631C;')
        self.mode_button.setToolTip(reason)
        teaching_issue = snapshot.get('teaching_exit_error') or ''
        self.teaching_reason.setText('正在记录；确认后结束本次记录，再返回 CAN 控制。' if exit_ready else
                                     ('等待当前操作完成。' if busy else teaching_issue or '仅用于正在记录的拖动示教。'))
        self.end_teaching_button.setToolTip(self.teaching_reason.text())
        config = data.get('config', {})
        speed = config.get('speed_percent')
        invalid_speed = type(speed) in (int, float) and not 0 < speed <= 20
        self.motion_config_notice.setVisible(invalid_speed)
        if invalid_speed:
            self.motion_config_notice.setText(
                f'关节运动仍受阻：驱动速度配置为 {speed:g}，需设为 1–20（建议 10）。'
                '先确认机械臂已可靠支撑，再停止旧驱动，用 common/tools/start_driver.sh 重启；只保留一个驱动。'
                '切换模式不会修改驱动的启动配置。')

    def render_diagnostics(self, snapshot, motor_fresh):
        data = snapshot.get('backend', {})
        for index, joint in enumerate(JOINTS[:6]):
            values = data.get('motor_details', {}).get(joint, {})
            enable = ('已使能' if data.get('motors', {}).get(joint) else '未使能') if motor_fresh else '未知'
            issue = diagnostic_issue(values, f'J{index+1}') if motor_fresh else '反馈过期'
            temperature = values.get('motor_temp_deg', '--')
            voltage = values.get('bus_voltage_v', '--')
            texts = (f'J{index+1}', enable, f'{temperature} °C', f'{voltage} V', issue or '正常')
            for col, text in enumerate(texts):
                item = self.motor_table.item(index, col)
                item.setText(str(text))
                item.setToolTip(str(text))
                item.setForeground(QColor('#A96928' if issue else '#247C66') if col == 4 else QColor('#354A5B'))
        config = data.get('config', {})
        blockers = snapshot.get('blockers', [])
        self.blockers_view.setVisible(bool(blockers))
        rows = []
        for item in blockers:
            detail = html.escape(str(item['detail']))
            if item['key'] in ('control_mode', 'motion_mode'):
                detail += ' <a href="mode">前往模式管理 →</a>'
            rows.append('<p style="margin:5px 0"><b>' + html.escape(str(item['title'])) +
                        '</b>　' + detail + '</p>')
        content = '<style>body{font-size:12px;color:#354A5B}a{color:#247C66}</style>' + ''.join(rows)
        if getattr(self, '_blockers_html', None) != content:
            self._blockers_html = content
            self.blockers_view.setHtml(content)
        self.configuration_text.setText('接口  ' + str(config.get('can_port', '未知')) + '     ·     固件  ' +
                                        str(config.get('resolved_firmware_version', '未知')) + '     ·     运动  ' +
                                        MOTION_MODES.get(integer(data.get('arm', {}).get('mode_feedback')), '未知'))
        gripper = data.get('gripper_values', {})
        grip_fresh = fresh(data, 'gripper_time', 1.)
        grip_enabled = data.get('gripper_enabled')
        grip_mode = {'width': '宽度模式', 'angle': '角度模式'}.get(str(gripper.get('mode')), '模式未知')
        grip_enable_text = ('已使能' if grip_enabled is True else '未使能') if grip_fresh else '状态过期'
        grip_age = max(0., time.monotonic() - data.get('gripper_time', 0.))
        grip_time_text = f'{grip_age*1000:.0f} ms' if grip_fresh else '过期 / 未收到'
        grip_fault = diagnostic_issue(gripper, '夹爪') if grip_fresh else '等待新反馈'
        self.gripper_diagnostic.setText(
            f'夹爪反馈  {grip_enable_text} · {grip_mode} · 反馈 {grip_time_text}'
            f'\n夹爪诊断  {grip_fault or "正常"}')
        idle = snapshot.get('state') in ('LOCKED', 'FAULT')
        self.diagnostic_reason.setText('控制检查：' + (snapshot.get('manual_start_error' if idle else 'readiness_error') or '全部通过，机械臂与夹爪可一起控制。'))
        if self.raw_toggle.isChecked():
            details = dict(config=config, arm=data.get('arm'), motors=data.get('motor_details'),
                           gripper=data.get('gripper_values'), connection=data.get('graph_error'),
                           graph=data.get('graph_details'), blockers=blockers)
            text = json.dumps(details, ensure_ascii=False, indent=2, default=repr)
            if text != self.raw_details.toPlainText():
                scroll = self.raw_details.verticalScrollBar().value()
                self.raw_details.setPlainText(text)
                self.raw_details.verticalScrollBar().setValue(scroll)

    def closeEvent(self, event):
        if self._allow_close:
            event.accept()
            return
        if self.controller.snapshot().get('can_close') and self.controller.close():
            self._allow_close = True
            self.timer.stop()
            QApplication.instance().removeEventFilter(self)
            event.accept()
        else:
            event.ignore()
            if not self._closing:
                self._closing = True
                self._close_deadline = time.monotonic()+5
                self.hold()
                self.log('退出前正在请求停止并关闭手动控制；保留电机使能。')


    def finish_embedded_close(self):
        """Finalize shutdown when hosted inside DualArmControlPanel."""
        self.timer.stop()
        QApplication.instance().removeEventFilter(self)
        if self.controller.snapshot().get('can_close'):
            self.controller.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description='PiPER 全系列单臂桌面控制台')
    parser.add_argument('--demo', action='store_true', help='离线演示，不连接 ROS / CAN')
    parser.add_argument('--can-channel', default='can_piper', help='SocketCAN 接口名（默认 can_piper）')
    parser.add_argument('--namespace', default='', help='ROS 2 命名空间（单臂默认为空）')
    parser.add_argument('--firmware', default='auto', help='固件协议版本（默认 auto）')
    parser.add_argument('--arm-type', default='auto',
                        choices=('auto',) + SUPPORTED_ARM_TYPES,
                        help='机械臂型号（默认 auto 自动识别驱动配置，或指定 piper/piper_h/piper_l/piper_x）')
    parser.add_argument('--smoke-test', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.smoke_test and not args.demo:
        parser.error('--smoke-test 只允许离线演示')
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app = QApplication([sys.argv[0]])
    from piperx_transport import DemoTransport, RosTransport
    try:
        demo_arm = DEFAULT_ARM_TYPE if args.arm_type == 'auto' else args.arm_type
        backend = (DemoTransport(arm_type=demo_arm, can_port=args.can_channel) if args.demo
                   else RosTransport(can_channel=args.can_channel, namespace=args.namespace,
                                     firmware=args.firmware, arm_type=args.arm_type))
    except ImportError as exc:
        raise SystemExit(f'运行依赖不可用：{exc}\n请使用 scripts/run_panel.sh 启动；离线预览加 --demo。') from exc
    panel = ControlPanel(Controller(backend), demo=args.demo, namespace=args.namespace)
    panel.show()
    if args.smoke_test:
        QTimer.singleShot(1000, panel.close)
    return app.exec_()


if __name__ == '__main__':
    sys.exit(main())
