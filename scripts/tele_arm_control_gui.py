#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tele 机械臂调试平台；沿用驱动 ROS 接口与控制行为。"""

import sys
import argparse
import time
import math
import os
import socket
import subprocess
from pathlib import Path
import yaml
import rclpy
from mit_step import ramp_limits
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                             QHBoxLayout, QLabel, QPushButton, QGridLayout,
                             QGroupBox, QFrame, QComboBox, QDoubleSpinBox,
                             QMessageBox, QScrollArea, QSizePolicy, QSplitter,
                             QToolButton, QMenu, QSlider)
from PyQt5.QtCore import QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QPalette, QColor
from tele_arm_msgs.msg import ArmMotorsState, MotorCommand, MotorControlArray, ActuatorState
from tele_arm_msgs.srv import EnableMotor, GetMitReference, SetMotorMode, SetMotorZero

TELE_JOINTS = {
    'j1': ('关节1', '左', '右', '居中'),
    'j2': ('关节2', '下降', '上升', '顶部'),
    'j3': ('关节3/4联动', '收缩', '伸出', '完全收缩'),
    'j4': ('关节5', '上', '下', '水平'),
    'gripper': ('关节6 · 夹爪', '闭合', '张开', '张开侧'),
}
MODE_IDS = (2, 3, 4, 5)
INITIAL_MODES = {'velocity': 2, 'position_velocity': 3, 'mit': 4, 'torque_position': 5}
# Match GetDamiaoDefaultParams in the driver's damiao_canbus dependency.
PROTOCOL_LIMITS = {
    'damiao_4310': (10.0, 10.0), 'damiao_4340': (10.0, 28.0),
    'damiao_4340p': (10.0, 28.0), 'damiao_3507': (50.0, 5.0),
    'damiao_6006': (45.0, 12.0), 'damiao_8006': (25.0, 20.0),
    'damiao_8009': (25.0, 40.0), 'damiao_8009p': (25.0, 40.0),
}


def default_config_dir():
    source_config = Path(__file__).resolve().parent.parent / 'config'
    if source_config.is_dir():
        return str(source_config)
    return str(Path(get_package_share_directory('tele_arm_driver')) / 'config')


def load_gui_config(config_dir):
    """Read the driver's grouped YAML; never create controls for disabled buses."""
    with (Path(config_dir) / 'telearm_params.yaml').open() as stream:
        motor_config = yaml.safe_load(stream)
    can_config = motor_config
    motors = {}
    for group in ('head_arm', 'tail_arm'):
        if not can_config['enabled_buses'].get(group, False):
            continue
        bus = can_config['can_buses'][group]
        for joint, values in motor_config[group].items():
            if joint not in ('j1', 'j2', 'j3', 'j4', 'gripper'):
                raise ValueError('不支持的电机配置项: {}.{}'.format(group, joint))
            spec = dict(values, group=group, joint=joint, interface=bus['interface'],
                        enable_fd=bus['enable_fd'])
            metadata = TELE_JOINTS.get(joint) if group == 'head_arm' else None
            if metadata:
                name, positive, negative, zero = metadata
                if spec.get('direction', 1) == -1:
                    positive, negative = negative, positive
                spec['hint'] = '正：{} / 负：{}；零位基准：{}'.format(positive, negative, zero)
            else:
                name = '{} {}'.format(group, joint)
                spec['hint'] = '方向系数：{}'.format(spec.get('direction', 1))
            spec['label'] = name
            motors['{}_{}'.format(group, joint)] = spec
    if not motors:
        raise ValueError('配置中没有启用的机械臂电机')
    return motors, motor_config.get('ros', {}), can_config

class TelearmStateCache(object):
    """机械臂分话题状态缓存（仅写数据；界面由 QTimer 限频刷新，避免 5×state_publish_rate 拖垮 Qt）"""

    def __init__(self):
        self.head_arm = None
        self.tail_arm = None
        self.head_gripper = None
        self.tail_gripper = None
        self.received_at = {}

    def store(self, name, msg):
        setattr(self, name, msg)
        self.received_at[name] = time.monotonic()

    def fresh(self, name, timeout_sec):
        if time.monotonic() - self.received_at.get(name, float('-inf')) > timeout_sec:
            return None
        return getattr(self, name)

THEME = """
    QMainWindow, QWidget#workspace { background: #f3f5f8; }
    QWidget { color: #25354a; font-family: 'Noto Sans CJK SC', 'Microsoft YaHei', sans-serif; font-size: 12px; }
    QLabel { background: transparent; border: none; }
    QLabel[role="title"] { color: #172b4d; font-size: 20px; font-weight: 700; }
    QLabel[role="section"] { color: #172b4d; font-size: 15px; font-weight: 600; }
    QLabel[role="muted"] { color: #6b7c93; font-size: 11px; }
    QLabel[role="eyebrow"] { color: #64748b; font-size: 11px; font-weight: 600; }
    QLabel[role="brand"] { background: #245bd6; color: white; font-size: 15px; font-weight: 700; border-radius: 6px; padding: 9px 12px; }
    QLabel[role="badge"] { background: #f1f5f9; border-radius: 5px; padding: 6px 10px; font-size: 11px; }
    QLabel#actualMode { background: #edf3ff; color: #245bd6; border-radius: 4px; padding: 4px 8px; font-family: 'DejaVu Sans Mono'; font-size: 11px; font-weight: 600; }
    QFrame#header, QFrame#footer, QFrame#monitorPanel, QFrame#controlPanel {
        background: #ffffff; border: 1px solid #e0e6ee; border-radius: 8px;
    }
    QFrame#motorDetails { background: #f7f9fc; border: 1px solid #e8edf4; border-radius: 5px; }
    QFrame#commandDock { background: #f8faff; border-top: 1px solid #e0e6ee; border-bottom-left-radius: 8px; border-bottom-right-radius: 8px; }
    MonitorCard { background: #ffffff; border: 1px solid #dce4ee; border-radius: 6px; }
    MonitorCard:hover { background: #f8faff; border-color: #9ab5ed; }
    MonitorCard[selected="true"] { background: #f0f5ff; border: 1px solid #5c87e5; }
    MonitorCard:focus { border: 1px solid #245bd6; }
    QLabel[role="motorName"] { color: #243750; font-size: 13px; font-weight: 600; }
    QLabel[role="metric"] { color: #253e62; font-family: 'DejaVu Sans Mono'; font-size: 14px; font-weight: 500; }
    QLabel[role="mode"] { color: #526681; font-family: 'DejaVu Sans Mono'; font-size: 10px; }
    QLabel[role="status"] { font-size: 11px; }
    QLabel[role="target"] { color: #245bd6; font-family: 'DejaVu Sans Mono'; font-size: 11px; }
    QSlider::groove:horizontal { height: 4px; background: #dce4ee; border-radius: 2px; }
    QSlider::sub-page:horizontal { background: #7297e5; border-radius: 2px; }
    QSlider::handle:horizontal { background: #245bd6; border: 2px solid white; width: 12px; margin: -5px 0; border-radius: 7px; }
    QSlider::handle:horizontal:hover { background: #1747b0; }
    QSlider::handle:horizontal:disabled { background: #b8c4d5; }
    QSlider::sub-page:horizontal:disabled { background: #dce4ee; }
    QPushButton, QToolButton {
        background: #ffffff; color: #334760; border: 1px solid #d4dde9;
        border-radius: 5px; padding: 6px 12px; min-height: 20px; font-weight: 500;
    }
    QPushButton:hover, QToolButton:hover { background: #f1f5fb; border-color: #96acd0; }
    QPushButton:pressed, QToolButton:pressed { background: #e5edf9; }
    QPushButton:focus, QToolButton:focus { border-color: #245bd6; }
    QPushButton[role="primary"] { background: #245bd6; border-color: #245bd6; color: white; font-weight: 600; }
    QPushButton[role="primary"]:hover { background: #194bbd; }
    QPushButton[role="stop"] { color: #b42332; border-color: #e9b6bd; background: #fff6f7; font-weight: 600; }
    QPushButton[role="stop"]:hover { background: #ffe8ec; border-color: #cb5d6b; }
    QPushButton:disabled, QToolButton:disabled { background: #f5f7fa; color: #a4afbd; border-color: #e5eaf0; }
    QToolButton::menu-indicator { subcontrol-position: right center; right: 5px; }
    QComboBox, QDoubleSpinBox {
        background: #ffffff; color: #233753; border: 1px solid #cad5e3;
        border-radius: 5px; padding: 5px 10px; min-height: 22px;
        selection-background-color: #245bd6; selection-color: white;
    }
    QComboBox:hover, QDoubleSpinBox:hover { border-color: #8da6cb; }
    QComboBox:focus, QDoubleSpinBox:focus { border-color: #245bd6; }
    QComboBox::drop-down { border: none; width: 24px; }
    QComboBox::down-arrow { image: url(@ICON_DIR@/chevron-down.svg); width: 12px; height: 12px; }
    QComboBox QAbstractItemView { background: white; color: #233753; selection-background-color: #e8efff; selection-color: #1747b0; outline: none; padding: 4px; }
    QDoubleSpinBox { font-family: 'DejaVu Sans Mono'; font-size: 12px; padding-right: 26px; }
    QDoubleSpinBox:disabled { color: #9aa7b8; background: #f5f7fa; }
    QDoubleSpinBox::up-button, QDoubleSpinBox::down-button { subcontrol-origin: border; width: 22px; border-left: 1px solid #dce4ee; background: #f3f6fb; }
    QDoubleSpinBox::up-button { subcontrol-position: top right; border-top-right-radius: 5px; }
    QDoubleSpinBox::down-button { subcontrol-position: bottom right; border-bottom-right-radius: 5px; }
    QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover { background: #e5edfb; }
    QDoubleSpinBox::up-arrow { image: url(@ICON_DIR@/chevron-up.svg); width: 10px; height: 10px; }
    QDoubleSpinBox::down-arrow { image: url(@ICON_DIR@/chevron-down.svg); width: 10px; height: 10px; }
    QGroupBox { border: 1px solid #e0e6ee; border-radius: 6px; margin-top: 13px; padding-top: 14px; font-weight: 600; }
    QGroupBox::title { subcontrol-origin: margin; subcontrol-position: top left; left: 10px; padding: 0 5px; color: #425571; }
    QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; border: none; }
    QScrollBar:vertical { background: transparent; width: 8px; margin: 2px 0; }
    QScrollBar::handle:vertical { background: #c4d0df; border-radius: 4px; min-height: 24px; }
    QScrollBar::handle:vertical:hover { background: #98acc7; }
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
    QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical { background: transparent; }
    QSplitter::handle { background: transparent; }
    QSplitter::handle:hover { background: #dbe5f5; border-radius: 3px; }
    QMenu { background: #ffffff; border: 1px solid #d4dde9; padding: 5px; }
    QMenu::item { padding: 8px 18px; border-radius: 4px; }
    QMenu::item:selected { background: #edf3ff; color: #245bd6; }
    QMessageBox { background: #ffffff; }
    QToolTip { color: #263951; background: #ffffff; border: 1px solid #cbd5e1; padding: 6px; }
"""


def styled_label(text='', role='muted'):
    label = QLabel(text)
    label.setProperty('role', role)
    return label


class PositionTargetSlider(QSlider):
    """Select before editing; scrolling an unfocused card must not edit its target."""
    activated = pyqtSignal()

    def __init__(self):
        super().__init__(Qt.Horizontal)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setFixedHeight(20)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.activated.emit()
        super().mousePressEvent(event)

    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Left, Qt.Key_Right, Qt.Key_Up, Qt.Key_Down,
                           Qt.Key_PageUp, Qt.Key_PageDown, Qt.Key_Home, Qt.Key_End):
            self.activated.emit()
        super().keyPressEvent(event)

    def wheelEvent(self, event):
        if self.hasFocus():
            self.activated.emit()
            super().wheelEvent(event)
        else:
            event.ignore()


class MonitorCard(QFrame):
    """Compact live feedback; selection goes through the existing motor selector."""
    selected = pyqtSignal(str)
    target_changed = pyqtSignal(str, float)
    SLIDER_SCALE = 1000  # Same 0.001 rad resolution as the existing position field.

    def __init__(self, motor_id, display_name, spec):
        super().__init__()
        self.motor_id = motor_id
        self.setProperty('selected', False)
        self.setCursor(Qt.PointingHandCursor)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setAccessibleName('选择电机 ' + display_name)
        self.setToolTip('{} · {} · {}\n{}\nCAN ID {} / master {}'.format(
            motor_id, spec['motor_type'], spec['interface'], spec['hint'], spec['can_id'], spec['master_id']))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 4, 12, 4)
        layout.setSpacing(4)
        header = QHBoxLayout()
        header.setSpacing(7)
        self.status_dot = styled_label('●', 'status')
        header.addWidget(self.status_dot)
        header.addWidget(styled_label(display_name, 'motorName'))
        header.addStretch()
        self.mode_value = styled_label('--', 'mode')
        self.temp_value = styled_label('--')
        header.addWidget(self.mode_value)
        header.addWidget(self.temp_value)
        self.conn_label = styled_label('待反馈', 'status')
        header.addWidget(self.conn_label)
        layout.addLayout(header)
        metrics = QHBoxLayout()
        metrics.setSpacing(12)
        for attr, caption in (('pos_value', '位置'), ('vel_value', '速度'), ('torque_value', '力矩')):
            column = QVBoxLayout()
            column.setSpacing(1)
            value = styled_label('--', 'metric')
            setattr(self, attr, value)
            column.addWidget(value)
            column.addWidget(styled_label(caption))
            metrics.addLayout(column, 1)
        layout.addLayout(metrics)
        target = QHBoxLayout()
        target.setSpacing(8)
        target.addWidget(styled_label('目标'))
        self.position_slider = PositionTargetSlider()
        self.position_slider.setAccessibleName(display_name + '目标位置（电机 rad）')
        self.position_slider.setSingleStep(10)
        self.position_slider.setPageStep(100)
        self.slider_limits = None
        low, high = spec.get('min_pos'), spec.get('max_pos')
        if (isinstance(low, (int, float)) and isinstance(high, (int, float))
                and math.isfinite(low) and math.isfinite(high) and low < high):
            minimum, maximum = math.ceil(low * self.SLIDER_SCALE), math.floor(high * self.SLIDER_SCALE)
            if -2147483648 <= minimum < maximum <= 2147483647:
                self.position_slider.setRange(minimum, maximum)
                self.slider_limits = (minimum / self.SLIDER_SCALE, maximum / self.SLIDER_SCALE)
        self.position_slider.setEnabled(False)
        self.position_slider.activated.connect(lambda: self.selected.emit(self.motor_id))
        self.position_slider.valueChanged.connect(
            lambda value: self.target_changed.emit(self.motor_id, value / self.SLIDER_SCALE))
        target.addWidget(self.position_slider, 1)
        self.target_value = styled_label('-- rad', 'target')
        self.target_value.setMinimumWidth(92)
        self.target_value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        target.addWidget(self.target_value)
        layout.addLayout(target)
        self.update_data(None)

    def show_target(self, position, enabled, reason):
        # Feedback and input-field synchronization never produce an editing signal.
        if self.slider_limits is not None and position is not None and math.isfinite(position):
            ticks = round(position * self.SLIDER_SCALE)
            ticks = max(self.position_slider.minimum(), min(self.position_slider.maximum(), ticks))
            blocked = self.position_slider.blockSignals(True)
            self.position_slider.setValue(ticks)
            self.position_slider.blockSignals(blocked)
            self.target_value.setText('{:.3f} rad'.format(ticks / self.SLIDER_SCALE))
        else:
            self.target_value.setText('-- rad')
        self.position_slider.setEnabled(enabled and self.slider_limits is not None)
        limits = ('配置范围 [{:.3f}, {:.3f}] rad\n'.format(*self.slider_limits)
                  if self.slider_limits is not None else '未配置有效位置范围，滑块不可用。\n')
        self.position_slider.setToolTip(limits + reason)

    def set_selected(self, selected):
        if self.property('selected') != selected:
            self.setProperty('selected', selected)
            self.style().unpolish(self)
            self.style().polish(self)
            self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.selected.emit(self.motor_id)
            self.setFocus(Qt.MouseFocusReason)
            event.accept()
        else:
            super().mousePressEvent(event)

    def keyPressEvent(self, event):
        if event.key() in (Qt.Key_Return, Qt.Key_Enter, Qt.Key_Space):
            self.selected.emit(self.motor_id)
            event.accept()
        else:
            super().keyPressEvent(event)

    def update_data(self, motor_state):
        if motor_state is None:
            color, text, detail = '#94a3b8', '待反馈', '没有有效反馈，或反馈已超时'
            for value in (self.pos_value, self.vel_value, self.torque_value,
                          self.temp_value, self.mode_value):
                value.setText('--')
            self.temp_value.setStyleSheet('color: #94a3b8;')
        else:
            if not motor_state.is_connected:
                color, text, detail = '#b42332', '已断联', '电机连接中断'
            elif motor_state.error_code:
                color, text = '#b45309', '故障 E{}'.format(motor_state.error_code)
                detail = motor_state.error_msg or text
            elif motor_state.is_enabled:
                color, text, detail = '#0f766e', '已使能', '反馈已连接，电机已使能'
            else:
                color, text, detail = '#64748b', '未使能', '反馈已连接，电机未使能'
            self.pos_value.setText('{:.3f} rad'.format(motor_state.position))
            self.vel_value.setText('{:.3f} rad/s'.format(motor_state.velocity))
            self.torque_value.setText('{:.3f} Nm'.format(motor_state.torque))
            temp = motor_state.temp_motor
            temp_color = '#b42332' if temp > 70 else '#b45309' if temp > 50 else '#64748b'
            self.temp_value.setText('{} °C'.format(temp))
            self.temp_value.setStyleSheet('color: {};'.format(temp_color))
            self.mode_value.setText(H1ControlGUI.STATE_MODE_NAMES.get(motor_state.work_mode, 'UNKNOWN'))
        self.status_dot.setStyleSheet('color: {};'.format(color))
        self.conn_label.setStyleSheet('color: {};'.format(color))
        self.conn_label.setText(text)
        self.conn_label.setToolTip(detail)
        self.status_dot.setToolTip(detail)

class H1ControlGUI(Node,QMainWindow):
    """tele 控制窗口；保留类名以兼容已有脚本引用。"""

    STATE_MODE_NAMES = {0: "IDLE", 2: "VELOCITY", 3: "POSITION", 4: "MIT", 5: "FORCE_POS", 255: "UNKNOWN"}

    def __init__(self):
        QMainWindow.__init__(self)
        Node.__init__(self, 'tele_arm_control_gui')
        self.config_dir = self._get_param_str('config_dir', default_config_dir())
        self.motor_specs, self.ros_config, self.can_config = load_gui_config(self.config_dir)
        self.step_legacy_topics = {}
        legacy_config = Path(self.config_dir) / 'motion_interface_params.yaml'
        if legacy_config.is_file():
            arms = yaml.safe_load(legacy_config.read_text())['motion_interface']['arms']
            self.step_legacy_topics = {g: v['namespace'].rstrip('/') + '/motor_velocity_command'
                                       for g,v in arms.items() if v.get('enabled')}
        self.TELEARM_MOTOR_IDS = {}
        for motor_id, spec in self.motor_specs.items():
            group_name = '前臂' if spec['group'] == 'head_arm' else '后臂'
            self.TELEARM_MOTOR_IDS.setdefault(group_name, []).append(motor_id)
        self.motor_states = {}
        self.monitor_cards = {}
        self.telearm_cache = None
        self.display_refresh_timer = None
        self.spin_timer = None
        self._display_refresh_ms = 33
        self.total_telearm_motors = len(self.motor_specs)
        self._active_command = None
        self._service_pending = False
        self._closing = False
        self._feedback_timeout_sec = 1.0
        self.command_publishers = {}
        self.reference_clients = {}
        self.control_revision = 0
        self.studio_link = None
        self.studio_process = None
        self.studio_background = False
        self.step_center = self.step_active = None
        self.step_ramp = None
        self.command_timer = QTimer(self)
        self.command_timer.setTimerType(Qt.PreciseTimer)
        self.command_timer.timeout.connect(self._repeat_motor_command)
        max_age = int(self.can_config.get('safety', {}).get('max_command_age_ms', 100))
        self.command_timer.setInterval(max(1, min(20, max_age // 3)))
        self.telearm_available = False
        self.enable_srv = None
        self.set_mode_srv = None
        self.set_zero_srv = None
        self.init_ros()
        self.init_ui()
        if self.telearm_available:
            self.on_motor_selected()

    def init_ui(self):
        self.setWindowTitle('TELE · 机械臂调试平台')
        self.resize(1280, 820)
        self.setMinimumSize(960, 640)
        icon_dir = (Path(__file__).resolve().parent / 'icons').as_posix()
        self.setStyleSheet(THEME.replace('@ICON_DIR@', icon_dir))
        central = QWidget()
        central.setObjectName('workspace')
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)
        layout.addWidget(self._create_top_bar())
        if self.telearm_available:
            self.workspace_splitter = QSplitter(Qt.Horizontal)
            self.workspace_splitter.setChildrenCollapsible(False)
            self.workspace_splitter.setHandleWidth(10)
            self.workspace_splitter.addWidget(self._create_monitor_panel())
            self.workspace_splitter.addWidget(self._create_control_panel())
            self.workspace_splitter.setStretchFactor(0, 6)
            self.workspace_splitter.setStretchFactor(1, 5)
            self.workspace_splitter.setSizes([660, 560])
            layout.addWidget(self.workspace_splitter, 1)
        else:
            unavailable = styled_label('ROS 接口初始化失败，请检查日志。', 'section')
            unavailable.setAlignment(Qt.AlignCenter)
            layout.addWidget(unavailable, 1)
        layout.addWidget(self._create_bottom_bar())
        self._update_ui_rate_text()

    def _button(self, text, callback, role='secondary'):
        button = QPushButton(text)
        button.setProperty('role', role)
        button.setCursor(Qt.PointingHandCursor)
        button.clicked.connect(callback)
        return button

    def _wrap_scroll_page(self, page_widget):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setWidget(page_widget)
        return scroll

    def _create_top_bar(self):
        frame = QFrame()
        frame.setObjectName('header')
        layout = QHBoxLayout(frame)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(12)
        layout.addWidget(styled_label('TELE', 'brand'))
        titles = QVBoxLayout()
        titles.setSpacing(0)
        titles.addWidget(styled_label('机械臂调试平台', 'title'))
        self.workspace_subtitle = styled_label('关节反馈 / 滑块调姿 / 电机参数')
        titles.addWidget(self.workspace_subtitle)
        layout.addLayout(titles)
        layout.addStretch()
        self.status_telearm_connected = styled_label('连接:--/{}'.format(self.total_telearm_motors), 'badge')
        self.status_telearm_enabled = styled_label('使能:--/{}'.format(self.total_telearm_motors), 'badge')
        self.status_error = styled_label('错误:--', 'badge')
        for label in (self.status_telearm_connected, self.status_telearm_enabled, self.status_error):
            layout.addWidget(label)
        self.status_rate = styled_label('界面:--Hz')
        self.status_rate.setToolTip('界面刷新频率；不是 CAN 反馈频率')
        layout.addWidget(self.status_rate)
        if not self.telearm_available:
            self.status_telearm_enabled.setText('ROS 接口不可用')
            self.status_telearm_connected.hide()
            self.status_error.hide()
        return frame

    def _create_monitor_panel(self):
        panel = QFrame()
        panel.setObjectName('monitorPanel')
        panel.setMinimumWidth(440)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(16, 14, 16, 12)
        layout.setSpacing(10)
        heading = QHBoxLayout()
        heading.addWidget(styled_label('关节监控与调姿', 'section'))
        heading.addStretch()
        heading.addWidget(styled_label('{} 个已配置电机'.format(self.total_telearm_motors)))
        layout.addLayout(heading)
        layout.addWidget(styled_label('电机输出轴反馈 · 位置 rad / 速度 rad/s / 力矩 Nm'))
        content = QWidget()
        cards = QVBoxLayout(content)
        cards.setContentsMargins(0, 0, 3, 0)
        cards.setSpacing(8)
        for group_name, motor_ids in self.TELEARM_MOTOR_IDS.items():
            if len(self.TELEARM_MOTOR_IDS) > 1:
                cards.addWidget(styled_label(group_name, 'eyebrow'))
            for motor_id in motor_ids:
                spec = self.motor_specs[motor_id]
                card = MonitorCard(motor_id, spec['label'], spec)
                card.selected.connect(self._select_monitor_motor)
                card.target_changed.connect(self._stage_slider_target)
                self.monitor_cards[motor_id] = card
                cards.addWidget(card)
        cards.addStretch()
        self.monitor_scroll = self._wrap_scroll_page(content)
        layout.addWidget(self.monitor_scroll, 1)
        hint = styled_label('先选关节与位置模式；拖动设目标，点击发送当前关节。')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        return panel

    def _create_control_panel(self):
        panel = QFrame()
        panel.setObjectName('controlPanel')
        panel.setMinimumWidth(440)
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        body = QWidget()
        form = QVBoxLayout(body)
        form.setContentsMargins(16, 14, 16, 14)
        form.setSpacing(10)
        form.addWidget(styled_label('电机控制', 'section'))
        self.motor_selector = QComboBox()
        self.motor_selector.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.motor_selector.setMinimumContentsLength(12)
        for motor_id, spec in self.motor_specs.items():
            self.motor_selector.addItem('{} · {}'.format(spec['label'], motor_id), motor_id)
        self.motor_selector.currentIndexChanged.connect(self.on_motor_selected)
        self.motor_selector.setAccessibleName('选择电机')
        form.addWidget(self.motor_selector)
        details = QFrame()
        details.setObjectName('motorDetails')
        details_layout = QVBoxLayout(details)
        details_layout.setContentsMargins(10, 8, 10, 8)
        self.motor_info_label = styled_label()
        self.motor_info_label.setWordWrap(True)
        details_layout.addWidget(self.motor_info_label)
        form.addWidget(details)
        feedback = QHBoxLayout()
        feedback.setSpacing(8)
        feedback.addWidget(styled_label('反馈模式'))
        self.current_mode_display = QLabel('--')
        self.current_mode_display.setObjectName('actualMode')
        feedback.addWidget(self.current_mode_display)
        feedback.addStretch()
        self.enable_current_button = self._button('使能', lambda: self.enable_current_motor(True))
        self.disable_current_button = self._button('失能', lambda: self.enable_current_motor(False))
        feedback.addWidget(self.enable_current_button)
        feedback.addWidget(self.disable_current_button)
        form.addLayout(feedback)
        mode = QHBoxLayout()
        mode.setSpacing(8)
        mode.addWidget(styled_label('命令模式'))
        self.mode_selector = QComboBox()
        self.mode_selector.addItems(['VELOCITY', 'POSITION', 'MIT', 'FORCE_POS'])
        self.mode_selector.currentIndexChanged.connect(self._on_command_mode_changed)
        self.mode_selector.setAccessibleName('命令模式')
        mode.addWidget(self.mode_selector, 1)
        self.set_mode_button = self._button('切换', self.set_motor_mode_action)
        mode.addWidget(self.set_mode_button)
        self.quick_mode_button = QToolButton()
        self.quick_mode_button.setText('快捷')
        self.quick_mode_button.setPopupMode(QToolButton.InstantPopup)
        quick_modes = QMenu(self.quick_mode_button)
        self.quick_mode_actions = {}
        for mode_id, caption in ((2, '速度 · VELOCITY'), (3, '位置 · POSITION'),
                                 (4, 'MIT 运控'), (5, '力位混控 · FORCE_POS')):
            action = quick_modes.addAction(caption)
            action.triggered.connect(lambda checked=False, value=mode_id: self.quick_set_mode(value))
            self.quick_mode_actions[mode_id] = action
        self.quick_mode_button.setMenu(quick_modes)
        mode.addWidget(self.quick_mode_button)
        form.addLayout(mode)
        params = QGroupBox('控制参数')
        grid = QGridLayout(params)
        grid.setContentsMargins(12, 16, 12, 12)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(8)
        grid.setColumnStretch(1, 1)
        self.parameter_rows = []
        fields = (
            ('param_position', '位置 (rad)', -12.5, 12.5, 3, 0.1, 0.0),
            ('param_velocity', '速度 (rad/s)', -30.0, 30.0, 2, 0.5, 1.0),
            ('param_torque', '力矩 (Nm)', -40.0, 40.0, 4, 0.1, 0.0),
            ('param_kp', 'Kp', 0.0, 500.0, 3, 1.0, 50.0),
            ('param_kd', 'Kd', 0.0, 10.0, 6, 1.0, 1.0),
            ('param_velocity_limit', '速度限制 (rad/s)', 0.01, 30.0, 2, 1.0, 3.0),
            ('param_torque_limit', '力位电流上限 (0–1)', 0.01, 1.0, 2, 0.01, 0.1),
        )
        for row, (attribute, caption, low, high, decimals, step, value) in enumerate(fields):
            label = QLabel(caption)
            field = QDoubleSpinBox()
            field.setRange(low, high)
            field.setDecimals(decimals)
            field.setSingleStep(step)
            field.setValue(value)
            field.setAccessibleName(caption)
            label.setBuddy(field)
            setattr(self, attribute, field)
            grid.addWidget(label, row, 0)
            grid.addWidget(field, row, 1)
            self.parameter_rows.append((label, field))
        self.param_torque_limit.setToolTip('协议归一化电流上限，0.1 表示 10%；不是 Nm。')
        self.param_position.valueChanged.connect(self._refresh_position_sliders)
        form.addWidget(params)
        tuning = QHBoxLayout()
        tuning.addWidget(self._button('MIT 参数整定…', self.open_mit_studio))
        tuning.addWidget(self._button('填入整定参数', self.paste_mit_gains))
        form.addLayout(tuning)
        form.addWidget(styled_label('仅显示当前命令模式所需参数；编辑后需点击发送。'))
        positions = QVBoxLayout()
        positions.setSpacing(6)
        positions.addWidget(styled_label('快捷位置 · 电机 rad', 'eyebrow'))
        row = QHBoxLayout()
        row.setSpacing(8)
        self.position_minus_button = self._button('当前 − 0.1', lambda: self.quick_position_offset(-0.1))
        self.position_zero_button = self._button('目标 0', lambda: self.quick_position(0.0))
        self.position_plus_button = self._button('当前 + 0.1', lambda: self.quick_position_offset(0.1))
        for button in (self.position_minus_button, self.position_zero_button, self.position_plus_button):
            row.addWidget(button, 1)
        positions.addLayout(row)
        positions.addWidget(styled_label('适用于 POSITION / FORCE_POS，遵循电机配置限位。'))
        form.addLayout(positions)
        form.addStretch()
        self.control_scroll = self._wrap_scroll_page(body)
        layout.addWidget(self.control_scroll, 1)
        dock = QFrame()
        dock.setObjectName('commandDock')
        dock_layout = QVBoxLayout(dock)
        dock_layout.setContentsMargins(16, 12, 16, 12)
        dock_layout.setSpacing(8)
        buttons = QHBoxLayout()
        buttons.setSpacing(8)
        self.send_button = self._button('开始 / 更新持续发送', self.send_motor_command, 'primary')
        self.stop_button = self._button('停止当前（失能）', self.stop_current_motor, 'stop')
        self.send_button.setMinimumHeight(30)
        self.stop_button.setMinimumHeight(30)
        buttons.addWidget(self.send_button, 3)
        buttons.addWidget(self.stop_button, 2)
        dock_layout.addLayout(buttons)
        self.command_status = styled_label('未发送；修改参数后需点击发送。')
        self.command_status.setWordWrap(True)
        dock_layout.addWidget(self.command_status)
        layout.addWidget(dock)
        return panel

    def _create_bottom_bar(self):
        frame = QFrame()
        frame.setObjectName('footer')
        layout = QHBoxLayout(frame)
        layout.setContentsMargins(16, 10, 16, 10)
        layout.setSpacing(10)
        layout.addWidget(styled_label('全局操作', 'eyebrow'))
        if self.telearm_available:
            self.enable_all_button = self._button('全部使能', self.enable_all_telearm_motors)
            self.disable_all_button = self._button('全部失能', self.disable_all_telearm_motors, 'stop')
            layout.addWidget(self.enable_all_button)
            layout.addWidget(self.disable_all_button)
            self.calibration_button = QToolButton()
            self.calibration_button.setText('零点校准')
            self.calibration_button.setToolTip('将当前位置写为电机零点；操作前仍需原有确认。')
            self.calibration_button.setPopupMode(QToolButton.InstantPopup)
            menu = QMenu(self.calibration_button)
            self.zero_current_action = menu.addAction('设置当前电机零点')
            self.zero_current_action.triggered.connect(self.set_zero_current_motor)
            menu.addSeparator()
            self.zero_all_action = menu.addAction('设置全部电机零点…')
            self.zero_all_action.triggered.connect(self.set_zero_all_motors)
            self.calibration_button.setMenu(menu)
            layout.addWidget(self.calibration_button)
        layout.addStretch()
        interfaces = ' / '.join(dict.fromkeys(spec['interface'] for spec in self.motor_specs.values()))
        self.config_summary = styled_label('{} · {} 个电机'.format(interfaces, self.total_telearm_motors))
        self.config_summary.setToolTip('配置目录：' + self.config_dir)
        layout.addWidget(self.config_summary)
        return frame

    def _select_monitor_motor(self, motor_id):
        # Reuse the selector's existing stop-before-switch behavior.
        self.motor_selector.setCurrentIndex(self.motor_selector.findData(motor_id))

    def _refresh_selection(self):
        selected = self._selected_motor_id()
        for motor_id, card in self.monitor_cards.items():
            card.set_selected(motor_id == selected)
        self._refresh_position_sliders()

    def _refresh_field_visibility(self):
        for label, field in self.parameter_rows:
            label.setVisible(field.isEnabled())
            field.setVisible(field.isEnabled())
        self._refresh_position_sliders()

    def _stage_slider_target(self, motor_id, position):
        self._select_monitor_motor(motor_id)
        self.param_position.setValue(position)
        self._refresh_position_sliders()

    def _refresh_position_sliders(self, _value=None):
        if not hasattr(self, 'param_position'):
            return
        selected = self._selected_motor_id()
        for motor_id, card in self.monitor_cards.items():
            state = self._motor_state(motor_id)
            connected = state is not None and state.is_connected and math.isfinite(state.position)
            mode = MODE_IDS[self.mode_selector.currentIndex()] if motor_id == selected else (state.work_mode if state else None)
            position = (self.param_position.value() if motor_id == selected
                        else state.position if connected else None)
            enabled = connected and not state.error_code and mode in (3, 4, 5) and not self._service_pending
            if not connected:
                reason = '等待有效反馈。'
            elif state.error_code:
                reason = '电机反馈故障，滑块不可用。'
            elif self._service_pending:
                reason = '等待服务操作完成。'
            elif mode not in (3, 4, 5):
                reason = '选择该关节，在右侧使用 POSITION、MIT 或 FORCE_POS 位置控制模式。'
            else:
                reason = '只编辑目标；点击发送才执行。切换关节沿用停止并读取反馈的行为。'
            card.show_target(position, enabled, reason)

    def _get_param_str(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _get_param_int(self, name, default):
        self.declare_parameter(name, default)
        return int(self.get_parameter(name).value)

    def init_ros(self):
        topics = self.ros_config.get('topics', {})
        services = self.ros_config.get('services', {})
        self.telearm_cache = TelearmStateCache()
        self._feedback_timeout_sec = max(0.1, self._get_param_int('feedback_timeout_ms', 1000) / 1000.0)
        enable_name = self._get_param_str('enable_motor', services.get('enable_motor', '/telearm/enable_motor'))
        mode_name = self._get_param_str('set_motor_mode', services.get('set_motor_mode', '/telearm/set_motor_mode'))
        zero_name = self._get_param_str('set_motor_zero', services.get('set_motor_zero', '/telearm/set_motor_zero'))
        self.enable_srv = self.create_client(EnableMotor, enable_name)
        self.set_mode_srv = self.create_client(SetMotorMode, mode_name)
        self.set_zero_srv = self.create_client(SetMotorZero, zero_name)
        for group in dict.fromkeys(spec['group'] for spec in self.motor_specs.values()):
            side = group.split('_')[0]
            arm_state = self._get_param_str(
                'telearm_{}_state'.format(group), topics.get(group + '_state', '/telearm/{}/motor_state'.format(group)))
            grip_state = self._get_param_str(
                'telearm_{}_gripper_state'.format(side), topics.get(side + '_gripper_state', '/{}_gripper/motor_state'.format(side)))
            arm_cmd = self._get_param_str(
                'telearm_{}_cmd'.format(group), topics.get(group + '_cmd', '/telearm/{}/motor_cmd'.format(group)))
            grip_cmd = self._get_param_str(
                'telearm_{}_gripper_cmd'.format(side), topics.get(side + '_gripper_cmd', '/{}_gripper/motor_cmd'.format(side)))
            # The grouped arm callback applies the driver's configured torque threshold.
            self.command_publishers[group] = self.create_publisher(MotorControlArray, arm_cmd, 1)
            self.reference_clients[group] = self.create_client(GetMitReference, arm_cmd + '/mit_reference')
            self.command_publishers[side + '_gripper'] = self.create_publisher(MotorCommand, grip_cmd, 1)
            self.create_subscription(ArmMotorsState, arm_state,
                                     getattr(self, '_telearm_cb_' + group), 1)
            self.create_subscription(ActuatorState, grip_state,
                                     getattr(self, '_telearm_cb_' + side + '_gripper'), 1)
        self.telearm_available = True
        self._display_refresh_ms = max(1, self._get_param_int('display_refresh_ms', 33))
        self.display_refresh_timer = QTimer(self)
        self.display_refresh_timer.timeout.connect(self.update_display_merged)
        self.display_refresh_timer.start(self._display_refresh_ms)
        self.spin_timer = QTimer(self)
        self.spin_timer.timeout.connect(self._ros_spin_once)
        self.spin_timer.start(10)
        self.get_logger().info('tele GUI：{} 个电机，配置目录 {}'.format(len(self.motor_specs), self.config_dir))

    def _update_ui_rate_text(self):
        if not hasattr(self, 'status_rate'):
            return
        ui_hz = int(round(1000.0 / float(self._display_refresh_ms)))
        self.status_rate.setText("界面:{:>2d}Hz".format(ui_hz))

    def _telearm_cb_head_arm(self, msg):
        self.telearm_cache.store('head_arm', msg)

    def _telearm_cb_tail_arm(self, msg):
        self.telearm_cache.store('tail_arm', msg)

    def _telearm_cb_head_gripper(self, msg):
        self.telearm_cache.store('head_gripper', msg)

    def _telearm_cb_tail_gripper(self, msg):
        self.telearm_cache.store('tail_gripper', msg)

    def _motor_state(self, motor_id):
        spec = self.motor_specs[motor_id]
        is_gripper = spec['joint'] == 'gripper'
        cache_name = spec['group'].split('_')[0] + '_gripper' if is_gripper else spec['group']
        msg = self.telearm_cache.fresh(cache_name, self._feedback_timeout_sec)
        state = msg if is_gripper else getattr(msg, 'arm_' + spec['joint'], None)
        if state is None or state.motor_id != motor_id or state.can_id != spec['can_id']:
            return None
        return state

    def update_display_merged(self):
        """Refresh configured motors only; expired ROS feedback is not a live connection."""
        if not self.telearm_available or self.telearm_cache is None:
            return
        self.motor_states = {mid: self._motor_state(mid) for mid in self.motor_specs}
        valid = [m for m in self.motor_states.values() if m is not None]
        enabled = sum(m.is_connected and m.is_enabled for m in valid)
        connected = sum(m.is_connected for m in valid)
        errors = sum(m.error_code != 0 for m in valid)
        total = len(self.motor_specs)
        self.status_telearm_enabled.setText('使能:{}/{}'.format(enabled, total))
        self.status_telearm_connected.setText('连接:{}/{}'.format(connected, total))
        self.status_error.setText('错误:{}'.format(errors))
        for label, good in ((self.status_telearm_enabled, enabled == total),
                            (self.status_telearm_connected, connected == total),
                            (self.status_error, errors == 0)):
            label.setStyleSheet('color: {}; font-weight: bold;'.format('#0f766e' if good else '#b42332'))
        for motor_id, card in self.monitor_cards.items():
            card.update_data(self.motor_states[motor_id])
        state = self.motor_states.get(self._selected_motor_id())
        self.current_mode_display.setText(self.STATE_MODE_NAMES.get(state.work_mode, 'UNKNOWN') if state else '--')

        if self.studio_link:
            motor = self._selected_motor_id()
            try:
                self.step_feedback(motor)
                ready = True
            except ValueError:
                ready = False
            if self.studio_readiness != (motor, ready):
                self.studio_readiness = (motor, ready)
                self.studio_link.send({'feedback_motor': motor, 'ready': ready})
        self._refresh_position_sliders()

    def _selected_motor_id(self):
        return self.motor_selector.currentData()

    def on_motor_selected(self, _index=None):
        if not hasattr(self, 'param_position'):
            return
        self._stop_active_command()
        motor_id = self._selected_motor_id()
        spec = self.motor_specs[motor_id]
        low, high = spec.get('min_pos'), spec.get('max_pos')
        configured = low is not None and high is not None
        self.param_position.setRange(float(low) if configured else -12.5,
                                     float(high) if configured else 12.5)
        max_velocity, max_torque = PROTOCOL_LIMITS.get(spec['motor_type'], (30.0, 10.0))
        self.param_velocity.setRange(-max_velocity, max_velocity)
        self.param_velocity_limit.setMaximum(max_velocity)
        self.param_torque.setRange(-max_torque, max_torque)
        state = self._motor_state(motor_id)
        self.param_position.setValue(state.position if state else 0.0)
        mode = state.work_mode if state and state.work_mode in MODE_IDS else INITIAL_MODES.get(spec.get('initial_mode'), 2)
        self.mode_selector.setCurrentIndex(MODE_IDS.index(mode))
        self._update_command_fields()
        self.current_mode_display.setText(self.STATE_MODE_NAMES.get(state.work_mode, 'UNKNOWN') if state else '--')
        limits = '[{}, {}] rad'.format(low, high) if configured else '未配置'
        threshold = spec.get('torque_threshold')
        self.motor_info_label.setText(
            '{} · {} · CAN ID {} / master {} · 配置 {}\n{}\n位置范围：{}；力矩阈值：{}'.format(
                spec['motor_type'].replace('damiao_', 'DM'), spec['interface'],
                spec['can_id'], spec['master_id'], 'CAN FD' if spec['enable_fd'] else 'CAN',
                spec['hint'], limits, '{} Nm'.format(threshold) if threshold else '未配置'))
        self.motor_info_label.setToolTip('配置目录：' + self.config_dir)
        self._refresh_selection()

    def _on_command_mode_changed(self, _index=None):
        self._stop_active_command()
        if hasattr(self, 'param_torque_limit'):
            self._update_command_fields()

    def _update_command_fields(self):
        mode = MODE_IDS[self.mode_selector.currentIndex()]
        for label, widget in self.parameter_rows:
            if widget is self.param_velocity:
                label.setText('目标速度 (rad/s)' if mode == 4 else '速度 (rad/s)')
        self.param_velocity.setToolTip('MIT 目标速度用于 Kd 项。实测速度还受位置误差、Kp、前馈和负载影响。'
                                       if mode == 4 else '')
        for widget, modes in ((self.param_position, (3, 4, 5)),
                              (self.param_velocity, (2, 3, 4)),
                              (self.param_torque, (4,)), (self.param_kp, (4,)),
                              (self.param_kd, (4,)), (self.param_velocity_limit, (5,)),
                              (self.param_torque_limit, (5,))):
            widget.setEnabled(mode in modes)
        self._refresh_field_visibility()

    def _call_service_async(self, client, req, on_done, timeout_sec=5.0):
        """非阻塞服务调用，完成后回调 on_done(result_or_none)"""
        if self._service_pending:
            QMessageBox.warning(self, '操作进行中', '请等待当前服务操作结束。')
            return
        if client is None or not client.service_is_ready():
            on_done(None)
            return
        self._stop_active_command()
        future = client.call_async(req)
        self._service_pending = True
        deadline = time.monotonic() + timeout_sec

        def check_future():
            if future.done():
                check_timer.stop()
                check_timer.deleteLater()
                self._service_pending = False
                try:
                    on_done(future.result())
                except Exception as exc:
                    self.get_logger().error("服务响应异常: {}".format(exc))
                    on_done(None)
            elif time.monotonic() > deadline:
                check_timer.stop()
                check_timer.deleteLater()
                self._service_pending = False
                future.cancel()
                on_done(None)

        check_timer = QTimer(self)
        check_timer.timeout.connect(check_future)
        check_timer.start(50)

    def set_motor_mode_action(self):
        if not self.telearm_available or self.set_mode_srv is None:
            return
        motor_id = self._selected_motor_id()
        actual_mode = MODE_IDS[self.mode_selector.currentIndex()]
        mode_name = self.STATE_MODE_NAMES[actual_mode]

        try:
            req = SetMotorMode.Request()
            req.motor_id = motor_id
            req.mode = actual_mode

            def on_done(resp):
                if resp is None:
                    QMessageBox.critical(self, "错误", "服务调用超时")
                elif resp.success:
                    if self._selected_motor_id() == motor_id:
                        self.mode_selector.setCurrentIndex(MODE_IDS.index(actual_mode))
                    self.get_logger().info("切换模式成功: {} → {}".format(motor_id, mode_name))
                else:
                    QMessageBox.warning(self, "模式切换失败", resp.message)

            self._call_service_async(self.set_mode_srv, req, on_done)
        except Exception as e:
            QMessageBox.critical(self, "错误", "服务调用失败: {}".format(e))

    def open_mit_studio(self, checked=False, output_dir=None):
        if self.studio_link and self.studio_link.connection:
            self.studio_link.send({'show': True})
            return
        motor = self._selected_motor_id()
        if self.motor_specs[motor]['joint'] == 'gripper':
            QMessageBox.information(self, 'MIT 参数整定', '请选择前臂或后臂的 J1～J4。')
            return
        script = Path(__file__).absolute().with_name('tele_arm_mit_tuning_gui.py')
        args = [str(script), '--motor', motor, '--config-dir', self.config_dir]
        for group in ('head_arm', 'tail_arm'):
            if group in self.command_publishers:
                state = self.get_parameter('telearm_' + group + '_state').value
                args.extend(['--' + group + '_cmd', self.command_publishers[group].topic_name,
                             '--' + group + '_state', self.resolve_topic_name(state)])
        if output_dir:
            args.extend(['--output-dir', str(output_dir)])
        owner, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            args.extend(['--driver-fd', str(peer.fileno())])
            self.studio_process = subprocess.Popen([sys.executable, *args], pass_fds=(peer.fileno(),))
        except OSError as exc:
            owner.close()
            QMessageBox.warning(self, '启动失败', str(exc))
            return
        finally:
            peer.close()
        self.attach_studio(owner)

    def attach_studio(self, owner):
        from mit_step import StudioLink
        self.studio_link = StudioLink(owner, self)
        self.studio_link.message.connect(self.studio_request)
        self.studio_link.disconnected.connect(self.studio_disconnected)
        self.studio_readiness = None
        self.studio_link.send({'live_edits': True, 'driver_reference': True, 'position_ramp': True,
                               'limit_motion': True,
                               'active': self.step_active is not None,
                               'message': '已连接调试端'})

    def studio_disconnected(self):
        # The visible driver GUI still owns its last explicitly submitted HOLD.
        if self.step_ramp is not None:
            self.step_active.velocity = 0.
            self.param_position.setValue(self.step_active.position)
        self.step_ramp = None
        self.studio_link.deleteLater()
        self.studio_link = None
        if self.studio_background and not self._closing:
            QTimer.singleShot(0, self.close)
        if self.studio_process:
            self.studio_process.poll()

    def step_feedback(self, motor):
        state = self._motor_state(motor)
        if state is None or not state.is_connected or not state.is_enabled or state.error_code or state.work_mode != 4:
            raise ValueError('需要已使能、无故障的 MIT 电机反馈')
        if not all(math.isfinite(value) for value in (state.position, state.velocity, state.torque)):
            raise ValueError('电机反馈包含无效数值')
        stamp = state.header.stamp.sec * 1_000_000_000 + state.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if stamp <= 0 or not 0 <= age <= 50_000_000:
            raise ValueError('电机采样戳过期，请核对实时反馈')
        return state

    def step_owner_conflict(self, motor):
        group = self.motor_specs[motor]['group']
        pub = self.command_publishers[group]
        generic = self.ros_config.get('topics', {}).get('motor_command', '/telearm/motor_cmd')
        if self.count_publishers(pub.topic_name) != 1 or self.count_publishers(generic):
            return True
        legacy = self.step_legacy_topics.get(group)
        return bool(legacy and self.count_publishers(legacy))

    def query_step_center(self, request):
        """Re-read the displayed reference before assuming ownership, without blocking command output."""
        motor = request['motor']
        client = self.reference_clients[self.motor_specs[motor]['group']]
        if not client.service_is_ready():
            raise ValueError('驱动参考查询服务未就绪')
        future = client.call_async(GetMitReference.Request(motor_id=motor))
        link, revision = self.studio_link, self.control_revision
        start = time.monotonic()

        def finish():
            if self.studio_link is not link or self._closing:
                future.cancel()
                return
            elapsed = time.monotonic() - start
            if elapsed >= .1 or self.control_revision != revision:
                future.cancel()
                link.send({'active': False, 'error': '参考查询超时或控制状态已变，请重新启用'})
            elif not future.done():
                QTimer.singleShot(5, finish)
            elif future.exception():
                link.send({'active': False, 'error': '驱动参考查询失败'})
            else:
                reply = future.result()
                if reply.age_s >= 0 and elapsed + reply.age_s >= .1:
                    link.send({'active': False, 'error': '驱动参考已过期，请重新启用'})
                else:
                    self.studio_request(request, reply)
        QTimer.singleShot(0, finish)

    def studio_request(self, request, reply=None):
        from mit_step import PositionRamp, reference_key, step_command
        motor = request.get('motor')
        try:
            if motor != self._selected_motor_id() or self.motor_specs[motor]['joint'] == 'gripper':
                raise ValueError('请在驱动窗口和整定窗口选同一个臂电机')
            action = request['action']
            if action == 'disable':
                if self.step_active is None or self._active_command is not self.step_active:
                    raise ValueError('当前没有本窗口接管的命令')
                self._stop_active_command()
                self.studio_link.send({'message': '已请求该轴失能', 'active': False})
                return
            if self._service_pending or self.step_owner_conflict(motor):
                raise ValueError('命令源未独占或驱动服务正在操作')
            if MODE_IDS[self.mode_selector.currentIndex()] != 4:
                raise ValueError('驱动窗口需选择 MIT 命令模式')
            state = self.step_feedback(motor)
            current = self._active_command
            if current and (current.motor_id != motor or current.control_mode != 4):
                raise ValueError('当前命令与所选轴的 MIT 模式不符')
            if self.step_ramp is not None:
                if action != 'hold':
                    raise ValueError('请等待缓移完成，或停止移动后再调整')
                self.step_ramp = None
                current.velocity = 0.
                self.report_studio_target(current.position, '已保持当前目标')
                return
            if current and current.velocity != 0.:
                raise ValueError('请先保持当前轴，再开始整定')
            if action == 'hold':
                if current is None or current is not self.step_active:
                    raise ValueError('本窗口没有正在发送的 MIT 参考')
                self.report_studio_target(current.position, '保持当前位置指令')
                return
            if action == 'update':
                if self.step_active is None or self.step_center is None or current is not self.step_active:
                    raise ValueError('原保持命令已经结束，请重新启用在线调参')
                action = 'apply'
            if current is not self.step_active:
                self.step_center = None
            previous = current.position if current else None
            if action == 'apply' and self.step_center is None:
                if reply is None:
                    self.query_step_center(request)
                    return
                key = reference_key(reply, motor)
                if not key or key != request.get('reference'):
                    raise ValueError('驱动参考已变化或不可用，请核对当前参考后重新启用')
                if key[0] == 'empty':
                    if current:
                        raise ValueError('驱动尚未发出当前调试命令')
                else:
                    if key[2] != 0. or (key[0] == 'stream' and current != reply.command):
                        raise ValueError('需先将静止参考交给驱动保持，或使用本窗口的静止命令')
                    previous = key[1]
            gains = tuple(float(request[k]) for k in ('kp', 'kd', 'ff'))
            if action == 'return' and current is not None:
                gains = current.kp, current.kd, current.torque
            direct_step = action == 'step' and request.get('direct_step') is True
            smooth = action in ('step', 'limit', 'return') and not direct_step
            center, target = step_command(action, self.step_center, previous,
                                          state.position, state.velocity, float(request['delta']), gains,
                                          self.motor_specs[motor])
            ramp = None
            if smooth and previous != target:
                if previous is None or current is not self.step_active:
                    raise ValueError('请先启用在线调参')
                ramp = PositionRamp(previous, target, ramp_limits(self.motor_specs[motor]), time.monotonic())
            position = ramp.start if ramp else target
            cmd = MotorCommand(motor_id=motor, control_mode=4, position=position, velocity=0.,
                               kp=gains[0], kd=gains[1], torque=gains[2])
            self._start_motor_command(cmd)
            if self._active_command is not cmd:
                raise ValueError('驱动未接收本次操作')
            self.step_active, self.step_center = cmd, center
            self.step_ramp = ramp
            for field, value in ((self.param_position,position), (self.param_velocity,0.),
                                 (self.param_kp,cmd.kp), (self.param_kd,cmd.kd), (self.param_torque,cmd.torque)):
                field.setValue(value)
            label = (f'预计 {ramp.duration:.2f} s · 峰值参考 {ramp.peak_velocity:.2f} rad/s · 目标'
                     if ramp else '目标')
            self.report_studio_target(target, label)
        except (ValueError, KeyError, TypeError) as exc:
            self.studio_link.send({'error': str(exc), 'active': self.step_active is not None,
                                   'moving': self.step_ramp is not None})

    def report_studio_target(self, target, label):
        self.param_position.setValue(self.step_active.position)
        if self.studio_link:
            self.studio_link.send({'active': True, 'moving': self.step_ramp is not None,
                                   'message': f'{label} {target:.5f} rad · 中心 {self.step_center:.5f} rad'})

    def paste_mit_gains(self):
        from mit_trial_data import parse_proposal
        motor = self._selected_motor_id()
        if MODE_IDS[self.mode_selector.currentIndex()] != 4 or self.motor_specs[motor]['joint'] == 'gripper':
            QMessageBox.warning(self, '无法填入', '请选择待整定的臂电机及 MIT 命令模式。')
            return
        fields = (self.param_kp, self.param_kd, self.param_torque)
        try:
            gains = parse_proposal(QApplication.clipboard().text(), motor, self.motor_specs[motor])
            if any(not w.minimum() <= v <= w.maximum() for w, v in zip(fields, gains)):
                raise ValueError('参数超出调试窗口限值')
        except (ValueError, KeyError, TypeError) as exc:
            QMessageBox.warning(self, '无法填入', str(exc))
            return
        for field, value in zip(fields, gains):
            field.setValue(value)
        self.command_status.setText('已填入本档 Kp、Kd 和前馈。核对位置与速度后，可手动提交。')

    def send_motor_command(self):
        if not self.telearm_available or not self.command_publishers:
            return
        motor_id = self._selected_motor_id()
        actual_mode = MODE_IDS[self.mode_selector.currentIndex()]

        cmd = MotorCommand()
        cmd.motor_id = motor_id
        cmd.control_mode = actual_mode
        cmd.position = self.param_position.value()
        cmd.velocity = self.param_velocity.value()
        cmd.torque = self.param_torque.value()
        cmd.kp = self.param_kp.value()
        cmd.kd = self.param_kd.value()
        cmd.velocity_limit = self.param_velocity_limit.value()
        cmd.torque_limit = self.param_torque_limit.value()

        self._start_motor_command(cmd)
        if self._active_command is cmd and self.studio_link:
            self.studio_link.send({'active': False, 'message': '调试窗口已手动更新命令，需要重新建立阶跃中心'})

    def _publish_motor_command(self, cmd):
        spec = self.motor_specs[cmd.motor_id]
        if spec['joint'] == 'gripper':
            self.command_publishers[spec['group'].split('_')[0] + '_gripper'].publish(cmd)
        else:
            message = MotorControlArray()
            message.commands = [cmd]
            self.command_publishers[spec['group']].publish(message)

    def _command_problem(self, cmd):
        if self._service_pending:
            return '服务操作尚未结束。'
        state = self._motor_state(cmd.motor_id)
        if state is None or not state.is_connected:
            return '没有当前电机的有效反馈，请检查驱动连接。'
        if state.error_code:
            return '电机反馈错误：{}'.format(state.error_msg or state.error_code)
        if not state.is_enabled:
            return '当前电机未使能，请先使能。'
        if state.work_mode != cmd.control_mode:
            return '请先将电机切换到 {} 模式。'.format(self.STATE_MODE_NAMES[cmd.control_mode])
        return None

    def _start_motor_command(self, cmd):
        problem = self._command_problem(cmd)
        if problem:
            QMessageBox.warning(self, '无法发送', problem)
            return
        if self.step_active is not None:
            self.step_active = self.step_center = self.step_ramp = None
        # Freeze the submitted values; editing widgets must not alter live commands.
        self._active_command = cmd
        self.control_revision += 1
        self._publish_motor_command(cmd)
        self.command_timer.start()
        self.command_status.setText('持续发送：{} · {} · {} Hz'.format(
            self.motor_specs[cmd.motor_id]['label'], self.STATE_MODE_NAMES[cmd.control_mode],
            round(1000 / self.command_timer.interval())))

    def _repeat_motor_command(self):
        cmd = self._active_command
        if cmd is None:
            return
        if self.step_active is cmd:
            if self.step_owner_conflict(cmd.motor_id):
                self.command_timer.stop()
                self._active_command = self.step_active = self.step_center = self.step_ramp = None
                self.command_status.setText('发现其他命令源，已停止阶跃命令输出')
                if self.studio_link:
                    self.studio_link.send({'active': False, 'error': '发现其他命令源，已停止阶跃输出'})
                return
            try:
                self.step_feedback(cmd.motor_id)
            except ValueError as exc:
                self._stop_active_command()
                self.command_status.setText(str(exc))
                return
        problem = self._command_problem(cmd)
        if problem:
            self._stop_active_command()
            self.command_status.setText('已停止发送：' + problem)
            return
        ramp = self.step_ramp
        if ramp is not None:
            cmd.position, cmd.velocity, complete = ramp.advance(
                time.monotonic(), self.command_timer.interval() / 1000)
            if complete:
                self.step_ramp = None
                self.report_studio_target(cmd.position, '目标')
        self._publish_motor_command(cmd)

    def _stop_active_command(self):
        self.control_revision += 1
        if self.step_active is not None and self.studio_link:
            self.studio_link.send({'active': False, 'message': '该轴阶跃输出已结束，请检查电机状态'})
        self.step_active = self.step_center = self.step_ramp = None
        self.command_timer.stop()
        cmd, self._active_command = self._active_command, None
        if cmd is not None:
            stop = MotorCommand()
            stop.motor_id = cmd.motor_id
            stop.control_mode = 0
            self._publish_motor_command(stop)
            self.command_status.setText('已发送停止/失能：' + self.motor_specs[cmd.motor_id]['label'])

    def stop_current_motor(self):
        motor_id = self._selected_motor_id()
        active_id = self._active_command.motor_id if self._active_command else None
        self._stop_active_command()
        if active_id != motor_id:
            stop = MotorCommand()
            stop.motor_id = motor_id
            stop.control_mode = 0
            self._publish_motor_command(stop)
        self.command_status.setText('已发送停止/失能：' + self.motor_specs[motor_id]['label'])

    def enable_current_motor(self, enable):
        if not self.telearm_available or self.enable_srv is None:
            return
        motor_id = self._selected_motor_id()
        try:
            req = EnableMotor.Request()
            req.motor_id = motor_id
            req.enable = enable

            def on_done(resp):
                if resp is None:
                    QMessageBox.warning(self, "服务不可用", "使能服务未连接或调用超时")
                elif not resp.success:
                    QMessageBox.warning(self, "使能失败", resp.message)
                else:
                    self.get_logger().info(resp.message)

            self._call_service_async(self.enable_srv, req, on_done)
        except Exception as e:
            self.get_logger().error("服务调用失败: {}".format(e))

    def quick_set_mode(self, mode):
        if not self.telearm_available or self.set_mode_srv is None:
            return
        motor_id = self._selected_motor_id()
        mode_names = {0: "IDLE", 2: "VELOCITY", 3: "POSITION", 4: "MIT", 5: "FORCE_POS"}
        try:
            req = SetMotorMode.Request()
            req.motor_id = motor_id
            req.mode = mode

            def on_done(resp):
                if resp is None:
                    QMessageBox.warning(self, "服务不可用", "模式服务未连接或调用超时")
                elif resp.success:
                    if self._selected_motor_id() == motor_id:
                        self.mode_selector.setCurrentIndex(MODE_IDS.index(mode))
                    self.get_logger().info("快捷切换模式: {} → {}".format(motor_id, mode_names.get(mode, "模式{}".format(mode))))
                else:
                    QMessageBox.warning(self, "模式切换失败", resp.message)

            self._call_service_async(self.set_mode_srv, req, on_done)
        except Exception as e:
            self.get_logger().error("服务调用失败: {}".format(e))

    def set_zero_current_motor(self):
        if not self.telearm_available or self.set_zero_srv is None:
            return
        motor_id = self._selected_motor_id()
        self._stop_active_command()
        reply = QMessageBox.question(self, '确认设置零点',
                                     '确定要将电机 {} 的当前位置设为零点吗？\n此操作会改变电机的零点位置！'.format(motor_id),
                                     QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply == QMessageBox.Yes:
            try:
                req = SetMotorZero.Request()
                req.motor_id = motor_id

                def on_done(resp):
                    if resp is None:
                        QMessageBox.critical(self, "错误", "服务调用超时")
                    elif resp.success:
                        QMessageBox.information(self, "成功", "电机 {} 零点设置成功！\n{}".format(motor_id, resp.message))
                    else:
                        QMessageBox.warning(self, "失败", "设置零点失败：{}".format(resp.message))

                self._call_service_async(self.set_zero_srv, req, on_done)
            except Exception as e:
                QMessageBox.critical(self, "错误", "服务调用失败: {}".format(e))

    def quick_position(self, position):
        if not self.telearm_available or not self.command_publishers:
            return
        motor_id = self._selected_motor_id()
        if not self.param_position.minimum() <= position <= self.param_position.maximum():
            QMessageBox.warning(self, '超出范围', '目标位置超出该电机配置的位置范围。')
            return
        state = self._motor_state(motor_id)
        if state is None or state.work_mode not in (3, 5):
            QMessageBox.warning(self, '模式不匹配', '快捷位置需要先切换到 POSITION 或 FORCE_POS 模式。')
            return
        self.mode_selector.setCurrentIndex(MODE_IDS.index(state.work_mode))
        self.param_position.setValue(position)
        self.send_motor_command()

    def quick_position_offset(self, offset):
        state = self._motor_state(self._selected_motor_id())
        if state is None or not state.is_connected:
            QMessageBox.warning(self, '无反馈', '无法读取当前电机位置。')
            return
        self.quick_position(state.position + offset)

    def enable_all_telearm_motors(self):
        if not self.telearm_available or self.enable_srv is None:
            return
        try:
            req = EnableMotor.Request()
            req.motor_id = ""
            req.enable = True

            def on_done(resp):
                if resp is None:
                    QMessageBox.warning(self, "服务不可用", "使能服务未连接或调用超时")
                elif resp.success:
                    self.get_logger().info("全部电机使能成功")
                else:
                    QMessageBox.warning(self, "使能失败", resp.message)

            self._call_service_async(self.enable_srv, req, on_done)
        except Exception as e:
            self.get_logger().error("服务调用失败: {}".format(e))

    def disable_all_telearm_motors(self):
        if not self.telearm_available or self.enable_srv is None:
            return
        self._stop_active_command()
        reply = QMessageBox.question(self, '确认', '确定要失能所有已配置电机吗？',
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply == QMessageBox.Yes:
            try:
                req = EnableMotor.Request()
                req.motor_id = ""
                req.enable = False

                def on_done(resp):
                    if resp is None:
                        QMessageBox.warning(self, "服务不可用", "使能服务未连接或调用超时")
                    elif resp.success:
                        self.get_logger().info("全部电机失能成功")
                    else:
                        QMessageBox.warning(self, "失能失败", resp.message)

                self._call_service_async(self.enable_srv, req, on_done)
            except Exception as e:
                self.get_logger().error("服务调用失败: {}".format(e))

    def set_zero_all_motors(self):
        if not self.telearm_available or self.set_zero_srv is None:
            return
        self._stop_active_command()
        reply = QMessageBox.question(self, '⚠️ 危险操作确认',
                                    '确定要设置所有已配置电机的零点吗？\n\n此操作会将所有电机的当前位置设为零点！\n请确保所有电机都在安全的零点位置！',
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if reply == QMessageBox.Yes:
            try:
                req = SetMotorZero.Request()
                req.motor_id = ""

                def on_done(resp):
                    if resp is None:
                        QMessageBox.critical(self, "错误", "服务调用超时")
                    elif resp.success:
                        QMessageBox.information(self, "成功", "所有已配置电机零点设置成功！\n{}".format(resp.message))
                    else:
                        QMessageBox.warning(self, "失败", "设置零点失败：{}".format(resp.message))

                self._call_service_async(self.set_zero_srv, req, on_done)
            except Exception as e:
                QMessageBox.critical(self, "错误", "服务调用失败: {}".format(e))

    def _ros_spin_once(self):
        if not rclpy.ok():
            self.close()
            return
        deadline = time.monotonic() + 0.003
        for _ in range(32):
            try:
                rclpy.spin_once(self, timeout_sec=0)
            except RuntimeError:
                if rclpy.ok():
                    raise
                self.close()
                return
            # spin_once returns None even when it executed a callback.
            if time.monotonic() >= deadline:
                break

    def closeEvent(self, event):
        if self._closing:
            event.accept()
            return
        self._closing = True
        if rclpy.ok():
            self._stop_active_command()
        else:
            self.command_timer.stop()
        if self.spin_timer is not None:
            self.spin_timer.stop()
        if self.display_refresh_timer is not None:
            self.display_refresh_timer.stop()
        if self.studio_link:
            self.studio_link.close()
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        event.accept()
        if self.studio_background:
            QApplication.instance().quit()

def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    palette = QPalette()
    palette.setColor(QPalette.Window, QColor(245, 247, 250))
    palette.setColor(QPalette.WindowText, QColor(31, 41, 51))
    palette.setColor(QPalette.Base, QColor(255, 255, 255))
    palette.setColor(QPalette.AlternateBase, QColor(248, 249, 251))
    palette.setColor(QPalette.Text, QColor(31, 41, 51))
    palette.setColor(QPalette.Button, QColor(230, 234, 240))
    palette.setColor(QPalette.ButtonText, QColor(31, 41, 51))
    palette.setColor(QPalette.Highlight, QColor(74, 144, 226))
    app.setPalette(palette)

    gui = H1ControlGUI()
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--studio-host-fd', type=int)
    parser.add_argument('--studio-motor')
    parser.add_argument('--studio-background', action='store_true')
    options, _ = parser.parse_known_args()
    if options.studio_host_fd is not None:
        gui._select_monitor_motor(options.studio_motor)
        gui.studio_background = options.studio_background
        if gui.studio_background:
            # This changes the local selector only; the normal command checks still require MIT feedback.
            gui.mode_selector.setCurrentIndex(MODE_IDS.index(4))
        gui.attach_studio(socket.socket(fileno=options.studio_host_fd))
    if not gui.studio_background:
        gui.show()

    sys.exit(app.exec_())


if __name__ == '__main__':
    # 远程双臂驱动使用 ROS_DOMAIN_ID=0 + Fast DDS；显式对齐跨主机服务通信配置。
    os.environ.setdefault('ROS_DOMAIN_ID', '0')
    os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '0')
    rclpy.init()
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
