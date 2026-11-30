#!/usr/bin/env python3
"""Compare motor-shaft MIT trials. The driver GUI owns MIT output through a private local link."""
import argparse
from collections import deque
from itertools import islice, takewhile
import math
import socket
import subprocess
import tempfile
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from PyQt5 import QtCore, QtWidgets as W
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg, NavigationToolbar2QT
from matplotlib.figure import Figure
from tele_arm_msgs.msg import ArmMotorsState, MotorControlArray
from tele_arm_msgs.srv import GetMitReference

from mit_step import (DEFAULT_STEP_RAD, MAX_STEP_RAD, StudioLink, move_duration,
                      ramp_limits, read_motor_baseline, reference_key)
from mit_trial_data import (Sample, decode, load_csv, measure, read_bag, save_csv, unpack,
                            step_edges, step_response)
from tele_arm_control_gui import default_config_dir, load_gui_config


class LiveMonitor(QtCore.QThread):
    problem = QtCore.pyqtSignal(str)

    def __init__(self, motor, topics, parent):
        super().__init__(parent)
        self.motor, self.topics = motor, topics
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.rows = deque(maxlen=180_000)
        self.latest = {}
        self.reference = None

    def driver_reference(self):
        with self.lock:
            entry = self.reference
        return entry[1] if entry and time.monotonic() - entry[0] < .30 else None

    def recent(self, seconds, limit=None):
        cutoff = time.monotonic_ns() - int(seconds * 1e9)
        with self.lock:
            stream = takewhile(lambda row: row[0] >= cutoff, reversed(self.rows))
            return [sample for _, sample in islice(stream, limit)][::-1]

    def current(self, kind):
        with self.lock:
            entry = self.latest.get(kind)
        if entry:
            received, s = entry
            transport_age = s.receipt_ns - s.stamp_ns
            age = time.monotonic_ns() - received + transport_age
            if transport_age >= 0 and age <= (50_000_000 if kind == 'fb' else 100_000_000):
                return s
        return None

    def healthy(self):
        s = self.current('fb')
        return bool(s and s.clock == 'header' and s.mode == 4 and s.enabled and s.connected
                    and not s.fault and all(math.isfinite(v) for v in (s.q, s.v, s.torque)))

    def run(self):
        node = None
        executor = None
        try:
            node = rclpy.create_node('mit_tuning_feedback', start_parameter_services=False)
            executor = SingleThreadedExecutor(context=node.context)
            executor.add_node(node)
            def receive(msg, kind):
                s = decode(msg, kind, self.motor, node.get_clock().now().nanoseconds)
                if s is None:
                    return
                now = time.monotonic_ns()
                with self.lock:
                    self.latest[kind] = (now, s)
                    self.rows.append((now, s))
                    while self.rows and now - self.rows[0][0] > 120_000_000_000:
                        self.rows.popleft()
            node.create_subscription(MotorControlArray, self.topics[0],
                                     lambda msg: receive(msg, 'cmd'), qos_profile_sensor_data)
            node.create_subscription(ArmMotorsState, self.topics[1],
                                     lambda msg: receive(msg, 'fb'), qos_profile_sensor_data)
            client = node.create_client(GetMitReference, self.topics[0] + '/mit_reference')
            future = None
            requested = -1.
            while not self.stop.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=.025)
                now = time.monotonic()
                if future and future.done():
                    reply = future.result() if not future.exception() else None
                    key = reference_key(reply, self.motor) if now - requested < .1 else None
                    with self.lock:
                        self.reference = (requested, key)
                    future = None
                if now - requested >= .1 and client.service_is_ready():
                    if future:
                        future.cancel()
                    requested = now
                    future = client.call_async(GetMitReference.Request(motor_id=self.motor))
        except Exception as exc:
            if not self.stop.is_set():
                self.problem.emit(str(exc))
        finally:
            if executor:
                executor.shutdown()
            if node:
                node.destroy_node()


class FileReader(QtCore.QThread):
    data_ready = QtCore.pyqtSignal(object, str)
    problem = QtCore.pyqtSignal(str)

    def __init__(self, motor, topics, path, parent):
        super().__init__(parent)
        self.motor, self.topics, self.path = motor, topics, path

    def run(self):
        try:
            rows = (read_bag(self.path, self.motor, self.topics) if self.path.is_dir()
                    else load_csv(self.path, self.motor))
            if not rows:
                raise ValueError('记录中没有所选电机的数据')
            self.data_ready.emit(rows, str(self.path))
        except Exception as exc:
            self.problem.emit(str(exc))


def spin(low, high, value, digits, suffix=''):
    box = W.QDoubleSpinBox()
    box.setDecimals(digits)
    box.setRange(low, high)
    box.setValue(value)
    box.setSuffix(suffix)
    box.setKeyboardTracking(False)
    return box


def edge_name(edge):
    direction = '正向' if edge.after.q > edge.before.q else '反向'
    return f'{direction}  {edge.before.q:.5f} → {edge.after.q:.5f} rad'


def response_text(edge, fb, band):
    data = step_response(edge, fb, band)
    if not data:
        return edge_name(edge) + '  ·  缺少连续健康反馈'
    def field(key, label, unit, digits):
        value = data.get(key)
        return f'{label} {value:.{digits}f}{unit}' if value is not None else label + ' —'
    settle = ('起点已在带内' if data.get('already_inside') else
              field('settle_ms', '入带', ' ms', 1))
    return '   '.join((edge_name(edge), field('rise_ms', '上升', ' ms', 1), settle,
                       field('overshoot', '超调', ' rad', 5), field('end_error', '末差', ' rad', 5),
                       field('peak_torque', '峰值', ' N·m', 2)))


class Studio(W.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle('TELE · MIT 参数整定')
        self.resize(1180, 820)
        self.specs, ros, _ = load_gui_config(args.config_dir)
        self.topics = {}
        for group in ('head_arm', 'tail_arm'):
            self.topics[group] = tuple(
                getattr(args, group+'_'+k) or ros.get('topics', {}).get(group+'_'+k, f'/telearm/{group}/motor_{k}')
                for k in ('cmd', 'state'))
        self.output_dir = Path(args.output_dir).expanduser()
        self.slots = {}
        self.tolerance_by_motor = {}
        self.job = self.monitor = None
        self.online = self.dirty = self.edited = False
        self.link = self.owner_process = None
        self.standalone = getattr(args, 'driver_fd', None) is None
        self.config_dir = args.config_dir
        self.host_feedback = self.owner_ready = self.active = self.pending = self.live_feedback = False
        self.moving = False
        main = W.QWidget()
        self.setCentralWidget(main)
        layout = W.QVBoxLayout(main)
        bar = W.QHBoxLayout()
        layout.addLayout(bar)
        self.motor = W.QComboBox()
        self.motor.addItems([k for k,v in self.specs.items() if v['joint'] != 'gripper'])
        if args.motor:
            index = self.motor.findText(args.motor)
            if index < 0:
                raise ValueError('当前配置未启用该电机 ' + args.motor)
            self.motor.setCurrentIndex(index)
        self.slot = W.QComboBox()
        self.slot.addItems(['A', 'B'])
        self.duration = spin(1, 120, 12, 0, ' s')
        self.view = W.QComboBox()
        self.view.addItems(['实时反馈', 'A/B 对照'])
        for caption, widget in [('电机', self.motor), ('视图', self.view)]:
            bar.addWidget(W.QLabel(caption))
            bar.addWidget(widget)
        def button(line, title, callback):
            b = W.QPushButton(title)
            b.clicked.connect(callback)
            line.addWidget(b)
            return b
        bar.addStretch()
        self.more = W.QToolButton()
        self.more.setText('更多')
        self.more.setCheckable(True)
        bar.addWidget(self.more)
        gains = W.QHBoxLayout()
        layout.addLayout(gains)
        self.kp = spin(0, 500, 0, 3)
        self.kd = spin(0, 5, 0, 6)
        self.ff = spin(-40, 40, 0, 4, ' Nm')
        self.kp.setSingleStep(.5)
        self.kd.setSingleStep(.01)
        self.ff.setSingleStep(.01)
        for caption, w in [('Kp', self.kp), ('Kd', self.kd), ('前馈', self.ff)]:
            gains.addWidget(W.QLabel(caption))
            gains.addWidget(w)
        gains.addStretch()
        step = W.QHBoxLayout()
        layout.addLayout(step)
        self.apply = button(step, '开始整定', self.start_tuning)
        self.delta_label = W.QLabel('阶跃位移')
        step.addWidget(self.delta_label)
        self.delta = spin(.001, MAX_STEP_RAD, DEFAULT_STEP_RAD, 3, ' rad')
        self.delta.setSingleStep(.001)
        self.delta.setToolTip('相对中心的电机输出轴位移')
        step.addWidget(self.delta)
        self.speed_limit = W.QLabel()
        self.speed_limit.setToolTip('所选轴的电机侧参考速度上限。短行程的峰值还受加速度和加加速度约束。')
        step.addWidget(self.speed_limit)
        self.plus = button(step, '正向到上限', lambda: self.move_in_direction(1))
        self.minus = button(step, '反向到下限', lambda: self.move_in_direction(-1))
        self.center = button(step, '回中心', lambda: self.command('hold' if self.moving else 'return'))
        self.disable = button(step, '该轴失能', lambda: self.command('disable'))
        step.addStretch()
        self.step_status = W.QLabel()
        self.step_status.setWordWrap(True)
        self.step_status.hide()
        layout.addWidget(self.step_status)
        self.feedback_status = W.QLabel('等待所选电机反馈')
        self.feedback_status.setWordWrap(True)
        layout.addWidget(self.feedback_status)

        self.record_tools = W.QWidget()
        records = W.QHBoxLayout(self.record_tools)
        records.setContentsMargins(0, 0, 0, 0)
        for caption, widget in [('对照记录', self.slot), ('最近', self.duration)]:
            records.addWidget(W.QLabel(caption))
            records.addWidget(widget)
        self.save_recent = button(records, '保存最近片段', self.snapshot)
        self.open_bag = button(records, '打开 rosbag', self.pick_bag)
        self.open_csv = button(records, '打开 CSV', self.pick_csv)
        self.save = button(records, '导出 CSV', self.export)
        self.copy = button(records, '复制参数', self.propose)
        records.addStretch()
        layout.addWidget(self.record_tools)

        self.tuning_options = W.QWidget()
        options = W.QHBoxLayout(self.tuning_options)
        options.setContentsMargins(0, 0, 0, 0)
        self.direct_step = W.QCheckBox('直接阶跃')
        self.direct_step.setToolTip('正向和反向将立即改变位置目标。回中心仍使用缓移。')
        options.addWidget(self.direct_step)
        options.addWidget(W.QLabel('分析到位带 ±'))
        self.band = spin(.00001, 2., .014, 5, ' rad')
        self.band.setSingleStep(.001)
        self.band.setToolTip('仅用于曲线统计，单位为电机输出轴 rad。修改后重新计算指标。')
        options.addWidget(self.band)
        self.take = button(options, '读入命令参数', self.use_observed)
        options.addStretch()
        layout.addWidget(self.tuning_options)
        self.response = W.QLabel()
        self.response.setWordWrap(True)
        self.response.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.response)
        self.figure = Figure(figsize=(8, 5), constrained_layout=True)
        self.axes = self.figure.subplots(3, 1, sharex=True)
        self.artists = {}
        for ax, label in zip(self.axes, ('Position [rad]', 'Velocity [rad/s]', 'Torque [Nm]')):
            ax.set_ylabel(label)
            ax.grid(alpha=.2)
        self.axes[-1].set_xlabel('Relative time [s]')
        self.canvas = FigureCanvasQTAgg(self.figure)
        layout.addWidget(self.canvas, 1)
        layout.addWidget(NavigationToolbar2QT(self.canvas, self))
        window = W.QHBoxLayout()
        self.analysis_tools = W.QWidget()
        self.analysis_tools.setLayout(window)
        layout.addWidget(self.analysis_tools)
        self.begin = spin(0, 86400, 0, 3, ' s')
        self.end = spin(0, 86400, 0, 3, ' s')
        self.edge_choice = W.QComboBox()
        window.addWidget(self.edge_choice)
        self.edge_choice.currentIndexChanged.connect(self.select_edge)
        window.addWidget(W.QLabel('本档分析区间'))
        window.addWidget(self.begin)
        window.addWidget(W.QLabel('至'))
        window.addWidget(self.end)
        self.crop = button(window, '应用区间', self.apply_window)
        window.addStretch()
        self.table = W.QTableWidget(2, 8)
        self.table.setHorizontalHeaderLabels(['有效配对/反馈', '位置 RMS [rad]', '末段静差 [rad]', '超调 [rad]',
                                             '峰值速度 [rad/s]', '峰值力矩 [Nm]', '末段力矩 [Nm]', '参数组数'])
        self.table.setToolTip('末段静差为带固定 MIT 参考的最后 200 ms。超调仅统计单向且有完整配对的区间。')
        self.table.setVerticalHeaderLabels(['A','B'])
        self.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.setMaximumHeight(94)
        layout.addWidget(self.table)
        self.motor.currentTextChanged.connect(self.change_motor)
        self.slot.currentTextChanged.connect(self.refresh)
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self.preview)
        self.start_timer = QtCore.QTimer(self)
        self.start_timer.setSingleShot(True)
        self.start_timer.setInterval(4000)
        self.start_timer.timeout.connect(self.start_timed_out)
        self.edit_timer = QtCore.QTimer(self)
        self.edit_timer.setSingleShot(True)
        self.edit_timer.setInterval(120)
        self.edit_timer.timeout.connect(self.flush_edits)
        for field in (self.kp, self.kd, self.ff):
            field.valueChanged.connect(self.edit_gain)
        self.view.currentIndexChanged.connect(self.change_view)
        self.more.toggled.connect(self.controls)
        self.direct_step.toggled.connect(self.controls)
        self.band.valueChanged.connect(self.change_band)
        self.change_motor()
        if getattr(args, 'driver_fd', None) is not None:
            self.attach(socket.socket(fileno=args.driver_fd))
        self.timer.start()

    def attach(self, connection):
        self.link = StudioLink(connection, self)
        self.link.message.connect(self.owner_reply)
        self.link.disconnected.connect(self.owner_lost)
        self.controls()

    def launch_owner(self):
        if self.link:
            return
        here, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        args = [sys.executable, str(Path(__file__).absolute().with_name('tele_arm_control_gui.py')),
                '--studio-host-fd', str(peer.fileno()), '--studio-motor', self.motor.currentText(),
                '--studio-background',
                '--ros-args', '-p', 'config_dir:=' + str(self.config_dir)]
        for group, (cmd, state) in self.topics.items():
            args.extend(['-p', f'telearm_{group}_cmd:={cmd}', '-p', f'telearm_{group}_state:={state}'])
        try:
            self.owner_process = subprocess.Popen(args, pass_fds=(peer.fileno(),))
        except OSError as exc:
            here.close()
            self.show_error(str(exc))
            return
        finally:
            peer.close()
        self.attach(here)
        self.step_status.setText('正在启动整定控制…')
        self.controls()

    def start_tuning(self):
        if self.link:
            self.command('apply')
            return
        self.start_timer.start()
        self.launch_owner()
        if not self.link:
            self.start_timer.stop()
            self.controls()

    def start_timed_out(self):
        if self.link:
            self.link.close()
        self.step_status.setText('整定控制未就绪，请核对驱动反馈后重试')
        self.controls()

    def owner_reply(self, reply):
        if reply.get('show'):
            self.showNormal()
            self.raise_()
            self.activateWindow()
            return
        if 'feedback_motor' in reply:
            self.host_feedback = reply['feedback_motor'] == self.motor.currentText() and reply['ready']
            if not self.host_feedback:
                self.suspend_edits()
            self.controls()
            return
        if not self.owner_ready:
            if not all(reply.get(feature) for feature in ('live_edits', 'driver_reference', 'position_ramp',
                                                          'limit_motion')):
                self.step_status.setText('此驱动调试窗口是旧版本，请在结束保持后重新打开调试窗口')
                return
            self.owner_ready = True
        previous_action = self.pending
        self.pending = False
        self.active = reply.get('active', False)
        self.moving = self.active and reply.get('moving', False)
        if not self.active or reply.get('error'):
            self.suspend_edits()
        elif previous_action == 'apply' and self.can_tune():
            self.online = True
            self.statusBar().showMessage('分别点「正向到上限」和「反向到下限」。每段到位并停稳后，再反向或改参。')
        if self.dirty and not self.edit_timer.isActive():
            self.edit_timer.start()
        self.step_status.setText(reply.get('error') or reply.get('message', ''))
        self.controls()

    def owner_lost(self):
        self.start_timer.stop()
        self.link.deleteLater()
        self.link = None
        self.host_feedback = self.owner_ready = self.pending = self.active = False
        self.moving = False
        self.suspend_edits()
        if self.owner_process:
            self.owner_process.poll()
        self.step_status.setText('驱动调试端已断开，请核对电机状态')
        self.controls()

    def live_view(self):
        return self.view.currentIndex() == 0

    def can_tune(self):
        return bool(self.owner_ready and self.host_feedback and self.live_view() and self.monitor and self.monitor.healthy())

    def suspend_edits(self):
        self.online = self.dirty = False
        self.edit_timer.stop()

    def edit_gain(self):
        self.edited = True
        if self.online and self.active:
            if self.can_tune():
                self.dirty = True
                self.edit_timer.start()
            else:
                self.suspend_edits()
        self.controls()

    def flush_edits(self):
        if not self.can_tune():
            self.suspend_edits()
        elif self.dirty and self.online and self.active and not self.pending:
            self.command('update')

    def command(self, action, direction=0):
        if not self.owner_ready or self.pending or not self.link:
            return
        if action not in ('disable', 'hold') and not self.can_tune():
            self.suspend_edits()
            self.controls()
            return
        if action == 'update' and not (self.active and self.online and self.dirty):
            return
        self.edit_timer.stop()
        self.dirty = False
        self.pending = action
        self.controls()
        delta = direction if action == 'limit' else self.delta.value() * direction
        self.link.send(dict(action=action, motor=self.motor.currentText(), delta=delta,
                            kp=self.kp.value(), kd=self.kd.value(), ff=self.ff.value(),
                            direct_step=self.direct_step.isChecked(),
                            reference=self.monitor.driver_reference()))

    def move_in_direction(self, direction):
        self.command('step' if self.direct_step.isChecked() else 'limit', direction)

    def group(self):
        return self.motor.currentText().rsplit('_', 1)[0]

    def key(self):
        return self.motor.currentText(), self.slot.currentText()

    def stop_monitor(self):
        if self.monitor is not None:
            self.monitor.stop.set()
            self.monitor.wait()
            self.monitor.deleteLater()
            self.monitor = None

    def change_motor(self):
        if self.standalone and self.link and not self.active:
            self.link.close()
            self.step_status.clear()
        self.stop_monitor()
        self.suspend_edits()
        self.edited = self.live_feedback = False
        self.seed_gains = None
        self.latest_edge = None
        self.response.clear()
        spec = self.specs[self.motor.currentText()]
        joint = spec['joint']
        self.motion_limits = ramp_limits(spec)
        low, high = spec.get('min_pos'), spec.get('max_pos')
        self.travel = 0. if low is None or high is None else high - low
        bounds = f'[{low:g}, {high:g}] rad' if self.travel > 0. else '行程未标定'
        self.speed_limit.setText(f'{bounds}   参考上限 {self.motion_limits[0]:.2f} rad/s')
        defaults = {'j1': .014, 'j2': .0008/.02292, 'j3': .003/.01337, 'j4': .015}
        with QtCore.QSignalBlocker(self.band):
            self.band.setValue(self.tolerance_by_motor.get(self.motor.currentText(), defaults[joint]))
        limits = self.specs[self.motor.currentText()].get('protocol_limits', {})
        for widget, key in [(self.kp,'kp_max'), (self.kd,'kd_max'), (self.ff,'t_max')]:
            maximum = float(limits.get(key, 0))
            with QtCore.QSignalBlocker(widget):
                widget.setRange(-maximum if key == 't_max' else 0, maximum)
                widget.setValue(0)
        self.monitor = LiveMonitor(self.motor.currentText(), self.topics[self.group()], self)
        self.monitor.problem.connect(self.show_error)
        self.monitor.start()
        self.feedback_status.setText('等待所选电机反馈')
        self.statusBar().showMessage('选择电机，填入 Kp、Kd 和前馈，然后点「开始整定」。')
        self.draw([])
        self.refresh()

    def change_view(self):
        self.suspend_edits()
        self.response.clear()
        self.draw([])
        self.refresh()

    def change_band(self):
        self.tolerance_by_motor[self.motor.currentText()] = self.band.value()
        if self.live_view():
            if self.latest_edge:
                self.response.setText(response_text(*self.latest_edge, self.band.value()))
        else:
            self.refresh()

    def controls(self):
        idle = self.job is None
        live = self.live_view()
        expanded = self.more.isChecked()
        data = self.key() in self.slots
        self.record_tools.setVisible(expanded or not live)
        self.tuning_options.setVisible(expanded)
        self.response.setVisible(bool(self.response.text()))
        self.step_status.setVisible(bool(self.step_status.text()))
        self.direct_step.setEnabled(live and not self.moving and not self.pending)
        direct_step = self.direct_step.isChecked()
        self.speed_limit.setVisible(not direct_step)
        self.delta_label.setVisible(direct_step)
        self.delta.setVisible(direct_step)
        self.slot.setEnabled(idle)
        self.view.setEnabled(idle and not self.pending and not self.moving)
        starting = self.start_timer.isActive()
        selectable = self.link is None or (self.standalone and not self.active)
        self.motor.setEnabled(idle and selectable and not starting and not self.pending)
        for w in (self.open_bag, self.open_csv):
            w.setEnabled(idle and not self.moving and not self.pending)
        self.save_recent.setEnabled(live and self.monitor is not None)
        self.save.setEnabled(idle and data)
        observed = self.observed_command()
        reference = self.monitor.driver_reference() if self.monitor else None
        no_reference = live and observed is None and reference == ['empty']
        self.take.setText('载入运控基线…' if no_reference else '读入命令参数')
        self.take.setEnabled(idle and not self.online and not self.pending and (observed is not None or no_reference))
        self.copy.setEnabled(idle)
        self.analysis_tools.setVisible(not live)
        self.table.setVisible(not live)
        self.feedback_status.setVisible(live)
        ready = live and self.owner_ready and self.host_feedback and not self.pending and self.live_feedback
        can_connect = self.standalone and self.link is None and self.live_feedback
        valid = self.kp.value() > 0 and self.kd.value() > 0
        self.apply.setText('整定中' if self.online else '正在启动…' if starting else '开始整定')
        self.apply.setEnabled(live and idle and (ready or can_connect) and valid and not starting
                              and not self.online and not self.moving
                              and (self.active or reference is not None))
        for field in (self.kp, self.kd, self.ff):
            field.setEnabled(not starting and self.pending != 'apply' and not self.moving)
        for w in (self.plus, self.minus):
            w.setEnabled(ready and self.active and self.online and valid and not self.moving and not self.dirty
                         and (direct_step or self.travel > 0.))
        self.plus.setText('正阶跃' if direct_step else '正向到上限')
        self.minus.setText('负阶跃' if direct_step else '反向到下限')
        self.center.setText('中止缓移' if self.moving else '回中心')
        self.center.setEnabled(self.active and not self.pending and (self.moving or (ready and not self.dirty)))
        self.disable.setEnabled(self.owner_ready and not self.pending and self.active)
        for w in (self.crop, self.begin, self.end):
            w.setEnabled(idle and data)

    def snapshot(self):
        rows = self.monitor.recent(self.duration.value())
        if rows:
            self.accept_rows(rows, '本次采集')
            self.controls()
        else:
            self.statusBar().showMessage('所选时间段内尚无数据')

    def pick_bag(self):
        p = W.QFileDialog.getExistingDirectory(self, '选择已结束的 rosbag 目录')
        if p:
            self.start(Path(p))

    def pick_csv(self):
        p, _ = W.QFileDialog.getOpenFileName(self, '打开整定记录', '', 'MIT CSV (*.csv)')
        if p:
            self.start(Path(p))

    def start(self, path):
        if self.job is not None:
            return
        if self.key() in self.slots and W.QMessageBox.question(
                self, '替换记录', '用新记录替换本档显示的数据？请先导出需要保留的采集。') != W.QMessageBox.Yes:
            return
        self.view.setCurrentIndex(1)
        self.job = FileReader(self.motor.currentText(), self.topics[self.group()], path, self)
        self.job.data_ready.connect(self.accept_rows)
        self.job.problem.connect(self.show_error)
        self.job.finished.connect(self.finished)
        self.controls()
        self.statusBar().showMessage('正在读取记录…')
        self.job.start()

    def finished(self):
        self.job.deleteLater()
        self.job = None
        self.refresh()

    def show_error(self, reason):
        self.statusBar().showMessage('反馈或记录读取失败 · '+reason)

    def accept_rows(self, rows, name):
        c, f = unpack(rows)
        low = min(s[0].stamp_ns for s in (c, f) if s)
        high = max(s[-1].stamp_ns for s in (c, f) if s)
        if name == '本次采集':
            try:
                self.output_dir.mkdir(parents=True, exist_ok=True)
                folder = Path(tempfile.mkdtemp(prefix='_'.join((*self.key(), datetime.now().strftime('%Y%m%d_%H%M%S'))) + '_',
                                               dir=self.output_dir))
                path = folder / 'samples.csv'
                save_csv(path, self.motor.currentText(), rows)
                name = str(path)
            except OSError as exc:
                name = f'自动保存失败（{exc}），请导出本档 CSV'
        edges = step_edges(c)
        self.slots[self.key()] = dict(rows=rows, cmd=c, fb=f, origin=low, edges=edges,
                                      selected=len(edges)-1,
                                      bounds=(low, high), source=name)
        self.statusBar().showMessage(f'{name}  ·  命令 {len(c)}，独立反馈 {len(f)}')

    def export(self):
        entry = self.slots.get(self.key())
        if not entry:
            return
        name = '_'.join((*self.key(), datetime.now().strftime('%Y%m%d_%H%M%S'))) + '.csv'
        p, _ = W.QFileDialog.getSaveFileName(self, '导出完整记录到新文件', name, 'CSV (*.csv)')
        if p:
            try:
                save_csv(p, self.motor.currentText(), entry['rows'])
                self.statusBar().showMessage('已导出 '+p)
            except OSError as exc:
                self.show_error(str(exc))

    def observed_command(self):
        if self.live_view():
            key = self.monitor.driver_reference() if self.monitor else None
            if key and key[0] != 'empty':
                _, q, v, kp, kd, ff = key
                return Sample('cmd', 0, 0, 'receipt', q, v, ff, 4, kp, kd)
            c = self.monitor.current('cmd') if self.monitor else None
        else:
            entry = self.slots.get(self.key())
            cmds = entry['cmd'] if entry else []
            c = cmds[-1] if cmds else None
        return c if c and c.mode == 4 else None

    def use_observed(self, checked=False, automatic=False):
        c = self.observed_command()
        if c is None:
            if (not automatic and self.live_view() and self.monitor is not None
                    and self.monitor.driver_reference() == ['empty']):
                self.load_baseline()
            return
        try:
            self.fill_gains(c.kp, c.kd, c.torque)
        except ValueError as exc:
            self.show_error(str(exc))
            return
        self.seed_gains = (c.kp, c.kd, c.torque)
        self.edited = not automatic
        self.controls()

    def fill_gains(self, kp, kd, ff):
        values = ((self.kp, kp), (self.kd, kd), (self.ff, ff))
        if not all(math.isfinite(v) and box.minimum() <= v <= box.maximum() for box, v in values):
            raise ValueError('参数超出当前电机配置范围')
        for box, value in values:
            with QtCore.QSignalBlocker(box):
                box.setValue(value)

    def load_baseline(self):
        paths = []
        for title, package, relative in (
            ('选择设备使用的运控配置', 'tele_arm_control', 'config/control.yaml'),
            ('选择设备使用的传动配置', 'tele_arm_description', 'config/robot/transmission.yaml'),
        ):
            try:
                suggested = Path(get_package_share_directory(package)) / relative
            except PackageNotFoundError:
                suggested = paths[0].parent if paths else Path.home()
            filename, _ = W.QFileDialog.getOpenFileName(self, title, str(suggested), 'YAML (*.yaml *.yml)')
            if not filename:
                return
            paths.append(Path(filename))
        try:
            spec = self.specs[self.motor.currentText()]
            kp, kd, ff = read_motor_baseline(*paths, spec)
            if kp <= 0 or kd <= 0:
                raise ValueError('整定基线要求 Kp 和 Kd 均大于零')
            self.fill_gains(kp, kd, ff)
        except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError, yaml.YAMLError) as exc:
            self.statusBar().showMessage(f'运控基线读入失败 · {exc}')
            return
        self.edited = True
        self.statusBar().showMessage(f'已填入 {paths[0].name} 的电机侧参数，核对后点击「开始整定」。')
        self.controls()

    def propose(self):
        if self.kp.value() <= 0 or self.kd.value() <= 0:
            self.statusBar().showMessage('请先载入或填写正数 Kp 和 Kd。')
            return
        proposal = dict(telearm_mit_trial=1, motor=self.motor.currentText(),
                        kp=self.kp.value(), kd=self.kd.value(), ff=self.ff.value())
        W.QApplication.clipboard().setText(json.dumps(proposal))
        self.statusBar().showMessage('已复制 · 在调试窗口选同一电机和 MIT，点击「填入整定参数」。')

    def apply_window(self):
        e = self.slots[self.key()]
        origin = e['origin']
        lo = origin + round(self.begin.value()*1e9)
        hi = origin + round(self.end.value()*1e9)
        upper = max(s[-1].stamp_ns for s in (e['cmd'],e['fb']) if s)
        hi = min(hi, upper)
        if hi <= lo:
            self.show_error('请选择非空的时间区间')
            return
        e['bounds'] = (lo, hi)
        e['selected'] = -1
        self.refresh()

    def select_edge(self, index):
        if self.key() in self.slots and index >= 0:
            self.slots[self.key()]['selected'] = index-1
            self.refresh()

    def preview(self):
        if not self.live_view():
            return
        self.live_feedback = self.monitor.healthy()
        if not self.live_feedback:
            self.suspend_edits()
        c = self.observed_command()
        if c and self.live_feedback and not self.edited and not self.active and self.seed_gains != (c.kp,c.kd,c.torque) and not any(
                w.lineEdit().isModified() for w in (self.kp,self.kd,self.ff)):
            self.use_observed(automatic=True)
        f = self.monitor.current('fb')
        feedback = (f'实测 {f.q:.5f} rad    {f.v:.4f} rad/s    {f.torque:.3f} N·m'
                    if f else '等待新鲜电机反馈')
        key = self.monitor.driver_reference()
        source = {'hold': '驱动保持', 'stream': '驱动发送'}.get(key[0] if key else '', 'ROS 命令')
        applied = (f'{source} {c.q:.5f} rad   Kp {c.kp:.4g}   Kd {c.kd:.6g}   前馈 {c.torque:.4g} N·m'
                   if c else '等待 MIT 命令')
        if not self.active and not key:
            applied += '  ·  等待驱动参考查询'
        elif not self.active and key == ['empty']:
            spec = self.specs[self.motor.currentText()]
            low, high = spec.get('min_pos'), spec.get('max_pos')
            if f and low is not None and high is not None and not low <= f.q <= high:
                target = min(high, max(low, f.q))
                applied += f'  ·  首帧取最近行程端点 {target:.6f} rad'
            else:
                applied += '  ·  当前无驱动保持，首次启用取静止实测位置'
            if self.kp.value() <= 0 or self.kd.value() <= 0:
                applied += '  ·  请填写 Kp 和 Kd'
        health = '' if f is None or self.live_feedback else '  ·  反馈未就绪'
        self.feedback_status.setText(f'{feedback}{health}    |    {applied}')
        if self.start_timer.isActive() and self.can_tune() and self.monitor.driver_reference() is not None:
            self.start_timer.stop()
            self.command('apply')
        self.controls()
        window = max(6., move_duration(self.travel, self.motion_limits) + 2.)
        rows = self.monitor.recent(window)
        if rows:
            cmd, fb = unpack(rows)
            edges = step_edges(cmd)
            if edges:
                edge = edges[-1]
                if not self.latest_edge or self.latest_edge[0] != edge:
                    states = [f for f in fb if edge.after.stamp_ns-20_000_000 <= f.stamp_ns <= edge.end_ns]
                    self.latest_edge = (edge, states)
            if self.latest_edge:
                self.response.setText(response_text(*self.latest_edge, self.band.value()))
                self.response.show()
            origin = min(s[0].stamp_ns for s in (cmd, fb) if s)
            self.draw([(self.slot.currentText(), cmd, fb, origin)], live=True)
        elif any(line.get_visible() for line in self.artists.values()):
            self.draw([])

    def refresh(self):
        self.controls()
        if self.live_view():
            return
        traces = []
        notes = []
        self.table.clearContents()
        current = self.slots.get(self.key())
        with QtCore.QSignalBlocker(self.edge_choice):
            self.edge_choice.clear()
            self.edge_choice.addItem('自选区间')
            if current:
                for edge in current['edges']:
                    at = (edge.after.stamp_ns-current['origin'])/1e9
                    self.edge_choice.addItem(f'{at:.3f} s  {edge_name(edge)}')
                self.edge_choice.setCurrentIndex(current['selected']+1)
        for i, slot in enumerate(('A','B')):
            e = self.slots.get((self.motor.currentText(), slot))
            if not e:
                continue
            lo, hi = e['bounds']
            origin = lo
            if e['selected'] >= 0:
                edge = e['edges'][e['selected']]
                origin, hi = edge.after.stamp_ns, edge.end_ns
                lo = max(e['origin'], origin-40_000_000)
                notes.append(slot+'  '+response_text(edge, e['fb'], self.band.value()))
            cmd = [c for c in e['cmd'] if lo <= c.stamp_ns <= hi]
            fb = [s for s in e['fb'] if lo <= s.stamp_ns <= hi]
            traces.append((slot, cmd, fb, origin))
            m = measure(e['cmd'], fb, lo, hi)
            cells = [f"{m['pairs']}/{m['states']}"] + [
                f'{m[k]:.5g}' if k in m else '—' for k in
                ('rms','hold_error','overshoot','peak_speed','peak_torque','hold_torque','gain_sets')]
            for j, value in enumerate(cells):
                self.table.setItem(i,j,W.QTableWidgetItem(value))
            self.table.verticalHeaderItem(i).setToolTip(e['source'])
            if slot == self.slot.currentText():
                self.begin.setValue((lo-e['origin'])/1e9)
                self.end.setValue((hi-e['origin'])/1e9)
        self.response.setText('\n'.join(notes))
        self.response.setVisible(bool(notes))
        self.draw(traces)

    def draw(self, traces, live=False):
        visible = set()
        old = {key for key, line in self.artists.items() if line.get_visible()}
        for slot, cmd, fb, origin in traces:
            for rows, style, tag in [(cmd, '--', 'cmd'), (fb, '-', 'feedback')]:
                stride = max(1, (len(rows)+2499)//2500)
                samples = rows[::stride]
                if rows and samples[-1] is not rows[-1]:
                    samples.append(rows[-1])
                if not samples:
                    continue
                color = {'A':'#1a609b', 'B':'#be5724'}[slot]
                t = [(s.stamp_ns-origin)/1e9 for s in samples]
                for idx, (ax, field) in enumerate(zip(self.axes, ('q','v','torque'))):
                    if live and tag == 'feedback':
                        values = [getattr(s, field) if s.connected and s.clock == 'header'
                                  else float('nan') for s in samples]
                    else:
                        values = [getattr(s, field) if s.mode == 4 and (tag == 'cmd' or
                                  (s.enabled and s.connected and not s.fault)) else float('nan') for s in samples]
                    label = 'FF' if idx == 2 and tag=='cmd' else tag
                    key = (idx, slot, tag)
                    visible.add(key)
                    if key not in self.artists:
                        line, = ax.plot([], [], style, color=color, linewidth=1.15,
                                        drawstyle='steps-post' if tag == 'cmd' else 'default',
                                        label=slot+' '+label)
                        self.artists[key] = line
                    self.artists[key].set_data(t, values)
                    self.artists[key].set_visible(True)
        for key in old - visible:
            self.artists[key].set_visible(False)
        for ax in self.axes:
            ax.relim(visible_only=True)
        for ax in self.axes:
            ax.autoscale(enable=True)
            if old != visible:
                handles = [line for line in ax.lines if line.get_visible()]
                if handles:
                    ax.legend(handles=handles, loc='upper right', ncol=4, fontsize=8)
                elif ax.get_legend():
                    ax.get_legend().remove()
        self.canvas.draw_idle()

    def closeEvent(self, event):
        if self.job:
            event.ignore()
            self.statusBar().showMessage('正在读取文件，请在完成后关闭。')
        elif self.standalone and (self.active or self.pending):
            event.ignore()
            self.statusBar().showMessage('整定控制仍在工作。结束时请先点击「该轴失能」并确认状态。')
        else:
            self.timer.stop()
            self.start_timer.stop()
            self.suspend_edits()
            self.stop_monitor()
            if self.link:
                self.link.close()
            event.accept()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--driver-fd', type=int, help=argparse.SUPPRESS)
    p.add_argument('--motor')
    p.add_argument('--output-dir', default=str(Path.home() / 'telearm_mit_trials'))
    p.add_argument('--config-dir', default=default_config_dir())
    for group in ('head_arm', 'tail_arm'):
        for k in ('cmd','state'):
            p.add_argument('--'+group+'_'+k)
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    app = W.QApplication(sys.argv)
    rclpy.init()
    try:
        panel = Studio(args)
        panel.show()
        return app.exec_()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
