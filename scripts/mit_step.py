"""Local GUI link and bounds for a single motor-shaft position step."""
import json
import math

import yaml
from PyQt5.QtCore import QObject, QSocketNotifier, pyqtSignal


MAX_STEP_RAD = 0.040
DEFAULT_STEP_RAD = 0.010
QUINTIC_PEAK_SLOPE = 1.875


def ramp_limits(spec):
    limits = spec.get('mit_tuning_limits')
    if limits is None:
        return .10, math.inf, math.inf  # Compatibility for external motor configs.
    velocity, acceleration, jerk = (float(limits[key]) for key in ('velocity', 'acceleration', 'jerk'))
    if not all(math.isfinite(x) and x > 0. for x in (velocity, acceleration, jerk)):
        raise ValueError('MIT 整定速度、加速度和加加速度必须为有限正数')
    if velocity > float(spec['protocol_limits']['v_max']):
        raise ValueError('MIT 整定速度超出电机编码范围')
    return velocity, acceleration, jerk


def move_duration(distance, limits):
    velocity, acceleration, jerk = limits
    travel = abs(distance)
    # Peak first, second and third derivatives of the normalized quintic.
    return max(QUINTIC_PEAK_SLOPE * travel / velocity,
               math.sqrt(10. / math.sqrt(3.) * travel / acceleration),
               (60. * travel / jerk)**(1. / 3.))


def read_motor_baseline(control_path, transmission_path, spec):
    """Convert the selected axis from the controller's wildcard YAML to MIT units."""
    def parameters(path):
        document = yaml.safe_load(path.read_text())
        if not isinstance(document, dict) or set(document) != {'/**'}:
            raise ValueError('请选择含 /** 全局参数的配置文件。节点专用参数请核实后手动填写。')
        return document['/**']['ros__parameters']

    config = parameters(control_path)
    arm = spec['group']
    axis = int(spec['joint'][1:]) - 1
    if config.get('motor_control_mode') != 'mit' or not config.get('native_mit'):
        raise ValueError('所选运控配置未启用原生 MIT 模式')
    scale = float(parameters(transmission_path)['transmission_scales'][axis])
    if not math.isfinite(scale) or scale == 0.:
        raise ValueError('所选电机的传动比例无效')
    kp = list(config['mit_joint_kp'])
    kd = config['mit_joint_kd']
    kp[3] = config.get(f'{arm}.mit_wrist_kp', kp[3])
    kp = config.get(f'{arm}.mit_joint_kp', kp)
    kd = config.get(f'{arm}.mit_joint_kd', kd)
    ff = config.get(f'{arm}.mit_motor_feedforward',
                    config.get('mit_motor_feedforward', [0.] * 4))
    if any(len(values) != 4 for values in (kp, kd, ff)):
        raise ValueError('运控 Kp、Kd 和前馈须各有四个轴的值')
    return float(kp[axis]) * scale**2, float(kd[axis]) * scale**2, float(ff[axis])


class PositionRamp:
    """Advance the MIT position reference without catching up after timer stalls."""

    def __init__(self, start, target, limits, now):
        self.start, self.target = start, target
        self.distance = target - start
        self.duration = move_duration(self.distance, limits)
        self.peak_velocity = QUINTIC_PEAK_SLOPE * abs(self.distance) / self.duration
        self.elapsed = 0.
        self.last_tick = now

    def advance(self, now, period):
        self.elapsed += min(now - self.last_tick, period)
        self.last_tick = now
        if self.elapsed >= self.duration:
            return self.target, 0., True
        phase = self.elapsed / self.duration
        fraction = phase**3 * (10 + phase * (-15 + 6 * phase))
        velocity = self.distance / self.duration * 30 * phase**2 * (1 - phase)**2
        return self.start + self.distance * fraction, velocity, False


def reference_key(reply, motor):
    """Compact identity for comparing the displayed and re-queried driver reference."""
    if reply is None:
        return None
    if reply.state == reply.NO_REFERENCE:
        return ['empty']
    c = reply.command
    if (reply.state not in (reply.STREAMING, reply.DRIVER_HOLD) or
            not 0 <= reply.age_s < .05 or c.motor_id != motor or c.control_mode != 4 or
            not all(math.isfinite(x) for x in (c.position, c.velocity, c.kp, c.kd, c.torque))):
        return None
    return [('hold' if reply.state == reply.DRIVER_HOLD else 'stream'),
            c.position, c.velocity, c.kp, c.kd, c.torque]


class StudioLink(QObject):
    """One message per Unix socket packet; only the spawned GUI inherits the peer."""
    message = pyqtSignal(object)
    disconnected = pyqtSignal()

    def __init__(self, connection, parent):
        super().__init__(parent)
        self.connection = connection
        self.connection.setblocking(False)
        self.reader = QSocketNotifier(connection.fileno(), QSocketNotifier.Read, self)
        self.reader.activated.connect(self.read)

    def read(self):
        try:
            packet = self.connection.recv(8192)
            if packet:
                self.message.emit(json.loads(packet))
                return
        except BlockingIOError:
            return
        except (OSError, ValueError):
            pass
        self.close()

    def send(self, data):
        if self.connection is None:
            return False
        try:
            self.connection.sendall(json.dumps(data, allow_nan=False).encode())
            return True
        except OSError:
            self.close()
            return False

    def close(self):
        if self.connection is not None:
            self.reader.setEnabled(False)
            self.connection.close()
            self.connection = None
            self.disconnected.emit()


def step_command(action, center, previous, measured, velocity, delta, gains, spec):
    """Return the test center and a position target within the driver's limits."""
    if action not in ('apply', 'step', 'limit', 'return'):
        raise ValueError('未知的阶跃操作')
    if not all(math.isfinite(v) for v in (measured, velocity, delta, *gains)):
        raise ValueError('反馈或参数无效')
    low, high = spec.get('min_pos'), spec.get('max_pos')
    if low is None or high is None or not low < high:
        raise ValueError('所选电机尚未配置有效行程')
    if center is None:
        if action != 'apply' or abs(velocity) > .05:
            raise ValueError('请在电机静止时先应用参数并建立中心')
        center = previous if previous is not None else min(high, max(low, measured))
    if action == 'limit':
        if previous is None or delta not in (-1., 1.):
            raise ValueError('请先开始整定，并选择上限或下限')
        goal = high if delta > 0. else low
    elif action == 'step':
        if previous != center:
            raise ValueError('请先回中心，再施加下一次阶跃')
        if not 0 < abs(delta) <= MAX_STEP_RAD:
            raise ValueError(f'阶跃位移须大于零且不超过 {MAX_STEP_RAD:.3f} rad')
        goal = center + delta
    else:
        goal = previous if action == 'apply' and previous is not None else center
    if not low <= center <= high or not low <= goal <= high or (
            previous is not None and not low <= previous <= high):
        raise ValueError('起点或目标超出已标定的位置限位')
    lim = spec['protocol_limits']
    kp, kd, ff = gains
    if not (0 < kp <= lim['kp_max'] and 0 < kd <= lim['kd_max'] and abs(ff) <= lim['t_max']):
        raise ValueError('Kp、Kd 或前馈超出电机配置范围')
    return center, goal
