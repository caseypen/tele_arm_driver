"""Motor-shaft MIT traces from the driver's grouped command and feedback topics."""
import csv
import json
import math
from bisect import bisect_left, bisect_right
from pathlib import Path
from statistics import median
from typing import NamedTuple


class Sample(NamedTuple):
    kind: str
    stamp_ns: int
    receipt_ns: int
    clock: str
    q: float
    v: float
    torque: float
    mode: int
    kp: float = 0.
    kd: float = 0.
    enabled: int = 0
    connected: int = 0
    fault: int = 0
    temp_motor: int = 0
    temp_mos: int = 0


def decode(message, kind, motor, receipt):
    if kind == 'cmd':
        matches = [item for item in message.commands if item.motor_id == motor]
        if len(matches) != 1:
            return None
        item = matches[0]
        header = message.header
    else:
        item = getattr(message, 'arm_' + motor.rsplit('_', 1)[1])
        if item.motor_id != motor:
            return None
        header = item.header
    stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
    values = (kind, stamp or receipt, receipt, 'header' if stamp else 'receipt',
              item.position, item.velocity, item.torque)
    if kind == 'cmd':
        return Sample(*values, item.control_mode, item.kp, item.kd)
    return Sample(*values, item.work_mode, enabled=int(item.is_enabled),
                  connected=int(item.is_connected), fault=item.error_code,
                  temp_motor=item.temp_motor, temp_mos=item.temp_mos)


def unpack(rows):
    """Keep the last state for a repeated CAN stamp (its health flag may change)."""
    cmd = sorted((s for s in rows if s.kind == 'cmd'), key=lambda s: s.stamp_ns)
    fb = {s.stamp_ns: s for s in rows if s.kind == 'fb'}
    return cmd, [fb[t] for t in sorted(fb)]


def measure(commands, feedback, first, last):
    """Compare a selected time window, using only causal, fresh MIT references."""
    times = [s.stamp_ns for s in commands]
    pairs = []
    states = [s for s in feedback if first <= s.stamp_ns <= last]
    for state in states:
        i = bisect_right(times, state.stamp_ns) - 1
        if i < 0:
            continue
        cmd = commands[i]
        if (cmd.mode != 4 or state.mode != 4 or state.clock != 'header' or
                not state.enabled or not state.connected or state.fault or
                state.stamp_ns - cmd.stamp_ns > 100_000_000 or
                not all(math.isfinite(v) for v in (state.q, state.v, state.torque, cmd.q,
                                                    cmd.v, cmd.torque, cmd.kp, cmd.kd))):
            continue
        pairs.append((cmd, state))
    if not pairs:
        return {'pairs': 0, 'states': len(states)}
    errors = [s.q - c.q for c, s in pairs]
    result = dict(pairs=len(pairs), states=len(states),
                  rms=math.sqrt(sum(x*x for x in errors) / len(errors)),
                  peak_speed=max(abs(s.v) for _, s in pairs),
                  peak_torque=max(abs(s.torque) for _, s in pairs),
                  gain_sets=len({(c.kp, c.kd, c.torque) for c, _ in pairs}))
    # End at the last selected feedback. A lost/stale tail must not masquerade as HOLD.
    end = states[-1].stamp_ns
    window = [(c, s) for c, s in pairs if s.stamp_ns >= end - 200_000_000]
    window_cmd = [c for c in commands if end - 200_000_000 <= c.stamp_ns <= end]
    if len(window) < 2:
        return result
    last_cmd = window[-1][0]
    relevant = [c for c, _ in window] + window_cmd
    gaps = [b.stamp_ns-a.stamp_ns for (_, a), (_, b) in zip(window, window[1:])]
    healthy = len(window) == sum(s.stamp_ns >= end - 200_000_000 for s in states)
    if (healthy and end-window[0][1].stamp_ns >= 190_000_000 and
            last-end <= 20_000_000 and max(gaps) <= 20_000_000 and
            all(c.mode == 4 and abs(c.q-last_cmd.q) < 1e-8 and abs(c.v) < 1e-8 and
                (c.kp, c.kd, c.torque) == (last_cmd.kp, last_cmd.kd, last_cmd.torque)
                for c in relevant)):
        path_cmds = [c for c in commands if first <= c.stamp_ns <= last]
        if path_cmds and len(pairs) == len(states) and result['gain_sets'] == 1:
            start = path_cmds[0].q
            sign = 1 if last_cmd.q > start else -1
            moves = [sign * (b.q - a.q) for a, b in zip(path_cmds, path_cmds[1:])]
            if (all(c.mode == 4 for c in path_cmds) and abs(last_cmd.q-start) > 1e-6
                    and moves and min(moves) >= -1e-8):
                result['overshoot'] = max(0., max(sign*(s.q-last_cmd.q) for _, s in pairs))
        result.update(hold_error=median(s.q-last_cmd.q for _, s in window),
                      hold_torque=median(s.torque for _, s in window))
    return result


class StepEdge(NamedTuple):
    before: Sample
    after: Sample
    end_ns: int


def step_edges(commands):
    """Find a single reference jump between two observed, zero-velocity MIT plateaus."""
    edges = []
    prior = start = last = None

    def finish():
        if (prior and start and last.stamp_ns - start.stamp_ns >= 40_000_000 and
                .001 - 1e-8 <= abs(start.q - prior.q) <= .040 + 1e-8 and
                (prior.kp, prior.kd, prior.torque) == (start.kp, start.kd, start.torque)):
            edges.append(StepEdge(prior, start, min(last.stamp_ns, start.stamp_ns + 1_000_000_000)))

    for c in commands:
        valid = (c.mode == 4 and c.v == 0 and c.kp > 0 and c.kd > 0 and
                 all(math.isfinite(x) for x in (c.q, c.kp, c.kd, c.torque)))
        continuous = last is not None and 0 <= c.stamp_ns - last.stamp_ns <= 100_000_000
        if (valid and continuous and
                (last.q, last.kp, last.kd, last.torque) == (c.q, c.kp, c.kd, c.torque)):
            last = c
            continue
        finish()
        prior = last if valid and continuous and last.stamp_ns - start.stamp_ns >= 40_000_000 else None
        start = last = c if valid else None
    finish()
    return edges


def step_response(edge, feedback, tolerance):
    """Use independent CAN samples around a command edge. Times are relative to that edge."""
    t0, end = edge.after.stamp_ns, edge.end_ns
    goal = edge.after.q
    sign = 1 if goal > edge.before.q else -1
    first = bisect_left(feedback, t0, key=lambda s: s.stamp_ns)
    stop = bisect_right(feedback, end, key=lambda s: s.stamp_ns)
    if first == 0 or stop == first:
        return {}
    baseline = feedback[first-1]
    rows = feedback[first:stop]
    if (t0 - baseline.stamp_ns > 20_000_000 or end - rows[-1].stamp_ns > 20_000_000 or
            any(b.stamp_ns-a.stamp_ns > 20_000_000
                for a, b in zip(feedback[first-1:stop-1], rows)) or
            any(s.mode != 4 or s.clock != 'header' or not s.connected or not s.enabled or
                s.fault or not all(math.isfinite(x) for x in (s.q, s.v, s.torque))
                for s in [baseline, *rows])):
        return {}
    result = dict(peak_torque=max(abs(s.torque) for s in rows),
                  overshoot=max(0., max(sign*(s.q-goal) for s in rows)))
    travel = sign*(goal-baseline.q)
    if travel > 1e-8:
        crossings = [next((s.stamp_ns for s in rows if sign*(s.q-baseline.q) >= f*travel), None)
                     for f in (.1, .9)]
        if None not in crossings:
            result['rise_ms'] = (crossings[1]-crossings[0])/1e6
    outside = [i for i,s in enumerate(rows) if abs(s.q-goal) > tolerance]
    if not outside and abs(baseline.q-goal) <= tolerance:
        result['already_inside'] = True
    else:
        inside = outside[-1] + 1 if outside else 0
        if inside < len(rows) and rows[-1].stamp_ns-rows[inside].stamp_ns >= 40_000_000:
            result['settle_ms'] = (rows[inside].stamp_ns-t0)/1e6
    if rows[-1].stamp_ns-t0 >= 200_000_000:
        tail = [s.q-goal for s in rows if s.stamp_ns >= rows[-1].stamp_ns-200_000_000]
        result['end_error'] = median(tail)
    return result


def save_csv(path, motor, rows):
    with Path(path).open('x', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(('motor_id', *Sample._fields))
        w.writerows((motor, *s) for s in rows)


def load_csv(path, motor):
    with Path(path).open(newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != ['motor_id', *Sample._fields]:
            raise ValueError('CSV 格式不匹配')
        rows = []
        for r in reader:
            if r['motor_id'] != motor:
                raise ValueError('记录属于 ' + r['motor_id'] + '，请先选同一电机')
            row = Sample(r['kind'], int(r['stamp_ns']), int(r['receipt_ns']), r['clock'],
                         *[float(r[k]) for k in ('q','v','torque')], int(r['mode']),
                         float(r['kp']), float(r['kd']),
                         *[int(r[k]) for k in Sample._fields[10:]])
            if row.kind not in ('cmd', 'fb') or row.clock not in ('receipt', 'header'):
                raise ValueError('CSV 样本类型或时钟字段无效')
            rows.append(row)
    return rows


def read_bag(path, motor, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tele_arm_msgs.msg import MotorControlArray, ArmMotorsState
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    messages = {topics[0]: ('cmd', MotorControlArray), topics[1]: ('fb', ArmMotorsState)}
    for name, (_, cls) in messages.items():
        if types.get(name) != 'tele_arm_msgs/msg/' + cls.__name__:
            raise ValueError('录包缺少对应类型的话题 ' + name)
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(messages)))
    rows = []
    while reader.has_next():
        topic, serialized, receipt = reader.read_next()
        kind, cls = messages[topic]
        sample = decode(deserialize_message(serialized, cls), kind, motor, receipt)
        if sample:
            rows.append(sample)
    return rows


def parse_proposal(text, motor, spec):
    data = json.loads(text)
    if not isinstance(data, dict) or data.get('telearm_mit_trial') != 1 or data.get('motor') != motor:
        raise ValueError('请复制当前所选电机的一组 MIT 参数')
    limits = spec.get('protocol_limits', {})
    values = []
    for key, limit_key in [('kp', 'kp_max'), ('kd', 'kd_max'), ('ff', 't_max')]:
        bound = float(limits[limit_key])
        value = float(data[key])
        if not math.isfinite(value) or not math.isfinite(bound) or bound <= 0 or not (
                -bound <= value <= bound if key == 'ff' else 0 < value <= bound):
            raise ValueError(key + ' 超出当前电机配置范围')
        values.append(value)
    return values
