#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 launch file for tele_arm_driver.
"""

import os
import platform
import re
import resource
import shutil
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _detect_big_little_cpus():
    """检测 ARM 异构大小核平台（如 RK3588 4+4）；PC 或同构平台返回空列表。"""
    if platform.machine().lower() not in ('aarch64', 'arm64'):
        return [], []
    freqs = {}
    for entry in sorted(Path('/sys/devices/system/cpu').glob('cpu[0-9]*')):
        suffix = entry.name[3:]
        if not suffix.isdigit():
            continue
        freq_file = entry / 'cpufreq/cpuinfo_max_freq'
        if not freq_file.is_file():
            continue
        try:
            freqs[int(suffix)] = int(freq_file.read_text().strip())
        except (OSError, ValueError):
            continue
    if len(freqs) < 4:
        return [], []
    hi, lo = max(freqs.values()), min(freqs.values())
    if hi <= lo:
        return [], []
    return sorted(c for c, f in freqs.items() if f < hi), sorted(
        c for c, f in freqs.items() if f == hi
    )


def _rt_priority_prefix(spec, auto_priority):
    """解析驱动节点实时调度优先级；有 rtprio 权限时自动使用 chrt -r，否则平滑回落。"""
    spec = spec.strip().lower()
    if not spec or spec in ('none', '0'):
        return ''
    if spec == 'auto':
        priority = auto_priority
    else:
        if not spec.isdigit():
            raise ValueError(f'Invalid rt_priority: {spec!r}')
        priority = int(spec)
    if priority <= 0:
        return ''
    if shutil.which('chrt'):
        try:
            soft, _ = resource.getrlimit(resource.RLIMIT_RTPRIO)
        except (AttributeError, OSError, ValueError):
            soft = 0
        cap = 99 if os.geteuid() == 0 or soft == resource.RLIM_INFINITY else int(soft)
        if cap > 0:
            return f'chrt -r {min(priority, cap)}'
    if shutil.which('nice'):
        try:
            nice_soft, _ = resource.getrlimit(resource.RLIMIT_NICE)
        except (AttributeError, OSError, ValueError):
            nice_soft = 0
        if os.geteuid() == 0 or nice_soft >= 35:
            return 'nice -n -15'
    return ''


def _cpu_affinity_prefix(spec):
    """解析驱动节点 CPU 亲和核列表；auto 在 RK3588 上独占第 1 颗大核 big[0]（cpu4），避免 EAS 降核至小核 cpu0/1。"""
    spec = spec.strip()
    if not spec or spec.lower() == 'none':
        return ''
    if spec.lower() == 'auto':
        _, big = _detect_big_little_cpus()
        return f'taskset -c {big[0]}' if len(big) >= 4 else ''
    if not re.fullmatch(r'[0-9]+([,-][0-9]+)*', spec):
        raise ValueError(f'Invalid cpu_affinity list: {spec!r}')
    return f'taskset -c {spec}'


def _make_driver_node(context, condition=None):
    _, big = _detect_big_little_cpus()
    cpu_prefix = _cpu_affinity_prefix(LaunchConfiguration('cpu_affinity').perform(context))
    rt_prefix = _rt_priority_prefix(
        LaunchConfiguration('rt_priority').perform(context),
        50 if len(big) >= 4 else 0,
    )
    prefix = ' '.join(p for p in (cpu_prefix, rt_prefix) if p)
    extra = {'prefix': prefix} if prefix else {}
    return Node(
        package='tele_arm_driver',
        executable='tele_arm_driver',
        name='tele_arm_driver',
        output='screen',
        **extra,
        parameters=[{
            'config_dir': LaunchConfiguration('config_dir'),
            'auto_zero': ParameterValue(LaunchConfiguration('auto_zero'), value_type=bool),
        }],
        condition=condition,
    )


def generate_launch_description():
    pkg_share = get_package_share_directory('tele_arm_driver')
    config_dir = LaunchConfiguration('config_dir')
    setup_can = LaunchConfiguration('setup_can')
    # Use the root-owned deployment copy authorized by /etc/sudoers.d.
    setup_script = '/usr/local/sbin/damiao_setup_can_auto.sh'

    can_setup = ExecuteProcess(
        # The sudoers rule grants only this root-owned script permission to
        # configure SocketCAN; -n makes missing authorization fail fast.
        cmd=['sudo', '-n', '--preserve-env=DAMIAO_CONFIG_DIR', setup_script],
        name='can_bus_auto_setup',
        additional_env={'DAMIAO_CONFIG_DIR': config_dir},
        output='screen',
        condition=IfCondition(setup_can),
    )

    def on_can_setup_exit(event, context):
        if event.returncode != 0:
            return [
                LogInfo(msg=f'CAN setup failed (code={event.returncode}), aborting launch'),
                EmitEvent(event=Shutdown(reason='CAN setup failed')),
            ]
        return [
            LogInfo(msg='CAN setup finished, starting tele_arm_driver'),
            _make_driver_node(context),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=os.path.join(pkg_share, 'config')),
        DeclareLaunchArgument(
            'setup_can',
            default_value='false',
            description='Run setup_can_auto.sh before starting the driver'),
        DeclareLaunchArgument(
            'auto_zero',
            default_value='true',
            description='Run startup zero calibration for motors with auto_zero=true in telearm_params.yaml; set false to skip'),
        DeclareLaunchArgument(
            'cpu_affinity',
            default_value='auto',
            description='Optional taskset CPU list for tele_arm_driver; auto pins dedicated big[0] (cpu4) on RK3588 (no-op on PC), none disables'),
        DeclareLaunchArgument(
            'rt_priority',
            default_value='auto',
            description='Optional SCHED_RR priority for tele_arm_driver; auto uses 50 on RK3588 when rtprio is permitted (no-op on PC), 0/none disables'),
        SetEnvironmentVariable('RCUTILS_COLORIZED_OUTPUT', '1'),
        can_setup,
        RegisterEventHandler(
            OnProcessExit(
                target_action=can_setup,
                on_exit=on_can_setup_exit,
            )
        ),
        LogInfo(
            msg='Skipping CAN setup, starting tele_arm_driver directly',
            condition=UnlessCondition(setup_can)),
        OpaqueFunction(
            function=lambda context: [_make_driver_node(context, condition=UnlessCondition(setup_can))]
        ),
    ])
