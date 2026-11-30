#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 launch file for tele_arm_driver.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _make_driver_node(condition=None):
    return Node(
        package='tele_arm_driver',
        executable='tele_arm_driver',
        name='tele_arm_driver',
        output='screen',
        parameters=[{'config_dir': LaunchConfiguration('config_dir')}],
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

    def on_can_setup_exit(event, _context):
        if event.returncode != 0:
            return [
                LogInfo(msg=f'CAN setup failed (code={event.returncode}), aborting launch'),
                EmitEvent(event=Shutdown(reason='CAN setup failed')),
            ]
        return [
            LogInfo(msg='CAN setup finished, starting tele_arm_driver'),
            _make_driver_node(),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=os.path.join(pkg_share, 'config')),
        DeclareLaunchArgument(
            'setup_can',
            default_value='false',
            description='Run setup_can_auto.sh before starting the driver'),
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
        _make_driver_node(condition=UnlessCondition(setup_can)),
    ])
