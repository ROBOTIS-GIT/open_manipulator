#!/usr/bin/env python3
#
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Start the L100 leader and bridge only; follower impedance is launched separately."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    from open_manipulator_friction_diagnostic.torque_teleop import launch_gripper_bridge

    package = FindPackageShare('open_manipulator_joint_impedance_controller')
    leader = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('open_manipulator_bringup'),
                    'launch',
                    'omy_l100_leader_ai.launch.py',
                ]
            )
        ),
        condition=IfCondition(LaunchConfiguration('start_leader')),
        launch_arguments={
            'port_name': LaunchConfiguration('port_name'),
            'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
            'use_self_collision_avoidance': LaunchConfiguration(
                'use_self_collision_avoidance'
            ),
        }.items(),
    )
    bridge = Node(
        package='open_manipulator_joint_impedance_controller',
        executable='l100_impedance_leader.py',
        name='l100_impedance_leader',
        output='screen',
        condition=IfCondition(LaunchConfiguration('arm_bridge_enabled')),
        parameters=[LaunchConfiguration('config')],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('arm_bridge_enabled', default_value='true'),
            DeclareLaunchArgument(
                'gripper_state_topic',
                default_value='/friction_compensation_controller/impedance_state',
            ),
            DeclareLaunchArgument('gripper_enabled', default_value='true'),
            DeclareLaunchArgument('port_name', default_value='/dev/ttyUSB0'),
            DeclareLaunchArgument('use_mock_hardware', default_value='false'),
            DeclareLaunchArgument('use_self_collision_avoidance', default_value='false'),
            DeclareLaunchArgument(
                'start_leader',
                default_value='true',
                description='false connects to an already running L100 leader',
            ),
            DeclareLaunchArgument(
                'config',
                default_value=PathJoinSubstitution(
                    [package, 'config', 'l100_impedance_leader.yaml']
                ),
            ),
            leader,
            bridge,
            OpaqueFunction(
                function=launch_gripper_bridge,
                condition=IfCondition(LaunchConfiguration('gripper_enabled')),
            ),
        ]
    )
