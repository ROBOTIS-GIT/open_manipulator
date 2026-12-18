# Copyright 2026 OpenMANIPULATOR contributors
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

"""Compose one OMY current-mode follower and its L100 in one ROS launch service."""

import json
from pathlib import Path
import signal
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from .launch_support import runtime_directory


def spin_bridge(factory, args=None):
    """Let the in-flight subscription finish before tearing down its ROS context."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = factory()
        executor.add_node(node)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def include(package, filename, args):
    source = PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare(package), 'launch', filename + '.launch.py'])
    )
    return GroupAction(
        actions=[IncludeLaunchDescription(source, launch_arguments=args.items())]
    )


def launch_gripper_bridge(context):
    # Resolve scoped include arguments now; the spawner exits after that scope ends.
    package = 'open_manipulator_joint_impedance_controller'
    mock = LaunchConfiguration('use_mock_hardware').perform(context) == 'true'
    topic = LaunchConfiguration('gripper_state_topic').perform(context)
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'leader_gripper_controller',
            '-c',
            '/controller_manager',
            '--controller-manager-timeout',
            '40',
            '-p',
            PathJoinSubstitution([FindPackageShare(package), 'config', 'l100_gripper.yaml']),
        ],
    )

    def after_active(event, context):
        if context.is_shutdown or event.returncode != 0:
            return []
        return [
            Node(
                package=package,
                executable='l100_gripper_bridge.py',
                output='screen',
                parameters=[{'use_mock_hardware': mock, 'follower_state_topic': topic}],
            )
        ]

    return [
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_active)),
        spawner,
    ]


def paired_launch(package, follower_launch, reference):
    def setup(context):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        freedrive = reference == 'freedrive'
        mock = arg('use_mock_hardware')
        if mock == 'false':
            from .integration import description

            port = Path(arg('leader_port')).resolve(strict=True)
            if not port.is_char_device():
                raise ValueError(f'L100 leader_port must be a serial device: {port}')
            hardware = ET.fromstring(description('current'))
            for device in hardware.findall(
                ".//ros2_control/hardware/param[@name='port_name']"
            ):
                if Path(device.text).resolve() == port:
                    raise ValueError(
                        f'L100 leader_port also belongs to the OMY follower: {port}'
                    )
        run = runtime_directory()
        follower = include(
            package,
            follower_launch,
            {
                '_torque_teleop_run': str(run),
                'use_mock_hardware': mock,
                'measured_start': 'true',
                'calibration_file': arg('calibration_file'),
            },
        )
        leader_args = {
            'port_name': arg('leader_port'),
            'use_mock_hardware': mock,
            'use_self_collision_avoidance': arg('use_self_collision_avoidance'),
            'gripper_enabled': arg('gripper_enabled'),
        }
        if reference == 'cartesian':
            leader = include(
                'open_manipulator_cartesian_contact_controller',
                'omy_l100_cartesian_leader',
                leader_args,
            )
        else:
            if freedrive:
                leader_args.update(
                    arm_bridge_enabled='false',
                    gripper_state_topic='/friction_compensation_controller/friction_diagnostics',
                )
            leader = include(
                'open_manipulator_joint_impedance_controller', 'omy_l100_leader', leader_args
            )

        def wait_ready(context):
            if context.is_shutdown:
                return []
            # This supervisor atomically replaces its own receipt. A manager on
            # a different ROS domain or an earlier run cannot open this gate.
            receipt = run / 'runtime.json'
            if receipt.exists():
                status = json.loads(receipt.read_text())
                if (
                    status['phase'] == 'running'
                    and status['ready']
                    and not status['failure']
                    and status['mode'] == 'current'
                    and status['mock'] == (mock == 'true')
                ):
                    return [LogInfo(msg='Torque follower ready. Starting the L100.'), leader]
            return [TimerAction(period=0.25, actions=[OpaqueFunction(function=wait_ready)])]

        def child_exit(event, context):
            if context.is_shutdown:
                return []
            # The follower launch already owns its supervisor's ordered shutdown.
            executable = Path(event.cmd[0]).name
            if executable in (
                'ros2_control_node',
                'l100_impedance_leader.py',
                'l100_cartesian_leader.py',
                'l100_gripper_bridge.py',
            ) or (executable == 'spawner' and event.returncode != 0):
                return [
                    EmitEvent(
                        event=Shutdown(reason=f'{executable} exited ({event.returncode})')
                    )
                ]
            return []

        return [
            RegisterEventHandler(OnProcessExit(on_exit=child_exit)),
            follower,
            OpaqueFunction(function=wait_ready),
        ]

    boolean = ['true', 'false']
    return LaunchDescription(
        [
            DeclareLaunchArgument('use_mock_hardware', default_value='false', choices=boolean),
            DeclareLaunchArgument('leader_port', default_value='/dev/ttyUSB0'),
            DeclareLaunchArgument(
                'use_self_collision_avoidance', default_value='true', choices=boolean
            ),
            DeclareLaunchArgument('calibration_file', default_value=''),
            DeclareLaunchArgument('gripper_enabled', choices=boolean, default_value='true'),
            OpaqueFunction(function=setup),
        ]
    )
