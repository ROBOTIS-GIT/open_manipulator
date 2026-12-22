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
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from open_manipulator_friction_compensation.integration import description
from open_manipulator_friction_compensation.launch_support import (
    controller_document, runtime_action, runtime_directory,
)

from .impedance_follower import BRINGUP, config_path, follower, initial_motion, PROFILES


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


def reference_bridge(key):
    controller = PROFILES[key]['name'] + '_controller'
    cartesian = key.startswith('c')
    executable = 'l100_cartesian_leader' if cartesian else 'l100_impedance_leader'
    topics = {
        'follower_state_topic': f'/{controller}/state',
        'reference_topic': f'/{controller}/reference',
    }
    if cartesian:
        topics.update(
            follower_reference_topic=f'/{controller}/target_pose_state',
            reference_topic=f'/{controller}/leader_target_pose',
        )
    return Node(
        package=BRINGUP, executable=executable, name=executable,
        parameters=[str(config_path('omy_f3m_impedance', executable + '.yaml')), topics],
        output='screen',
    )


def leader_hardware(port):
    return include(BRINGUP, 'omy_l100_leader_ai', {
        'port_name': LaunchConfiguration(port),
        'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
        'use_self_collision_avoidance': LaunchConfiguration('use_self_collision_avoidance'),
        'ros2_control_type': 'omy_l100_current',
    })


def leader(key):
    """Start the stock L100 stack and one command publisher for this profile."""
    flags = ['true', 'false']
    return LaunchDescription([
        DeclareLaunchArgument('port_name', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false', choices=flags),
        DeclareLaunchArgument('use_self_collision_avoidance', default_value='true', choices=flags),
        leader_hardware('port_name'),
        reference_bridge(key),
    ])


def paired(key):
    def setup(context, current):
        def arg(name):
            return LaunchConfiguration(name).perform(context)

        mock = arg('use_mock_hardware')
        if mock == 'false':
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
        plan = initial_motion(config_path('omy_f3m_follower_ai', arg('init_position_file')))
        (run / 'plan.json').write_text(json.dumps(plan))
        position = runtime_action(
            'position', description('position', mock=mock == 'true'),
            controller_document('position'), run, mock=mock == 'true',
            defer_position_enable=mock != 'true',
        )
        startup = Node(
            package=BRINGUP, executable='omy_position_start', output='screen',
            arguments=[str(run), mock],
        )
        leader_action = leader_hardware('leader_port')
        current_run = runtime_directory()
        leader_pid = None
        finished = set()

        def wait_ready(context):
            if context.is_shutdown:
                return []
            if (run / 'ready').exists():
                return [LogInfo(msg='Ready held in position mode. Starting L100.'), leader_action]
            return [TimerAction(period=.1, actions=[OpaqueFunction(function=wait_ready)])]

        def wait_current(context):
            if context.is_shutdown:
                return []
            receipt = current_run / 'runtime.json'
            if receipt.exists():
                state = json.loads(receipt.read_text())
                if state['phase'] == 'running' and state['ready'] and not state['failure']:
                    return [reference_bridge(key)]
            return [TimerAction(period=.1, actions=[OpaqueFunction(function=wait_current)])]

        def started(event, context):
            nonlocal leader_pid
            if Path(event.cmd[0]).name == 'ros2_control_node':
                leader_pid = event.pid

        def exited(event, context):
            if context.is_shutdown:
                return []
            executable = Path(event.cmd[0]).name
            if event.action in (position, startup):
                if event.returncode != 0:
                    raise RuntimeError(f'Position startup failed ({executable}). No handover.')
                finished.add(event.action)
                if len(finished) != 2:
                    return []
                status = json.loads((run / 'runtime.json').read_text())
                if not leader_pid or not released(status, mock == 'true'):
                    raise RuntimeError('Position shutdown unconfirmed. No current-mode startup.')
                pose = json.loads((run / 'handover.json').read_text())
                return [
                    LogInfo(msg='Position runtime stopped. Starting F3M current mode.'),
                    *current(leader_pid=leader_pid, handover_pose=pose, output=current_run),
                    OpaqueFunction(function=wait_current),
                ]
            if executable == 'spawner' and event.returncode == 0:
                if 'joint_trajectory_command_broadcaster' in event.cmd:
                    (run / 'leader_active').touch()
                return []
            if executable in (
                'ros2_control_node', 'spawner', 'l100_impedance_leader',
                'l100_cartesian_leader', 'l100_gripper_bridge',
            ):
                return [
                    EmitEvent(event=Shutdown(reason=f'{executable} exited ({event.returncode})'))
                ]
            return []

        return [
            RegisterEventHandler(OnProcessStart(on_start=started)),
            RegisterEventHandler(OnProcessExit(on_exit=exited)),
            position,
            startup,
            OpaqueFunction(function=wait_ready),
        ]

    return follower(key, ai=True, sequence=setup)


def released(status, mock):
    """Accept only the expected stop of this run, never a signal or an earlier trial."""
    return (
        status['mode'] == 'position' and status['mock'] is mock
        and status['phase'] == 'stopped' and status['reason'] == 'Stop service requested'
        and status['failure'] is None and status['software_stopped'] is True
        and (mock or (status['motor_enable_requested'] and status['all_off_confirmed']))
    )
