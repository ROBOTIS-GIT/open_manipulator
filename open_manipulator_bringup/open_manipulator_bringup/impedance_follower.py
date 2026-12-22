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

"""OMY-F3M torque controller profiles and follower launch composition."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from open_manipulator_friction_compensation.follower_launch import follower_launch
from open_manipulator_friction_compensation.gains import normalize_gains
from open_manipulator_friction_compensation.launch_support import boolean
import yaml

BRINGUP = 'open_manipulator_bringup'
PROFILES = {
    'jimp': {
        'name': 'joint_impedance', 'plugin': 'JointImpedanceController',
        'vectors': {
            'impedance.stiffness',
            'impedance.damping',
            'impedance.integral_gain',
            'impedance.integral_limit',
            'impedance.effort_limit',
        },
        'scalars': {'impedance.integral_leak'},
    },
    'jcontact': {
        'name': 'joint_contact', 'plugin': 'JointContactController',
        'qp': True,
        'vectors': {
            'nominal.stiffness',
            'nominal.damping',
            'inner.stiffness',
            'inner.damping',
            'contact.task_limit_nm',
            'contact.correction_limit_nm',
            'contact.motion_limit_nm',
            'contact.nominal_error_rad',
            'model.rotor_inertia',
        },
        'links': {'model.root_link', 'model.tip_link'},
    },
    'cimp': {
        'name': 'cartesian_impedance', 'plugin': 'CartesianImpedanceController',
        'vectors': {'task.stiffness', 'task.damping'},
        'scalars': {'task.publish_rate_hz'},
        'links': {'task.root_link', 'task.tip_link'},
    },
    'ccontact': {
        'name': 'cartesian_contact', 'plugin': 'CartesianContactController',
        'qp': True,
        'vectors': {
            'nominal.stiffness',
            'nominal.damping',
            'nominal.mass',
            'inner.stiffness',
            'inner.damping',
            'contact.task_wrench',
            'contact.correction_wrench',
            'contact.motion_wrench',
            'contact.nominal_error',
        },
        'scalars': {'task.publish_rate_hz'},
        'links': {'task.root_link', 'task.tip_link'},
    },
}


def config_path(folder, name):
    return Path(get_package_share_directory(BRINGUP)) / 'config' / folder / name


def initial_motion(path):
    plan = yaml.safe_load(path.read_text())['joint_trajectory_executor']['ros__parameters']
    joints = [f'joint{i}' for i in range(1, 7)]
    if plan['joint_names'] != joints + ['rh_r1_joint'] or plan['step_names'] != ['home', 'ready']:
        raise ValueError('Expected F3M home and ready joint positions')
    targets = []
    for name in plan['step_names']:
        pose = plan[name]
        if len(pose) != 7 or not all(math.isfinite(x) and abs(x) <= math.pi for x in pose):
            raise ValueError('Invalid startup pose')
        targets.extend(map(float, pose[:6]))
    duration = float(plan['duration'])
    epsilon = float(plan['epsilon'])
    if not 0.0 < epsilon <= 0.05 or not 1.0 <= duration <= 120.0:
        raise ValueError('Invalid initial motion duration or tolerance')
    return {
        'startup.positions': targets,
        'startup.duration': duration,
        'startup.epsilon': epsilon,
    }


def gripper(name, mock):
    path = config_path('omy_f3m_impedance', 'l100_gripper.yaml')
    spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['leader_gripper_controller', '-c', '/controller_manager',
                   '--controller-manager-timeout', '40', '-p', str(path)],
    )

    def activated(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError('Follower gripper controller failed to start')
        return [Node(
            package=BRINGUP, executable='l100_gripper_bridge', output='screen',
            parameters=[{'use_mock_hardware': mock, 'follower_state_topic': f'/{name}/state'}],
        )]

    return [RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=activated)), spawner]


def follower(key, *, ai=False, sequence=None):
    profile = dict(PROFILES[key])
    name = profile.pop('name')
    plugin = profile.pop('plugin')
    controller = name + '_controller'
    base = config_path('omy_f3m_impedance', name + '.yaml')

    def configure(context, params):
        def arg(option):
            return LaunchConfiguration(option).perform(context)

        gains = yaml.safe_load(Path(arg('gains')).expanduser().read_text())
        params.update(normalize_gains(
            gains[controller]['ros__parameters'], profile.get('vectors', ()),
            profile.get('scalars', ()), profile.get('links', ()), profile.get('qp', False),
        ))
        if sequence and not params.get('gravity_compensation_enabled', True):
            raise ValueError('Position-to-current handover requires gravity compensation')
        if ai and not sequence and boolean(arg('init_position')):
            if not params.get('gravity_compensation_enabled', True):
                raise ValueError('Initial motion requires gravity compensation')
            initial = config_path('omy_f3m_follower_ai', arg('init_position_file'))
            params.update(initial_motion(initial))
            print(f'{controller}: moving through home and ready before accepting targets.',
                  flush=True)
        actions = []
        if ai and boolean(arg('gripper_enabled')):
            actions += gripper(controller, boolean(arg('use_mock_hardware')))
        if boolean(arg('start_rviz')):
            rviz = Path(get_package_share_directory('open_manipulator_description'))
            actions.append(Node(
                package='rviz2', executable='rviz2',
                arguments=['-d', str(rviz / 'rviz/open_manipulator.rviz')],
            ))
        return actions

    options = [
        DeclareLaunchArgument('gains', default_value=str(base)),
        DeclareLaunchArgument('start_rviz', default_value='false', choices=['true', 'false']),
    ]
    if ai and not sequence:
        options.append(DeclareLaunchArgument(
            'init_position', default_value='false', choices=['true', 'false']
        ))
    if ai:
        options.extend([
            DeclareLaunchArgument('init_position_file', default_value='initial_positions.yaml'),
            DeclareLaunchArgument(
                'gripper_enabled', default_value='true', choices=['true', 'false']
            ),
        ])
    if sequence:
        options.extend([
            DeclareLaunchArgument('leader_port', default_value='/dev/ttyUSB0'),
            DeclareLaunchArgument(
                'use_self_collision_avoidance', default_value='true', choices=['true', 'false']
            ),
        ])
    return follower_launch(
        name=controller, plugin='open_manipulator_impedance_controller/' + plugin,
        configure=configure, arguments=options, sequence=sequence,
    )
