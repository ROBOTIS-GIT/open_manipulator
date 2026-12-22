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

"""Small launch assembly; compensation startup only loads ready parameters."""

import math
from pathlib import Path
import tempfile

import yaml

from .artifact import compensation_settings, controller_parameters, JOINTS, resource_path

FREEDRIVE = 'open_manipulator_friction_compensation/FrictionCompensationController'
FREEDRIVE_RATIOS = (0.80, 0.80, 0.80, 0.95, 0.95, 0.95)


def boolean(value):
    if str(value).lower() not in ('true', 'false'):
        raise ValueError('Use true or false')
    return str(value).lower() == 'true'


def verify_geometry(calibration, urdf):
    from .device_identity import robot_unit
    from .integration import fingerprint

    unit = robot_unit(calibration['robot_unit'])
    if calibration['source'] == 'hardware':
        identity = calibration['identity']
        if (
            identity['robot_fingerprint'] != fingerprint(urdf)
            or identity['robot_unit'] != unit
        ):
            raise ValueError('Expected a complete calibration for this OMY geometry and unit')


def start_guards(measured_start, zero_tolerance=''):
    tolerance = float(zero_tolerance) if zero_tolerance else None
    zero_limit = math.radians(0.5)
    if tolerance is not None and (
        not math.isfinite(tolerance) or tolerance <= 0 or tolerance > zero_limit
    ):
        raise ValueError('Invalid zero start tolerance (maximum is 0.5 degrees)')
    if not measured_start and tolerance is None:
        tolerance = zero_limit
    return {
        'zero_start_tolerance_rad': tolerance,
        'start_drift_tolerance_rad': math.radians(5.0) if measured_start else None,
    }


def controller_document(
    mode, calibration=None, settings=None, *, hardware=True, plugin=FREEDRIVE,
    name='friction_compensation_controller',
):
    if mode == 'current':
        kind = plugin
        if settings is None:
            settings = yaml.safe_load(resource_path('config/omy_f3m_friction.yaml').read_text())
        ratios, dither = compensation_settings(settings)
        if plugin == FREEDRIVE:
            ratios = FREEDRIVE_RATIOS
        parameters = controller_parameters(calibration, ratios, hardware=hardware)
        parameters['dither_enabled'] = dither
    elif mode == 'position':
        name = 'arm_controller'
        kind = 'joint_trajectory_controller/JointTrajectoryController'
        parameters = {
            'joints': JOINTS,
            'command_interfaces': ['position'],
            'state_interfaces': ['position', 'velocity'],
            'allow_partial_joints_goal': False,
        }
    else:
        raise ValueError('Unknown controller mode')
    return {
        'controller_manager': {
            'ros__parameters': {
                'update_rate': 400,
                'joint_state_broadcaster': {
                    'type': 'joint_state_broadcaster/JointStateBroadcaster'
                },
                name: {'type': kind},
            }
        },
        name: {'ros__parameters': parameters},
    }


def runtime_action(
    mode,
    urdf,
    controllers,
    output,
    *,
    mock=False,
    defer_position_enable=False,
    zero_start_tolerance_rad=None,
    start_drift_tolerance_rad=None,
    leader_pid=None,
    handover_pose=None,
):
    from launch_ros.actions import Node

    output = Path(output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    description = output / 'input.urdf'
    description.write_text(urdf)
    config = output / 'controllers.yaml'
    config.write_text(yaml.safe_dump(controllers))
    return Node(
        package='open_manipulator_friction_compensation',
        executable='friction_runtime',
        arguments=[
            '--mode',
            mode,
            '--urdf',
            str(description),
            '--controllers',
            str(config),
            '--output',
            str(output),
        ]
        + (['--mock'] if mock else [])
        + (['--leader-pid', str(leader_pid)] if leader_pid is not None else [])
        + (['--handover-pose', *map(str, handover_pose)] if handover_pose is not None else [])
        + (['--defer-position-enable'] if defer_position_enable else [])
        + (
            ['--start-drift-tolerance-rad', str(start_drift_tolerance_rad)]
            if start_drift_tolerance_rad is not None
            else []
        )
        + (
            ['--zero-start-tolerance-rad', str(zero_start_tolerance_rad)]
            if zero_start_tolerance_rad is not None
            else []
        ),
        output='screen',
        sigterm_timeout='45',
        sigkill_timeout='10',
    )


def runtime_directory():
    return Path(tempfile.mkdtemp(prefix='omy-friction-runtime-'))
