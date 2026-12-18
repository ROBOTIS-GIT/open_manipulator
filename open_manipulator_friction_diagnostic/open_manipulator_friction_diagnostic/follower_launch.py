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

"""Shared bringup for the five OMY current-mode follower plugins."""

import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import yaml

from .artifact import load_runtime_calibration
from .integration import description
from .launch_support import (
    boolean,
    controller_document,
    runtime_action,
    runtime_directory,
    start_guards,
    verify_geometry,
)

FRICTION = 'open_manipulator_friction_diagnostic'
SWITCHES = {'friction_compensation_enabled', 'gravity_compensation_enabled'}
QP_SCALARS = {'qp.error_slack_weight', 'qp.tolerance', 'qp.max_period_s', 'fallback.ramp_s'}


def normalize_gains(gains, vectors, scalars, links, qp):
    """Only the plugin's control gains can override the private parameter document."""
    if not isinstance(gains, dict):
        raise ValueError('Expected a mapping of controller gains')
    result = {}
    for key, value in gains.items():
        if key in SWITCHES:
            if type(value) is not bool:
                raise ValueError(f'{key} must be YAML true or false')
        elif key in vectors:
            if (
                not isinstance(value, list)
                or len(value) != 6
                or any(
                    type(x) not in (float, int) or not math.isfinite(x) or x < 0 for x in value
                )
            ):
                raise ValueError(f'{key} requires six finite nonnegative values')
            value = list(map(float, value))
        elif key in links:
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f'{key} requires a link name')
        elif qp and key == 'qp.max_iterations':
            if type(value) is not int or not 1 <= value <= 10000:
                raise ValueError('qp.max_iterations must be an integer in [1, 10000]')
        elif key in scalars or (qp and key in QP_SCALARS):
            if (
                type(value) not in (float, int)
                or not math.isfinite(value)
                or value < 0
                or (value == 0 and key != 'impedance.integral_leak')
                or (key == 'task.publish_rate_hz' and value > 400)
            ):
                raise ValueError(f'Invalid {key}')
            value = float(value)
        else:
            raise ValueError(f'Unexpected controller setting {key}')
        result[key] = value
    return result


def follower_launch(
    name=None,
    plugin=None,
    *,
    vectors=(),
    scalars=(),
    links=(),
    qp=False,
    optional_zero_limit=False,
):
    """Freedrive uses the common controller directly. The other plugins add gains."""

    def setup(context):
        def value(key):
            return LaunchConfiguration(key).perform(context)

        mock = boolean(value('use_mock_hardware'))
        model = load_runtime_calibration(value('calibration_file'), hardware=not mock)
        urdf = description('current', mock=mock)
        verify_geometry(model, urdf)
        if name:
            params = controller_document(
                'current', model, hardware=not mock, plugin=package + '/' + plugin
            )
            gains = yaml.safe_load(Path(value('gains')).expanduser().read_text())
            gains = normalize_gains(
                gains[name + '_controller']['ros__parameters'], vectors, scalars, links, qp
            )
            params['friction_compensation_controller']['ros__parameters'].update(gains)
        else:
            settings = yaml.safe_load(Path(value('controllers')).expanduser().read_text())
            params = controller_document('current', model, settings, hardware=not mock)
        measured = boolean(value('measured_start'))
        guards = start_guards(
            measured, value('zero_start_tolerance_rad') if optional_zero_limit else ''
        )
        runtime = runtime_action(
            'current',
            urdf,
            params,
            runtime_directory(context),
            mock=mock,
            **guards,
        )
        return [
            RegisterEventHandler(OnProcessExit(target_action=runtime, on_exit=stopped)),
            runtime,
        ]

    def stopped(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(
                f'OMY motor supervisor failed ({event.returncode}). Check its stop reason.'
            )
        return [EmitEvent(event=Shutdown(reason='OMY motor supervisor stopped'))]

    def config(package, filename):
        return PathJoinSubstitution([FindPackageShare(package), 'config', filename])

    actions = [
        DeclareLaunchArgument(
            'measured_start',
            default_value='true',
            choices=['true', 'false'],
            description='Capture the measured pose and check drift during motor enable',
        ),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false', choices=['true', 'false']
        ),
    ]
    if name:
        package = 'open_manipulator_' + name + '_controller'
        actions.append(
            DeclareLaunchArgument('gains', default_value=config(package, name + '.yaml'))
        )
    else:
        actions.append(
            DeclareLaunchArgument(
                'controllers', default_value=config(FRICTION, 'controllers.yaml')
            )
        )
    if optional_zero_limit:
        actions.append(
            DeclareLaunchArgument(
                'zero_start_tolerance_rad',
                default_value='',
                description='Optional absolute angle limit before torque enable',
            )
        )
    return LaunchDescription([*actions, OpaqueFunction(function=setup)])
