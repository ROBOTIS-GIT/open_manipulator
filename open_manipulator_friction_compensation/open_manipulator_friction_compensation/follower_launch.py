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

"""Shared bringup for the five OMY current-mode follower plugins."""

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
    FREEDRIVE,
    runtime_action,
    runtime_directory,
    start_guards,
    verify_geometry,
)

FRICTION = 'open_manipulator_friction_compensation'


def follower_launch(*, name='friction_compensation_controller', plugin=FREEDRIVE,
                    arguments=(), configure=None, sequence=None):
    """Launch the compensation runtime with an optional derived plugin."""
    def setup(context):
        def value(key):
            return LaunchConfiguration(key).perform(context)

        # ROS launch accepts undeclared arguments. Do not silently ignore dither:=false.
        if 'dither' in context.launch_configurations:
            raise ValueError('Set dither_enabled in omy_f3m_friction.yaml instead of dither:=')
        mock = boolean(value('use_mock_hardware'))
        model = load_runtime_calibration(value('calibration_file'), hardware=not mock)
        urdf = description('current', mock=mock)
        verify_geometry(model, urdf)
        settings = yaml.safe_load(Path(value('controllers')).expanduser().read_text())
        params = controller_document(
            'current', model, settings, hardware=not mock, plugin=plugin, name=name,
        )
        extra = configure(context, params[name]['ros__parameters']) if configure else []
        measured = boolean(value('measured_start'))
        guards = start_guards(measured, value('zero_start_tolerance_rad'))
        if sequence and (not measured or guards['zero_start_tolerance_rad'] is not None):
            raise ValueError('Paired startup captures Ready, not a zero-start pose')

        def current(*, leader_pid=None, handover_pose=None, output=None):
            current_urdf = urdf
            if mock and handover_pose is not None:
                # A new GenericSystem has no physical encoders to retain the last pose.
                import xml.etree.ElementTree as ET

                root = ET.fromstring(urdf)
                for j, q in enumerate(handover_pose, 1):
                    state = root.find(
                        f"./ros2_control/joint[@name='joint{j}']/state_interface[@name='position']"
                    )
                    for old in state.findall("param[@name='initial_value']"):
                        state.remove(old)
                    ET.SubElement(state, 'param', name='initial_value').text = str(q)
                current_urdf = ET.tostring(root, encoding='unicode')
            runtime = runtime_action(
                'current', current_urdf, params, output or runtime_directory(), mock=mock,
                leader_pid=leader_pid, handover_pose=handover_pose, **guards,
            )
            return [
                RegisterEventHandler(OnProcessExit(target_action=runtime, on_exit=stopped)),
                runtime,
                *extra,
            ]

        return sequence(context, current) if sequence else current()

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
            'controllers', default_value=config(FRICTION, 'omy_f3m_friction.yaml')
        ),
        DeclareLaunchArgument(
            'use_mock_hardware', default_value='false', choices=['true', 'false']
        ),
        DeclareLaunchArgument('zero_start_tolerance_rad', default_value=''),
    ]
    return LaunchDescription([*actions, *arguments, OpaqueFunction(function=setup)])
