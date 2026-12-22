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

"""Load a complete, arm-specific six-axis sliding-friction model."""

import json
import math
import os
from pathlib import Path

import yaml

from .calibration.identification import ORDERS
from .calibration.protocol import JOINTS, sha
from .device_identity import data_directory, require_unit
from .integration import baseline_path, original_gravity

SCHEMA = 'omy_sliding_friction_v2'
UNLOADED_PROTOCOL = 'omy_f3m_unloaded_v2'
CALIBRATE = 'ros2 launch open_manipulator_friction_compensation omy_f3m_calibrate.launch.py'


def resource_path(relative):
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('open_manipulator_friction_compensation')) / relative


def calibration_path():
    override = os.environ.get('OM_FRICTION_CALIBRATION_FILE')
    return (
        Path(override).expanduser().absolute()
        if override
        else data_directory() / 'current.yaml'
    )


def _vector(values, size, key):
    if (
        not isinstance(values, list)
        or len(values) != size
        or any(type(x) not in (int, float) or not math.isfinite(x) for x in values)
    ):
        raise ValueError(f'{key} requires {size} finite numbers')
    return list(map(float, values))


def compensation_settings(settings):
    try:
        user = settings['friction_compensation_controller']['ros__parameters']
    except (KeyError, TypeError) as exc:
        raise ValueError('Expected friction_compensation_controller.ros__parameters') from exc
    if not isinstance(user, dict) or set(user) != {'compensation_ratios', 'dither_enabled'}:
        raise ValueError('Specify only compensation_ratios and dither_enabled')
    if type(user['dither_enabled']) is not bool:
        raise ValueError('dither_enabled must be YAML true or false')
    values = _vector(user['compensation_ratios'], len(JOINTS), 'compensation_ratios')
    if min(values) < 0 or max(values) > 1:
        raise ValueError('Use compensation ratios between zero and one')
    return values, user['dither_enabled']


def table_parameters(models):
    """Allow only table data to become ROS parameters. Structure and units are fixed."""
    if set(models) != set(JOINTS):
        raise ValueError('Require exactly six joints in one calibration')
    params = {}
    for name in JOINTS:
        model = models[name]
        prefix = 'friction.' + name + '.'
        n = 1
        for key, minimum in (('speeds_rad_s', 2), ('gravity_nm', 1)):
            values = _vector(model[key], len(model[key]), key)
            if (
                len(values) < minimum
                or any(a >= b for a, b in zip(values, values[1:]))
                or (key == 'speeds_rad_s' and values[0] <= 0)
            ):
                raise ValueError(f'{name} invalid {key}')
            n *= len(values)
            params[prefix + key] = values
        for direction in ('positive', 'negative'):
            row = model[direction]
            table = _vector(row['table_nm'], n, name)
            if min(table) < 0:
                raise ValueError(f'{name} expected nonnegative resistance magnitudes')
            params[prefix + direction + '.table_nm'] = table
            params[prefix + direction + '.ripple_nm'] = _vector(
                row['ripple_nm'], 2 * len(ORDERS), name
            )
    return params


def _mock_calibration():
    """Zero sliding tables for a new installation's hardware-free interface check."""
    row = {'table_nm': [0.0, 0.0], 'ripple_nm': [0.0] * (2 * len(ORDERS))}
    model = {
        'speeds_rad_s': [0.04, 0.3],
        'gravity_nm': [0.0],
        'positive': row,
        'negative': row,
    }
    return {
        'schema': SCHEMA,
        'source': 'mock',
        'robot_unit': 'MOCK',
        'models': {j: model for j in JOINTS},
    }


def _matches_baseline(recorded):
    # The original F3M receipt covered the entire manager file. Accept that
    # exact revision only while the extracted gravity section is unchanged.
    current = sha(baseline_path())
    return recorded == current or (
        recorded == '9cf263478214dfbb10a18fcf5ed08640e9f2d7ea1c8a23c1e216c98b52faa3c2'
        and current == 'b4650ac2caae19d39517b8d399621ecd146b34a7fa73f1bec8cec709f472bde1'
    )


def load_runtime_calibration(path=None, *, hardware=True):
    if not path:
        if not hardware and not os.environ.get('OM_FRICTION_CALIBRATION_FILE'):
            print(
                'Mock hardware only. Using zero friction tables for interface checks.',
                flush=True,
            )
            return _mock_calibration()
        path = calibration_path()
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f'No calibration at {path}. Run {CALIBRATE} first.')
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or data.get('schema') != SCHEMA:
        raise ValueError(f'Incompatible friction model. Run {CALIBRATE} on the unloaded arm.')
    if data.get('source') == 'hardware':
        require_unit(data)
        receipt = json.loads((path.parent / 'unloaded.json').read_text())
        if (
            receipt.get('protocol') != UNLOADED_PROTOCOL
            or type(receipt.get('payload_mass_kg')) not in (int, float)
            or receipt['payload_mass_kg'] != 0.0
            or receipt.get('all_off_confirmed') is not True
            or receipt.get('sha256', {}).get('current.yaml') != sha(path)
            or data.get('validation_passed') is not True
            or not _matches_baseline(data.get('identity', {}).get('baseline_sha256'))
            or data.get('units') != 'joint_equivalent_Nm'
        ):
            raise ValueError(
                'Incomplete or inconsistent unloaded calibration or gravity configuration'
            )
    elif hardware or data.get('source') != 'mock':
        raise ValueError('Real controllers require a completed hardware calibration')
    table_parameters(data['models'])
    return data


def controller_parameters(data, ratios, *, hardware=True):
    if hardware and data.get('source') != 'hardware':
        raise ValueError('Cannot use mock coefficients on hardware')
    baseline = original_gravity(baseline_path())
    if (
        baseline['joints'] != JOINTS
        or baseline['command_interfaces'] != ['effort']
        or baseline['state_interfaces'] != ['position', 'velocity']
    ):
        raise ValueError('Unexpected OMY-F3M effort interfaces')
    params = {
        key: baseline[key] for key in ('joints', 'command_interfaces', 'state_interfaces')
    }
    for key in (
        'input_velocity_scaling_factors',
        'input_acceleration_scaling_factors',
        'torque_scaling_factors',
    ):
        params[key] = _vector(baseline.get(key, [1.0] * 6), 6, key)
    params.update(table_parameters(data['models']))
    for i, name in enumerate(JOINTS):
        params[f'friction.{name}.fraction'] = float(ratios[i])
    params['require_motor_ready'] = True
    return params
