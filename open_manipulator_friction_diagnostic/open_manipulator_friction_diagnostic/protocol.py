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

"""Shared units, kinematic checks and provenance for the OMY-F3M scan."""

import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .device_identity import robot_unit
from .device_settings import apply_settings
from .settling import validate_settings

JOINTS = [f'joint{i}' for i in range(1, 7)]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def config(path):
    settings = yaml.safe_load(Path(path).read_text())
    settings['robot_unit'] = robot_unit()
    c = apply_settings(settings)
    for key, maximum in (
        ('sample_period_s', 0.02),
        ('max_velocity_rad_s', 2.0),
        ('max_acceleration_rad_s2', 3.0),
        ('transfer_velocity_rad_s', 0.12),
        ('reposition_velocity_rad_s', 0.6),
    ):
        if not 0 < c[key] <= maximum:
            raise ValueError(f'Invalid trajectory setting {key}')
    if (
        not np.isfinite([c['ramp_s'], c['dwell_s']]).all()
        or min(c['ramp_s'], c['dwell_s']) <= 0
    ):
        raise ValueError('Invalid ramp or dwell')
    for field in (
        'current_measurement_delay_s',
        'current_filter_time_constant_s',
        'sensor_settling_s',
    ):
        values = np.asarray(c[field], dtype=float)
        if values.shape != (6,) or not np.isfinite(values).all() or min(values) < 0:
            raise ValueError(f'Invalid actuator timing {field}')
    if any(
        5 * tau + delay > hold
        for tau, delay, hold in zip(
            c['current_filter_time_constant_s'],
            c['current_measurement_delay_s'],
            c['sensor_settling_s'],
        )
    ):
        raise ValueError('Sensor timing exceeds settling window')
    validate_settings(c)
    return c


def validate_urdf_plan(data, urdf):
    root = ET.fromstring(urdf)
    t = data['t']
    if len(t) < 2 or not np.isfinite(t).all() or t[0] != 0 or np.any(np.diff(t) <= 0):
        raise ValueError('Invalid trajectory timestamps')
    for key in ('q', 'v', 'a'):
        if data[key].shape != (len(t), len(JOINTS)) or not np.isfinite(data[key]).all():
            raise ValueError('Invalid trajectory ' + key)
    for j, name in enumerate(JOINTS):
        limit = root.find(f"joint[@name='{name}']/limit")
        if (
            limit is None
            or np.min(data['q'][:, j]) < float(limit.get('lower'))
            or np.max(data['q'][:, j]) > float(limit.get('upper'))
            or np.max(abs(data['v'][:, j])) > float(limit.get('velocity'))
        ):
            raise ValueError(f'Trajectory outside URDF limits for {name}')


def smooth(x):
    return x * x * x * (10 + x * (-15 + 6 * x))
