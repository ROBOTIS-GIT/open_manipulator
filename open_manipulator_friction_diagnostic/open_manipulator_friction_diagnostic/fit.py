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

"""Direction-specific steady resistance measurements from the assembled F3M."""

import json
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

from .acquisition_timing import AcquisitionTiming
from .integration import original_gravity
from .protocol import JOINTS
from .settling import replay


def validate_log(meta, data):
    t = np.asarray(data['t'])
    if (
        t.ndim != 1
        or len(t) < 100
        or any(data[k].shape != (len(t), 6) for k in ('q', 'v', 'effort'))
    ):
        raise ValueError('Incomplete position/velocity/joint-equivalent effort arrays')
    if any(not np.isfinite(data[k]).all() for k in ('t', 'q', 'v', 'effort')):
        raise ValueError('Nonfinite measurements')
    if t[0] > 0.1 or not meta['duration_s'] - 0.1 <= t[-1] <= meta['duration_s'] + 0.2:
        raise ValueError('Incomplete or mismatched collection')
    AcquisitionTiming(meta).check(t)
    if np.any(np.max(abs(data['q']), axis=0) > np.asarray(meta['motion_limits_rad']) + 0.02):
        raise ValueError('Measured excursion outside protocol')
    if not replay(meta, data)['passed']:
        raise ValueError('Mechanical rest checks failed')


class Gravity:
    """Static URDF effort at each measured configuration, including fixed tooling."""

    def __init__(self, urdf, baseline):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(str(urdf))
        self.data = self.model.createData()
        self.q = pin.neutral(self.model)
        self.scale = original_gravity(baseline).get('torque_scaling_factors', [1.0] * 6)
        joints = [self.model.joints[self.model.getJointId(name)] for name in JOINTS]
        self.iq = [j.idx_q for j in joints]
        self.iv = [j.idx_v for j in joints]

    def __call__(self, joint, positions):
        result = np.empty(len(positions))
        for i, q in enumerate(positions):
            self.q[self.iq] = q
            g = self.pin.computeGeneralizedGravity(self.model, self.data, self.q)
            result[i] = g[self.iv[joint]] * self.scale[joint]
        return result


def align_configuration(t, q, tau, delay):
    """
    Express every coordinate at the same effort-channel response time.

    Forward filtering avoids deconvolution. For a moving joint's effort use
    that channel's timing for the entire configuration, including held joints.
    """
    t, q = np.asarray(t), np.asarray(q)
    if (
        t.ndim != 1
        or len(t) < 2
        or q.ndim not in (1, 2)
        or q.shape[0] != len(t)
        or not np.isfinite(t).all()
        or not np.isfinite(q).all()
        or np.any(np.diff(t) <= 0)
        or not np.isfinite([tau, delay]).all()
        or tau < 0
        or delay < 0
    ):
        raise ValueError('Invalid configuration stream or effort-channel timing')
    if tau == 0 and delay == 0:
        return q
    values = q[:, None] if q.ndim == 1 else q
    if tau == 0:
        aligned = np.column_stack([np.interp(t - delay, t, col) for col in values.T])
    else:
        step = np.median(np.diff(t))
        uniform = np.arange(t[0], t[-1] + step / 2, step)
        position = np.column_stack([np.interp(uniform, t, col) for col in values.T])
        decay = np.exp(-step / tau)
        position, _ = lfilter(
            [1 - decay], [1, -decay], position, axis=0, zi=decay * position[:1]
        )
        aligned = np.column_stack([np.interp(t - delay, uniform, col) for col in position.T])
    return aligned[:, 0] if q.ndim == 1 else aligned


def interval_means(x, y, bins=96):
    """Integrate a piecewise linear trace into equal angular bins."""
    edges = np.linspace(x[0], x[-1], bins + 1)
    knots = np.union1d(x, edges)
    values = np.interp(knots, x, y)
    area = np.r_[0.0, np.cumsum(np.diff(knots) * (values[:-1] + values[1:]) * 0.5)]
    return np.diff(area[np.searchsorted(knots, edges)]) / np.diff(edges)


def measure_segment(t, positions, velocities, effort, aligned, joint, speed, gravity):
    """Use all samples in one steady window. No opposite trace enters this estimate."""
    q = positions[:, joint]
    other = np.arange(6) != joint
    if len(t) < 20 or np.ptp(t) < 0.25:
        raise ValueError(f'J{joint + 1} has insufficient steady samples')
    measured = np.polyfit(t - t[0], q, 1)[0]
    travel = np.sign(speed) * np.diff(q)
    if (
        abs(measured - speed) > max(0.0001, abs(speed) * 0.1)
        or -np.minimum(travel, 0).sum() > 0.01 * abs(travel).sum()
        or np.max(np.ptp(positions[:, other], axis=0)) > 0.003
        or np.max(abs(np.mean(velocities[:, other], axis=0))) > 0.003
    ):
        raise ValueError(f'J{joint + 1} inconsistent settled motion at {speed} rad/s')
    x, inverse, counts = np.unique(aligned[:, joint], return_inverse=True, return_counts=True)
    if len(x) < 20 or x[-1] - x[0] < abs(speed) * 0.25:
        raise ValueError(f'J{joint + 1} has insufficient angular coverage')

    def means(samples):
        return interval_means(x, np.bincount(inverse.ravel(), weights=samples) / counts)

    pose = np.column_stack([means(col) for col in aligned.T])
    g = gravity(joint, pose)
    y = np.sign(speed) * (means(effort[:, joint]) - g)
    if not np.isfinite(y).all() or np.mean(y) <= 0:
        raise ValueError(f'J{joint + 1} invalid directional resistance')
    return {
        'joint': joint,
        'speed_rad_s': speed,
        'angle_rad': pose[:, joint].tolist(),
        'gravity_nm': g.tolist(),
        'resistance_nm': y.tolist(),
    }


def extract(folder, meta, baseline):
    folder = Path(folder)
    status = json.loads((folder / 'collection.json').read_text())
    if (
        status['source'] != 'hardware'
        or not status['completed']
        or status['failure']
        or status['plan_sha256'] != meta['sha256']
        or any((p / 'human_contact_review.json').exists() for p in (folder, folder.parent))
    ):
        raise ValueError('Require complete, no-contact position-mode data')
    data = dict(np.load(folder / 'measurements.npz'))
    return extract_measurements(meta, data, Gravity(folder / 'robot.urdf', baseline))


def extract_measurements(meta, data, gravity):
    validate_log(meta, data)
    c = meta['config']
    t = data['t']
    rows = []
    last = None
    for s in meta['segments']:
        if s['phase'] != 'steady':
            continue
        j = s['joint']
        timing = (c['current_filter_time_constant_s'][j], c['current_measurement_delay_s'][j])
        if timing != last:
            aligned = align_configuration(t, data['q'], *timing)
            last = timing
        start, end = np.array([s['start'], s['stop']]) * c['sample_period_s']
        settle = c['sensor_settling_s'][j]
        window = slice(*np.searchsorted(t, [start + settle, end - settle]))
        values = measure_segment(
            t[window],
            data['q'][window],
            data['v'][window],
            data['effort'][window],
            aligned[window],
            j,
            s['speed_rad_s'],
            gravity,
        )
        rows.append(dict(values, role=s['role'], group=s['group'], scan=s['scan']))
    return rows
