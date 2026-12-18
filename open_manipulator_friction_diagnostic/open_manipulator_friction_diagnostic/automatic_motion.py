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

"""Offline, single-axis velocity scans for an assembled, unloaded F3M."""

from pathlib import Path

import numpy as np

from .generalization_motion import check_geometry
from .protocol import JOINTS, smooth, validate_urdf_plan


def transfer_plan(start, target, c, *, local=False):
    delta = np.asarray(target) - start
    distance = float(max(abs(delta)))
    dt = c['sample_period_s']
    speed = c['reposition_velocity_rad_s' if local else 'transfer_velocity_rad_s']
    duration = max(
        1.5 if local else 5.0,
        1.9 * distance / speed,
        np.sqrt(6 * distance / c['max_acceleration_rad_s2']),
    )
    t = np.arange(int(np.ceil(duration / dt)) + 1) * dt
    x = t / t[-1]
    q = start + smooth(x)[:, None] * delta
    v = (30 * x * x * (1 - x) ** 2 / t[-1])[:, None] * delta
    a = (60 * x * (1 - x) * (1 - 2 * x) / t[-1] ** 2)[:, None] * delta
    return {'t': t, 'q': q, 'v': v, 'a': a}


def reviewed_homing(q, velocity, c, urdf_path):
    """Review the actual measured start before any torque enable request."""
    q, velocity = np.asarray(q, float), np.asarray(velocity, float)
    if (
        q.shape != (6,)
        or velocity.shape != (6,)
        or not np.isfinite([q, velocity]).all()
        or max(abs(velocity)) > 0.01
    ):
        raise ValueError('Measured start must be finite and stationary')
    data = transfer_plan(q, np.zeros(6), c)
    validate_urdf_plan(data, Path(urdf_path).read_text())
    geometry = check_geometry(data['q'], urdf_path)
    if not geometry['passed']:
        raise ValueError('Actual-start homing fails self/table clearance')
    return data, {
        'start_region': 'sampled_geometry_reviewed_current_pose',
        'start_rad': q.tolist(),
        'target_rad': [0.0] * 6,
        'duration_s': float(data['t'][-1]),
        'geometry': geometry,
        'maximum_velocity_rad_s': float(np.max(abs(data['v']))),
    }


def check_schedule(c):
    """Reserve entire held configurations, including all speeds and signs."""
    fit = {j: [] for j in range(6)}
    for role in ('fit', 'validation'):
        covered = set()
        for axis, pose, *scans in c[role]:
            if type(axis) is not int or axis not in range(1, 7) or not scans:
                raise ValueError('Specify an arm axis and at least one scan')
            j = axis - 1
            q = np.asarray(pose, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                raise ValueError('Expected a finite six-axis centre')
            for speed, travel in scans:
                if (
                    not np.isfinite([speed, travel]).all()
                    or not 0.001 <= speed <= c['max_velocity_rad_s']
                    or not 0.022 <= travel <= 3.2
                ):
                    raise ValueError('Invalid scan speed or travel')
            other = np.delete(q, j)
            if role == 'fit':
                fit[j].append(other)
            elif any(max(abs(other - p)) < 0.01 for p in fit[j]):
                raise ValueError(f'J{axis} validation posture overlaps fitting')
            covered.add(j)
        if covered != set(range(6)):
            raise ValueError(f'Incomplete six-axis {role} schedule')


def generate(c):
    """Connect scans with bounded, stopped transfers through the reviewed waypoints."""
    check_schedule(c)
    dt = c['sample_period_s']
    current = np.zeros(6)
    segments, positions, velocities = [], [], []
    index = 0

    def add(q, v, phase, **tags):
        nonlocal current, index
        if len(q) < 2 or not np.allclose(q[0], current, atol=1e-10, rtol=0):
            raise ValueError('Discontinuous scan')
        start = index
        index += len(q) - 1
        positions.append(q[:-1])
        velocities.append(v[:-1])
        current = q[-1].copy()
        segments.append(dict(start=start, stop=index, phase=phase, **tags))

    def move(q, *, local=False):
        if max(abs(current - q)) > 1e-9:
            path = transfer_plan(current, q, c, local=local)
            add(path['q'], path['v'], 'transition', joint=-1)

    def hold():
        q = np.tile(current, (int(np.ceil(c['dwell_s'] / dt)) + 1, 1))
        add(q, np.zeros_like(q), 'hold', joint=-1)

    def ticks(seconds):
        return int(np.ceil(seconds / dt))

    def scan(j, speed, ramp, plateau, role, group, scan_id):
        if segments[-1]['phase'] != 'hold':
            hold()
        for phase, steps in [('start', ramp), ('steady', plateau), ('stop', ramp)]:
            t = np.arange(steps + 1) * dt
            x, dx = t, np.ones_like(t)
            if phase != 'steady':
                sign = -1 if phase == 'start' else 1
                x = 0.5 * (t + sign * t[-1] / np.pi * np.sin(np.pi * t / t[-1]))
                dx = 0.5 * (1 + sign * np.cos(np.pi * t / t[-1]))
            q = np.tile(current, (steps + 1, 1))
            v = np.zeros_like(q)
            q[:, j] += speed * x
            v[:, j] = speed * dx
            add(q, v, phase, joint=j, speed_rad_s=speed, role=role, group=group, scan=scan_id)
        hold()

    hold()
    for role in ('fit', 'validation'):
        for group, (axis, pose, *scans) in enumerate(c[role]):
            j = axis - 1
            centre = np.asarray(pose, dtype=float)
            move(centre)
            for scan_id, (speed, travel) in enumerate(scans):
                ramp = ticks(
                    max(c['ramp_s'], np.pi * speed / (2 * c['max_acceleration_rad_s2']))
                )
                settling = 2 * c['sensor_settling_s'][j]
                forward = ticks(max(1.5, settling + travel / speed))
                # Keep the second trace shorter. Fit each direction at its own
                # measured positions, with no equal-angle subtraction or pairing.
                reverse = ticks(settling + 0.8 * (forward * dt - settling))
                start = centre.copy()
                start[j] -= speed * dt * (ramp + forward) / 2
                move(start, local=True)
                scan(j, speed, ramp, forward, role, group, scan_id)
                scan(j, -speed, ramp, reverse, role, group, scan_id)
            move(centre, local=True)
    move(np.zeros(6))
    hold()

    q = np.vstack(positions + [current[None]])
    v = np.vstack(velocities + [np.zeros((1, 6))])
    a = np.gradient(v, dt, axis=0, edge_order=2)
    if (
        np.max(abs(v)) > c['max_velocity_rad_s'] + 1e-7
        or np.max(abs(a)) > c['max_acceleration_rad_s2'] + 1e-7
    ):
        raise ValueError('Scan exceeds velocity or acceleration limits')
    meta = {
        'config': c,
        'joints': JOINTS,
        'duration_s': float(index * dt),
        'segments': segments,
        'motion_limits_rad': np.max(abs(q), axis=0).tolist(),
    }
    return meta, {'t': np.arange(index + 1) * dt, 'q': q, 'v': v, 'a': a}
