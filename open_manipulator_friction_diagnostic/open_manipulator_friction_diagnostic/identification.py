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

"""Fit one bounded interpolator per direction. Only steady scans enter the fit."""

from collections import Counter

import numpy as np

from .protocol import JOINTS

# Fixed spatial harmonics of the 99:1 transmission. No per-unit frequency search.
ORDERS = (1, 2, 4, 20)


def _angular(angle, speed, *, binned=False):
    q = np.atleast_1d(angle)
    frequencies = 99.0 * np.array(ORDERS)
    phase = np.outer(q, frequencies)
    # Fade out the highest order earlier to avoid a high-frequency drive command.
    gain = np.full(len(ORDERS), np.clip((0.3 - abs(speed)) / 0.2, 0.0, 1.0))
    gain[-1] = np.clip((0.07 - abs(speed)) / 0.03, 0.0, 1.0)
    if binned:
        # The measured response is an interval mean. Integrate the regressors
        # over the same interval rather than fitting aliased bin-centre values.
        width = (q[-1] - q[0]) / (len(q) - 1)
        gain *= np.sinc(frequencies * width / (2 * np.pi))
    return np.stack((np.cos(phase) * gain, np.sin(phase) * gain), axis=2).reshape(len(q), -1)


def _weights(values, knots):
    """Linear interpolation with constant endpoints, including a one-column table."""
    return np.stack([np.interp(values, knots, row) for row in np.eye(len(knots))], axis=-1)


def _coordinates(joint, rows):
    # Use signed *static* arm gravity as a posture coordinate only where
    # the scans span appreciable torque. The other axes have a speed curve.
    if joint not in (1, 2, 3):
        return [0.0]
    scale = max(np.max(np.abs(row['gravity_nm'])) for row in rows)
    if not np.isfinite(scale) or scale < 1.0:
        raise ValueError(f'J{joint + 1} insufficient gravity coverage')
    # J2 has both fine central scans and long excursions. J3 spans the
    # load range in a single scan. The wrist has only three distinct loads.
    if joint == 1:
        grid = [-1.0, -0.8, -0.5, -0.2, -0.08, 0.0, 0.08, 0.2, 0.5, 0.8, 1.0]
    else:
        grid = np.linspace(-1.0, 1.0, 7 if joint == 2 else 3)
    return (np.array(grid) * scale).tolist()


def _direction(rows, speeds, gravity):
    nv, ng = len(speeds), len(gravity)
    design, values = [], []
    for row in rows:
        speed = abs(row['speed_rad_s'])
        y = np.asarray(row['resistance_nm'])
        # One vote per scan, independent of duration, timing and encoder density.
        matrix = np.zeros((len(y), nv, ng))
        matrix[:, speeds.index(speed), :] = _weights(row['gravity_nm'], gravity)
        x = np.column_stack(
            (matrix.reshape(len(y), -1), _angular(row['angle_rad'], speed, binned=True))
        )
        design.append(x / np.sqrt(len(y)))
        values.append(y / np.sqrt(len(y)))

    # Smooth neighbouring table slopes, particularly where only a few
    # speeds traverse the full range of gravity. Regularize the Fourier terms.
    nr = 2 * len(ORDERS)
    basis = np.eye(nv * ng + nr)
    design.append(np.sqrt(0.1) * basis[-nr:])
    if ng > 1:
        table = basis[:-nr].reshape(nv, ng, -1)
        change = np.diff(table, axis=1)
        slopes = change / (np.diff(gravity)[None, :, None] / gravity[-1])
        mixed = np.diff(change, axis=0).reshape(-1, len(basis))
        curve = np.diff(slopes, axis=1).reshape(-1, len(basis))
        design.extend([np.sqrt(0.15 if ng == 3 else 0.01) * mixed, np.sqrt(0.001) / 3 * curve])
    a = np.vstack(design)
    b = np.concatenate(values)
    solution, _, rank, _ = np.linalg.lstsq(a, np.pad(b, (0, len(a) - len(b))), rcond=None)
    if rank != a.shape[1] or not np.isfinite(solution).all():
        raise ValueError('Friction table is underdetermined')
    return {
        'table_nm': np.maximum(solution[:-nr], 0.0).tolist(),
        'ripple_nm': solution[-nr:].tolist(),
    }


def fit_axis(joint, rows):
    if not rows or any(row['role'] != 'fit' or row['joint'] != joint for row in rows):
        raise ValueError('Fit one joint using only its designated calibration scans')
    speeds = sorted({abs(row['speed_rad_s']) for row in rows})
    if len(speeds) < 2 or speeds[0] <= 0:
        raise ValueError('Insufficient speed coverage')
    gravity = _coordinates(joint, rows)
    result = {'speeds_rad_s': speeds, 'gravity_nm': gravity}
    for name, sign in (('positive', 1), ('negative', -1)):
        subset = [r for r in rows if r['speed_rad_s'] * sign > 0]
        if {abs(r['speed_rad_s']) for r in subset} != set(speeds):
            raise ValueError(f'J{joint + 1} incomplete {name} speed coverage')
        result[name] = _direction(subset, speeds, gravity)
    return result


def predict(model, angle, speed, gravity, *, binned=False):
    """Unscaled resistance magnitude at steady speed, matching the C++ lookup."""
    v, g = model['speeds_rad_s'], model['gravity_nm']
    direction = model['positive' if speed > 0 else 'negative']
    table = np.asarray(direction['table_nm']).reshape(len(v), len(g))
    mean = _weights(gravity, g) @ (_weights(abs(speed), v) @ table)
    ripple = _angular(angle, speed, binned=binned) @ direction['ripple_nm']
    return mean + np.clip(ripple, -0.25 * mean, 0.25 * mean)


def _review(model, row, ratio):
    y = np.asarray(row['resistance_nm'])
    p = predict(model, row['angle_rad'], row['speed_rad_s'], row['gravity_nm'], binned=True)
    residual = y - ratio * p
    rms_before = float(np.sqrt(np.mean(y * y)))
    rms_after = float(np.sqrt(np.mean(residual**2)))
    excess = float(np.mean(np.maximum(-residual, 0.0)))
    # Screen for net assistance and excess work, independently for each sign.
    # This is a steady-state proxy check, not a closed-loop stability test.
    passed = (
        np.mean(y) > 0 and rms_after <= 0.75 * rms_before and excess <= 0.08 + 0.1 * np.mean(y)
    )
    return {
        'speed_rad_s': row['speed_rad_s'],
        'uncompensated_rms_nm': rms_before,
        'compensated_rms_nm': rms_after,
        'mean_excess_nm': excess,
        'mean_resistance_nm': float(np.mean(y)),
        'passed': bool(passed),
    }


def identify(rows, config, ratios):
    """Use reserved postures only to accept or reject the fitted tables."""
    expected = Counter(
        (role, index, scan, axis - 1, sign * speed)
        for role in ('fit', 'validation')
        for index, (axis, _, *scans) in enumerate(config[role])
        for scan, (speed, _) in enumerate(scans)
        for sign in (1, -1)
    )
    measured = Counter(
        (r['role'], r['group'], r['scan'], r['joint'], r['speed_rad_s']) for r in rows
    )
    if measured != expected:
        raise ValueError('Missing, repeated or unexpected scan')
    for row in rows:
        arrays = np.array([row[k] for k in ('angle_rad', 'gravity_nm', 'resistance_nm')])
        if (
            arrays.shape != (3, 96)
            or not np.isfinite(arrays).all()
            or np.any(np.diff(arrays[0]) <= 0)
            or np.mean(arrays[2]) <= 0
        ):
            raise ValueError('Invalid scan data')
    models, validation = {}, {}
    for joint, name in enumerate(JOINTS):
        local = [r for r in rows if r['joint'] == joint]
        model = fit_axis(joint, [r for r in local if r['role'] == 'fit'])
        models[name] = model
        validation[name] = [
            _review(model, r, ratios[joint]) for r in local if r['role'] == 'validation'
        ]
    passed = all(checks and all(r['passed'] for r in checks) for checks in validation.values())
    return models, {'passed': passed, 'per_joint': validation, 'compensation_ratios': ratios}
