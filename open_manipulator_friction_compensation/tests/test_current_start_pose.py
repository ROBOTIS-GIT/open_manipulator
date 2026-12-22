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

import math

from open_manipulator_friction_compensation.launch_support import start_guards
from open_manipulator_friction_compensation.runtime.drive_lifecycle import DriveLifecycle
import pytest


@pytest.mark.parametrize(
    'tolerance, angle, enables',
    [
        (math.radians(0.5), math.radians(0.49), True),
        (math.radians(0.5), math.radians(-0.51), False),
        (None, math.radians(-49.0), True),
    ],
)
def test_current_start_pose_checked_before_any_enable(tolerance, angle, enables):
    machine = DriveLifecycle('current', started_at=0.0, zero_start_tolerance_rad=tolerance)
    for tick in (1, 2):
        packet = {
            f'dxl{j}': {
                'Operating Mode': 0,
                'Bus Watchdog': 1,
                'Torque Enable': 0,
                'Controller State': 2,
                'Error Code': 0,
                'Goal Current': 0.0,
                'Goal Position': 0.0,
                'Present Position': angle if j == 3 else 0.0,
                'Realtime Tick': tick,
            }
            for j in range(1, 7)
        }
        machine.observe(packet, tick * 0.01)
    machine.command({f'joint{j}': 0.0 for j in range(1, 7)}, 0.02)
    if enables:
        assert machine.step(0.02) == tuple((j, True) for j in range(1, 7))
        assert machine.phase == 'enabling'
    else:
        assert machine.step(0.02) == ()
        assert machine.phase == 'stopped'
        assert 'zero-start tolerance' in machine.reason


@pytest.mark.parametrize('axis', range(1, 7))
@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize(
    'degrees, phase',
    [
        (0.4, 'running'),
        (0.5, 'running'),
        (0.501, 'running'),
        (2.0, 'running'),
        (5.0, 'running'),
        (5.001, 'stopping'),
        (float('nan'), 'stopping'),
    ],
)
def test_measured_pose_guard_through_last_enable_readback(
    degrees, phase, direction, axis
):
    last_position = math.radians(-49.0 + direction * degrees)
    start = math.radians(-49.0)
    machine = DriveLifecycle('current', started_at=0.0, **start_guards(True))
    for tick in range(1, 5):
        now = tick * 0.01
        active = tick >= 3
        rows = {
            f'dxl{j}': {
                'Operating Mode': 0,
                'Bus Watchdog': 1,
                'Torque Enable': int(active),
                'Controller State': 5 if active else 2,
                'Error Code': 0,
                'Goal Current': 0.2,
                'Goal Position': 0.0,
                'Present Position': (last_position if tick == 4 else start)
                if j == axis
                else 0.1,
                'Realtime Tick': tick,
            }
            for j in range(1, 7)
        }
        machine.observe(rows, now)
        machine.command({f'joint{j}': 0.2 for j in range(1, 7)}, now)
        requests = machine.step(now)
        if tick == 2:
            assert requests == tuple((j, True) for j in range(1, 7))
            assert machine.startup['measured_start_rad'][axis - 1] == start
            for joint, enabled in requests:
                machine.requested(joint, enabled, now)
    if degrees > 0.5:
        assert machine.startup['settling_peak_rad'][axis] == pytest.approx(
            last_position - start
        )
    else:
        assert 'settling_peak_rad' not in machine.startup
    assert machine.phase == phase
    if phase == 'stopping':
        assert f'J{axis}' in machine.reason
        assert requests == tuple((j, False) for j in range(1, 7))


@pytest.mark.parametrize(
    'before, after, expected',
    [(5.1, 5.1, 'stopped'), (3., 5.1, 'stopping'), (3., -3., 'stopping'), (3., 5., 'running')],
)
def test_handover_checks_both_position_hold_and_enable_baselines(before, after, expected):
    ready = [0., -1.57, 2.65, -1.08, 1.57, 0.]
    machine = DriveLifecycle('current', started_at=0., handover_pose=ready, **start_guards(True))
    for tick in range(1, 5):
        active = tick >= 3
        drift = math.radians(after if tick == 4 else before)
        packet = {
            f'dxl{j}': {
                'Operating Mode': 0, 'Bus Watchdog': 1, 'Torque Enable': int(active),
                'Controller State': 5 if active else 2, 'Error Code': 0,
                'Goal Current': 0., 'Goal Position': 0., 'Realtime Tick': tick,
                'Present Position': q + (drift if j == 3 else 0.),
            }
            for j, q in enumerate(ready, 1)
        }
        now = tick * .01
        machine.observe(packet, now)
        machine.command({f'joint{j}': 0. for j in range(1, 7)}, now)
        for joint, enable in machine.step(now):
            assert not enable or before <= 5.
            machine.requested(joint, enable, now)
        if machine.phase == 'stopped':
            break
    assert machine.phase == expected
    if expected != 'running':
        assert 'J3' in machine.reason
