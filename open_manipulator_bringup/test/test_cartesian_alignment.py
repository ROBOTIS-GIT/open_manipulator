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

import numpy as np

from open_manipulator_bringup.cartesian_leader_math import pose_gap
from open_manipulator_bringup.l100_cartesian_leader import CartesianSync
from open_manipulator_bringup.l100_impedance_leader import ReferenceSync


HELD = (np.zeros(3), np.array([0., 0., 0., 1.]))
GOAL = (np.array([.1, 0., 0.]), np.array([0., -math.sin(.3), 0., -math.cos(.3)]))


def test_joint_start_blends_from_reference_for_small_and_large_gaps():
    for delta in (.03, .6):
        sync = ReferenceSync(.3)
        held = [.1] * 6
        goal = [.1 + delta, .1 - delta] + [.1] * 4
        last = sync.target(0., goal, held)
        assert last == held and sync.phase == 'SYNCING'
        for i in range(1, 501):
            target = sync.target(i * .01, goal, last)
            assert -.0000001 <= target[0] - last[0] <= .002501
            assert abs(target[0] + target[1] - .2) < 1e-9
            last = target
        assert sync.phase == 'FOLLOWING' and last == goal
        assert sync.target(5.01, held, goal) == held


def test_cartesian_start_takes_short_rotation_and_limits_translation():
    sync = CartesianSync(.3)
    last = sync.target(0., GOAL, HELD)
    assert last is HELD and sync.phase == 'SYNCING'
    for i in range(1, 501):
        current = sync.target(i * .01, GOAL, last)
        distance, angle = pose_gap(current, last)
        assert distance <= .000501 and angle <= .002501
        assert abs(np.linalg.norm(current[1]) - 1.) < 1e-9
        assert pose_gap(current, HELD)[1] <= .600001
        last = current
    assert sync.phase == 'FOLLOWING' and last is GOAL


def test_moving_leader_cannot_skip_ramp_at_deadline():
    for sync, held, goal in (
        (ReferenceSync(.3), [0.] * 6, [.4] * 6),
        (CartesianSync(.3), HELD, GOAL),
    ):
        last = sync.target(0., held, held)
        for i in range(1, 100):
            last = sync.target(i * .01, held, held)
        for i in range(100, 401):
            current = sync.target(i * .01, goal, last)
            assert sync.travel_time(last, current) <= .01001
            last = current
        assert sync.phase == 'FOLLOWING' and last is goal


def test_timeout_discards_ramp_and_lost_tracking_requires_realign():
    for sync, held, goal in (
        (ReferenceSync(.3), [0.] * 6, [.4] * 6),
        (CartesianSync(.3), HELD, GOAL),
    ):
        assert sync.target(0., goal, held) is held
        assert sync.target(.5, held, goal) is goal
        for i in range(1, 501):
            sync.target(.5 + i * .01, held, held)
        assert sync.phase == 'FOLLOWING'
        assert sync.target(6., goal, held) is None
        assert sync.phase == 'ALIGN'
        assert sync.target(6.01, held, held) is held and sync.phase == 'SYNCING'
