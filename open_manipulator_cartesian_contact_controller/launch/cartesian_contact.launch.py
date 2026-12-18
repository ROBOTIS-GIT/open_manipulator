#!/usr/bin/env python3
#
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

"""Cartesian contact response with calibrated friction."""

from open_manipulator_friction_diagnostic.follower_launch import follower_launch


def generate_launch_description():
    return follower_launch(
        'cartesian_contact',
        'CartesianContactController',
        qp=True,
        vectors={
            'nominal.stiffness',
            'nominal.damping',
            'nominal.mass',
            'inner.stiffness',
            'inner.damping',
            'contact.task_wrench',
            'contact.correction_wrench',
            'contact.motion_wrench',
            'contact.nominal_error',
        },
        scalars={'task.publish_rate_hz'},
        links={'task.root_link', 'task.tip_link'},
    )
