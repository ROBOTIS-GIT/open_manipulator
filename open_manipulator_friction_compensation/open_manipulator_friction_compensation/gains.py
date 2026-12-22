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

"""Validate controller gain overrides before building a runtime document."""

import math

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
