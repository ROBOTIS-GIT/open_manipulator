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

"""Separate measured-window quality from recovered transport gaps in transitions."""

import numpy as np

from .settling import windows


class AcquisitionTiming:
    def __init__(self, meta):
        dt = meta['config']['sample_period_s']
        # Protect the scans, starts, reversals and rest checks.
        self.required = [
            (s['start'] * dt, s['stop'] * dt) for s in meta['segments'] if s['joint'] >= 0
        ]
        self.required += [(w['begin'], w['end']) for w in windows(meta)]

    def allowed(self, before, after):
        gap = after - before
        if gap <= 0 or gap > 0.1:
            return False
        if gap <= 0.05:
            return True
        return not any(before <= end and after >= begin for begin, end in self.required)

    def check(self, times):
        differences = np.diff(times)
        if np.any(differences <= 0):
            raise ValueError('Nonmonotonic or stale measurements')
        for i in np.flatnonzero(differences > 0.05):
            if not self.allowed(times[i], times[i + 1]):
                raise ValueError(
                    'Nonmonotonic or stale measurements in required acquisition window'
                )
