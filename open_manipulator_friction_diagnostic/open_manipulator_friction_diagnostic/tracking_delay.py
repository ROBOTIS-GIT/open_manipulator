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

"""Measure command-to-position lag from the first slow sweeps in this run."""

from collections import deque

import numpy as np


def at(reference, t, delays):
    # Search all six times together. This does not copy the whole trajectory at
    # 400 Hz, unlike repeatedly interpolating strided columns with np.interp.
    times = t - delays
    indices = np.clip(np.searchsorted(reference['t'], times), 1, len(reference['t']) - 1)
    fraction = np.clip(
        (times - reference['t'][indices - 1])
        / (reference['t'][indices] - reference['t'][indices - 1]),
        0,
        1,
    )
    joints = np.arange(6)
    return reference['q'][indices - 1, joints] + fraction * (
        reference['q'][indices, joints] - reference['q'][indices - 1, joints]
    )


class CollectionTrackingDelay:
    """
    Freeze each axis's host-position lag from this run's slow bidirectional moves.

    No extra motion, firmware changes or current-sensor correction. Once frozen,
    high-speed errors cannot change the delay and still face the 0.08 rad check.
    """

    def __init__(self, metadata, reference):
        self.reference = reference
        self.delays = np.zeros(6)
        self.results = {}
        self.windows = [[] for _ in range(6)]
        self.samples = []
        self.pending = deque(
            {
                'joint': s['joint'],
                'speed': s['speed_rad_s'],
                'begin': float(reference['t'][s['start']]) + 0.5,
                'end': float(reference['t'][s['stop']]) - 0.05,
            }
            for s in metadata['segments']
            if s['phase'] == 'steady' and 0.1 - 1e-9 <= abs(s['speed_rad_s']) <= 0.3 + 1e-9
        )

    def observe(self, t, position):
        while self.pending:
            window = self.pending[0]
            j = window['joint']
            if j in self.results:
                self.pending.popleft()
                continue
            if t < window['begin']:
                return
            if t <= window['end']:
                self.samples.append((t, position[j]))
                return
            self.pending.popleft()
            samples = np.asarray(self.samples)
            self.samples = []
            if (
                len(samples) < 100
                or samples[-1, 0] - samples[0, 0] < 0.5
                or samples[0, 0] > window['begin'] + 0.05
                or samples[-1, 0] < window['end'] - 0.05
            ):
                raise ValueError(f'joint{j + 1}: missing position-lag measurement window')
            times, q = samples.T
            speed = window['speed']
            slope = float(np.polyfit(times - times[0], q, 1)[0])
            if abs(slope / speed - 1) > 0.01:
                raise ValueError(
                    f'joint{j + 1}: speed {slope:.5f} differs from {speed:.5f} rad/s'
                )
            rt, rq = self.reference['t'], self.reference['q'][:, j]
            delay = float(np.median((np.interp(times, rt, rq) - q) / speed))
            residual = float(np.max(abs(q - np.interp(times - delay, rt, rq))))
            if not 0 <= delay <= 0.1 or residual > 0.01:
                raise ValueError(
                    f'joint{j + 1}: position lag outside 0–100 ms or inconsistent motion'
                )
            self.windows[j].append(
                dict(window, measured_speed_rad_s=slope, delay_s=delay, residual_rad=residual)
            )
            speeds = {round(w['speed'], 6) for w in self.windows[j]}
            if len({v for v in speeds if v > 0 and -v in speeds}) < 2:
                continue
            delays = [w['delay_s'] for w in self.windows[j]]
            if np.ptp(delays) > 0.01:
                raise ValueError(
                    f'joint{j + 1}: direction/speed-dependent lag is inconsistent'
                )
            self.delays[j] = float(np.median(delays))
            self.results[j] = {
                'delay_s': self.delays[j],
                'frozen_at_s': t,
                'windows': self.windows[j],
            }

    def report(self):
        return {
            'schema': 'collection_position_tracking_delay_v1',
            'joints': {str(j + 1): r for j, r in self.results.items()},
            'delays_s': self.delays.tolist(),
            'current_sensor_timing_identified': False,
            'firmware_settings_changed': False,
            'residual_tracking_tolerance_rad': 0.08,
            'scope': 'This run only. Freeze the delay before high-speed checks.',
        }
