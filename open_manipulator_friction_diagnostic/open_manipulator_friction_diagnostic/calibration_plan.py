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

"""Build and verify the fixed part of a single OMY-F3M calibration."""

import json
from pathlib import Path

import numpy as np

from .automatic_motion import generate
from .generalization_motion import sources
from .geometry_cache import review
from .integration import fingerprint, verify_current_units
from .protocol import config, sha, validate_urdf_plan
from .trajectory_transport import compact_points


def prepare_session(recipe, folder, urdf, baseline):
    c = config(recipe)
    verify_current_units(c)
    meta, data = generate(c)
    validate_urdf_plan(data, urdf)
    anchors = [s[key] for s in meta['segments'] for key in ('start', 'stop')]
    _, transport = compact_points(
        data, anchors, acceleration_limit=c['max_acceleration_rad_s2']
    )
    if max(transport['max_continuous_speed_rad_s']) > c['max_velocity_rad_s'] + 1e-9:
        raise ValueError('Cubic interpolation exceeds the configured velocity limit')
    folder = Path(folder)
    folder.mkdir(exist_ok=False, parents=True)
    robot = folder / 'robot.urdf'
    robot.write_text(urdf)
    geometry, cache = review(data, robot)
    if not geometry['passed']:
        raise ValueError(
            'The fixed trajectory failed self-collision or table clearance review'
        )
    np.savez_compressed(folder / 'trajectory.npz', **data)
    meta.update(
        sha256=sha(folder / 'trajectory.npz'),
        robot_fingerprint=fingerprint(urdf),
        baseline_sha256=sha(baseline),
        source_hashes=sources(),
    )
    (folder / 'plan.json').write_text(json.dumps(meta, indent=2, allow_nan=False))
    result = {
        'plan_sha256': sha(folder / 'plan.json'),
        'geometry': geometry,
        'geometry_cache': cache,
        'transport': transport,
        'duration_s': meta['duration_s'],
        'hardware_started': False,
        'scans': {
            role: sum(s['phase'] == 'steady' and s['role'] == role for s in meta['segments'])
            for role in ('fit', 'validation')
        },
    }
    (folder / 'motion_review.json').write_text(json.dumps(result, indent=2, allow_nan=False))
    return result


def load_reviewed(folder, baseline):
    meta = json.loads((folder / 'plan.json').read_text())
    report = json.loads((folder / 'motion_review.json').read_text())
    urdf = (folder / 'robot.urdf').read_text()
    if (
        report['geometry']['passed'] is not True
        or report['plan_sha256'] != sha(folder / 'plan.json')
        or meta['sha256'] != sha(folder / 'trajectory.npz')
        or meta['source_hashes'] != sources()
        or meta['robot_fingerprint'] != fingerprint(urdf)
        or meta['baseline_sha256'] != sha(baseline)
    ):
        raise ValueError('Calibration plan, geometry review, or gravity configuration changed')
    data = dict(np.load(folder / 'trajectory.npz'))
    validate_urdf_plan(data, urdf)
    return meta, data
