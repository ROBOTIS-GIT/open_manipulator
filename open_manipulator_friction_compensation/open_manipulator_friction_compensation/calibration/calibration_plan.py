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

"""Stage a previously reviewed F3M scan or check a new one before motor startup."""

import json
from pathlib import Path

import numpy as np

from .generalization_motion import sources
from .geometry_cache import passed, reuse_scan, save_scan, scan_inputs
from .protocol import config, sha
from ..device_identity import data_directory
from ..integration import fingerprint, verify_current_units


def _review_scan(c, robot, inputs, archive, reason):
    from .automatic_motion import generate
    from .generalization_motion import check_geometry
    from .protocol import validate_urdf_plan
    from .trajectory_transport import compact_points

    meta, data = generate(c)
    print(f"Checking {len(data['q'])} OMY path samples ({reason}).", flush=True)
    validate_urdf_plan(data, robot.read_text())
    anchors = [s[key] for s in meta['segments'] for key in ('start', 'stop')]
    sent, transport = compact_points(
        data, anchors, acceleration_limit=c['max_acceleration_rad_s2']
    )
    if max(transport['max_continuous_speed_rad_s']) > c['max_velocity_rad_s'] + 1e-9:
        raise ValueError('Cubic interpolation exceeds the configured velocity limit')
    geometry = check_geometry(data['q'], robot)
    if not passed(geometry, len(data['q'])):
        raise ValueError('Fixed scan failed the self-collision or table clearance check')
    if inputs != scan_inputs(c, robot):
        raise ValueError('Robot geometry changed during the scan review')

    # Store the exact measurement reference and the knots sent to ros2_control.
    del meta['config']
    np.savez_compressed(
        archive, metadata=json.dumps(meta, separators=(',', ':'), allow_nan=False),
        t=data['t'], q=data['q'], goal_t=sent['t'], goal_q=sent['q'], goal_v=sent['v'],
    )
    return {
        'inputs': inputs, 'sha256': sha(archive), 'geometry': geometry, 'transport': transport,
    }


def prepare_session(recipe, folder, urdf, baseline):
    """Check the fixed path once per geometry. Always review actual-start homing separately."""
    c = config(recipe)
    verify_current_units(c)
    folder = Path(folder)
    folder.mkdir(exist_ok=False, parents=True)
    robot = folder / 'robot.urdf'
    robot.write_text(urdf)
    archive = folder / 'trajectory.npz'
    cache = data_directory(c['robot_unit']) / 'reviewed_scan'
    inputs = scan_inputs(c, robot)
    report, reason = reuse_scan(cache, inputs, archive)
    if report is None:
        report = _review_scan(c, robot, inputs, archive, reason)
        save_scan(cache, archive, report)
    else:
        print('Reusing the last reviewed OMY scan.', flush=True)
    with np.load(archive, allow_pickle=False) as saved:
        meta = json.loads(saved['metadata'].item())
    meta.update(
        config=c, sha256=report['sha256'], robot_fingerprint=fingerprint(urdf),
        baseline_sha256=sha(baseline), source_hashes=sources(),
    )
    plan = folder / 'plan.json'
    plan.write_text(json.dumps(meta, indent=2, allow_nan=False))
    report.update(plan_sha256=sha(plan), duration_s=meta['duration_s'])
    (folder / 'motion_review.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


def load_reviewed(folder, baseline):
    meta = json.loads((folder / 'plan.json').read_text())
    report = json.loads((folder / 'motion_review.json').read_text())
    urdf = (folder / 'robot.urdf').read_text()
    if (
        report['geometry']['passed'] is not True
        or report['inputs'] != scan_inputs(meta['config'], folder / 'robot.urdf')
        or report['plan_sha256'] != sha(folder / 'plan.json')
        or meta['sha256'] != report['sha256']
        or meta['sha256'] != sha(folder / 'trajectory.npz')
        or meta['source_hashes'] != sources()
        or meta['robot_fingerprint'] != fingerprint(urdf)
        or meta['baseline_sha256'] != sha(baseline)
    ):
        raise ValueError('Calibration plan, geometry review, or gravity configuration changed')
    with np.load(folder / 'trajectory.npz', allow_pickle=False) as saved:
        data = {key: saved[key] for key in ('t', 'q', 'goal_t', 'goal_q', 'goal_v')}
    return meta, data
