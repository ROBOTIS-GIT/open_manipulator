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

"""Remember only the last successfully reviewed scan for each F3M."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

import numpy as np

from .protocol import JOINTS, sha


def _digest(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    ).hexdigest()


def _mesh_path(filename, urdf_path):
    uri = urlparse(filename)
    if uri.scheme == 'package':
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory(uri.netloc)) / unquote(uri.path.lstrip('/'))
    if uri.scheme == 'file' and uri.netloc in ('', 'localhost'):
        return Path(unquote(uri.path))
    if uri.scheme:
        raise ValueError('Unsupported collision mesh URI: ' + filename)
    path = Path(filename)
    return path if path.is_absolute() else urdf_path.parent / path


def scan_inputs(config, urdf_path):
    """Only properties affecting motion, joint limits and collision geometry."""
    recipe = {k: config[k] for k in (
        'sample_period_s', 'ramp_s', 'dwell_s', 'transfer_velocity_rad_s',
        'reposition_velocity_rad_s', 'max_velocity_rad_s', 'max_acceleration_rad_s2',
        'sensor_settling_s', 'fit', 'validation',
    )}
    root = ET.fromstring(urdf_path.read_text())
    geometry = ET.Element('robot')
    meshes = {}
    for node in sorted(root, key=lambda n: (n.tag, n.get('name', ''))):
        if node.tag == 'link':
            node[:] = node.findall('collision')
        elif node.tag == 'joint':
            node[:] = [child for child in node if child.tag in (
                'parent', 'child', 'origin', 'axis', 'limit', 'mimic', 'safety_controller',
            )]
        else:
            continue
        for mesh in node.findall('collision/geometry/mesh'):
            path = _mesh_path(mesh.attrib['filename'], urdf_path).resolve()
            if path not in meshes:
                meshes[path] = sha(path)
            mesh.attrib['filename'] = 'sha256:' + meshes[path]
        for child in node.iter():
            child.text = None
            child.tail = None
        geometry.append(node)
    xml = ET.canonicalize(ET.tostring(geometry, encoding='unicode'))
    return {
        'schema': 1,
        'robot_unit': config['robot_unit'],
        'recipe_sha256': _digest(recipe),
        'geometry_sha256': hashlib.sha256(xml.encode()).hexdigest(),
        'joint_names': JOINTS,
    }


def passed(result, samples):
    try:
        return (
            result['passed'] is True
            and result['samples'] == samples
            and result['collision_samples'] == 0
            and result['collision_pairs'] > 0
            and 0 < result['unique_positions'] <= samples
            and result['minimum_distance_m'] >= result['minimum_required_distance_m'] > 0
            and result['floor_minimum_m'] >= result['minimum_table_clearance_m'] > 0
            and np.isfinite(
                [
                    result[k]
                    for k in (
                        'minimum_distance_m',
                        'minimum_required_distance_m',
                        'floor_minimum_m',
                        'minimum_table_clearance_m',
                        'table_plane_world_z_m',
                    )
                ]
            ).all()
        )
    except (KeyError, TypeError, ValueError):
        return False


def reuse_scan(directory, inputs, archive):
    """Copy the last scan into this session only if its review and bytes still match."""
    try:
        record = json.loads((directory / 'review.json').read_text())
        result = record['result']
        if record['checksum'] != _digest(result):
            return None, 'invalid review'
        previous = result['inputs']
        if previous['geometry_sha256'] != inputs['geometry_sha256']:
            return None, 'robot geometry or joint limits changed'
        if previous['recipe_sha256'] != inputs['recipe_sha256']:
            return None, 'scan settings changed'
        if previous != inputs:
            return None, 'incompatible review'
        if not passed(result['geometry'], result['transport']['original_points']):
            return None, 'invalid clearance review'
        shutil.copyfile(directory / 'trajectory.npz', archive)
        if sha(archive) != result['sha256']:
            return None, 'invalid trajectory checksum'
    except FileNotFoundError:
        return None, 'no previous scan'
    except (OSError, ValueError, KeyError, TypeError):
        return None, 'unreadable scan'
    return result, None


def save_scan(directory, archive, result):
    """Commit the receipt last. An interrupted replacement cannot authorize other bytes."""
    directory.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=directory) as tmp:
        path = Path(tmp)
        record = {'result': result, 'checksum': _digest(result)}
        (path / 'review.json').write_text(json.dumps(record, allow_nan=False))
        shutil.copyfile(archive, path / 'trajectory.npz')
        for name in ('trajectory.npz', 'review.json'):
            os.replace(path / name, directory / name)
