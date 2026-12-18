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

from pathlib import Path

import numpy as np

from .protocol import JOINTS, sha


def sources():
    return {
        name: sha(Path(__file__).with_name(name))
        for name in (
            'generalization_motion.py',
            'protocol.py',
            'geometry_cache.py',
            'settling.py',
            'trajectory_transport.py',
            'automatic_motion.py',
            'calibration_plan.py',
        )
    }


def floor_bounds(geoms, gd):
    """Conservative world-Z bound of moving collision shapes; table at Z=0."""
    minimum = float('inf')
    name = None
    for i, obj in enumerate(geoms.geometryObjects):
        if obj.parentJoint == 0:
            continue
        box = obj.geometry.aabb_local
        tf = gd.oMg[i]
        z = (
            tf.translation[2]
            + np.minimum(tf.rotation[2] * box.min_, tf.rotation[2] * box.max_).sum()
        )
        if z < minimum:
            minimum = float(z)
            name = obj.name
    return minimum, name


def check_geometry(positions, urdf_path):
    import pinocchio as pin

    model = pin.buildModelFromUrdf(str(urdf_path))
    data = model.createData()
    geoms = pin.buildGeomFromUrdf(model, str(urdf_path), pin.GeometryType.COLLISION)

    def group(g):
        j = g.parentJoint
        while j and model.names[j] not in JOINTS:
            j = model.parents[j]
        return JOINTS.index(model.names[j]) + 1 if j else 0

    for i, a in enumerate(geoms.geometryObjects):
        for k in range(i + 1, len(geoms.geometryObjects)):
            if abs(group(a) - group(geoms.geometryObjects[k])) > 1:
                geoms.addCollisionPair(pin.CollisionPair(i, k))
    if not len(geoms.collisionPairs):
        raise ValueError('Missing collision geometry')
    for obj in geoms.geometryObjects:
        obj.geometry.computeLocalAABB()
    gd = pin.GeometryData(geoms)
    q = pin.neutral(model)
    minimum = float('inf')
    collisions = 0
    closest = None
    floor_minimum = float('inf')
    floor_closest = None
    # Exact duplicate resting positions need not run the same geometric query twice.
    unique = np.unique(positions, axis=0)
    for position in unique:
        for j, name in enumerate(JOINTS):
            q[model.joints[model.getJointId(name)].idx_q] = position[j]
        pin.computeDistances(model, data, geoms, gd, q)
        values = [r.min_distance for r in gd.distanceResults]
        k = int(np.argmin(values))
        if values[k] < minimum:
            minimum = float(values[k])
            pair = geoms.collisionPairs[k]
            closest = {
                'q_rad': position.tolist(),
                'links': [
                    geoms.geometryObjects[pair.first].name,
                    geoms.geometryObjects[pair.second].name,
                ],
            }
        collisions += min(values) <= 0
        floor, name = floor_bounds(geoms, gd)
        if floor < floor_minimum:
            floor_minimum = floor
            floor_closest = {'geometry': name, 'q_rad': position.tolist()}
    return {
        'passed': minimum >= 0.01 and collisions == 0 and floor_minimum >= 0.02,
        'minimum_distance_m': minimum,
        'floor_minimum_m': floor_minimum,
        'table_plane_world_z_m': 0.0,
        'minimum_table_clearance_m': 0.02,
        'floor_closest': floor_closest,
        'minimum_required_distance_m': 0.01,
        'collision_samples': int(collisions),
        'samples': len(positions),
        'unique_positions': len(unique),
        'closest': closest,
        'collision_pairs': len(geoms.collisionPairs),
        'exclusions': 'Adjacent links, cables, objects on the table, interpolation',
    }
