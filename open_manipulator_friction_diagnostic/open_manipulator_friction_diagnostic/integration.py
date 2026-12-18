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

"""Build ROS bringup using original OMY description and gravity parameters."""

import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


class MergeLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=True)
        value = loader.construct_object(value_node, deep=True)
        if key in result and isinstance(result[key], dict) and isinstance(value, dict):
            result[key].update(value)
        elif key in result:
            raise ValueError(f'Duplicate non-mapping YAML key: {key}')
        else:
            result[key] = value
    return result


MergeLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def original_gravity(path):
    # Upstream configuration repeats the /** key. Ordinary safe_load would lose controllers.
    document = yaml.load(Path(path).read_text(), Loader=MergeLoader)
    return document['/**']['gravity_compensation_controller']['ros__parameters']


def fingerprint(urdf):
    root = ET.fromstring(urdf)
    elements = []
    for tag in ('link', 'joint'):
        for node in sorted(root.findall(tag), key=lambda x: x.attrib['name']):
            # Mesh paths may differ between installed and source trees. Geometry is unchanged.
            for el in node.iter():
                el.text = None
                el.tail = None
                if el.tag == 'mesh':
                    el.attrib['filename'] = el.attrib['filename'].split(
                        'open_manipulator_description/'
                    )[-1]
            elements.append(ET.tostring(node, encoding='unicode'))
    return hashlib.sha256(''.join(elements).encode()).hexdigest()


def description(mode, mock=False):
    from ament_index_python.packages import get_package_share_directory
    import xacro

    path = (
        Path(get_package_share_directory('open_manipulator_description'))
        / 'urdf/omy_f3m/omy_f3m.urdf.xacro'
    )
    return xacro.process_file(
        str(path),
        mappings={
            'ros2_control_type': 'omy_f3m_' + mode,
            'use_mock_hardware': str(mock).lower(),
            'use_sim': 'false',
        },
    ).toxml()


def baseline_path():
    from ament_index_python.packages import get_package_share_directory

    return (
        Path(get_package_share_directory('open_manipulator_bringup'))
        / 'config/omy_f3m_leader_ai/hardware_controller_manager.yaml'
    )


def verify_current_units(c, model_folder=None):
    """Check spec-derived candidate thresholds against installed software units only."""
    expected = c.get('expected_current_units_nm_per_count', {})
    if not expected:
        return
    if model_folder is None:
        from ament_index_python.packages import get_package_share_directory

        model_folder = (
            Path(get_package_share_directory('dynamixel_hardware_interface'))
            / 'param/dxl_model'
        )
    for model, scale in expected.items():
        if model not in ('ym080_230_a099', 'ym070_210_a099'):
            raise ValueError('Unknown actuator model for current-unit verification')
        rows = {}
        for line in (
            (Path(model_folder) / (model + '.model'))
            .read_text()
            .split('[control table]')[0]
            .splitlines()
        ):
            fields = line.split('\t')
            if fields[0] in ('Present Current', 'Goal Current'):
                rows[fields[0]] = fields
        for item in ('Present Current', 'Goal Current'):
            row = rows.get(item, [])
            if (
                len(row) != 5
                or row[2:4] != ['N m', 'signed']
                or float(row[4]) != 0
                or not np.isfinite(scale)
                or scale <= 0
                or not np.isclose(float(row[1]), scale, rtol=1e-8, atol=0)
            ):
                raise ValueError(
                    f'{model}: {item} conversion differs. Review the model table.'
                )
