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

"""Inspect or initialize local OMY data without opening any hardware interface."""

import argparse
import json

import yaml

from .artifact import calibration_path, resource_path
from .device_identity import data_directory, robot_unit


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('show', help='Show resolved device ID and storage paths')
    commands.add_parser('init', help='Create optional local sensor settings; never overwrite')
    args = parser.parse_args(argv)
    folder = data_directory()
    if args.command == 'init':
        data = yaml.safe_load(resource_path('config/device.example.yaml').read_text())
        data['robot_unit'] = robot_unit()
        folder.mkdir(parents=True, exist_ok=True)
        with (folder / 'device.yaml').open('x') as stream:
            yaml.safe_dump(data, stream, sort_keys=False)
    path = calibration_path()
    print(
        json.dumps(
            {
                'robot_unit': robot_unit(),
                'device_config': str(folder / 'device.yaml'),
                'calibration_file': str(path),
                'calibration_exists': path.is_file(),
            },
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
