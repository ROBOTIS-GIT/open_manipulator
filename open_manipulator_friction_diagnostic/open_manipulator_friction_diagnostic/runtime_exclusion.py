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

"""Prevent a mock or a second trial from sharing a live controller host context."""

import subprocess


def require_no_controller(process_names=None):
    # Linux comm is truncated to 15 characters. Check real processes, not the
    # ROS graph: a different RMW/domain still shares CPU and restoration checks.
    if process_names is None:
        process_names = subprocess.check_output(['ps', '-eo', 'comm='], text=True)
    if any(
        name.strip() in ('ros2_control_no', 'ros2_control_node')
        for name in process_names.splitlines()
    ):
        raise RuntimeError(
            'A controller manager is already running. Do not run '
            'a mock or another trial on this host while it is active.'
        )
