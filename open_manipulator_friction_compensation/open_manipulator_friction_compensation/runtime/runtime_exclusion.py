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

"""Prevent a mock or a second trial from sharing a live controller host context."""

import os
from pathlib import Path
import subprocess


def require_paired_leader(pid):
    """Only the L100 process started by our own launch may coexist with the arm."""
    proc = Path('/proc') / str(pid)
    parent = int((proc / 'stat').read_text().rsplit(')', 1)[1].split()[1])
    args = (proc / 'cmdline').read_bytes().decode().split('\0')
    if (
        parent != os.getppid()
        or Path(args[0]).name != 'ros2_control_node'
        or '__ns:=/leader' not in args
        or not any(arg.endswith('/omy_l100_leader_ai/hardware_controller_manager.yaml')
                   for arg in args)
    ):
        raise RuntimeError('The running controller is not the L100 leader of this launch')


def require_no_controller(process_names=None, *, leader_pid=None):
    # Check processes across RMW domains. Never exempt a manager by namespace alone.
    if process_names is None:
        if leader_pid is not None:
            require_paired_leader(leader_pid)
        rows = subprocess.check_output(['ps', '-eo', 'pid=,comm='], text=True)
        process_names = '\n'.join(
            name for pid, name in (line.split(None, 1) for line in rows.splitlines())
            if int(pid) != leader_pid
        )
    if any(
        name.strip() in ('ros2_control_no', 'ros2_control_node')
        for name in process_names.splitlines()
    ):
        raise RuntimeError('Another controller manager is already running on this host.')
