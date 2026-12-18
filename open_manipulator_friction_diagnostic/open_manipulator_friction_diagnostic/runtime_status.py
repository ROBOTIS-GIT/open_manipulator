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

"""Share only the latest supervisor state without blocking the motor loop."""

import json
from pathlib import Path
import threading


class RuntimeStatus:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.condition = threading.Condition()
        self.pending = None
        self.closing = False
        self.error = None
        self.worker = threading.Thread(target=self._run, name='runtime_status', daemon=True)
        self.worker.start()

    def _check(self):
        if self.error is not None:
            raise OSError(f'Runtime status writer failed: {self.error}') from self.error

    def status(self, state):
        with self.condition:
            self._check()
            self.pending = state  # Superseded periodic snapshots need not reach disk.
            self.condition.notify()

    def _write_status(self, state):
        temporary = self.folder / 'runtime.json.tmp'
        temporary.write_text(json.dumps(state, indent=2, allow_nan=False))
        temporary.replace(self.folder / 'runtime.json')

    def _run(self):
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(lambda: self.pending is not None or self.closing)
                    if self.pending is None:
                        return
                    state, self.pending = self.pending, None
                self._write_status(state)
        except Exception as exc:
            with self.condition:
                self.error = exc

    def close(self):
        with self.condition:
            self.closing = True
            self.condition.notify()
        self.worker.join(timeout=10.0)
        if self.worker.is_alive():
            raise TimeoutError('Runtime status writer did not finish after motor shutdown')
        self._check()
