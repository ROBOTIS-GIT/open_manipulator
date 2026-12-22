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

"""One unloaded ROS launch. Fit only after both motor and recording processes exit."""

import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile

import yaml

from .calibration_plan import load_reviewed, prepare_session
from .protocol import sha
from ..artifact import (
    calibration_path,
    compensation_settings,
    load_runtime_calibration,
    resource_path,
    SCHEMA,
    table_parameters,
    UNLOADED_PROTOCOL,
)
from ..device_identity import require_unit, robot_unit
from ..integration import baseline_path, description, fingerprint
from ..launch_support import boolean, controller_document, runtime_action, verify_geometry
from ..runtime.runtime_exclusion import require_no_controller


def require_shutdown(collection):
    state = json.loads((collection / 'runtime/runtime.json').read_text())
    if (
        state['mode'] != 'position'
        or state['mock'] is not False
        or state['phase'] != 'stopped'
        or state['motor_enable_requested'] is not True
        or state['all_off_confirmed'] is not True
        or state['software_stopped'] is not True
        or state['failure'] is not None
    ):
        raise ValueError(
            'No confirmed physical position-mode shutdown. Keeping the previous calibration.'
        )


def validation_ratios():
    settings = yaml.safe_load(resource_path('config/omy_f3m_friction.yaml').read_text())
    ratios, _ = compensation_settings(settings)
    return ratios


def fit_session(folder):
    from .fit import extract
    from .identification import identify

    collection = folder / 'collection'
    require_shutdown(collection)
    baseline = baseline_path()
    meta, _ = load_reviewed(collection, baseline)
    require_unit(meta['config'])
    rows = extract(collection, meta, baseline)
    models, validation = identify(rows, meta['config'], validation_ratios())
    if not validation['passed']:
        failed = [
            f'{name} {row["speed_rad_s"]:+g} rad/s'
            for name, checks in validation['per_joint'].items()
            for row in checks
            if not row['passed']
        ]
        raise ValueError(f'Validation failed at {", ".join(failed)}')
    table_parameters(models)
    identity = {
        'robot_unit': robot_unit(),
        'robot_fingerprint': meta['robot_fingerprint'],
        'baseline_sha256': meta['baseline_sha256'],
    }
    model = {
        'schema': SCHEMA,
        'source': 'hardware',
        'units': 'joint_equivalent_Nm',
        'robot_unit': robot_unit(),
        'identity': identity,
        'validation_passed': True,
        'models': models,
    }
    verify_geometry(model, description('current'))
    candidate = folder / 'current.yaml'
    candidate.write_text(yaml.safe_dump(model, sort_keys=False))
    receipt = {
        'protocol': UNLOADED_PROTOCOL,
        'payload_mass_kg': 0.0,
        'all_off_confirmed': True,
        'sha256': {'current.yaml': sha(candidate)},
    }
    (folder / 'unloaded.json').write_text(json.dumps(receipt, indent=2))


def publish(path, folder, expected):
    """Select the fully written session with one atomic rename."""
    require_shutdown(folder / 'collection')
    candidate = folder / 'current.yaml'
    verify_geometry(load_runtime_calibration(candidate), description('current'))
    if (sha(path) if path.is_file() else None) != expected:
        raise RuntimeError('The active calibration changed during collection')
    if path.is_file() and not path.is_symlink():
        shutil.copy2(path, folder / 'previous.yaml')
    tmp = path.with_name('.' + folder.name + '.link')
    tmp.symlink_to(os.path.relpath(candidate, path.parent))
    try:
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def setup(context):
    from launch.actions import ExecuteProcess, RegisterEventHandler, EmitEvent
    from launch.event_handlers import OnProcessExit
    from launch.events import matches_action
    from launch.events.process import SignalProcess

    options = context.launch_configurations
    preview = boolean(options['prepare_only'])
    # ROS launch accepts arbitrary keys. Never mistake a misspelled preview for a motor run.
    unknown = set(options) - {'prepare_only'}
    if unknown:
        raise ValueError(
            f'Unsupported calibration options {sorted(unknown)}. Use prepare_only:=true.'
        )
    if not preview:
        require_no_controller()
    validation_ratios()
    path = calibration_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    lock = (path.parent / '.auto_identify.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    expected = sha(path) if path.is_file() else None
    urdf = description('position')
    if fingerprint(urdf) != fingerprint(description('current')):
        raise ValueError('Acquisition and control robot descriptions differ')
    folder = Path(
        tempfile.mkdtemp(prefix='preview-' if preview else 'calibration-', dir=path.parent)
    )
    collection = folder / 'collection'
    try:
        result = prepare_session(
            resource_path('config/omy_f3m_calibration.yaml'), collection, urdf, baseline_path()
        )
    except BaseException:
        shutil.rmtree(folder, ignore_errors=True)
        lock.close()
        raise
    print(
        f'OMY scan ready ({result["duration_s"] / 60:.2f} min). '
        'Homing will be checked from the measured start before enabling motors.', flush=True
    )
    if preview or context.is_shutdown:
        shutil.rmtree(folder, ignore_errors=True)
        lock.close()
        if preview:
            print('PREPARED. No motor runtime launched.', flush=True)
        return []

    env = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    runtime = runtime_action(
        'position',
        urdf,
        controller_document('position'),
        collection / 'runtime',
        defer_position_enable=True,
    )
    collector = ExecuteProcess(
        cmd=[
            sys.executable,
            '-m',
            'open_manipulator_friction_compensation.calibration.calibration_node',
            '--output',
            str(collection),
            '--baseline',
            str(baseline_path()),
        ],
        output='screen',
        additional_env=env,
        sigterm_timeout='45',
        sigkill_timeout='10',
    )
    fitter = ExecuteProcess(
        cmd=[
            sys.executable,
            '-m',
            'open_manipulator_friction_compensation.calibration.auto_identify',
            str(folder),
        ],
        output='screen',
        additional_env=env,
    )
    exits = {}

    def finished(which, event, ctx):
        exits[which] = event.returncode
        if ctx.is_shutdown:
            return []
        if which == 'runtime' and event.returncode and 'collector' not in exits:
            return [
                EmitEvent(
                    event=SignalProcess(
                        signal_number=signal.SIGINT, process_matcher=matches_action(collector)
                    )
                )
            ]
        if which == 'collector' and 'runtime' not in exits:
            try:
                state = json.loads((collection / 'runtime/runtime.json').read_text())
                if state['phase'] == 'stopped' and state['all_off_confirmed']:
                    return []
            except (OSError, KeyError, ValueError):
                pass
            return [
                EmitEvent(
                    event=SignalProcess(
                        signal_number=signal.SIGINT, process_matcher=matches_action(runtime)
                    )
                )
            ]
        if len(exits) < 2:
            return []
        if any(code != 0 for code in exits.values()):
            if which == 'fit':
                # Both motor and collection processes have already stopped.
                shutil.rmtree(folder, ignore_errors=True)
            lock.close()
            raise RuntimeError(f'Calibration failed {exits}. Previous model retained.')
        if which != 'fit':
            require_shutdown(collection)
            print(
                'Motor OFF confirmed. Fitting six tables and checking reserved postures.',
                flush=True,
            )
            return [fitter]
        try:
            publish(path, folder, expected)
            # Only this launch's own staging directory is disposable. The
            # selected table, receipt and any previous selection remain intact.
            shutil.rmtree(collection, ignore_errors=True)
        finally:
            lock.close()
        print(f'COMPLETE {path}', flush=True)
        return []

    def watch(process, name):
        return RegisterEventHandler(
            OnProcessExit(
                target_action=process, on_exit=lambda event, ctx: finished(name, event, ctx)
            )
        )

    return [
        watch(collector, 'collector'),
        watch(runtime, 'runtime'),
        watch(fitter, 'fit'),
        runtime,
        collector,
    ]


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'prepare_only',
                default_value='false',
                choices=['true', 'false'],
                description='Review the fixed motion without starting motors',
            ),
            OpaqueFunction(function=setup),
        ]
    )


if __name__ == '__main__':
    fit_session(Path(sys.argv[1]))
