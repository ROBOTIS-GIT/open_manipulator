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

"""Public calibration contract. No motor runtime, ROS graph or experiment data needed."""

from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from open_manipulator_friction_diagnostic import artifact, auto_identify, protocol
from open_manipulator_friction_diagnostic.automatic_motion import check_schedule, generate
from open_manipulator_friction_diagnostic.fit import align_configuration, measure_segment
from open_manipulator_friction_diagnostic.follower_launch import normalize_gains
from open_manipulator_friction_diagnostic.identification import identify, predict
from open_manipulator_friction_diagnostic.integration import fingerprint
from open_manipulator_friction_diagnostic.launch_support import (
    controller_document,
    verify_geometry,
)
from open_manipulator_friction_diagnostic.position_runtime import RuntimeHeartbeat
from open_manipulator_friction_diagnostic.runtime_status import RuntimeStatus
from open_manipulator_friction_diagnostic.settling import SettlingMonitor, windows
from open_manipulator_friction_diagnostic.trajectory_transport import compact_points
import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture(autouse=True)
def isolated(monkeypatch, tmp_path):
    monkeypatch.setenv('OMY_FRICTION_DATA_DIR', str(tmp_path))
    monkeypatch.setenv('OMY_ROBOT_UNIT', 'test')
    monkeypatch.delenv('OM_FRICTION_CALIBRATION_FILE', raising=False)


def recipe():
    return protocol.config(CONFIG / 'calibration.yaml')


def ratios():
    return artifact.compensation_ratios(
        yaml.safe_load((CONFIG / 'controllers.yaml').read_text())
    )


def test_only_freedrive_scales_the_fitted_friction(monkeypatch):
    baseline = {
        'joints': artifact.JOINTS,
        'command_interfaces': ['effort'],
        'state_interfaces': ['position', 'velocity'],
    }
    monkeypatch.setattr(artifact, 'baseline_path', lambda: None)
    monkeypatch.setattr(artifact, 'original_gravity', lambda _: baseline)
    model = artifact.load_runtime_calibration(hardware=False)
    settings = yaml.safe_load((CONFIG / 'controllers.yaml').read_text())
    freedrive = controller_document('current', model, settings, hardware=False)
    plugin = 'open_manipulator_joint_impedance_controller/JointImpedanceController'
    impedance = controller_document('current', model, plugin=plugin, hardware=False)
    name = 'friction_compensation_controller'
    assert impedance['controller_manager']['ros__parameters'][name]['type'] == plugin
    for joint, ratio in zip(artifact.JOINTS, ratios()):
        key = f'friction.{joint}.fraction'
        assert freedrive[name]['ros__parameters'][key] == ratio
        assert impedance[name]['ros__parameters'][key] == 1.0


def test_scan_and_transmitted_spline():
    c = recipe()
    meta, data = generate(c)
    assert meta['duration_s'] < 20 * 60
    assert np.allclose(data['q'][[0, -1]], 0.0)
    anchors = [s[k] for s in meta['segments'] for k in ('start', 'stop')]
    _, review = compact_points(data, anchors, acceleration_limit=c['max_acceleration_rad_s2'])
    assert max(review['max_continuous_speed_rad_s']) <= c['max_velocity_rad_s'] + 1e-9
    assert review['max_continuous_acceleration_rad_s2'] <= c['max_acceleration_rad_s2'] + 1e-9
    assert review['max_grid_position_error_rad'] <= review['position_tolerance_rad']
    for j in range(6):
        speeds = set()
        for s in meta['segments']:
            if s['phase'] != 'steady' or s['joint'] != j:
                continue
            if abs(s['speed_rad_s']) > 0.3:
                assert {-0.3, -0.1, 0.1, 0.3} <= speeds
            speeds.add(s['speed_rad_s'])
    c['validation'][0][1] = c['fit'][0][1]
    with pytest.raises(ValueError, match='overlaps'):
        check_schedule(c)


def test_stale_or_moving_hold_rejected():
    meta, _ = generate(recipe())
    w = windows(meta)[0]
    for samples in [(), np.linspace(w['begin'], w['end'] - 0.001, 40)]:
        monitor = SettlingMonitor(meta)
        with pytest.raises(ValueError, match='Settling check failed'):
            for t in samples:
                monitor.observe(t, np.full(6, t * 0.01))
            monitor.observe(w['end'], np.zeros(6))


def test_supervisor_cannot_be_renewed_by_replayed_status():
    monitor = RuntimeHeartbeat()
    state = {'sequence': 1, 'generated_at': 1.0, 'phase': 'running', 'ready': True}
    monitor.observe(state, 1.0)
    monitor.check(1.1)
    monitor.observe(state, 1.49)
    with pytest.raises(RuntimeError, match='heartbeat'):
        monitor.check(1.51)


@pytest.mark.parametrize('speed', [0.04, -0.04])
def test_steady_measurement_uses_only_one_direction(speed):
    t = np.arange(400) / 400.0
    q = np.zeros((len(t), 6))
    v, e = q.copy(), q.copy()
    q[:, 1], v[:, 1] = speed * t, speed
    aligned = align_configuration(t, q, 0.0, 0.01)
    e[:, 1] = 8.0 * aligned[:, 1] + np.sign(speed) * 2.0

    def measure():
        return measure_segment(t, q, v, e, aligned, 1, speed, lambda j, p: 8.0 * p[:, j])

    assert np.allclose(measure()['resistance_nm'], 2.0)
    q[:, 3] = t * 0.01
    with pytest.raises(ValueError, match='motion'):
        measure()


def synthetic_rows(c):
    q = np.linspace(-0.2, 0.2, 96)
    return [
        {
            'joint': j - 1,
            'group': i,
            'role': role,
            'scan': k,
            'speed_rad_s': sign * speed,
            'angle_rad': q,
            'gravity_nm': 20 * q,
            'resistance_nm': np.full(96, 3.0 + sign * 0.2 + speed),
        }
        for role in ('fit', 'validation')
        for i, (j, _, *scans) in enumerate(c[role])
        for k, (speed, _) in enumerate(scans)
        for sign in (1, -1)
    ]


def test_reserved_scans_can_veto_but_never_tune():
    c = recipe()
    rows = synthetic_rows(c)
    models, review = identify(rows, c, ratios())
    assert review['passed']
    assert all(len(checks) == 4 for checks in review['per_joint'].values())
    assert len(artifact.table_parameters(models)) == 36
    assert ratios() == [0.8] * 3 + [0.95] * 3
    for resistance in (0.25, 100.0):
        rows[-1]['resistance_nm'] = np.full(96, resistance)
        again, rejected = identify(rows, c, ratios())
        assert not rejected['passed']
        assert models == again
    with pytest.raises(ValueError, match='Missing'):
        identify(rows[:-1], c, ratios())
    # The short and long J2 scans have the same speed, but different scan IDs.
    both = [r for r in rows if r['joint'] == 1 and r['speed_rad_s'] == 0.1]
    assert len(both) == 2
    both[0]['scan'] = both[1]['scan']
    with pytest.raises(ValueError, match='Missing'):
        identify(rows, c, ratios())


def test_interpolation_and_parameter_isolation():
    m = deepcopy(artifact._mock_calibration()['models']['joint1'])
    m['positive'] = {'table_nm': [2.0, 4.0], 'ripple_nm': [0.0] * 6 + [0.3, 0.0]}
    assert predict(m, [0.0], 0.04, [0.0])[0] == pytest.approx(2.3)
    assert predict(m, [0.0], 0.17, [0.0])[0] == pytest.approx(3.0)
    assert predict(m, [0.0], -0.17, [0.0])[0] == 0.0
    with pytest.raises(ValueError):
        normalize_gains({'friction.joint1.fraction': 1.0}, (), (), (), False)
    with pytest.raises(ValueError):
        normalize_gains({'friction_compensation_enabled': 1}, (), (), (), False)
    assert normalize_gains({'x': [1] * 6}, {'x'}, (), (), False) == {'x': [1.0] * 6}


@pytest.mark.parametrize(
    'option', ['use_mock_hardware', 'use_sim', 'resume', 'preview', 'prepare_oly']
)
def test_unknown_options_never_start_motors(option):
    with pytest.raises(ValueError, match='prepare_only'):
        auto_identify.setup(
            SimpleNamespace(launch_configurations={'prepare_only': 'false', option: 'true'})
        )


def test_status_retains_only_the_final_state(tmp_path):
    shared = RuntimeStatus(tmp_path)
    try:
        for phase in ('priming', 'running', 'stopping', 'stopped'):
            shared.status({'phase': phase})
    finally:
        shared.close()
    path = tmp_path / 'runtime.json'
    assert list(tmp_path.iterdir()) == [path]
    assert json.loads(path.read_text()) == {'phase': 'stopped'}


@pytest.mark.parametrize('failed', [False, True])
def test_preview_discards_only_its_own_files(monkeypatch, failed):
    active = artifact.calibration_path()
    active.parent.mkdir(parents=True)
    active.write_text('previous')

    def prepare(config, collection, urdf, baseline):
        collection.mkdir()
        (collection / 'plan.json').write_text('{}')
        if failed:
            raise ValueError('path rejected')
        return {'duration_s': 5}

    monkeypatch.setattr(auto_identify, 'settings', ratios)
    monkeypatch.setattr(auto_identify, 'description', lambda _: '<robot name="test"/>')
    monkeypatch.setattr(auto_identify, 'resource_path', lambda name: CONFIG / name)
    monkeypatch.setattr(auto_identify, 'baseline_path', lambda: CONFIG / 'controllers.yaml')
    monkeypatch.setattr(auto_identify, 'prepare_session', prepare)
    ctx = SimpleNamespace(launch_configurations={'prepare_only': 'true'})
    if failed:
        with pytest.raises(ValueError, match='path rejected'):
            auto_identify.setup(ctx)
    else:
        assert auto_identify.setup(ctx) == []
    assert active.read_text() == 'previous'
    assert not list(active.parent.glob('preview-*'))


def test_mock_cannot_be_used_on_hardware(tmp_path):
    model = artifact.load_runtime_calibration(hardware=False)
    path = tmp_path / 'mock.yaml'
    path.write_text(yaml.safe_dump(model))
    with pytest.raises(ValueError, match='hardware'):
        artifact.load_runtime_calibration(path)
    with pytest.raises(ValueError, match='No calibration'):
        artifact.load_runtime_calibration()
    for bad in [float('nan'), -1.0, True]:
        model['models']['joint3']['negative']['table_nm'][0] = bad
        with pytest.raises(ValueError):
            artifact.table_parameters(model['models'])


def test_activation_is_atomic_and_specific_to_device_and_geometry(monkeypatch, tmp_path):
    urdf = '<robot name="fixture"><link name="a"/></robot>'
    baseline = CONFIG / 'controllers.yaml'
    monkeypatch.setattr(artifact, 'baseline_path', lambda: baseline)
    monkeypatch.setattr(auto_identify, 'description', lambda _: urdf)
    active = artifact.calibration_path()
    folder = active.parent / 'new'
    status = folder / 'collection/runtime/runtime.json'
    status.parent.mkdir(parents=True)
    active.write_text('previous')
    old = protocol.sha(active)
    state = {
        'mode': 'position',
        'mock': False,
        'phase': 'stopped',
        'motor_enable_requested': True,
        'all_off_confirmed': False,
        'software_stopped': True,
        'failure': None,
    }
    status.write_text(json.dumps(state))
    with pytest.raises(ValueError, match='shutdown'):
        auto_identify.publish(active, folder, old)
    status.write_text(json.dumps(dict(state, all_off_confirmed=True)))
    model = artifact._mock_calibration()
    model.update(
        source='hardware',
        units='joint_equivalent_Nm',
        robot_unit='TEST',
        validation_passed=True,
        identity={
            'robot_unit': 'TEST',
            'robot_fingerprint': fingerprint(urdf),
            'baseline_sha256': protocol.sha(baseline),
        },
    )
    candidate = folder / 'current.yaml'
    candidate.write_text(yaml.safe_dump(model))
    receipt = {
        'protocol': artifact.UNLOADED_PROTOCOL,
        'payload_mass_kg': 0.0,
        'all_off_confirmed': True,
        'sha256': {'current.yaml': protocol.sha(candidate)},
    }
    for invalid in [
        dict(receipt, payload_mass_kg=0.1),
        dict(receipt, all_off_confirmed=False),
        dict(receipt, sha256={}),
    ]:
        (folder / 'unloaded.json').write_text(json.dumps(invalid))
        with pytest.raises(ValueError, match='unloaded'):
            auto_identify.publish(active, folder, old)
    (folder / 'unloaded.json').write_text(json.dumps(receipt))
    with pytest.raises(RuntimeError, match='changed'):
        auto_identify.publish(active, folder, 'unexpected')
    assert active.read_text() == 'previous'
    auto_identify.publish(active, folder, old)
    assert active.resolve() == candidate
    assert (folder / 'previous.yaml').read_text() == 'previous'
    assert artifact.load_runtime_calibration() == model
    with pytest.raises(ValueError, match='geometry'):
        verify_geometry(model, urdf.replace('name="a"', 'name="b"'))
    monkeypatch.setenv('OMY_ROBOT_UNIT', 'other')
    with pytest.raises(ValueError, match='belong'):
        artifact.load_runtime_calibration(active)
