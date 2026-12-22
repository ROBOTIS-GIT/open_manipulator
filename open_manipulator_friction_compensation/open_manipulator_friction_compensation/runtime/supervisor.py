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

"""
Own ROS children through ordered motor shutdown and explicit process exit.

DYNAMIXEL hardware interfaces own both UARTs. This process uses direct startup
configuration reads, queued Torque Enable writes and periodic GPIO readback.
"""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

from .drive_lifecycle import CONFIGURATION_ITEMS, DriveLifecycle, prepare_hardware_urdf


class ChildProcesses:
    """Separate process groups keep terminal/launch signals away during braking."""

    def __init__(self):
        self.children = []
        self.last_output = {}

    def start(self, label, command):
        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        def drain():
            # Keep the motor process independent of the terminal. Retain only
            # a bounded error context in memory, even during long sessions.
            reported = 0
            partial = b''
            with process.stdout:
                while chunk := process.stdout.read1(65536):
                    self.last_output[label] = (self.last_output.get(label, b'') + chunk)[-2048:]
                    if label == 'controller_manager' and reported < 5:
                        *lines, partial = (partial + chunk).split(b'\n')
                        partial = partial[-2048:]
                        for line in lines:
                            if b'[ERROR]' in line or b'[FATAL]' in line:
                                print(line[:512].decode(errors='replace'), flush=True)
                                reported += 1
                                if reported == 5:
                                    break

        worker = threading.Thread(target=drain, name=label + '_output', daemon=True)
        self.children.append((process, worker))
        worker.start()
        return process

    def error(self, label):
        return self.last_output.get(label, b'').decode(errors='replace').strip()

    @staticmethod
    def _group_alive(group):
        # ros2 run can exit before the executable it spawned. Check the owned
        # process group, excluding zombies which cannot hold a UART or log pipe.
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():
                continue
            try:
                fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
                if int(fields[2]) == group and fields[0] != 'Z':
                    return True
            except (OSError, ValueError, IndexError):
                continue
        return False

    def stop_all(
        self,
        *,
        confirmed_off,
        never_enabled=False,
        bus_owner_exited=False,
        shutdown_requested=False,
    ):
        if not (confirmed_off or never_enabled or bus_owner_exited or shutdown_requested):
            raise RuntimeError(
                'Torque OFF is unconfirmed; keep controller and bus owner alive'
            )
        # Give the driver its normal SIGINT cleanup first. Each deadline is
        # shared by all children, rather than multiplied by the node count.
        groups = {process.pid for process, _ in self.children}
        for signum, grace in (
            (signal.SIGINT, 5.0),
            (signal.SIGTERM, 2.0),
            (signal.SIGKILL, 2.0),
        ):
            groups = {group for group in groups if self._group_alive(group)}
            if not groups:
                break
            for group in groups:
                try:
                    os.killpg(group, signum)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + grace
            while groups and time.monotonic() < deadline:
                for process, _ in self.children:
                    process.poll()
                groups = {group for group in groups if self._group_alive(group)}
                if groups:
                    time.sleep(0.05)
        if groups:
            raise RuntimeError(f'ROS process groups did not exit: {sorted(groups)}')
        for process, worker in self.children:
            try:
                process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                raise RuntimeError(f'Child {process.pid} was not reaped')
            worker.join(timeout=0.5)


def _json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _json_safe(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_json_safe(item) for item in value]
    return value


def stop_output_acknowledged(mode, gate_may_be_enabled):
    """Check whether the real-time output has acknowledged the stop request."""
    if mode == 'current':
        return not gate_may_be_enabled
    return True


def wait_for_motor_shutdown(status_path, *, process=None, timeout=30.0):
    """Bound collector waits; software exit is not physical OFF proof."""
    deadline = time.monotonic() + timeout
    while True:
        try:
            state = json.loads(Path(status_path).read_text())
        except (OSError, ValueError):
            state = {}
        exited = process is not None and process.poll() is not None
        if state.get('all_off_confirmed'):
            if process is None or exited:
                return state
        elif (
            exited
            or state.get('software_stopped')
            or state.get('controller_manager_exit_code') is not None
        ):
            raise RuntimeError('Runtime exited without confirmed motor OFF')
        if time.monotonic() >= deadline:
            raise TimeoutError(
                'Motor shutdown confirmation timed out; no new motion will start'
            )
        time.sleep(0.05)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('current', 'position'), required=True)
    parser.add_argument('--zero-start-tolerance-rad', type=float)
    parser.add_argument('--start-drift-tolerance-rad', type=float)
    parser.add_argument('--leader-pid', type=int)
    parser.add_argument('--handover-pose', type=float, nargs=6)
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--controllers', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--defer-position-enable',
        action='store_true',
        help='Keep torque OFF until the collector prepares its actual-start trajectory',
    )
    parser.add_argument(
        '--mock',
        action='store_true',
        help='Developer only: require GenericSystem and never send drive writes',
    )
    application_args = list(sys.argv[1:] if argv is None else argv)
    if '--ros-args' in application_args:
        from rclpy.utilities import remove_ros_args

        application_args = remove_ros_args(args=[sys.argv[0], *application_args])[1:]
    args = parser.parse_args(application_args)
    if args.leader_pid is not None and (
        args.mode != 'current' or args.handover_pose is None
    ):
        parser.error('A paired leader requires a measured current-mode handover')
    if not args.mock:
        # Another RMW/domain can still own the same physical OMY UARTs.
        # Never start a second writer beside an already running bringup.
        from .runtime_exclusion import require_no_controller

        require_no_controller(leader_pid=args.leader_pid)
    # Imports stay after parsing so --help is usable outside a ROS installation.
    import yaml
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from control_msgs.msg import DynamicJointState
    from dynamixel_interfaces.srv import GetDataFromDxl, SetDataToDxl
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String
    from std_srvs.srv import SetBool, Trigger
    from .position_runtime import heartbeat_message

    args.output.mkdir(parents=True, exist_ok=True)
    urdf = prepare_hardware_urdf(args.urdf.read_text(), args.mode)
    root = ET.fromstring(urdf)
    plugins = [node.text for node in root.findall('ros2_control/hardware/plugin')]
    expected = (
        {'mock_components/GenericSystem'}
        if args.mock
        else {
            'dynamixel_hardware_interface/DynamixelHardware',
            'open_manipulator_friction_compensation/FrictionDynamixelHardware',
        }
    )
    if not plugins or any(plugin not in expected for plugin in plugins):
        raise ValueError('--mock must match every hardware plugin; physical mode requires DHI')
    arm = next(
        system
        for system in root.findall('ros2_control')
        if system.find("joint[@name='joint6']") is not None
    )
    torque_service = '/' + arm.findtext(
        "hardware/param[@name='set_dynamixel_data_srv_name']"
    ).lstrip('/')
    read_service = '/' + arm.findtext(
        "hardware/param[@name='get_dynamixel_data_srv_name']"
    ).lstrip('/')
    prepared = args.output / 'hardware.urdf'
    prepared.write_text(urdf)
    # The broadcaster must expose GPIOs, including the drive's own freshness tick.
    # Torque Enable=0 makes normal immediate hardware activation safe for priming.
    parameters = {
        'controller_manager': {
            'ros__parameters': {
                'robot_description': urdf,
            }
        },
        'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}},
        'joint_state_broadcaster': {
            'ros__parameters': {
                'use_local_topics': False,
                'use_urdf_to_filter': False,
            }
        },
    }
    parameter_file = args.output / 'runtime_parameters.yaml'
    parameter_file.write_text(yaml.safe_dump(parameters))
    children = ChildProcesses()
    machine = DriveLifecycle(
        args.mode,
        started_at=time.monotonic(),
        defer_enable=args.defer_position_enable,
        zero_start_tolerance_rad=args.zero_start_tolerance_rad,
        start_drift_tolerance_rad=args.start_drift_tolerance_rad,
        handover_pose=args.handover_pose,
    )
    settling_reported = set()
    requested_stop = [None]
    previous_handlers = {}
    control = None
    ever_enabled = False
    software_stopped = False
    gate_enabled = False
    gate_may_be_enabled = False
    failure = None
    last_phase = None
    last_ready = None
    heartbeat_at = 0.0
    heartbeat_sequence = 0
    from .runtime_status import RuntimeStatus

    shared_status = RuntimeStatus(args.output)

    def on_signal(signum, _frame):
        if requested_stop[0] is None:
            requested_stop[0] = f'Signal {signal.Signals(signum).name}'

    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.signal(signum, on_signal)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('friction_runtime')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    heartbeat_pub = node.create_publisher(
        String,
        '/friction_runtime/heartbeat',
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
    )

    leader_at = float('-inf')
    if args.leader_pid is not None:
        from trajectory_msgs.msg import JointTrajectory

        def leader_sample(msg):
            nonlocal leader_at
            if (len(msg.points) == 1 and len(msg.points[0].positions) == len(msg.joint_names)
                    and all(f'joint{j}' in msg.joint_names for j in range(1, 7))
                    and all(math.isfinite(q) for q in msg.points[0].positions)):
                leader_at = time.monotonic()

        node.create_subscription(
            JointTrajectory, '/leader/joint_trajectory', leader_sample, qos_profile_sensor_data
        )

    def readback(message):
        rows = {
            name: dict(zip(item.interface_names, item.values))
            for name, item in zip(message.joint_names, message.interface_values)
        }
        machine.observe(rows, time.monotonic())

    def commands(message):
        machine.command(dict(zip(message.name, message.effort)), time.monotonic())

    node.create_subscription(
        DynamicJointState, '/dynamic_joint_states', readback, qos_profile_sensor_data
    )
    config = yaml.safe_load(args.controllers.read_text())
    manager = config['controller_manager']['ros__parameters']
    controller, = (k for k in config if k != 'controller_manager')
    if controller not in manager:
        raise ValueError('Missing controller type in runtime configuration')
    node.create_subscription(
        JointState, '/' + controller + '/command_state', commands, qos_profile_sensor_data
    )
    # Controller readiness is independent of motor enable during initial motion.
    task_required = args.mode == 'current' and controller != 'friction_compensation_controller'
    task_at = float('-inf')
    holding = False
    startup_status = None
    startup_failed = False
    if task_required:
        # ImpedanceControllerBase publishes fault, stage, progress and signed
        # joint errors. Preserve the last sample through brake/stop in runtime.json.
        def initial_motion(message):
            nonlocal startup_failed, startup_status
            if startup_failed or len(message.data) != 9:
                return
            code, stage, progress, *errors = message.data
            reasons = ('', 'control period', 'step range', 'tracking error', 'stall', 'timeout')
            reason = reasons[int(code)] if 0 <= code < len(reasons) else 'unknown fault'
            joint = max(range(6), key=lambda i: abs(errors[i]))
            changed = startup_status is None or startup_status['stage'] != int(stage)
            label = {0: 'Home', 1: 'Ready'}.get(int(stage), 'Complete')
            startup_status = {
                'stage': int(stage), 'target': label, 'progress': progress,
                'error_rad': errors, 'reason': reason,
            }
            if reason:
                startup_failed = True
                print(
                    f'Initial motion interrupted: {reason}, target {label}, '
                    f'progress {progress:.0%}, largest error J{joint + 1} '
                    f'{math.degrees(errors[joint]):+.2f} deg. '
                    'Holding measured pose with motors enabled. '
                    'No leader started. Support the arm before shutdown.',
                    flush=True,
                )
                shared_status.status(status())
            elif changed and label != 'Complete':
                print(f'Initial motion: moving to {label}.', flush=True)

        node.create_subscription(
            Float64MultiArray, '/' + controller + '/initial_motion', initial_motion, 1
        )

        def controller_state(message):
            nonlocal task_at, holding
            if len(message.interface_values) != 6:
                return
            rows = [dict(zip(r.interface_names, r.values)) for r in message.interface_values]
            enabled = not startup_failed and all(row.get('enabled') == 1 for row in rows)
            task_at = time.monotonic() if enabled else float('-inf')
            state = rows[0]
            fault = state.get('mode') == 2
            if fault and not holding:
                print(
                    'Contact controller holding fault pose. Motors may still be ON. '
                    f'failure_reason={state.get("failure_reason")} '
                    f'qp_status={state.get("qp_status")} '
                    f'qp_iterations={state.get("qp_iterations")}',
                    flush=True,
                )
            holding = fault

        node.create_subscription(
            DynamicJointState, '/' + controller + '/state', controller_state,
            qos_profile_sensor_data,
        )
    writer = node.create_client(SetDataToDxl, torque_service)
    reader = node.create_client(GetDataFromDxl, read_service)
    gate = node.create_client(
        SetBool, '/' + controller + '/accept_external_effort'
    )
    gate_status = node.create_client(
        Trigger, '/' + controller + '/get_friction_status'
    )

    def ready_for_commands():
        return requested_stop[0] is None and machine.accept_external and (
            args.mode == 'position' or (
                gate_enabled and not startup_failed
                and (not task_required or time.monotonic() - task_at < 0.3)
            )
        )

    def brief_status():
        return {
            'phase': machine.phase,
            'reason': machine.reason,
            'ready': ready_for_commands(),
            'failure': failure,
            'controller_manager_exit_code': control.poll() if control is not None else None,
        }

    def publish_heartbeat(force=False):
        nonlocal heartbeat_at, heartbeat_sequence
        now = time.monotonic()
        if force or now - heartbeat_at >= 0.05:
            heartbeat_sequence += 1
            heartbeat_pub.publish(
                String(
                    data=json.dumps(
                        heartbeat_message(brief_status(), heartbeat_sequence, now),
                        allow_nan=False,
                    )
                )
            )
            heartbeat_at = now

    def status():
        result = {
            **machine.status(),
            **brief_status(),
            'mode': args.mode,
            'mock': args.mock,
            'software_stopped': software_stopped,
            'motor_enable_requested': ever_enabled,
            'initial_motion': startup_status,
            'failure': failure,
            'final_arm_modes_restored': False,
            'mode_restore_policy': 'Next bringup sets modes with torque OFF.',
        }
        if args.mock:
            result['all_off_confirmed'] = False
            result['physical_state_confirmed'] = False
        return _json_safe(result)

    def stop_service(_request, response):
        requested_stop[0] = requested_stop[0] or 'Stop service requested'
        response.success = True
        response.message = (
            'Ordered stop requested; poll /friction_runtime/status for all_off_confirmed'
        )
        return response

    def start_position_service(_request, response):
        try:
            if requested_stop[0] is not None:
                raise ValueError(requested_stop[0])
            machine.request_position_start(time.monotonic())
            response.success = True
            response.message = 'Position enable requested after actual-start preparation'
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def status_service(_request, response):
        response.success = True
        response.message = json.dumps(status(), allow_nan=False)
        return response

    node.create_service(Trigger, '/friction_runtime/stop', stop_service)
    node.create_service(Trigger, '/friction_runtime/status', status_service)
    if args.defer_position_enable:
        node.create_service(
            Trigger, '/friction_runtime/start_position', start_position_service
        )

    def save(force=False):
        nonlocal last_phase, last_ready
        ready = ready_for_commands()
        if last_phase != machine.phase:
            print(f'Friction runtime: {machine.phase} {machine.reason}', flush=True)
            if machine.phase == 'shutdown_unconfirmed':
                if not ever_enabled:
                    print(
                        'Startup failed before any motor ON request. Physical OFF readback is '
                        'unavailable; closing startup processes.',
                        flush=True,
                    )
                elif control is None or control.poll() is not None:
                    print(
                        'Torque OFF is UNCONFIRMED. Controller/bus process is no longer alive.',
                        flush=True,
                    )
                else:
                    print(
                        'Torque OFF is UNCONFIRMED. Motor power may be cut or communication lost. '
                        'Ctrl+C closes ROS processes after the stop deadline. '
                        'software exit does not confirm motor OFF.',
                        flush=True,
                    )
            if machine.phase == 'enabling' and machine.current_joints:
                print(
                    'Gravity/current goal primed. Firmware brake/goal delays are unchanged; '
                    'preloaded current is not proof of support during that transition.',
                    flush=True,
                )
            last_phase = machine.phase
            force = True
        publish_heartbeat(force)
        if force or ready != last_ready:
            if task_required and ready and not last_ready:
                print(f'{controller} ready for targets.', flush=True)
            shared_status.status(status())
            last_ready = ready

    def spin(seconds=0.02):
        # Keep the executor registration and its ready-callback iterator alive.
        # rclpy.spin_once(node) adds/removes the node on every 400 Hz message.
        executor.spin_once(timeout_sec=seconds)
        publish_heartbeat()

    def call(client, request, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Service unavailable: {client.srv_name}')
            spin()
        future = client.call_async(request)
        while not future.done():
            if time.monotonic() >= deadline:
                client.remove_pending_request(future)
                raise TimeoutError(f'Service response timed out: {client.srv_name}')
            spin()
        result = future.result()
        if result is None:
            raise RuntimeError(f'Empty service response: {client.srv_name}')
        return result

    def set_gate(enabled):
        nonlocal gate_enabled, gate_may_be_enabled
        if args.mode != 'current':
            return
        request = SetBool.Request()
        request.data = enabled
        if enabled:
            # A lost response does not prove the controller rejected ON.
            gate_may_be_enabled = True
        response = call(gate, request)
        if not response.success:
            raise RuntimeError('External effort gate rejected request: ' + response.message)
        deadline = time.monotonic() + 3.0
        while True:
            applied = call(gate_status, Trigger.Request())
            if (
                applied.success
                and json.loads(applied.message).get('motor_ready_applied') is enabled
            ):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Controller did not apply motor-ready gate in an RT update')
            spin()
        gate_enabled = enabled
        gate_may_be_enabled = enabled

    def apply_requests(requests):
        nonlocal ever_enabled, failure
        for joint, enabled in requests:
            if enabled and requested_stop[0] is not None:
                break
            if enabled and machine.phase != 'enabling':
                break
            machine.requested(joint, enabled, time.monotonic())
            ever_enabled = ever_enabled or enabled
            request = SetDataToDxl.Request()
            request.id = joint
            request.item_name = 'Torque Enable'
            request.item_data = int(enabled)
            try:
                response = call(writer, request)
                if not response.result:
                    raise RuntimeError(f'Drive {joint} rejected torque request')
                if enabled:
                    # Service waits spin the executor and may expose a drive
                    # fault. Re-evaluate before sending ON to another axis.
                    machine.step(time.monotonic())
            except Exception as exc:
                failure = str(exc)
                machine.request_stop(time.monotonic(), failure)
                if enabled:
                    break

    def wait_spawner(process):
        deadline = time.monotonic() + 50.0
        while process.poll() is None:
            spin()
            if requested_stop[0] is not None:
                raise InterruptedError(requested_stop[0])
            if control.poll() is not None:
                raise RuntimeError(
                    f'Controller manager exited. {children.error("controller_manager")}'
                )
            if time.monotonic() >= deadline:
                raise TimeoutError('Controller spawner timed out')
        if process.returncode:
            raise RuntimeError(f'Controller spawner failed. {children.error("spawner")}')

    try:
        try:
            children.start(
                'robot_state_publisher',
                [
                    'ros2',
                    'run',
                    'robot_state_publisher',
                    'robot_state_publisher',
                    '--ros-args',
                    '--params-file',
                    str(parameter_file),
                ],
            )
            control = children.start(
                'controller_manager',
                [
                    'ros2',
                    'run',
                    'controller_manager',
                    'ros2_control_node',
                    '--ros-args',
                    '--params-file',
                    str(args.controllers),
                    '--params-file',
                    str(parameter_file),
                    '--disable-external-lib-logs',
                ],
            )
            spawner = children.start(
                'spawner',
                [
                    'ros2',
                    'run',
                    'controller_manager',
                    'spawner',
                    'joint_state_broadcaster',
                    controller,
                    '--controller-manager-timeout',
                    '40',
                ],
            )
            wait_spawner(spawner)
            if not args.mock:
                settings = {}
                for joint in range(1, 7):
                    settings[joint] = {}
                    for item in CONFIGURATION_ITEMS:
                        if requested_stop[0] is not None:
                            raise InterruptedError(requested_stop[0])
                        request = GetDataFromDxl.Request()
                        request.id, request.item_name, request.timeout_sec = joint, item, 1.0
                        response = call(reader, request)
                        if not response.result:
                            raise RuntimeError(
                                f'Drive {joint}: startup read failed for {item}'
                            )
                        settings[joint][item] = response.item_data
                machine.configure_readback(settings)
            machine.started_at = time.monotonic()
            if args.mode == 'current':
                set_gate(False)
            if args.leader_pid is not None:
                from .runtime_exclusion import require_paired_leader

                require_paired_leader(args.leader_pid)
                deadline = time.monotonic() + 5.
                while time.monotonic() - leader_at > .3:
                    if requested_stop[0] or time.monotonic() > deadline:
                        raise RuntimeError('No live L100 input at current-mode startup')
                    spin()
            if args.mock:
                print(
                    'Mock runtime. No drive writes or physical confirmation.',
                    flush=True,
                )
                machine.phase = 'running'
            save(True)
        except Exception as exc:
            failure = str(exc)
            machine.request_stop(time.monotonic(), failure)

        while True:
            spin()
            now = time.monotonic()
            if requested_stop[0] is not None:
                machine.request_stop(now, requested_stop[0])
            if control is None or control.poll() is not None:
                if not machine.safe_to_exit:
                    failure = (
                        failure or 'Controller manager exited before physical OFF confirmation'
                    )
                    machine.phase = 'shutdown_unconfirmed'
                    machine.reason = failure
                save(True)
                break
            if args.mock:
                requests = ()
                if machine.stop_at is not None:
                    machine.phase = 'stopped'
            else:
                if (args.leader_pid is not None and machine.phase in ('priming', 'enabling')
                        and now - leader_at > .3):
                    machine.request_stop(now, 'Lost L100 input during current-mode enable')
                requests = machine.step(now)
                for axis, peak in machine.startup.get('settling_peak_rad', {}).items():
                    if axis not in settling_reported:
                        settling_reported.add(axis)
                        limit_deg = math.degrees(machine.start_drift_tolerance_rad)
                        print(
                            f'WARNING: J{axis} moved {math.degrees(peak):+.4f} deg during enable '
                            f'(startup limit {limit_deg:g} deg)',
                            flush=True,
                        )
            if machine.stop_at is not None and requested_stop[0] is None and failure is None:
                failure = machine.reason
            if machine.stop_at is not None and gate_may_be_enabled:
                try:
                    # Controller gate OFF also clears external input and friction;
                    # original gravity continues throughout the brake transition.
                    set_gate(False)
                except Exception as exc:
                    failure = str(exc)
            # A stop acknowledgement queues work; wait for RT to report its
            # gravity-only stopping/completion state before torque-OFF writes.
            if (
                machine.stop_at is None
                or not ever_enabled
                or stop_output_acknowledged(args.mode, gate_may_be_enabled)
            ):
                apply_requests(requests)
            if (
                machine.accept_external
                and requested_stop[0] is None
                and args.mode == 'current'
                and not gate_enabled
            ):
                try:
                    set_gate(True)
                except Exception as exc:
                    failure = str(exc)
                    machine.request_stop(time.monotonic(), failure)
            save()
            if machine.safe_to_exit:
                save(True)
                break
            if machine.phase == 'shutdown_unconfirmed' and (
                not ever_enabled or requested_stop[0] is not None
            ):
                # The generated URDF inhibited automatic ON, and this process
                # sent no ON request. An explicit stop also closes processes
                # after the bounded OFF attempt (e.g. power cut by E-stop).
                # Neither case turns unavailable readback into confirmed OFF.
                save(True)
                break
    finally:
        explicit_exit = (
            requested_stop[0] is not None and machine.phase == 'shutdown_unconfirmed'
        )
        can_stop = (
            machine.safe_to_exit
            or not ever_enabled
            or control is None
            or control.poll() is not None
            or explicit_exit
        )
        if can_stop:
            children.stop_all(
                confirmed_off=machine.safe_to_exit,
                never_enabled=not ever_enabled,
                bus_owner_exited=control is None or control.poll() is not None,
                shutdown_requested=explicit_exit,
            )
            software_stopped = True
            if not machine.safe_to_exit and ever_enabled:
                print(
                    'ROS child processes stopped. Motor OFF remains UNCONFIRMED; '
                    'check emergency-stop/motor power before another bringup.',
                    flush=True,
                )
        else:
            # Unexpected exceptions must not silently kill the only gravity/bus
            # owner. Normal signal/service shutdown is handled by the loop above.
            machine.phase = 'shutdown_unconfirmed'
            machine.reason = 'Supervisor failed before OFF; ROS children remain alive'
            print(machine.reason, flush=True)
        save(True)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        shared_status.close()
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)
    return 0 if machine.safe_to_exit and failure is None else 1


if __name__ == '__main__':
    raise SystemExit(main())
