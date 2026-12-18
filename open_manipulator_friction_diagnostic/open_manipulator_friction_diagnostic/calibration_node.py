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

"""Collect one complete, unloaded position-mode calibration and confirm shutdown."""

import argparse
import json
from pathlib import Path
import signal
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .acquisition_timing import AcquisitionTiming
from .calibration_plan import load_reviewed
from .device_identity import require_unit
from .homing_review import (
    EnableSettling,
    rebase_homing,
    require_unchanged_start,
    review_in_worker,
)
from .node import prepare_goal
from .position_runtime import require_position_runtime, RuntimeHeartbeat
from .protocol import JOINTS, validate_urdf_plan
from .runtime import wait_for_motor_shutdown
from .settling import SettlingMonitor
from .tracking_delay import at, CollectionTrackingDelay


class Collector(Node):
    def __init__(self, meta):
        super().__init__('friction_calibration')
        self.meta = meta
        self.config = meta['config']
        self.latest = None
        self.last_stamp = None
        self.last_rx = time.monotonic()
        self.failure = None
        self.timing = AcquisitionTiming(meta)
        self.rest = SettlingMonitor(meta)
        self.delays = np.zeros(6)
        self.reference = None
        self.epoch = None
        self.record = False
        self.count = 0
        self.lock = threading.Lock()
        self.max_tracking = 0.0
        self.max_raw_tracking = 0.0
        self.tracking = None
        self.buffer = np.empty((int((meta['duration_s'] + 1) * 600), 19))
        self.runtime_monitor = False
        self.runtime_heartbeat = RuntimeHeartbeat()
        self.create_subscription(
            String,
            '/friction_runtime/heartbeat',
            self.receive_runtime,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_timer(0.05, self.poll_runtime)
        self.client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.create_subscription(
            JointState,
            '/joint_states',
            self.state,
            QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(String, '~/status', latched)

    def receive_runtime(self, message):
        try:
            self.runtime_heartbeat.observe(json.loads(message.data), time.monotonic())
            self.poll_runtime()
        except Exception as exc:
            self.failure = str(exc)

    def poll_runtime(self):
        if not self.runtime_monitor or self.failure:
            return
        try:
            self.runtime_heartbeat.check(time.monotonic(), preparing=self.reference is None)
        except Exception as exc:
            self.failure = str(exc)

    def check_runtime(self, *, preparing=False):
        if self.failure:
            raise RuntimeError(self.failure)
        return require_position_runtime(
            json.loads(self.call('/friction_runtime/status', timeout=2.0)), preparing=preparing
        )

    def wait_settled(self, phase):
        monitor = EnableSettling()
        started = time.monotonic()
        self.status(phase)
        while True:
            with self.lock:
                q, v, _ = self.latest
                stamp, received = self.last_stamp, self.last_rx
                failure = self.failure
            if failure or time.monotonic() - received > 0.1:
                raise RuntimeError(failure or 'Stale position state while settling')
            if monitor.observe(stamp, q, v):
                self.check_runtime()
                return q.copy(), v.copy(), time.monotonic() - started
            if time.monotonic() - started > 5.0:
                raise RuntimeError(
                    f'Position did not settle within 5 seconds. last velocity={v.tolist()}'
                )
            time.sleep(0.005)

    def status(self, phase, **values):
        text = json.dumps(dict(phase=phase, **values))
        self.publisher.publish(String(data=text))
        self.get_logger().info(phase)

    def state(self, msg):
        with self.lock:
            if self.failure or not all(j in msg.name for j in JOINTS):
                return
            if any(len(x) != len(msg.name) for x in (msg.position, msg.velocity, msg.effort)):
                self.failure = 'Position, velocity and effort states are required'
                return
            ids = [msg.name.index(j) for j in JOINTS]
            q, v, e = [np.asarray(x)[ids] for x in (msg.position, msg.velocity, msg.effort)]
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not np.isfinite(np.r_[stamp, q, v, e]).all():
                self.failure = 'Nonfinite measured state'
                return
            if self.last_stamp is not None:
                gap = stamp - self.last_stamp
                if gap <= 0:
                    self.failure = 'Nonmonotonic measured state'
                    return
                if self.record and gap > 0.05 and not self.timing.allowed(
                    self.last_stamp - self.epoch, stamp - self.epoch
                ):
                    self.failure = f'Acquisition state gap exceeds window limit: {gap:.6f} s'
                    return
            self.latest = (q, v, e)
            self.last_stamp = stamp
            self.last_rx = time.monotonic()
            if self.reference is None or self.epoch is None:
                return
            t = stamp - self.epoch
            if t < 0:
                return
            if self.tracking is not None:
                try:
                    self.rest.observe(t, q)
                    self.tracking.observe(t, q)
                except ValueError as exc:
                    self.failure = str(exc)
                    return
                self.delays = self.tracking.delays
            errors = abs(q - at(self.reference, t, self.delays))
            error = float(np.max(errors))
            raw = abs(q - at(self.reference, t, np.zeros(6)))
            self.max_raw_tracking = max(self.max_raw_tracking, float(np.max(raw)))
            self.max_tracking = max(self.max_tracking, error)
            if error > 0.08:
                j = int(np.argmax(errors))
                self.failure = (
                    f'Position tracking error on joint{j + 1}: {error:.4f} rad '
                    f'(raw {raw[j]:.4f}, position lag {self.delays[j]:.4f} s)'
                )
                return
            if self.record and t <= self.reference['t'][-1] + 0.05:
                if self.count >= len(self.buffer):
                    self.failure = 'Acquisition buffer full'
                    return
                age = self.get_clock().now().nanoseconds * 1e-9 - stamp
                if age > 0.1:
                    self.failure = f'Acquisition sample older than 100 ms: {age:.6f} s'
                    return
                self.buffer[self.count] = np.r_[t, q, v, e]
                self.count += 1

    def call(self, name, timeout=30.0):
        client = self.create_client(Trigger, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError('Service unavailable: ' + name)
            future = client.call_async(Trigger.Request())
            end = time.monotonic() + timeout
            while not future.done():
                if time.monotonic() > end:
                    raise RuntimeError('Service timeout: ' + name)
                time.sleep(0.01)
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            return response.message
        finally:
            self.destroy_client(client)

    def run_goal(self, data, prepared, *, record=False):
        label = 'COLLECTING' if record else 'HOMING'
        goal, _ = prepared
        lead = 5.0 if record else 1.0
        self.check_runtime()
        tracking = CollectionTrackingDelay(self.meta, data) if record else None
        with self.lock:
            self.reference, self.record, self.tracking = data, record, tracking
            self.epoch = self.get_clock().now().nanoseconds * 1e-9 + lead
        ns = round(self.epoch * 1e9)
        goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec = divmod(
            ns, 10**9
        )
        handle = None
        started = time.monotonic()
        try:
            request = self.client.send_goal_async(goal)
            while not request.done():
                if self.failure or time.monotonic() - started > 30:
                    raise RuntimeError(self.failure or 'Trajectory acceptance timed out')
                time.sleep(0.005)
            handle = request.result()
            if not handle.accepted:
                raise RuntimeError('Trajectory rejected')
            result = handle.get_result_async()
            self.status(label, duration_s=float(data['t'][-1]))
            while not result.done():
                now = time.monotonic()
                elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.epoch
                if self.failure or now - self.last_rx > 0.1:
                    raise RuntimeError(self.failure or 'Joint state reception stopped')
                if elapsed > data['t'][-1] + 15:
                    raise RuntimeError('Trajectory did not finish on time')
                time.sleep(0.005)
            if (
                self.failure
                or result.result().status != GoalStatus.STATUS_SUCCEEDED
                or result.result().result.error_code != 0
            ):
                raise RuntimeError(self.failure or str(result.result().result))
        except BaseException:
            if handle is not None:
                cancelled = handle.cancel_goal_async()
                end = time.monotonic() + 2
                while not cancelled.done() and time.monotonic() < end:
                    time.sleep(0.005)
            raise
        finally:
            with self.lock:
                self.record = False
                self.reference = None
                self.epoch = None
        if record:
            self.rest.finish()
            if len(self.tracking.results) != len(JOINTS):
                raise ValueError('Missing slow position-lag measurements')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--baseline', type=Path, required=True)
    args = parser.parse_args(argv)
    folder = args.output.resolve()
    meta, data = load_reviewed(folder, args.baseline)
    c = meta['config']
    require_unit(c)
    anchors = [s[k] for s in meta['segments'] for k in ('start', 'stop')]
    prepared = prepare_goal(data, c['max_acceleration_rad_s2'], anchors)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Collector(meta)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()

    def stop(_signum, _frame):
        node.failure = 'Collection interrupted'

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    report = {
        'source': 'hardware',
        'completed': False,
        'failure': None,
        'plan_sha256': meta['sha256'],
    }
    status_path = folder / 'runtime/runtime.json'
    try:
        node.status('WAITING_FOR_POSITION_CONTROLLER')
        deadline = time.monotonic() + 120
        while node.latest is None or not node.client.server_is_ready():
            if node.failure or time.monotonic() > deadline:
                raise RuntimeError(node.failure or 'Position bringup timed out')
            time.sleep(0.02)
        node.runtime_monitor = True
        while node.check_runtime(preparing=True)['phase'] != 'awaiting_position_start':
            if node.failure or time.monotonic() > deadline:
                raise RuntimeError(
                    node.failure or 'Drives did not become ready for torque-OFF preparation'
                )
            time.sleep(0.05)
        q, v, _ = node.latest
        node.status('PREPARING_HOMING', motors_enabled=False)
        homing, info = review_in_worker(q, v, c, folder / 'robot.urdf', folder)
        prepare_goal(homing, c['max_acceleration_rad_s2'])
        if node.check_runtime(preparing=True)['phase'] != 'awaiting_position_start':
            raise RuntimeError('Drive state changed while reviewing the approach')
        require_unchanged_start(q, node.latest[0], node.latest[1])
        if node.failure or time.monotonic() - node.last_rx > 0.1:
            raise RuntimeError(node.failure or 'Stale torque-OFF state')
        node.call('/friction_runtime/start_position')
        deadline = time.monotonic() + 30.0
        while not node.check_runtime(preparing=True)['ready']:
            if time.monotonic() > deadline:
                raise RuntimeError('Motors did not become ready after preparation')
            time.sleep(0.05)

        settled_q, settled_v, _ = node.wait_settled('SETTLING_AFTER_ENABLE')
        homing, info = rebase_homing(homing, info, settled_q, settled_v, c)
        validate_urdf_plan(homing, (folder / 'robot.urdf').read_text())
        approach = prepare_goal(homing, c['max_acceleration_rad_s2'])
        require_unchanged_start(settled_q, node.latest[0], node.latest[1])
        node.run_goal(homing, approach)
        node.wait_settled('SETTLING_AFTER_HOMING')
        if max(abs(node.latest[0])) > 0.01:
            raise RuntimeError('Arm did not reach the start of the scan')
        node.run_goal(data, prepared, record=True)
        node.wait_settled('SETTLING_AFTER_COLLECTION')
        if max(abs(node.latest[0])) > 0.01:
            raise RuntimeError('Arm did not return to zero')
        report['completed'] = True
    except BaseException as exc:
        report['failure'] = f'{type(exc).__name__}: {exc}'
        node.get_logger().error(report['failure'])
    finally:
        node.runtime_monitor = False
        node.status('STOPPING_MOTORS')
        try:
            try:
                state = json.loads(status_path.read_text())
            except (OSError, ValueError):
                state = {}
            if not (state.get('software_stopped') or state.get('all_off_confirmed')):
                node.call('/friction_runtime/stop', timeout=2.0)
            wait_for_motor_shutdown(status_path)
        except Exception as exc:
            report.update(completed=False, failure=f'Motor shutdown unconfirmed: {exc}')
            node.get_logger().error(report['failure'])
        executor.shutdown()
        worker.join(timeout=2)
        node.destroy_node()
        rclpy.shutdown()
    if node.failure:
        report.update(completed=False, failure=report['failure'] or node.failure)
    if report['completed']:
        a = node.buffer[: node.count]
        np.savez_compressed(
            folder / 'measurements.npz',
            t=a[:, 0],
            q=a[:, 1:7],
            v=a[:, 7:13],
            effort=a[:, 13:19],
        )
    (folder / 'collection.json').write_text(json.dumps(report, indent=2))
    return 0 if report['completed'] and not node.failure else 1


if __name__ == '__main__':
    raise SystemExit(main())
