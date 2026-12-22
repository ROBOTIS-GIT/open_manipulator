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

"""Position-mode initialization for paired OMY teleoperation."""

import json
import math
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from open_manipulator_friction_compensation.runtime.position_runtime import RuntimeHeartbeat
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .l100_impedance_leader import ordered_positions

JOINTS = [f'joint{j}' for j in range(1, 7)]


def goal(start, target, duration, epsilon):
    if any(abs(a - b) > math.pi for a, b in zip(start, target)):
        raise ValueError('Refusing a startup step over 180 degrees')
    request = FollowJointTrajectory.Goal()
    request.trajectory.joint_names = JOINTS
    # JTC uses a quintic spline when both endpoint derivatives are specified.
    for pose, seconds in ((start, 0.), (target, duration)):
        request.trajectory.points.append(JointTrajectoryPoint(
            positions=pose, velocities=[0.] * 6, accelerations=[0.] * 6,
            time_from_start=Duration(seconds=seconds).to_msg(),
        ))
    request.path_tolerance = [JointTolerance(name=j, position=.15) for j in JOINTS]
    request.goal_tolerance = [JointTolerance(name=j, position=epsilon) for j in JOINTS]
    request.goal_time_tolerance = Duration(seconds=5.).to_msg()
    return request


class PositionStart(Node):
    def __init__(self, folder):
        super().__init__('omy_position_start')
        self.folder = folder
        plan = json.loads((folder / 'plan.json').read_text())
        self.home = plan['startup.positions'][:6]
        self.ready = plan['startup.positions'][6:]
        self.duration = plan['startup.duration']
        self.epsilon = plan['startup.epsilon']
        self.runtime = RuntimeHeartbeat()
        self.q = self.v = None
        self.sample_at = self.leader_at = float('-inf')
        self.create_subscription(JointState, '/joint_states', self.state, qos_profile_sensor_data)
        self.create_subscription(
            JointTrajectory, '/leader/joint_trajectory', self.leader, qos_profile_sensor_data)
        self.create_subscription(
            String, '/friction_runtime/heartbeat',
            lambda msg: self.runtime.observe(json.loads(msg.data), time.monotonic()), 1)
        self.arm = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )

    def state(self, msg):
        self.q = ordered_positions(msg.name, msg.position, JOINTS)
        self.v = ordered_positions(msg.name, msg.velocity, JOINTS)
        if self.q is not None and self.v is not None:
            self.sample_at = time.monotonic()

    def leader(self, msg):
        if len(msg.points) == 1 and ordered_positions(
            msg.joint_names, msg.points[0].positions, JOINTS
        ) is not None:
            self.leader_at = time.monotonic()

    def wait(self, condition, timeout, label, *, preparing=False):
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.02)
            now = time.monotonic()
            if now > deadline:
                raise TimeoutError(f'Timed out waiting for {label}')
            if self.runtime.state is None and preparing:
                continue
            self.runtime.check(now, preparing=preparing)
            if self.q is None or self.v is None or now - self.sample_at > .25:
                if preparing:
                    continue
                raise RuntimeError('Missing or stale F3M arm feedback')
            if condition():
                return
        raise RuntimeError('Interrupted during startup')

    def trigger(self, name):
        client = self.create_client(Trigger, '/friction_runtime/' + name)
        if not client.wait_for_service(timeout_sec=3.):
            raise RuntimeError(f'Missing runtime service {name}')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'Runtime rejected {name}')

    def at_pose(self, target):
        return all(abs(a - b) < self.epsilon for a, b in zip(self.q, target)) and all(
            abs(v) < .03 for v in self.v)

    def settle(self, target):
        since = None

        def stable():
            nonlocal since
            if not self.at_pose(target):
                since = None
                return False
            if since is None:
                since = self.sample_at
            return self.sample_at - since >= .1

        self.wait(stable, 5., 'settled joint feedback')

    def move(self, name, target):
        self.get_logger().info(f'Position mode: moving to {name}')
        request = goal(self.q, target, self.duration, self.epsilon)
        sent = self.arm.send_goal_async(request)
        self.wait(sent.done, 3., 'trajectory acceptance')
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError(f'{name} trajectory rejected')
        result = handle.get_result_async()
        self.wait(result.done, self.duration + 8., name)
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f'{name} failed: {response.result.error_string}')
        self.settle(target)

    def run(self, mock):
        phase = 'running' if mock else 'awaiting_position_start'
        self.wait(lambda: self.runtime.state['phase'] == phase and self.arm.server_is_ready(),
                  55., 'position controller', preparing=True)
        goal(self.q, self.home, self.duration, self.epsilon)
        goal(self.home, self.ready, self.duration, self.epsilon)
        if not mock:
            self.trigger('start_position')
            self.wait(lambda: self.runtime.state['ready'], 16., 'drive enable', preparing=True)
        self.settle(self.q)
        self.move('Home', self.home)
        self.move('Ready', self.ready)
        (self.folder / 'ready').touch()

        def leader_active():
            if not self.at_pose(self.ready):
                raise RuntimeError('Lost Ready while starting L100')
            active = (self.folder / 'leader_active').exists()
            return active and time.monotonic() - self.leader_at < .3

        self.wait(leader_active, 45., 'active L100 controllers and live trajectory')
        self.get_logger().info('L100 active. Stopping F3M position control for handover.')
        (self.folder / 'handover.json').write_text(json.dumps(self.q))
        self.trigger('stop')


def main():
    args = rclpy.utilities.remove_ros_args(args=sys.argv)
    rclpy.init()
    node = PositionStart(Path(args[1]))
    try:
        node.run(args[2] == 'true')
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    except (RuntimeError, TimeoutError, ValueError) as exc:
        node.get_logger().error(f'Position startup aborted: {exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
