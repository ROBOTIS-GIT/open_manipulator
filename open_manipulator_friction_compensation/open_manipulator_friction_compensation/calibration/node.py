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

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from .protocol import JOINTS
from .trajectory_transport import compact_points


def prepare_goal(data, acceleration_limit):
    """Reduce only the measured-start homing path at runtime."""
    sent, _ = compact_points(data, acceleration_limit=acceleration_limit)
    return playback_goal(sent['t'], sent['q'], sent['v'])


def playback_goal(times, positions, velocities):
    """Populate the trajectory message from the reviewed knots before subscribing."""
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    for t, q, v in zip(times, positions, velocities):
        point = JointTrajectoryPoint(positions=q.tolist(), velocities=v.tolist())
        ns = round(t * 1e9)
        point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
        goal.trajectory.points.append(point)
    return goal
