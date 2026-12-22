#!/usr/bin/env python3
#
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

"""L100 position reference bridge; never starts or switches follower controllers."""

import math
import time


def ordered_positions(names, values, required):
    if len(names) != len(values) or len(set(names)) != len(names):
        return None
    mapping = dict(zip(names, values))
    if any(name not in mapping for name in required):
        return None
    result = [mapping[name] for name in required]
    return result if all(math.isfinite(x) for x in result) else None


def waiting_reason(enabled, leader_age, follower_age, subscribers, timeout, states):
    """Explain loss of readiness without changing the reference/enable policy."""
    if follower_age >= timeout:
        return 'FOLLOWER_STALE: no fresh follower telemetry'
    faults = [s for s in states if s.get('mode') == 2.0]
    if faults:
        s = faults[0]
        residuals = ''
        if 'qp_primal_residual' in s and 'qp_dual_residual' in s:
            residuals = (
                f' qp_primal_residual={s["qp_primal_residual"]:.6g}'
                f' qp_dual_residual={s["qp_dual_residual"]:.6g}'
            )
        return (
            'QP_FALLBACK: follower holds its fault pose; '
            f'failure_reason={s.get("failure_reason")} qp_status={s.get("qp_status")} '
            f'qp_iterations={s.get("qp_iterations")}{residuals}; explicit reset required'
        )
    if not enabled:
        return 'FOLLOWER_NOT_READY: follower reports enabled=0'
    if leader_age >= timeout:
        return 'LEADER_STALE: no fresh L100 trajectory'
    if subscribers == 0:
        return 'NO_REFERENCE_SUBSCRIBER: follower reference endpoint unavailable'
    return ''


def joint_gap(leader, reference):
    """Largest signed leader minus follower mismatch in F3M joint order."""
    errors = [a - b for a, b in zip(leader, reference)]
    index = max(range(len(errors)), key=lambda i: abs(errors[i]))
    return index + 1, errors[index]


class ReferenceSync:
    """Blend the held reference into the live leader, then pass targets through."""

    def __init__(self, timeout):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Positive state timeout required')
        self.timeout = timeout
        self.has_followed = False
        self.reset()

    def reset(self):
        self.phase = 'WAITING'
        self.last = None
        self.start = self.command = None

    @staticmethod
    def travel_time(start, goal):
        return abs(joint_gap(goal, start)[1]) / 0.25  # rad/s during synchronization

    @staticmethod
    def interpolate(start, goal, fraction):
        return [a + fraction * (b - a) for a, b in zip(start, goal)]

    @staticmethod
    def can_reconnect(leader, reference):
        return abs(joint_gap(leader, reference)[1]) <= math.radians(5.)

    def target(self, now, leader, reference):
        if self.last is not None and now - self.last >= self.timeout:
            self.reset()
        if self.phase == 'FOLLOWING':
            self.last = now
            return leader
        if self.phase != 'SYNCING':
            # Only a lost session requires re-alignment. Initial startup always blends.
            if self.has_followed and not self.can_reconnect(leader, reference):
                self.phase = 'ALIGN'
                return None
            self.phase = 'SYNCING'
            self.last = now
            self.elapsed = 0.
            self.start = self.command = reference
            # Peak slope of quintic smoothstep is 1.875.
            self.duration = max(1., 1.875 * self.travel_time(reference, leader))
            return reference

        dt = min(.02, max(0., now - self.last))
        self.last = now
        self.elapsed += dt
        t = min(1., self.elapsed / self.duration)
        blend = t ** 3 * (10. + t * (-15. + 6. * t))
        desired = leader if t == 1. else self.interpolate(self.start, leader, blend)
        # A moving leader can outrun the original ramp. Limit each step until
        # the command actually reaches the live target, even after the timer ends.
        step_time = self.travel_time(self.command, desired)
        if step_time > dt:
            self.command = self.interpolate(self.command, desired, dt / step_time)
        else:
            self.command = desired
            if t == 1.:
                self.phase = 'FOLLOWING'
                self.has_followed = True
        return self.command


def main(args=None):
    from .impedance_teleop import spin_bridge
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile
    from control_msgs.msg import DynamicJointState
    from std_msgs.msg import Float64MultiArray, String
    from trajectory_msgs.msg import JointTrajectory

    class Bridge(Node):
        def __init__(self):
            super().__init__('l100_impedance_leader')
            defaults = {
                'leader_topic': '/leader/joint_trajectory',
                'follower_state_topic': '/joint_impedance_controller/state',
                'reference_topic': '/joint_impedance_controller/reference',
                'joint_names': [f'joint{i}' for i in range(1, 7)],
                'publish_rate_hz': 100.0,
                'state_timeout_s': 0.3,
            }
            for name, value in defaults.items():
                self.declare_parameter(name, value)

            def param(name):
                return self.get_parameter(name).value

            self.names = param('joint_names')
            if len(self.names) != 6 or len(set(self.names)) != 6:
                raise ValueError(
                    'joint_names must contain six unique leader arm joints in follower order'
                )
            rate = param('publish_rate_hz')
            if not math.isfinite(rate) or rate <= 0 or rate > 400:
                raise ValueError('publish_rate_hz must be in (0, 400]')
            self.timeout = param('state_timeout_s')
            self.sync = ReferenceSync(self.timeout)
            self.leader = self.reference = None
            self.leader_time = self.follower_time = float('-inf')
            self.sequence = None
            self.enabled = False
            self.follower_states = []
            self.previous_phase = None
            self.previous_wait_reason = None
            self.publisher = self.create_publisher(
                Float64MultiArray, param('reference_topic'), QoSProfile(depth=1)
            )
            self.status = self.create_publisher(String, '~/status', 1)
            self.create_subscription(
                JointTrajectory, param('leader_topic'), self.on_leader, qos_profile_sensor_data
            )
            self.create_subscription(
                DynamicJointState,
                param('follower_state_topic'),
                self.on_follower,
                qos_profile_sensor_data,
            )
            self.create_timer(1.0 / rate, self.tick)
            self.get_logger().info(
                'Waiting for fresh leader commands and enabled follower impedance telemetry. '
                'Starting from the held joint reference.'
            )

        def on_leader(self, msg):
            values = (
                ordered_positions(msg.joint_names, msg.points[0].positions, self.names)
                if len(msg.points) == 1
                else None
            )
            if values is None:
                self.leader_time = float('-inf')
                return
            self.leader, self.leader_time = values, time.monotonic()

        def on_follower(self, msg):
            # Synchronization starts from the current target, not the tracking error.
            try:
                if len(msg.joint_names) != len(msg.interface_values) or len(
                    set(msg.joint_names)
                ) != len(msg.joint_names):
                    raise ValueError('malformed names')
                joints = {}
                for name, state in zip(msg.joint_names, msg.interface_values):
                    if len(state.interface_names) != len(state.values):
                        raise ValueError('malformed interfaces')
                    joints[name] = dict(zip(state.interface_names, state.values))
                states = [joints[f'joint{i}'] for i in range(1, 7)]
                self.follower_states = states
                reference = [s['reference_position'] for s in states]
                sequence = states[0]['update_sequence']
                if not all(math.isfinite(x) for x in reference + [sequence]):
                    raise ValueError('nonfinite state')
                if self.sequence is not None and sequence <= self.sequence:
                    self.sync.reset()
                    if sequence == self.sequence:
                        return
                self.sequence = sequence
                self.enabled = all(s['enabled'] == 1.0 for s in states)
                if not self.enabled:
                    self.sync.reset()
                self.reference = reference
                self.follower_time = time.monotonic()
            except (KeyError, ValueError):
                self.enabled = False
                self.sync.reset()

        def tick(self):
            now = time.monotonic()
            ready = (
                self.enabled
                and now - self.leader_time < self.timeout
                and now - self.follower_time < self.timeout
                and self.publisher.get_subscription_count() > 0
            )
            if not ready:
                self.sync.reset()
            else:
                target = self.sync.target(now, self.leader, self.reference)
                if target is not None:
                    self.publisher.publish(Float64MultiArray(data=target))
                else:
                    joint, gap = joint_gap(self.leader, self.reference)
                    self.get_logger().info(
                        f'ALIGN: Reconnect. L100 - target J{joint} {math.degrees(gap):+.1f} deg. '
                        'Align all joints within 5 deg.', throttle_duration_sec=3.0)
            if self.sync.phase != self.previous_phase and self.sync.phase != 'ALIGN':
                detail = {
                    'WAITING': 'No new targets; follower holds its last reference.',
                    'SYNCING': 'Blending from held joint reference to L100 target.',
                    'FOLLOWING': 'Synchronization complete; live leader tracking active.',
                }[self.sync.phase]
                self.get_logger().info(f'{self.sync.phase}: {detail}')
            self.previous_phase = self.sync.phase
            reason = (
                waiting_reason(
                    self.enabled,
                    now - self.leader_time,
                    now - self.follower_time,
                    self.publisher.get_subscription_count(),
                    self.timeout,
                    self.follower_states,
                )
                if self.sync.phase == 'WAITING'
                else ''
            )
            if reason and reason != self.previous_wait_reason:
                self.get_logger().warning(reason)
            self.previous_wait_reason = reason
            self.status.publish(String(data=self.sync.phase))

    spin_bridge(Bridge, args)


if __name__ == '__main__':
    main()
