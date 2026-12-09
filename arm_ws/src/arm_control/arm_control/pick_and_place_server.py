"""Action server that runs a full pick and place cycle."""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from arm_interfaces.action import PickAndPlace

from arm_control.common import (ARM_JOINTS, ARM_TOPIC, GRIPPER_JOINTS,
                                GRIPPER_TOPIC, make_trajectory)
from arm_control.kinematics import dimensions_from_urdf, forward, inverse

MOVING_TO_PICK, GRIPPING, MOVING_TO_DROP, DROPPING = 0, 1, 2, 3
OPEN, CLOSED = 0.015, 0.0
PERIOD = 0.1  # seconds between feedback messages


class Stop(Exception):
    """Ends the sequence early."""


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.tolerance_mm = self.declare_parameter('tolerance_mm', 10.0).value
        self.joint_speed = self.declare_parameter('joint_speed', 0.5).value  # rad/s

        self.dimensions = None
        self.joints = {}
        self.busy = False
        self.lock = threading.Lock()

        self.arm_publisher = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.gripper_publisher = self.create_publisher(JointTrajectory, GRIPPER_TOPIC, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        self.create_subscription(
            String, '/robot_description', self.on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.server = ActionServer(
            self, PickAndPlace, 'pick_and_place',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda request: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info('Waiting for goals on /pick_and_place')

    def on_description(self, message):
        self.dimensions = dimensions_from_urdf(message.data)
        self.get_logger().info(f'Link lengths (m): {tuple(self.dimensions)}')

    def on_joint_state(self, message):
        self.joints.update(zip(message.name, message.position))

    def on_goal(self, request):
        with self.lock:
            if self.busy:
                self.get_logger().warn('Busy, goal rejected')
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        result = PickAndPlace.Result()
        try:
            self.run_sequence(goal_handle)
            goal_handle.succeed()
            result.success = True
            self.get_logger().info('Pick and place finished')
        except Stop as reason:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            result.success = False
            self.get_logger().error(str(reason))
        finally:
            self.busy = False
        return result

    def run_sequence(self, goal_handle):
        if self.dimensions is None or not all(n in self.joints for n in ARM_JOINTS):
            raise Stop('No data from the arm yet, is the simulation running?')

        # Solve both poses first, so nothing is picked up that cannot be dropped
        targets = {}
        for label, pose in (('pick', goal_handle.request.pick_pose),
                            ('drop', goal_handle.request.drop_pose)):
            point = (pose.position.x, pose.position.y, pose.position.z)
            joints = inverse(*point, self.dimensions)
            if joints is None:
                raise Stop(f'The {label} pose {point} is unreachable')
            self.get_logger().info(f'{label} angles: {[round(a, 3) for a in joints]}')
            targets[label] = (joints, point)

        self.set_gripper(goal_handle, OPEN)
        self.move(goal_handle, MOVING_TO_PICK, *targets['pick'])
        self.set_gripper(goal_handle, CLOSED, GRIPPING)
        self.move(goal_handle, MOVING_TO_DROP, *targets['drop'])
        self.set_gripper(goal_handle, OPEN, DROPPING)

    def arm_positions(self):
        return [self.joints[name] for name in ARM_JOINTS]

    def check_cancel(self, goal_handle):
        if goal_handle.is_cancel_requested:
            # Hold the current position
            self.arm_publisher.publish(
                make_trajectory(ARM_JOINTS, self.arm_positions(), 0.5))
            raise Stop('Goal cancelled')

    def report(self, goal_handle, status, distance_mm):
        feedback = PickAndPlace.Feedback()
        feedback.status = status
        feedback.distance = int(round(distance_mm))
        goal_handle.publish_feedback(feedback)

    def move(self, goal_handle, status, target_joints, target_point):
        change = max(abs(t - c) for t, c in zip(target_joints, self.arm_positions()))
        duration = max(2.0, change / self.joint_speed)
        self.arm_publisher.publish(make_trajectory(ARM_JOINTS, target_joints, duration))
        deadline = time.monotonic() + 3 * duration + 5
        while True:
            self.check_cancel(goal_handle)
            current = self.arm_positions()
            # Forward kinematics on /joint_states gives the distance to the target
            distance = 1000 * math.dist(forward(current, self.dimensions), target_point)
            self.report(goal_handle, status, distance)
            settled = max(abs(t - c) for t, c in zip(target_joints, current)) < 0.03
            if distance <= self.tolerance_mm and settled:
                return
            if time.monotonic() > deadline:
                raise Stop(f'Arm did not arrive, still {distance:.0f} mm away')
            time.sleep(PERIOD)

    def set_gripper(self, goal_handle, opening, status=None):
        self.gripper_publisher.publish(
            make_trajectory(GRIPPER_JOINTS, [opening, opening], 1.0))
        start = time.monotonic()
        while time.monotonic() - start < 4.0:
            self.check_cancel(goal_handle)
            if status is not None:
                self.report(goal_handle, status, 0)
            finger = self.joints.get(GRIPPER_JOINTS[0])
            if (time.monotonic() - start >= 1.0 and finger is not None
                    and abs(finger - opening) < 0.001):
                return
            time.sleep(PERIOD)
        self.get_logger().warn('Gripper did not reach its target, continuing')


def main():
    rclpy.init()
    node = PickAndPlaceServer()
    # Several threads, so joint states keep arriving while a goal is running
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
