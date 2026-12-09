"""Moves the arm through a list of poses, one every few seconds."""
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from arm_control.common import ARM_JOINTS, ARM_TOPIC, make_trajectory

# Angles in radians for joint1 to joint4
POSES = [
    [0.8, 0.5, 0.6, 0.3],
    [-0.8, 0.4, 0.8, 0.2],
    [0.0, -0.5, -0.6, -0.3],
    [0.0, 0.0, 0.0, 0.0],
]


class TrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('trajectory_publisher')
        self.publisher = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.index = 0
        self.create_timer(3.0, self.publish_next)

    def publish_next(self):
        pose = POSES[self.index % len(POSES)]
        self.publisher.publish(make_trajectory(ARM_JOINTS, pose, 2.0))
        self.get_logger().info(f'Moving to {pose}')
        self.index += 1


def main():
    rclpy.init()
    node = TrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
