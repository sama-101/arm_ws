"""Sends JointTrajectory commands to a microcontroller over serial or Wi-Fi."""
import math
import socket
import time

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory

from arm_hardware.servo import (SERVO_NAMES, Motion, gripper_to_degrees,
                                joint_to_degrees, make_frame)


class UdpLink:
    """Wi-Fi connection with the same write() call as a serial port."""

    def __init__(self, ip, port):
        self.address = (ip, port)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def write(self, data):
        self.socket.sendto(data, self.address)


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        port = self.declare_parameter('port', '/dev/ttyACM0').value
        baud = self.declare_parameter('baud', 115200).value
        dry_run = self.declare_parameter('dry_run', False).value
        udp_ip = self.declare_parameter('udp_ip', '').value
        udp_port = self.declare_parameter('udp_port', 8888).value
        self.directions = self.declare_parameter('directions', [1, 1, 1, 1]).value
        self.offsets = self.declare_parameter('offsets', [0.0, 0.0, 0.0, 0.0]).value
        self.closed_deg = self.declare_parameter('gripper_closed_deg', 10.0).value
        self.open_deg = self.declare_parameter('gripper_open_deg', 90.0).value

        # Same start angles as the firmware
        start = [joint_to_degrees(0.0, d, o) for d, o in zip(self.directions, self.offsets)]
        self.motions = [Motion(a) for a in start + [self.closed_deg]]

        self.serial = None
        if dry_run:
            self.get_logger().warn('Dry run, nothing is sent to a board')
        elif udp_ip:
            self.serial = UdpLink(udp_ip, udp_port)
            self.get_logger().info(f'Sending over Wi-Fi (UDP) to {udp_ip}:{udp_port}')
        else:
            self.serial = self.open_port(port, baud)

        self.last_frame = ''
        self.last_sent = 0.0
        for topic in ('/arm_controller/joint_trajectory',
                      '/gripper_controller/joint_trajectory'):
            self.create_subscription(JointTrajectory, topic, self.on_trajectory, 10)
        self.create_timer(0.02, self.send)

    def open_port(self, port, baud):
        import serial
        try:
            connection = serial.Serial(port, baud, timeout=0, write_timeout=1)
        except serial.SerialException as error:
            self.get_logger().fatal(f'Cannot open {port}: {error}')
            raise SystemExit(1)
        time.sleep(2.0)  # many boards reset when the port opens
        self.get_logger().info(f'Connected to {port} at {baud} baud')
        return connection

    def to_degrees(self, index, value):
        if index == 4:
            return gripper_to_degrees(value, self.closed_deg, self.open_deg)
        return joint_to_degrees(value, self.directions[index], self.offsets[index])

    def on_trajectory(self, message):
        now = time.monotonic()
        targets = []
        for column, name in enumerate(message.joint_names):
            if name not in SERVO_NAMES:
                continue
            index = SERVO_NAMES.index(name)
            waypoints = []
            for point in message.points:
                if column < len(point.positions) and math.isfinite(point.positions[column]):
                    seconds = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
                    waypoints.append((seconds, self.to_degrees(index, point.positions[column])))
            if waypoints:
                self.motions[index].set_path(now, waypoints)
                targets.append(f'{name}={waypoints[-1][1]:.0f}')
        if targets:
            self.get_logger().info('Servo targets (deg): ' + ', '.join(targets))

    def send(self):
        if self.serial is None:
            return
        now = time.monotonic()
        frame = make_frame([m.value(now) for m in self.motions])
        # Send on change, and once a second in case a frame was lost
        if frame == self.last_frame and now - self.last_sent < 1.0:
            return
        try:
            self.serial.write(frame.encode('ascii'))
        except OSError as error:
            self.get_logger().error(f'Send failed: {error}', throttle_duration_sec=2.0)
            return
        self.last_frame = frame
        self.last_sent = now


def main():
    rclpy.init()
    node = None
    try:
        node = SerialBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
