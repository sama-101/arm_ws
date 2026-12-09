"""Sliders that publish arm and gripper trajectories."""
import tkinter as tk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from arm_control.common import (ARM_JOINTS, ARM_TOPIC, GRIPPER_JOINTS,
                                GRIPPER_TOPIC, make_trajectory)

LIMIT = 1.57
MAX_OPENING_MM = 15.0
PERIOD_MS = 100


class SliderGui(Node):
    def __init__(self, window):
        super().__init__('slider_gui')
        self.window = window
        self.arm_publisher = self.create_publisher(JointTrajectory, ARM_TOPIC, 10)
        self.gripper_publisher = self.create_publisher(JointTrajectory, GRIPPER_TOPIC, 10)

        window.title('Robot arm control')
        self.arm_scales = [
            self.add_scale(f'{name} (rad)', -LIMIT, LIMIT, 0.01) for name in ARM_JOINTS]
        self.gripper_scale = self.add_scale(
            'gripper opening per finger (mm)', 0.0, MAX_OPENING_MM, 0.5)
        tk.Button(window, text='Home', command=self.home).pack(pady=8)

        # Nothing is published until a slider actually changes
        self.last_arm = self.arm_values()
        self.last_gripper = self.gripper_scale.get()
        self.synced = False
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)

    def add_scale(self, label, low, high, step):
        scale = tk.Scale(self.window, label=label, from_=low, to=high, resolution=step,
                         orient=tk.HORIZONTAL, length=420)
        scale.pack(padx=10)
        return scale

    def arm_values(self):
        return [scale.get() for scale in self.arm_scales]

    def home(self):
        for scale in self.arm_scales:
            scale.set(0.0)

    def on_joint_state(self, message):
        """Start the sliders where the arm currently is."""
        positions = dict(zip(message.name, message.position))
        if self.synced or not all(name in positions for name in ARM_JOINTS):
            return
        for name, scale in zip(ARM_JOINTS, self.arm_scales):
            scale.set(positions[name])
        if GRIPPER_JOINTS[0] in positions:
            self.gripper_scale.set(positions[GRIPPER_JOINTS[0]] * 1000.0)
        self.last_arm = self.arm_values()
        self.last_gripper = self.gripper_scale.get()
        self.synced = True

    def tick(self):
        arm = self.arm_values()
        gripper = self.gripper_scale.get()
        if arm != self.last_arm:
            self.arm_publisher.publish(make_trajectory(ARM_JOINTS, arm, 0.3))
            self.last_arm = arm
            self.synced = True
        if gripper != self.last_gripper:
            opening = gripper / 1000.0
            self.gripper_publisher.publish(
                make_trajectory(GRIPPER_JOINTS, [opening, opening], 0.3))
            self.last_gripper = gripper
            self.synced = True
        rclpy.spin_once(self, timeout_sec=0.0)
        self.window.after(PERIOD_MS, self.tick)


def main():
    rclpy.init()
    window = tk.Tk()
    node = SliderGui(window)
    window.after(PERIOD_MS, node.tick)
    try:
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
