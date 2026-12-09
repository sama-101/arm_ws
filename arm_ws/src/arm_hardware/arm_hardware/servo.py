"""Conversion from ROS joint values to servo angles. No ROS code here."""
import math

SERVO_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'left_finger_joint']
GRIPPER_STROKE = 0.015  # metres, matches the URDF finger limit


def clamp(value, low, high):
    return max(low, min(high, value))


def joint_to_degrees(radians, direction=1, offset=0.0):
    """0 rad is the servo centre (90 degrees)."""
    return clamp(90.0 + direction * math.degrees(radians) + offset, 0.0, 180.0)


def gripper_to_degrees(position, closed_deg, open_deg):
    ratio = clamp(position / GRIPPER_STROKE, 0.0, 1.0)
    return clamp(closed_deg + ratio * (open_deg - closed_deg), 0.0, 180.0)


def make_frame(angles):
    return '<' + ','.join(str(int(round(a))) for a in angles) + '>\n'


class Motion:
    """Linear interpolation of one servo over time, so it moves smoothly."""

    def __init__(self, angle):
        self.points = [(0.0, angle)]

    def set_path(self, now, waypoints):
        """waypoints is a list of (seconds from now, angle)."""
        start = self.value(now)
        self.points = [(now, start)] + [(now + t, a) for t, a in waypoints]

    def value(self, now):
        if now >= self.points[-1][0]:
            return self.points[-1][1]
        for (t0, a0), (t1, a1) in zip(self.points, self.points[1:]):
            if now < t1:
                if now <= t0:
                    return a0
                return a0 + (a1 - a0) * (now - t0) / (t1 - t0)
        return self.points[-1][1]
