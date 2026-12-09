"""Names and helpers shared by the control nodes."""
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINTS = ['left_finger_joint', 'right_finger_joint']
ARM_TOPIC = '/arm_controller/joint_trajectory'
GRIPPER_TOPIC = '/gripper_controller/joint_trajectory'


def make_trajectory(joint_names, positions, seconds):
    """Build a one point JointTrajectory that arrives after `seconds`."""
    point = JointTrajectoryPoint()
    point.positions = [float(p) for p in positions]
    whole = int(seconds)
    point.time_from_start = Duration(sec=whole, nanosec=int((seconds - whole) * 1e9))
    message = JointTrajectory()
    message.joint_names = list(joint_names)
    message.points = [point]
    return message
