"""Forward and inverse kinematics of the 4 joint arm. No ROS code here.

Joint 1 turns the base. Joints 2 to 4 bend in one vertical plane.
All angles are zero when the arm points straight up.
"""
import math
import xml.etree.ElementTree as ET
from collections import namedtuple

LIMIT = 1.5708          # joint limit in radians, same as the URDF
SINGULAR_MARGIN = 0.05  # keep the elbow at least this far from straight
MIN_HEIGHT = 0.01       # elbow and wrist must stay above the working plane

Dimensions = namedtuple('Dimensions', 'base l1 l2 l3 tool')


def dimensions_from_urdf(urdf):
    """Read the link lengths from the joint origins of the robot description."""
    heights = {}
    for joint in ET.fromstring(urdf).findall('joint'):
        origin = joint.find('origin')
        if origin is not None:
            heights[joint.get('name')] = float(origin.get('xyz').split()[2])
    names = ('joint1', 'joint2', 'joint3', 'joint4', 'tool_tip_joint')
    return Dimensions(*(heights[name] for name in names))


def dh_matrix(theta, d, a, alpha):
    """Standard DH transform Rz(theta) Tz(d) Tx(a) Rx(alpha)."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [[ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0]]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def forward(joints, dim):
    """Joint angles to the (x, y, z) position of the tool tip in base_link."""
    q1, q2, q3, q4 = joints
    table = [
        # theta,            d,                 a,        alpha
        (q1,                dim.base + dim.l1, 0.0,      -math.pi / 2),
        (q2 - math.pi / 2,  0.0,               dim.l2,   0.0),
        (q3,                0.0,               dim.l3,   0.0),
        (q4,                0.0,               dim.tool, 0.0),
    ]
    total = dh_matrix(*table[0])
    for row in table[1:]:
        total = multiply(total, dh_matrix(*row))
    return (total[0][3], total[1][3], total[2][3])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _solve_plane(r, height, pitch, dim):
    """Solve joints 2 to 4 for a given tool pitch (measured from vertical)."""
    # Step back from the tip along the tool to find the wrist
    wrist_r = r - dim.tool * math.sin(pitch)
    wrist_h = height - dim.tool * math.cos(pitch)
    # Law of cosines for the elbow
    c3 = (wrist_r ** 2 + wrist_h ** 2 - dim.l2 ** 2 - dim.l3 ** 2) / (2 * dim.l2 * dim.l3)
    if abs(c3) > 1.0:
        return None
    side = 1.0 if r >= 0 else -1.0
    for sign in (side, -side):  # elbow up first
        q3 = sign * math.acos(c3)
        q2 = wrap(math.atan2(wrist_r, wrist_h)
                  - math.atan2(dim.l3 * math.sin(q3), dim.l2 + dim.l3 * math.cos(q3)))
        q4 = wrap(pitch - q2 - q3)
        if abs(q3) < SINGULAR_MARGIN or max(abs(q2), abs(q3), abs(q4)) > LIMIT:
            continue
        elbow_z = dim.base + dim.l1 + dim.l2 * math.cos(q2)
        wrist_z = elbow_z + dim.l3 * math.cos(q2 + q3)
        if min(elbow_z, wrist_z) < MIN_HEIGHT:
            continue
        return [q2, q3, q4]
    return None


def inverse(x, y, z, dim, pitch=None):
    """Target position to joint angles, or None if it cannot be reached.

    With pitch=None the tool points as close to straight down as possible.
    """
    rho = math.hypot(x, y)
    heading = math.atan2(y, x) if rho > 1e-6 else 0.0
    # Either face the target, or face away and reach backwards (negative r)
    bases = [(heading, rho), (heading - math.pi, -rho), (heading + math.pi, -rho)]
    bases = [(q1, r) for q1, r in bases if abs(q1) <= LIMIT]
    height = z - dim.base - dim.l1

    for step in range(181):
        offset = math.radians(step)
        for q1, r in bases:
            if pitch is None:
                down = math.pi if r >= 0 else -math.pi
                candidates = (down - offset, down + offset)
            else:
                candidates = (pitch,)
            for candidate in candidates:
                solution = _solve_plane(r, height, candidate, dim)
                if solution:
                    return [q1] + solution
        if pitch is not None:
            break
    return None
