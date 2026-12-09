import math
import random

from arm_control.kinematics import LIMIT, Dimensions, forward, inverse

LAB3 = Dimensions(0.071, 0.10, 0.128, 0.07, 0.11)


def test_home_is_straight_up():
    x, y, z = forward([0, 0, 0, 0], LAB3)
    assert abs(x) < 1e-9 and abs(y) < 1e-9
    assert abs(z - sum(LAB3)) < 1e-9


def test_inverse_of_forward_returns_the_angles():
    joints = [0.4, 0.3, 0.9, 0.6]
    target = forward(joints, LAB3)
    solved = inverse(*target, LAB3, pitch=sum(joints[1:]))
    assert max(abs(a - b) for a, b in zip(joints, solved)) < 1e-6


def test_solutions_reach_the_target_within_limits():
    random.seed(1)
    found = 0
    for _ in range(300):
        joints = [random.uniform(-LIMIT, LIMIT) for _ in range(4)]
        target = forward(joints, LAB3)
        solved = inverse(*target, LAB3)
        if solved is None:
            continue
        found += 1
        assert math.dist(forward(solved, LAB3), target) < 1e-6
        assert max(abs(a) for a in solved) <= LIMIT
    assert found > 200


def test_assignment_example_poses_are_reachable():
    assert inverse(0.1, 0.0, 0.2, LAB3)
    assert inverse(0.2, 0.1, 0.05, LAB3)


def test_far_target_is_rejected():
    assert inverse(0.6, 0.0, 0.1, LAB3) is None
