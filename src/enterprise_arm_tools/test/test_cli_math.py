import math

from enterprise_arm_tools.cli import quaternion_from_rpy


def test_identity_quaternion():
    assert quaternion_from_rpy(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0, 1.0)


def test_quaternion_is_normalized():
    quaternion = quaternion_from_rpy(0.4, -0.7, 1.1)
    assert math.isclose(sum(value * value for value in quaternion), 1.0,
                        abs_tol=1e-12)
