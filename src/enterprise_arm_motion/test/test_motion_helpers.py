import math

from enterprise_arm_motion.motion_server import JOINT_NAMES, finite_six


def test_joint_names_are_canonical():
    assert JOINT_NAMES == [f'joint_{index}' for index in range(1, 7)]


def test_finite_six_rejects_bad_commands():
    assert finite_six([0.0] * 6)
    assert not finite_six([0.0] * 5)
    assert not finite_six([0.0, 0.0, math.nan, 0.0, 0.0, 0.0])
