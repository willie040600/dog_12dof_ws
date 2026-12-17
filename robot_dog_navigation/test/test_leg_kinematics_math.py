import os

import numpy as np
import pytest
from pytest import approx

from robot_dog_navigation.leg_kinematics_math import LegChain, load_legs

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, '..', '..', 'robot_dog_description', 'urdf', 'robot_dog_core.xacro')) as f:
    CORE = f.read()
LEGS = load_legs(CORE)


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def test_four_legs_with_three_joints():
    assert sorted(LEGS) == ['FL', 'FR', 'RL', 'RR']
    assert LEGS['FL'].name == 'FL'
    assert LEGS['FL'].joint_names == ('FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint')
    assert all(len(leg.joint_names) == 3 for leg in LEGS.values())


def test_zero_pose_foot_positions():
    expected = {'FL': (0.2, 0.14, -0.32), 'FR': (0.2, -0.14, -0.32), 'RL': (-0.2, 0.14, -0.32), 'RR': (-0.2, -0.14, -0.32)}
    for name, xyz in expected.items():
        assert tuple(LEGS[name].foot((0.0, 0.0, 0.0))[0]) == approx(xyz, abs=1e-12)


def test_foot_matches_the_closed_form():
    q0, q1, q2 = 0.3, 0.5, -1.0
    hip_origin = np.array([0.2, 0.04, 0.0])
    leg = np.array([0.0, 0.0, -0.16])
    expected = hip_origin + rx(q0) @ (np.array([0.0, 0.1, 0.0]) + ry(q1) @ (leg + ry(q2) @ leg))
    assert tuple(LEGS['FL'].foot((q0, q1, q2))[0]) == approx(tuple(expected), abs=1e-12)


def test_jacobian_matches_finite_differences():
    rng = np.random.default_rng(0)
    eps = 1e-6
    for leg in LEGS.values():
        for _ in range(5):
            q = rng.uniform(-1.0, 1.0, 3)
            jac = leg.foot(q)[1]
            assert jac.shape == (3, 3)
            for j in range(3):
                step = np.zeros(3)
                step[j] = eps
                numeric = (leg.foot(q + step)[0] - leg.foot(q - step)[0]) / (2 * eps)
                assert numeric == approx(jac[:, j], abs=1e-6)


def test_unknown_foot_raises():
    with pytest.raises(ValueError):
        LegChain.from_urdf(CORE, 'XX_foot')


def test_ros2_control_joints_are_not_links():
    """The processed robot_dog.urdf.xacro also has <joint name=...> elements inside <ros2_control>, with no parent or child."""
    assert CORE.count('</robot>') == 1
    urdf = CORE.replace('</robot>', '<ros2_control name="x" type="system"><joint name="FL_hip_joint">'
                                    '<command_interface name="position"/></joint></ros2_control></robot>')
    assert load_legs(urdf)['FL'].joint_names == ('FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint')
