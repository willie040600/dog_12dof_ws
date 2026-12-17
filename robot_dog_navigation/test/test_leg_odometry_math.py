import math
import os

import numpy as np
import pytest
from pytest import approx

from robot_dog_navigation.footprint_math import rpy_to_quat
from robot_dog_navigation.leg_kinematics_math import load_legs
from robot_dog_navigation.leg_odometry_math import LegConfig, LegOdometry

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, '..', '..', 'robot_dog_description', 'urdf', 'robot_dog_core.xacro')) as f:
    LEGS = load_legs(f.read())
STAND = (0.0, 0.7, -1.4)          # the same angles on every leg: all four feet at the same height
LIFT = (0.0, 1.2, -2.0)           # a foot held well above the others
ZERO3 = (0.0, 0.0, 0.0)
LEVEL = rpy_to_quat(0.0, 0.0, 0.0)


def joints(u, w=ZERO3, lift=()):
    """Joint positions and rates (dicts by joint name). Every stance leg's rates make its foot move as the
    kinematics of a body standing still would see it: v + w x p = u  (u = -V for a body moving with V)."""
    pos, vel = {}, {}
    for name, leg in LEGS.items():
        if name in lift:
            q, qd = LIFT, (5.0, -4.0, 3.0)      # junk rates: this leg must not be believed
        else:
            q = STAND
            p, jac = leg.foot(q)
            qd = np.linalg.solve(jac, np.asarray(u, float) - np.cross(w, p))
        for joint, a, b in zip(leg.joint_names, q, qd):
            pos[joint], vel[joint] = float(a), float(b)
    return pos, vel


def run(V=ZERO3, w=ZERO3, steps=100, dt=0.02, anchor=(0.0, 0.0, 0.0), imu_yaw0=0.0, lift=()):
    odo = LegOdometry(LEGS, LegConfig())
    pos, vel = joints(-np.asarray(V, float), w, lift)
    sample = odo.update(0.0, pos, vel, rpy_to_quat(0.0, 0.0, imu_yaw0), w, anchor)
    for i in range(1, steps + 1):
        t = i * dt
        sample = odo.update(t, pos, vel, rpy_to_quat(0.0, 0.0, imu_yaw0 + w[2] * t), w, anchor)
    return sample, odo


def test_straight_walk_recovers_the_velocity():
    s, odo = run(V=(0.3, 0.0, 0.0))
    assert s.x == approx(0.6, abs=1e-9)
    assert s.y == approx(0.0, abs=1e-9)
    assert s.vx == approx(0.3)
    assert all(c == approx(1.0) for c in odo.contacts.values())


def test_turning_walk_follows_the_arc():
    s, _ = run(V=(0.3, 0.0, 0.0), w=(0.0, 0.0, 0.5))
    assert s.x == approx(0.6 * math.sin(1.0), abs=1e-2)
    assert s.y == approx(0.6 * (1 - math.cos(1.0)), abs=1e-2)
    assert s.yaw == approx(1.0, abs=1e-9)


def test_swing_leg_is_ignored():
    for name in ('FL', 'RR'):
        assert LEGS[name].foot(LIFT)[0][2] - LEGS[name].foot(STAND)[0][2] > 0.05      # the premise: the lifted foot is high
    s, odo = run(V=(0.3, 0.0, 0.0), lift=('FL',))
    assert s.x == approx(0.6, abs=1e-9)
    assert odo.contacts['FL'] == 0.0
    assert all(odo.contacts[n] == approx(1.0) for n in ('FR', 'RL', 'RR'))


def test_all_feet_off_the_ground_holds_the_velocity():
    odo = LegOdometry(LEGS, LegConfig())
    walk = joints((-0.3, 0.0, 0.0))
    air = joints((0.0, 0.0, -0.5))                       # every foot moving up and down at 0.5 m/s: nobody is standing
    odo.update(0.0, *walk, LEVEL, ZERO3, ZERO3)
    for i in range(1, 11):
        odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    for i in range(11, 21):
        s = odo.update(i * 0.02, *air, LEVEL, ZERO3, ZERO3)
        assert all(c == 0.0 for c in odo.contacts.values())
        assert tuple(odo.body_velocity) == approx((0.3, 0.0, 0.0), abs=1e-9)
        assert math.isfinite(s.x) and math.isfinite(s.y)
    assert s.x == approx(0.3 * 20 * 0.02, abs=1e-9)


def test_standing_still():
    s, _ = run(steps=1000)
    assert (s.x, s.y) == approx((0.0, 0.0), abs=1e-12)


def test_second_dog_starts_from_its_own_pose():
    s, _ = run(V=(0.3, 0.0, 0.0), steps=50, anchor=(-1.5, 2.0, -math.pi / 2), imu_yaw0=-math.pi / 2)
    assert (s.x, s.y) == approx((-1.5, 2.0 - 0.3), abs=1e-9)
    assert s.yaw == approx(-math.pi / 2)


def test_yaw_is_wrapped():
    s, _ = run(w=(0.0, 0.0, 1.0), steps=50, anchor=(0.0, 0.0, 3.1), imu_yaw0=3.1)
    assert -math.pi < s.yaw <= math.pi
    assert s.yaw == approx(4.1 - 2 * math.pi, abs=1e-9)


def test_missing_joint_raises_key_error():
    pos, vel = joints((-0.3, 0.0, 0.0))
    odo = LegOdometry(LEGS, LegConfig())
    odo.update(0.0, pos, vel, LEVEL, ZERO3, ZERO3)
    broken = {k: v for k, v in pos.items() if k != 'FL_calf_joint'}
    with pytest.raises(KeyError):
        odo.update(0.02, broken, vel, LEVEL, ZERO3, ZERO3)
    shuffled = LegOdometry(LEGS, LegConfig())
    shuffled.update(0.0, dict(reversed(list(pos.items()))), dict(reversed(list(vel.items()))), LEVEL, ZERO3, ZERO3)
    straight = LegOdometry(LEGS, LegConfig())
    straight.update(0.0, pos, vel, LEVEL, ZERO3, ZERO3)
    a = shuffled.update(0.02, dict(reversed(list(pos.items()))), dict(reversed(list(vel.items()))), LEVEL, ZERO3, ZERO3)
    b = straight.update(0.02, pos, vel, LEVEL, ZERO3, ZERO3)
    assert a == b


def test_bad_time_steps():
    odo = LegOdometry(LEGS, LegConfig())
    walk = joints((-0.3, 0.0, 0.0))
    for i in range(11):
        last = odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    t_last = 10 * 0.02
    assert odo.update(t_last, *walk, LEVEL, ZERO3, ZERO3) == last                   # same stamp: ignored
    assert odo.update(t_last - 0.1, *walk, LEVEL, ZERO3, ZERO3) == last             # a little out of order: ignored
    after = odo.update(t_last + 0.02, *walk, LEVEL, ZERO3, ZERO3)                   # the clock is still t_last
    assert after.x == approx(last.x + 0.3 * 0.02)
    gap = odo.update(t_last + 0.02 + 10.0, *walk, LEVEL, ZERO3, ZERO3)             # a pause: no integration
    assert (gap.x, gap.y, gap.yaw) == (after.x, after.y, after.yaw)
    resumed = odo.update(t_last + 0.02 + 10.0 + 0.02, *walk, LEVEL, ZERO3, ZERO3)
    assert resumed.x == approx(after.x + 0.3 * 0.02)


def test_clock_restart_reanchors():
    odo = LegOdometry(LEGS, LegConfig())
    walk = joints((-0.3, 0.0, 0.0))
    for i in range(251):
        old = odo.update(i * 0.02, *walk, LEVEL, ZERO3, (0.0, 0.0, 0.0))
    assert old.x == approx(1.5) and odo.restarts == 0
    again = odo.update(0.3, *walk, LEVEL, ZERO3, (3.0, 1.0, 0.5))                    # the clock went back 4.7 s
    assert (again.x, again.y, again.yaw) == approx((3.0, 1.0, 0.5))
    assert odo.restarts == 1
    after = odo.update(0.32, *walk, LEVEL, ZERO3, (3.0, 1.0, 0.5))
    assert after.x == approx(3.0 + 0.3 * 0.02 * math.cos(0.5))
    assert after.y == approx(1.0 + 0.3 * 0.02 * math.sin(0.5))
    assert odo.restarts == 1
