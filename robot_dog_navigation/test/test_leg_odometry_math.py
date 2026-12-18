import math
import os

import numpy as np
import pytest
from pytest import approx

from robot_dog_navigation.footprint_math import rpy_to_quat
from robot_dog_navigation.leg_kinematics_math import load_legs
from robot_dog_navigation.leg_odometry_math import LegConfig, LegOdometry, stale_input, truth_is_fresh
from robot_dog_navigation.sensor_noise_math import NoiseConfig, SensorNoise

HERE = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(HERE, '..', '..', 'robot_dog_description', 'urdf', 'robot_dog_core.xacro')) as f:
    LEGS = load_legs(f.read())
STAND = (0.0, 0.7, -1.4)          # the same angles on every leg
ZERO3 = (0.0, 0.0, 0.0)
LEVEL = rpy_to_quat(0.0, 0.0, 0.0)
LOAD = 4.0                        # N.m on the calf of a standing foot
LIGHT = 0.1                       # N.m on the calf of a foot that is swinging


def joints(u, w=ZERO3, swing=(), load=LOAD):
    """Joint positions, rates and efforts (dicts by joint name). Every standing leg's rates make its foot move as the
    kinematics of a body standing still would see it: v + w x p = u  (u = -V for a body moving with V).
    A swing leg has junk rates, a light calf and heavy hip and thigh efforts (only the calf says anything about the ground)."""
    pos, vel, eff = {}, {}, {}
    for name, leg in LEGS.items():
        p, jac = leg.foot(STAND)
        swinging = name in swing
        qd = (5.0, -4.0, 3.0) if swinging else np.linalg.solve(jac, np.asarray(u, float) - np.cross(w, p))
        for joint, a, b in zip(leg.joint_names, STAND, qd):
            pos[joint], vel[joint] = float(a), float(b)
            eff[joint] = 6.0
        eff[leg.joint_names[-1]] = LIGHT if swinging else load
    return pos, vel, eff


def run(V=ZERO3, w=ZERO3, steps=100, dt=0.02, anchor=(0.0, 0.0, 0.0), imu_yaw0=0.0, swing=(), config=None):
    odo = LegOdometry(LEGS, config or LegConfig())
    walk = joints(-np.asarray(V, float), w, swing)
    sample = odo.update(0.0, *walk, rpy_to_quat(0.0, 0.0, imu_yaw0), w, anchor)
    for i in range(1, steps + 1):
        t = i * dt
        sample = odo.update(t, *walk, rpy_to_quat(0.0, 0.0, imu_yaw0 + w[2] * t), w, anchor)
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


def test_the_integration_uses_the_heading_in_the_middle_of_the_step():
    """The midpoint rule (spec 3.3): a body velocity held while the heading turns through a step is rotated by the heading at the
    middle of the step. End-point Euler (the heading at the end) turns the whole path by half a step's rotation: 1.4 mm in x and
    2.5 mm in y after 2 s on this 0.6 m circle; the midpoint rule is 100 times closer."""
    for w, steps in ((0.5, 100), (1.5, 200)):
        s, _ = run(V=(0.3, 0.0, 0.0), w=(0.0, 0.0, w), steps=steps)
        t, radius = steps * 0.02, 0.3 / w
        assert s.x == approx(radius * math.sin(w * t), abs=2e-5)
        assert s.y == approx(radius * (1 - math.cos(w * t)), abs=2e-5)
        assert s.yaw == approx(math.atan2(math.sin(w * t), math.cos(w * t)), abs=1e-9)      # the reported yaw is the one at the end of the step, wrapped
    s, _ = run(V=(0.3, 0.0, 0.0), w=(0.0, 0.0, 0.5), steps=100)
    assert (s.vx, s.vy) == approx((0.3, 0.0), abs=1e-9)           # the twist is the body velocity: unchanged by how the path is integrated


def test_swing_leg_is_ignored():
    """A leg whose calf carries a light load is in the air, whatever its hip and thigh read and however its joints move."""
    for swing in (('FL',), ('FL', 'RR')):
        s, odo = run(V=(0.3, 0.0, 0.0), swing=swing)
        assert s.x == approx(0.6, abs=1e-9)
        for name in LEGS:
            assert odo.contacts[name] == (0.0 if name in swing else 1.0)


def test_a_foot_counts_by_its_share_of_the_largest_load():
    """With the default fraction 0.5: a calf at half the heaviest load or more stands, less does not."""
    odo = LegOdometry(LEGS, LegConfig())
    pos, vel, eff = joints((-0.3, 0.0, 0.0))
    eff['FL_calf_joint'], eff['FR_calf_joint'], eff['RL_calf_joint'], eff['RR_calf_joint'] = 8.0, 4.0, 3.9, 1.0
    odo.update(0.0, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    odo.update(0.02, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    assert odo.contacts == {'FL': 1.0, 'FR': 1.0, 'RL': 0.0, 'RR': 0.0}


def test_all_feet_off_the_ground_holds_the_velocity():
    odo = LegOdometry(LEGS, LegConfig())
    walk = joints((-0.3, 0.0, 0.0))
    air = joints((0.0, 0.0, -0.5), load=0.2)             # every calf below min_load: nobody stands (and the joints move 0.5 m/s)
    for i in range(11):
        odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    for i in range(11, 21):
        s = odo.update(i * 0.02, *air, LEVEL, ZERO3, ZERO3)
        assert all(c == 0.0 for c in odo.contacts.values())
        assert tuple(odo.body_velocity) == approx((0.3, 0.0, 0.0), abs=1e-9)
        assert math.isfinite(s.x) and math.isfinite(s.y)
    assert s.x == approx(0.3 * 20 * 0.02, abs=1e-9)


def test_airborne_with_effort_noise_never_stands():
    """All four calves carry nothing; only the effort noise of the sensor (0.3 N.m, the default) is read. 5000 messages: nobody stands."""
    sn = SensorNoise(NoiseConfig(seed=7))
    odo = LegOdometry(LEGS, LegConfig())
    pos, vel, eff = joints((0.0, 0.0, -0.5), load=0.0)
    for i in range(5000):
        noisy = dict(zip(eff, sn.efforts(list(eff.values()))))
        for leg in LEGS.values():
            noisy[leg.joint_names[-1]] = sn.efforts([0.0])[0]            # the calf: no load, just noise
        odo.update(i * 0.02, pos, vel, noisy, LEVEL, ZERO3, ZERO3)
        assert all(c == 0.0 for c in odo.contacts.values()), i


def test_contact_lost_for_longer_than_hold_time_stops_the_integration():
    """No foot stands: the last velocity is held for hold_time (0.3 s), then the odometry stops and says so (lost_contact)."""
    odo = LegOdometry(LEGS, LegConfig())
    walk, air = joints((-0.3, 0.0, 0.0)), joints((0.0, 0.0, -0.5), load=0.2)
    for i in range(26):
        s = odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    assert not odo.lost_contact and s.x == approx(0.3 * 25 * 0.02)
    x_at_loss, held = s.x, []
    for i in range(26, 26 + 40):                                    # 0.8 s with nobody standing
        s = odo.update(i * 0.02, *air, LEVEL, ZERO3, ZERO3)
        held.append((odo.lost_contact, odo.body_velocity[0], s.x))
    assert not held[10][0] and held[10][1] == approx(0.3)           # 0.22 s after the loss: still held
    assert held[-1][0] and held[-1][1] == 0.0                       # 0.8 s: stopped, and flagged
    assert held[-1][2] == approx(x_at_loss + 0.3 * 0.3, abs=0.3 * 0.02 + 1e-9)    # it moved for hold_time and no more
    assert held[-1][2] == held[-5][2]


def test_standing_again_after_a_lost_contact_starts_from_the_measurement():
    """After the hold expired the old velocity is forgotten: the first foot on the ground sets the velocity, no ramp from a stale value."""
    odo = LegOdometry(LEGS, LegConfig())
    walk, air, slow = joints((-0.3, 0.0, 0.0)), joints((0.0, 0.0, -0.5), load=0.2), joints((-0.1, 0.0, 0.0))
    for i in range(10):
        odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    for i in range(10, 60):
        odo.update(i * 0.02, *air, LEVEL, ZERO3, ZERO3)
    assert odo.lost_contact
    odo.update(60 * 0.02, *slow, LEVEL, ZERO3, ZERO3)
    assert not odo.lost_contact
    assert odo.body_velocity[0] == approx(0.1)


def test_light_load_everywhere_is_not_standing_even_if_equal():
    """Four calves at 0.4 N.m are each 100% of the heaviest, but below min_load (0.5 N.m): nobody stands."""
    odo = LegOdometry(LEGS, LegConfig())
    pos, vel, eff = joints((-0.3, 0.0, 0.0), load=0.4)
    for i in range(5):
        odo.update(i * 0.02, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    assert all(c == 0.0 for c in odo.contacts.values())
    assert odo.body_velocity == (0.0, 0.0, 0.0)


def test_walking_starts_after_standing_through_the_zero_velocity_threshold():
    """Stand 1 s (the filtered velocity is 0), then walk at 0.05 m/s. The filter ramps up through min_speed (0.02 m/s) on its way:
    the filtered velocity must keep tracking while the output is still 0, or a slow walk never gets going."""
    odo = LegOdometry(LEGS, LegConfig())
    still, slow = joints(ZERO3), joints((-0.05, 0.0, 0.0))
    for i in range(51):
        odo.update(i * 0.02, *still, LEVEL, ZERO3, ZERO3)
    s = None
    for i in range(51, 551):                                         # 10 s of walking
        s = odo.update(i * 0.02, *slow, LEVEL, ZERO3, ZERO3)
    assert 0.48 < s.x <= 0.5                                         # 0.05 x 10 s, less the 0.1 s it took the filter to get over 0.02 m/s
    assert odo.body_velocity[0] == approx(0.05, abs=1e-3)


def test_the_calf_torque_counts_by_its_size_not_its_sign():
    """The sign of a torque depends on the motor and the joint axis: a foot stands by |torque|."""
    walk = joints((-0.3, 0.0, 0.0), load=-LOAD)
    odo = LegOdometry(LEGS, LegConfig())
    for i in range(51):
        s = odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    assert all(c == 1.0 for c in odo.contacts.values())
    assert s.x == approx(0.3 * 50 * 0.02, abs=1e-9)
    pos, vel, eff = joints((-0.3, 0.0, 0.0), swing=('FL',))          # one foot swinging; two others carry a negative load
    for name in ('FR', 'RL'):
        eff[LEGS[name].joint_names[-1]] = -LOAD
    odo = LegOdometry(LEGS, LegConfig())
    odo.update(0.0, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    odo.update(0.02, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    assert odo.contacts['FL'] == 0.0 and odo.contacts['FR'] == 1.0 and odo.contacts['RL'] == 1.0 and odo.contacts['RR'] == 1.0


def test_standing_still():
    s, _ = run(steps=1000)
    assert (s.x, s.y) == approx((0.0, 0.0), abs=1e-12)


def test_speeds_below_min_speed_are_not_integrated():
    """The zero-velocity update: a body velocity under min_speed (0.02 m/s) is bias and noise, not walking."""
    s, odo = run(V=(0.01, 0.0, 0.0), steps=500)
    assert (s.x, s.y) == approx((0.0, 0.0), abs=1e-12)
    assert odo.body_velocity == (0.0, 0.0, 0.0)
    assert (s.vx, s.vy) == (0.0, 0.0)
    s, odo = run(V=(0.03, 0.0, 0.0), steps=500)
    assert s.x == approx(0.03 * 500 * 0.02, abs=1e-9)
    assert odo.body_velocity[0] == approx(0.03)


def test_second_dog_starts_from_its_own_pose():
    s, _ = run(V=(0.3, 0.0, 0.0), steps=50, anchor=(-1.5, 2.0, -math.pi / 2), imu_yaw0=-math.pi / 2)
    assert (s.x, s.y) == approx((-1.5, 2.0 - 0.3), abs=1e-9)
    assert s.yaw == approx(-math.pi / 2)


def test_yaw_is_wrapped():
    s, _ = run(w=(0.0, 0.0, 1.0), steps=50, anchor=(0.0, 0.0, 3.1), imu_yaw0=3.1)
    assert -math.pi < s.yaw <= math.pi
    assert s.yaw == approx(4.1 - 2 * math.pi, abs=1e-9)


def test_missing_joint_raises_key_error():
    pos, vel, eff = joints((-0.3, 0.0, 0.0))
    odo = LegOdometry(LEGS, LegConfig())
    odo.update(0.0, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    broken = {k: v for k, v in pos.items() if k != 'FL_calf_joint'}
    with pytest.raises(KeyError):
        odo.update(0.02, broken, vel, eff, LEVEL, ZERO3, ZERO3)
    with pytest.raises(KeyError):                                   # the effort of a calf missing: also an error, not a guess
        odo.update(0.02, pos, vel, {k: v for k, v in eff.items() if k != 'RR_calf_joint'}, LEVEL, ZERO3, ZERO3)
    def reversed_dict(d):
        return dict(reversed(list(d.items())))
    shuffled, straight = LegOdometry(LEGS, LegConfig()), LegOdometry(LEGS, LegConfig())
    shuffled.update(0.0, reversed_dict(pos), reversed_dict(vel), reversed_dict(eff), LEVEL, ZERO3, ZERO3)
    straight.update(0.0, pos, vel, eff, LEVEL, ZERO3, ZERO3)
    a = shuffled.update(0.02, reversed_dict(pos), reversed_dict(vel), reversed_dict(eff), LEVEL, ZERO3, ZERO3)
    b = straight.update(0.02, pos, vel, eff, LEVEL, ZERO3, ZERO3)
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


def test_the_old_velocity_is_forgotten_after_a_pause():
    """Walking, then a pause longer than max_gap (nothing is integrated), then standing still: the velocity from before the
    pause must not come back as a decaying tail (0.3 m/s x tau 0.1 s = 3 cm of phantom walking)."""
    odo = LegOdometry(LEGS, LegConfig())
    walk, still = joints((-0.3, 0.0, 0.0)), joints(ZERO3)
    for i in range(26):
        odo.update(i * 0.02, *walk, LEVEL, ZERO3, ZERO3)
    t = 25 * 0.02 + 2.0
    gap = odo.update(t, *still, LEVEL, ZERO3, ZERO3)                  # the message that ends the pause: not integrated
    for i in range(1, 51):
        s = odo.update(t + i * 0.02, *still, LEVEL, ZERO3, ZERO3)
    assert s.x == approx(gap.x, abs=1e-9)
    assert odo.body_velocity == (0.0, 0.0, 0.0)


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


def test_a_true_pose_from_before_a_clock_restart_cannot_start_the_odometry():
    """The odometry starts (and re-starts after a clock jump) from the true pose, so that pose must be from about the same time."""
    assert truth_is_fresh(100.0, 100.02, 0.5)
    assert truth_is_fresh(100.0, 100.5, 0.5)                       # exactly max_gap: still fine
    assert truth_is_fresh(100.02, 100.0, 0.5)                      # the pose may also be a little newer
    assert not truth_is_fresh(100.0, 100.6, 0.5)
    assert not truth_is_fresh(100.0, 0.3, 0.5)                     # the clock went back: this pose is the old world
    assert not truth_is_fresh(0.3, 100.0, 0.5)


def test_a_stopped_imu_is_noticed():
    """The odometry reads the latest /odom_gt and /imu_noisy next to every joint message; either one that is not from about the
    same time (the sensor stopped, or it is from before a clock restart) must stop the message, and be named in the warning."""
    assert stale_input(100.0, 100.0, 100.0, 0.5) is None
    assert stale_input(100.0, 99.9, 100.2, 0.5) is None               # a little old or a little new: fine
    assert stale_input(100.0, 100.0, 99.0, 0.5) == 'imu'              # the IMU stopped a second ago
    assert stale_input(100.0, 99.0, 100.0, 0.5) == 'odom_gt'
    assert stale_input(0.3, 100.0, 0.2, 0.5) == 'odom_gt'             # restarted clock: the true pose is the old world, the IMU is fresh
    assert stale_input(0.3, 0.2, 100.0, 0.5) == 'imu'                 # and the other way round
    assert stale_input(100.0, 99.0, 99.0, 0.5) == 'odom_gt'           # both: the true pose is named first


def test_the_true_pose_is_only_needed_to_start():
    """On a real dog /odom_gt is the initial pose, not a stream: once the odometry runs, a stale or missing one must not stop it."""
    assert stale_input(100.0, 50.0, 100.0, 0.5, truth_needed=False) is None
    assert stale_input(100.0, None, 100.0, 0.5, truth_needed=False) is None
    assert stale_input(100.0, None, 100.0, 0.5) == 'odom_gt'                 # needed, and never received
    assert stale_input(100.0, 50.0, 99.0, 0.5, truth_needed=False) == 'imu'  # the IMU is read every time


def test_needs_truth_when_it_starts_or_the_clock_went_back():
    odo = LegOdometry(LEGS, LegConfig())
    walk = joints((-0.3, 0.0, 0.0))
    assert odo.needs_truth(0.0)                                              # the first message
    odo.update(0.0, *walk, LEVEL, ZERO3, ZERO3)
    assert not odo.needs_truth(0.02)
    assert not odo.needs_truth(0.0 + 10.0)                                   # a pause is not a restart
    assert not odo.needs_truth(-0.3)                                         # a little out of order is ignored, not a restart
    assert odo.needs_truth(-0.6)                                             # more than max_gap back: the simulator restarted
    odo.update(-0.6, *walk, LEVEL, ZERO3, ZERO3)
    assert odo.restarts == 1 and not odo.needs_truth(-0.58)
