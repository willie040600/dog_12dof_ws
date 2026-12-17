import math

import pytest
from pytest import approx

from robot_dog_navigation.odom_drift_math import DriftConfig, DriftIntegrator, Sample

ZERO = DriftConfig(scale_sigma=0, velocity_noise=0, yaw_rate_noise=0, yaw_bias_sigma=0, yaw_bias_walk=0)
SCALE_ONLY = DriftConfig(velocity_noise=0, yaw_rate_noise=0, yaw_bias_sigma=0, yaw_bias_walk=0)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def run(config, anchor, v, seconds, dt=0.02):
    """Feed the integrator constant true body velocity v = (vx, vy, wz) for `seconds`; returns (integrator, last Sample).

    The first call (t = 0) anchors at `anchor`; the rest are `n` equal steps adding up to exactly `seconds`.
    """
    integ = DriftIntegrator(config)
    n = round(seconds / dt)
    step = seconds / n
    sample = integ.update(0.0, *anchor, *v)
    for i in range(1, n + 1):
        sample = integ.update(i * step, *anchor, *v)
    return integ, sample


def test_sample_fields():
    assert Sample._fields == ('x', 'y', 'yaw', 'vx', 'vy', 'wz')


def test_zero_errors_follow_the_truth():
    _, s = run(ZERO, (1.0, 2.0, 0.5), (0.4, 0.0, 0.0), 25.0)
    assert s.x == approx(1.0 + 0.4 * 25 * math.cos(0.5), abs=1e-9)
    assert s.y == approx(2.0 + 0.4 * 25 * math.sin(0.5), abs=1e-9)
    assert s.yaw == approx(0.5, abs=1e-9)
    v, w, t = 0.3, 0.5, 10.0
    _, s = run(ZERO, (0.0, 0.0, 0.0), (v, 0.0, w), t)
    assert s.x == approx(v / w * math.sin(w * t), abs=1e-3)
    assert s.y == approx(v / w * (1 - math.cos(w * t)), abs=1e-3)
    assert s.yaw == approx(5.0 - 2 * math.pi, abs=1e-9)


def test_first_update_anchors_at_the_truth():
    first = DriftIntegrator(DriftConfig(seed=2)).update(0.0, -1.5, 2.0, -math.pi / 2, 0.4, 0.0, 0.0)
    assert (first.x, first.y) == approx((-1.5, 2.0))
    assert first.yaw == approx(-math.pi / 2)


def test_same_seed_same_run():
    def trajectory(seed):
        integ = DriftIntegrator(DriftConfig(seed=seed))
        samples = [integ.update(i * 0.02, 0.0, 0.0, 0.0, 0.4, 0.05, 0.2) for i in range(1500)]
        return integ, samples

    a, run_a = trajectory(1)
    b, run_b = trajectory(1)
    c, run_c = trajectory(2)
    assert run_a == run_b
    assert a.scale_x == b.scale_x
    assert c.scale_x != a.scale_x
    assert run_c != run_a


def test_scale_error_is_fixed_per_run():
    sigma = DriftConfig().scale_sigma
    for seed in range(50):
        integ = DriftIntegrator(DriftConfig(seed=seed))
        for scale in (integ.scale_x, integ.scale_y, integ.scale_yaw):
            assert abs(scale - 1.0) <= 2 * sigma + 1e-12
    integ, s = run(SCALE_ONLY, (0.0, 0.0, 0.0), (0.4, 0.0, 0.0), 25.0)
    assert s.x == approx(10 * integ.scale_x, abs=1e-9)
    assert s.y == approx(0.0, abs=1e-9)


def test_turn_in_place_error():
    integ, s = run(SCALE_ONLY, (0.0, 0.0, 0.0), (0.0, 0.0, 0.5), 4 * math.pi)
    assert wrap(s.yaw) == approx(wrap(2 * math.pi * integ.scale_yaw), abs=1e-9)
    assert (s.x, s.y) == approx((0.0, 0.0), abs=1e-9)


def test_error_grows_with_distance():
    def mean_error(meters):
        errors = []
        for seed in range(10):
            _, s = run(DriftConfig(seed=seed), (0.0, 0.0, 0.0), (0.4, 0.0, 0.0), meters / 0.4)
            errors.append(math.hypot(s.x - meters, s.y))
        return errors

    at_10 = mean_error(10.0)
    assert max(at_10) < 0.75
    assert sum(mean_error(20.0)) > sum(mean_error(5.0))


def test_yaw_is_wrapped():
    _, s = run(ZERO, (0.0, 0.0, 3.1), (0.0, 0.0, 1.0), 1.0)
    assert -math.pi < s.yaw <= math.pi
    assert s.yaw == approx(4.1 - 2 * math.pi, abs=1e-9)


def test_bad_time_steps():
    integ = DriftIntegrator(ZERO)
    step = 0.02
    for i in range(11):
        last = integ.update(i * step, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0)
    assert last.x == approx(0.4 * 10 * step)
    t_last = 10 * step
    assert integ.update(t_last, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0) == last        # same stamp: ignored
    assert integ.update(t_last - 0.1, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0) == last  # a little out of order: ignored
    after = integ.update(t_last + step, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0)         # the clock is still t_last
    assert after.x == approx(last.x + 0.4 * step)
    gap = integ.update(t_last + step + 10.0, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0)    # a pause: no integration
    assert (gap.x, gap.y, gap.yaw) == (after.x, after.y, after.yaw)
    assert gap.vx == approx(0.4)
    resumed = integ.update(t_last + step + 10.0 + step, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0)
    assert resumed.x == approx(after.x + 0.4 * step)


def test_clock_restart_reanchors():
    """The simulator restarted (its clock went back by more than max_gap) while the node kept running: start over from the truth."""
    integ = DriftIntegrator(ZERO)
    for i in range(501):
        old = integ.update(i * 0.02, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0)
    assert old.x == approx(4.0) and integ.restarts == 0
    again = integ.update(0.5, 3.0, 1.0, 0.5, 0.4, 0.0, 0.0)
    assert (again.x, again.y, again.yaw) == approx((3.0, 1.0, 0.5))
    assert integ.restarts == 1
    after = integ.update(0.52, 3.0, 1.0, 0.5, 0.4, 0.0, 0.0)
    assert after.x == approx(3.0 + 0.4 * 0.02 * math.cos(0.5))
    assert after.y == approx(1.0 + 0.4 * 0.02 * math.sin(0.5))
    assert integ.restarts == 1


def test_bias_walks():
    walking = DriftConfig(scale_sigma=0, velocity_noise=0, yaw_rate_noise=0, yaw_bias_sigma=0, yaw_bias_walk=1e-4)
    integ, _ = run(walking, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 2.0)
    assert integ.bias != 0.0
    still = DriftConfig(scale_sigma=0, velocity_noise=0, yaw_rate_noise=0, yaw_bias_walk=0)
    integ = DriftIntegrator(still)
    start = integ.bias
    assert start != 0.0
    for i in range(100):
        integ.update(i * 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert integ.bias == start


def test_measured_velocities():
    config = DriftConfig(velocity_noise=0, yaw_rate_noise=0, yaw_bias_walk=0)
    integ = DriftIntegrator(config)
    first = integ.update(0.0, 0.0, 0.0, 0.0, 0.4, 0.1, 0.3)
    assert first.vx == approx(0.4 * integ.scale_x)
    assert first.vy == approx(0.1 * integ.scale_y)
    assert first.wz == approx(0.3 * integ.scale_yaw + integ.bias)
    later = integ.update(0.02, 0.0, 0.0, 0.0, 0.4, 0.1, 0.3)
    assert (later.vx, later.vy, later.wz) == approx((first.vx, first.vy, first.wz))
