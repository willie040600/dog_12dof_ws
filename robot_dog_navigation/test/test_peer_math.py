import math

import pytest

from robot_dog_navigation.peer_math import (BEAMS, MIN_HIT, RADIUS, RANGE_MAX, SCAN_RANGE_MAX, STALE_AFTER,
                                           PeerTracker, virtual_scan)


def angle(i, beams=BEAMS):
    return -math.pi + i * 2.0 * math.pi / beams


def beam_at(rel, beams=BEAMS):
    """Index of the beam closest to the relative angle rel."""
    return int(round((rel + math.pi) * beams / (2.0 * math.pi))) % beams


def test_constants():
    assert (BEAMS, RANGE_MAX, RADIUS, STALE_AFTER, SCAN_RANGE_MAX) == (360, 3.0, 0.30, 1.0, 3.5)


def test_hits_are_never_beyond_range_max():
    ranges = virtual_scan((0.0, 0.0, 0.0), (3.2, 0.0))  # the near side at 2.9 m, the circle reaches 3.5 m
    assert max(r for r in ranges if math.isfinite(r)) <= RANGE_MAX


def test_peer_straight_ahead():
    ranges = virtual_scan((0.0, 0.0, 0.0), (2.0, 0.0))
    assert len(ranges) == 360
    assert ranges[beam_at(0.0)] == pytest.approx(1.70, abs=1e-6)
    assert math.isinf(ranges[beam_at(math.pi / 2)])


def test_peer_follows_observer_yaw():
    ranges = virtual_scan((0.0, 0.0, math.pi / 2), (0.0, 2.0))
    assert ranges[beam_at(0.0)] == pytest.approx(1.70, abs=1e-6)
    assert math.isinf(ranges[beam_at(math.pi)])


def test_hit_beams_span_the_circle():
    ranges = virtual_scan((1.0, -1.0, 0.3), (1.0 + 2.0 * math.cos(1.0), -1.0 + 2.0 * math.sin(1.0)))
    hits = [i for i, r in enumerate(ranges) if math.isfinite(r)]
    width = 2.0 * math.asin(RADIUS / 2.0)
    assert len(hits) <= width / math.radians(1.0) + 3
    assert len(hits) >= width / math.radians(1.0) - 1
    centre = beam_at(1.0 - 0.3)
    assert centre in hits and all(abs(i - centre) <= len(hits) for i in hits)


def test_out_of_range_is_all_clear():
    assert all(math.isinf(r) for r in virtual_scan((0.0, 0.0, 0.0), (4.0, 0.0)))
    assert all(math.isinf(r) for r in virtual_scan((0.0, 0.0, 0.0), None))


def test_overlapping_marks_towards_the_peer():
    ranges = virtual_scan((0.0, 0.0, 0.0), (0.1, 0.0))
    for i, r in enumerate(ranges):
        a = angle(i)
        if abs(a) < math.pi / 2 - 1e-9:
            assert r == pytest.approx(MIN_HIT), a
        elif abs(a) > math.pi / 2 + 1e-9:
            assert math.isinf(r), a


def test_same_position_marks_ahead():
    ranges = virtual_scan((0.0, 0.0, 0.0), (0.0, 0.0))
    assert ranges[beam_at(0.0)] == pytest.approx(MIN_HIT)


def test_hits_stay_outside_the_own_footprint():
    # a point inside the dog's own footprint makes collision_monitor stop it whatever way it moves, so two dogs
    # this close would hold each other for good; just outside it, moving away is allowed and moving closer is not
    assert MIN_HIT >= math.hypot(0.22, 0.16)
    ranges = virtual_scan((0.0, 0.0, 0.0), (0.45, 0.0))  # the near side of the circle at 0.15 m
    assert min(r for r in ranges if math.isfinite(r)) == pytest.approx(MIN_HIT)


def test_never_seen_is_all_clear_and_still_published():
    assert PeerTracker().current(5.0) == (None, 'never')


def test_fresh_then_stale_keeps_the_last_pose():
    t = PeerTracker()
    t.update((1.0, 2.0), 0.0)
    assert t.current(0.5) == ((1.0, 2.0), 'fresh')
    assert t.current(1.6) == ((1.0, 2.0), 'stale')
    t.update((1.5, 2.0), 2.0)
    assert t.current(2.1) == ((1.5, 2.0), 'fresh')


def test_change_is_reported_once():
    t = PeerTracker()
    assert t.change(0.0) is None
    t.update((1.0, 2.0), 0.0)
    assert t.change(0.5) is None
    assert '超過 1 秒沒更新' in t.change(1.6)
    assert t.change(1.7) is None
    t.update((1.0, 2.0), 2.0)
    assert '恢復' in t.change(2.0)
    assert t.change(2.1) is None
