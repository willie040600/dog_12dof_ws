import itertools
import math

from robot_dog_agent import places
from robot_dog_navigation.nav_goals import clearance, reachable

TRUTH = places.load_body_truth()


def test_place_table():
    assert [p.id for p in places.PLACES] == ['start', 'living_room', 'master_bedroom', 'second_bedroom',
                                             'dining_table', 'kitchen', 'entrance', 'bathroom_door']
    k = places.find_place('kitchen')
    assert (k.x, k.y) == (2.5, -0.6) and abs(k.yaw + math.pi / 2) < 1e-9 and places.find_place('fridge') is None


def test_places_are_clear_reachable_and_apart():
    for p in places.PLACES:
        assert clearance(TRUTH, p.x, p.y) >= 0.45 and reachable(TRUTH, p.x, p.y), p.id
        assert places.check_target(TRUTH, p.x, p.y) is None, p.id
    assert min(math.hypot(a.x - b.x, a.y - b.y) for a, b in itertools.combinations(places.PLACES, 2)) >= 0.7


def test_relative_target():
    x, y, yaw = places.relative_target((1.0, 2.0, math.pi / 2), forward=1.0)
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.0) < 1e-9 and abs(yaw - math.pi / 2) < 1e-9
    x, y, yaw = places.relative_target((0.0, 0.0, 0.0), left=0.5, turn_left_deg=-90)
    assert abs(x) < 1e-9 and abs(y - 0.5) < 1e-9 and abs(yaw + math.pi / 2) < 1e-9
    assert abs(places.relative_target((0, 0, math.radians(170)), turn_left_deg=30)[2] - math.radians(-160)) < 1e-9


def test_check_target_reasons():
    assert places.check_target(TRUTH, 0.0, 0.0) is None
    assert places.check_target(TRUTH, 20.0, 0.0) == 'outside the map'
    assert places.check_target(TRUTH, -3.45, 0.0) == 'on an obstacle'           # the west wall
    assert places.check_target(TRUTH, 0.4, 2.7).startswith('not connected')     # the middle of the bed
    assert places.check_target(TRUTH, 0.0, -0.55) == \
        'the target point is only 0.25 m from an obstacle; the robot needs 0.30 m of room'   # by the sofa


def test_area_and_nearest():
    assert places.area_of(0.0, 0.0) == 'living, dining and kitchen area'
    assert places.area_of(-1.5, 3.0) == 'master bedroom' and places.area_of(3.0, 2.2) == 'second bedroom'
    assert places.area_of(5.0, -1.0) == 'bathroom'
    place, dist = places.nearest_place(2.4, -0.6)
    assert place.id == 'kitchen' and abs(dist - 0.1) < 1e-9


def test_stand_near_the_sofa():
    x, y, yaw = places.stand_near(TRUTH, (0.0, -0.75), (0.0, 0.0))     # the sofa's front, seen from the start
    d = math.hypot(x - 0.0, y + 0.75)
    assert 0.5 - 1e-9 <= d <= 1.0 + 1e-9 and places.check_target(TRUTH, x, y) is None
    assert abs(places.wrap(yaw - math.atan2(-0.75 - y, 0.0 - x))) < 1e-9


def test_stand_near_picks_the_side_nearest_the_robot():
    x, _, _ = places.stand_near(TRUTH, (0.0, -0.75), (1.5, -0.3))
    assert x > 0


def test_stand_near_nowhere():
    assert places.stand_near(TRUTH, (20.0, 0.0), (0.0, 0.0)) is None


def test_stand_near_stays_on_the_things_side_of_a_wall():
    # the dog in the master bedroom, the TV cabinet's front in the living room, a wall at y ~1.25 between them
    x, y, _ = places.stand_near(TRUTH, (-0.68, 0.81), (-1.5, 3.0))
    assert y < 1.2


# --- a dog that waits must not stand in the way of the other one (2026-12-18) ---

def test_a_dog_in_the_kitchen_aisle_cuts_the_way():
    assert places.blocks_a_way(TRUTH, 2.5, -0.6)          # the one way between the two halves of the apartment
    assert not places.blocks_a_way(TRUTH, -2.5, -0.3)     # the open west end of the living room
    assert not places.blocks_a_way(TRUTH, 2.5, -0.6, radius=0.0)


def test_waiting_spot_leaves_the_aisle_for_a_place_that_cuts_no_way():
    x, y = places.waiting_spot(TRUTH, (2.5, -0.6))
    assert places.check_target(TRUTH, x, y) is None and not places.blocks_a_way(TRUTH, x, y)
    assert math.hypot(x - 2.5, y + 0.6) < 6.0             # not at the far end of the apartment


def test_waiting_spot_keeps_away_from_the_points_still_to_visit():
    ahead = [(p.x, p.y) for p in places.PLACES if p.id in ('living_room', 'entrance', 'second_bedroom')]
    x, y = places.waiting_spot(TRUTH, (2.5, -0.6), keep_away=ahead)
    assert all(math.hypot(x - ax, y - ay) >= places.KEEP_AWAY - 1e-9 for ax, ay in ahead)
    assert not places.blocks_a_way(TRUTH, x, y)


def test_waiting_spot_none_when_nothing_fits():
    everywhere = [(float(x), float(y)) for x in range(-5, 10) for y in range(-4, 6)]
    assert places.waiting_spot(TRUTH, (2.5, -0.6), keep_away=everywhere) is None


def test_around_a_place():
    assert places.around('kitchen') == '廚房附近' and places.around('dining_table') == '餐桌附近'


def test_place_near_stays_in_the_same_part_of_the_apartment():
    for p in places.PLACES:
        assert places.place_near(p.x, p.y) == p
    # just inside the master bedroom, the living room's point on the other side of the wall may be nearer
    for x, y in ((-2.5, 1.6), (0.5, 1.6), (3.0, 1.6)):
        same = [p for p in places.PLACES if places.area_of(p.x, p.y) == places.area_of(x, y)]
        assert places.place_near(x, y) in same
