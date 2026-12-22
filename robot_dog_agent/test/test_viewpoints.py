import math
import random

import numpy as np
import pytest

from robot_dog_agent import places
from robot_dog_agent.map_view import load_saved_map
from robot_dog_agent.viewpoints import WAIT, ViewPlanner, planner_maker
from robot_dog_navigation.nav_goals import load_truth

RES = 0.05


def room(width, height, walls=()):
    """A walled room of width x height m with its corner at (0, 0); walls: (x0, y0, x1, y1) blocks in metres."""
    grid = np.zeros((int(round(height / RES)), int(round(width / RES))), dtype=np.int8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    for x0, y0, x1, y1 in walls:
        grid[int(round(y0 / RES)):int(round(y1 / RES)), int(round(x0 / RES)):int(round(x1 / RES))] = 100
    return grid, RES, (0.0, 0.0)


TWO_ROOMS = room(8.0, 3.0, [(3.95, 0.0, 4.05, 1.0), (3.95, 2.0, 4.05, 3.0)])  # a 1 m door in the middle


def look_everywhere(planner, pose, limit=60, error=lambda: (0.0, 0.0, 0.0), start=None):
    """Follow the planner until it has nothing left; the poses where pictures were taken."""
    taken = []
    while len(taken) < limit:
        view = planner.next_view('dog1', pose)
        if view is None:
            return taken
        dx, dy, dyaw = error()
        pose = (view.x + dx, view.y + dy, view.yaw + dyaw)
        planner.photographed('dog1', pose)
        taken.append(pose)
    return taken


def test_a_view_is_on_free_floor_with_room_for_the_dog():
    view = ViewPlanner(*room(5.0, 4.0)).next_view('dog1', (1.0, 1.0, 0.0))
    assert 0.35 <= view.x <= 4.65 and 0.35 <= view.y <= 3.65 and -math.pi <= view.yaw <= math.pi


def test_sees_a_whole_room_and_then_stops():
    planner = ViewPlanner(*room(5.0, 4.0))
    assert planner.coverage() == 0.0
    taken = look_everywhere(planner, (1.0, 1.0, 0.0))
    assert planner.coverage() >= 0.9 and len(taken) <= 14
    assert len({(round(x, 3), round(y, 3), round(yaw, 3)) for x, y, yaw in taken}) == len(taken)


def test_goes_through_the_door_to_the_other_room():
    taken = look_everywhere(ViewPlanner(*TWO_ROOMS), (1.0, 1.5, 0.0))
    assert any(x > 4.3 for x, _, _ in taken)


def test_a_map_without_free_floor_has_no_view():
    assert ViewPlanner(np.full((40, 40), -1, dtype=np.int8), RES, (0.0, 0.0)).next_view('dog1', (1.0, 1.0, 0.0)) is None


def test_does_not_stand_next_to_unknown_floor():
    grid, res, origin = room(5.0, 4.0)
    grid[13:79, 1:99] = -1  # only a strip 0.6 m wide along one wall is known: 0.35 m of room is nowhere
    assert ViewPlanner(grid, res, origin).next_view('dog1', (1.0, 0.3, 0.0)) is None


def test_floor_the_dog_cannot_walk_to_is_not_chosen():
    grid, res, origin = room(8.0, 3.0, [(3.95, 0.0, 4.05, 3.0)])  # a wall without a door
    planner = ViewPlanner(grid, res, origin)
    taken = look_everywhere(planner, (1.0, 1.5, 0.0))
    assert all(x < 4.0 for x, _, _ in taken) and planner.coverage() >= 0.9  # of what it could see


def test_an_unreachable_spot_and_its_surroundings_are_left_out():
    planner = ViewPlanner(*room(5.0, 4.0))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.unreachable('dog1', first)
    for x, y, _ in look_everywhere(planner, (1.0, 1.0, 0.0)):
        assert math.hypot(x - first.x, y - first.y) >= 0.35


def test_what_counts_is_where_the_dog_really_looked():
    planner = ViewPlanner(*room(5.0, 4.0))
    view = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.photographed('dog1', (view.x, view.y, view.yaw + math.pi))  # it ended up facing the other way
    wrong_way = planner.coverage()
    planner.photographed('dog1', tuple(view))
    assert wrong_way > 0.0 and planner.coverage() >= wrong_way + 0.1  # the planned part was still to be seen


def test_a_thing_seen_from_far_away_is_looked_at_again_from_nearby():
    planner = ViewPlanner(*room(5.0, 1.2))  # a corridor
    planner.next_view('dog1', (1.0, 0.6, 0.0))
    planner.photographed('dog1', (1.2, 0.6, 0.0))  # the far wall is 3.6 m from the camera
    end_wall = 4.95
    nearest = min(end_wall - x for x, _, yaw in look_everywhere(planner, (1.2, 0.6, 0.0)) if math.cos(yaw) > 0.8)
    assert nearest <= 2.3


def test_errors_at_the_goal_do_not_cost_endless_pictures():
    rng = random.Random(1)
    planner = ViewPlanner(*room(5.0, 4.0))
    taken = look_everywhere(planner, (1.0, 1.0, 0.0),
                            error=lambda: (rng.uniform(-.07, .07), rng.uniform(-.07, .07), rng.uniform(-.25, .25)))
    assert planner.coverage() >= 0.9 and len(taken) <= 16


def test_where_one_dog_could_not_get_the_other_may_still_try():
    planner = ViewPlanner(*room(5.0, 4.0), dogs=('dog1', 'dog2'))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.unreachable('dog1', first)
    assert planner.next_view('dog1', (1.0, 1.0, 0.0)) != first
    planner.release('dog1')
    assert planner.next_view('dog2', (1.0, 1.0, 0.0)) == first


def test_a_spot_the_safety_check_refuses_rules_out_only_itself():
    planner = ViewPlanner(*room(5.0, 4.0))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.unreachable('dog1', first, radius=0.1)
    second = planner.next_view('dog1', (1.0, 1.0, 0.0))
    assert 0.1 < math.hypot(second.x - first.x, second.y - first.y) < 0.5


def test_a_released_view_can_be_chosen_again():
    planner = ViewPlanner(*room(5.0, 4.0))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.release('dog1')
    assert planner.next_view('dog1', (1.0, 1.0, 0.0)) == first


def test_after_a_failed_picture_another_spot_is_tried_and_nothing_counts_as_seen():
    planner = ViewPlanner(*room(5.0, 4.0))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    planner.failed('dog1')
    assert planner.coverage() == 0.0
    second = planner.next_view('dog1', (1.0, 1.0, 0.0))
    assert (second.x, second.y) != (first.x, first.y)


def test_two_dogs_do_not_look_at_the_same_thing():
    planner = ViewPlanner(*TWO_ROOMS, dogs=('dog1', 'dog2'))
    p1, p2 = (3.0, 1.5, 0.0), (3.0, 2.5, 0.0)
    a = planner.next_view('dog1', p1, partner=p2)
    b = planner.next_view('dog2', p2, partner=p1)
    assert math.hypot(a.x - b.x, a.y - b.y) >= 0.8
    planner.photographed('dog1', a)
    alone = planner.coverage()
    planner.photographed('dog2', b)
    fresh = ViewPlanner(*TWO_ROOMS)
    fresh.next_view('dog1', p1)
    fresh.photographed('dog1', b)
    assert planner.coverage() - alone >= 0.8 * fresh.coverage()  # hardly any of b was in a


def test_a_dog_waits_while_the_other_stands_in_the_only_door():
    planner = ViewPlanner(*TWO_ROOMS, dogs=('dog1', 'dog2'))
    door, pose = (4.0, 1.5, 0.0), (1.0, 1.5, 0.0)
    view = None
    for _ in range(40):
        view = planner.next_view('dog1', pose, partner=door)
        if view is WAIT or view is None:
            break
        assert view.x < 4.0
        pose = tuple(view)
        planner.photographed('dog1', pose)
    assert view is WAIT
    moved = planner.next_view('dog1', pose, partner=(6.0, 1.5, 0.0))
    assert moved not in (WAIT, None)
    planner.release('dog1')
    planner.finish('dog2')  # done for good and still in the door: nothing to wait for
    assert planner.next_view('dog1', pose, partner=door) is None


def test_two_dogs_never_wait_for_each_other():
    planner = ViewPlanner(*TWO_ROOMS, dogs=('dog1', 'dog2'))
    pose, partner = (1.0, 1.5, 0.0), (4.0, 1.5, 0.0)
    for _ in range(40):  # until everything on this side is seen
        view = planner.next_view('dog1', pose, partner=partner)
        if view is WAIT:
            break
        pose = tuple(view)
        planner.photographed('dog1', pose)
    assert view is WAIT
    # dog 2 sees no way past dog 1 either
    pose, blocked = (0.5, 1.5, 0.0), None
    for _ in range(40):
        blocked = planner.next_view('dog2', pose, partner=(4.0, 1.5, 0.0))
        if blocked in (WAIT, None):
            break
        pose = tuple(blocked)
        planner.photographed('dog2', pose)
    assert blocked is None


def test_what_the_partner_is_about_to_see_is_worth_waiting_for():
    planner = ViewPlanner(*room(2.0, 2.0), dogs=('dog1', 'dog2'))
    first = planner.next_view('dog1', (1.0, 1.0, 0.0))
    assert first not in (WAIT, None)
    second = planner.next_view('dog2', (1.0, 1.0, 0.0), partner=(1.0, 1.0, 0.0))
    assert second is WAIT  # no room to stand 0.8 m from dog 1, but dog 1's picture may fail
    planner.finish('dog1')
    assert planner.next_view('dog2', (1.0, 1.0, 0.0)) not in (WAIT, None)


def beside(points, x, y):
    """Metres from (x, y) to the nearest of the points."""
    return min(math.hypot(px - x, py - y) for px, py in points)


def test_a_dog_does_not_walk_through_the_spot_the_other_is_on_its_way_to():
    """Isaac Sim, 2026-12-22: both chose at the same moment, dog 2's way led over dog 1's goal and their bodies passed
    0.05 m apart. Poses and pictures of that run."""
    planner = ViewPlanner(*load_saved_map(), dogs=('dog1', 'dog2'))
    for key, pose in (('dog1', (0.12, 0.01, -0.17)), ('dog2', (-1.27, 1.52, 0.30)), ('dog2', (-1.26, 1.52, 1.61)),
                      ('dog1', (-0.63, 0.04, 2.83)), ('dog2', (-1.27, 1.52, 2.90))):
        planner.photographed(key, pose)
    dog1, dog2 = (-0.667, 0.038, 2.83), (-1.248, 1.506, 2.887)
    first = planner.next_view('dog1', dog1, partner=dog2)
    assert first[:2] == pytest.approx((-1.59, 0.62), abs=0.05)  # in front of the bedroom door dog 2 has to go through
    second = planner.next_view('dog2', dog2, partner=dog1)
    assert second is WAIT or second.y > 1.4  # stays in the bedroom until dog 1 has left the door
    planner.photographed('dog1', first)
    planner.release('dog2')
    after = planner.next_view('dog2', dog2, partner=(1.0, 0.0, 0.0))
    assert after not in (WAIT, None)


def test_a_dog_does_not_stop_on_the_way_the_other_is_walking():
    # a corridor with a side room in the middle: dog 1 walks along the corridor, dog 2 comes out of the side room
    corridor = room(10.0, 3.4, [(0.0, 1.2, 4.4, 3.4), (5.6, 1.2, 10.0, 3.4)])
    planner = ViewPlanner(*corridor, dogs=('dog1', 'dog2'))
    for x in (0.6, 1.8, 3.0, 4.2):
        for yaw in (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0):
            planner.photographed('dog1', (x, 0.6, yaw))
    dog1, dog2 = (0.6, 0.6, 0.0), (5.0, 2.8, 1.57)
    first = planner.next_view('dog1', dog1, partner=dog2)
    way = [(x, 0.6) for x in np.arange(dog1[0], first.x, 0.05)]
    assert beside(way, 5.0, 0.6) < 0.1  # it goes past the side room
    while True:
        view = planner.next_view('dog2', dog2, partner=dog1)
        if view is WAIT:
            break
        assert beside(way, view.x, view.y) >= 0.7, view
        dog2 = tuple(view)
        planner.photographed('dog2', dog2)
    planner.photographed('dog1', first)  # there now: the corridor behind it is free again
    assert planner.next_view('dog2', dog2, partner=tuple(first)) not in (WAIT, None)


def judged(poses):
    """Share of the truth floor plan's surface in the pictures taken from these poses."""
    judge = ViewPlanner(*load_truth('apartment_lidar'))
    judge.next_view('dog1', (0.0, 0.0, 0.0))  # works out what can be seen at all, for coverage()
    judge.release('dog1')
    for pose in poses:
        judge.photographed('dog1', pose)
    return judge.coverage()


@pytest.mark.parametrize('noisy', [False, True])
def test_the_apartment_from_the_dogs_own_map(noisy):
    """Chosen on the map the dog built, judged on the truth floor plan, against the eight preset points x 4."""
    rng = random.Random(2)
    error = (lambda: (rng.uniform(-.07, .07), rng.uniform(-.07, .07), rng.uniform(-.2, .2))) if noisy else \
        (lambda: (0.0, 0.0, 0.0))
    taken = look_everywhere(ViewPlanner(*load_saved_map()), (0.0, 0.0, 0.0), limit=32, error=error)
    preset = [(p.x, p.y, p.yaw + k * math.pi / 2.0) for p in places.PLACES for k in range(4)]
    assert judged(taken) >= 0.75 and judged(taken) >= judged(preset) + 0.15


def test_planner_maker_makes_a_fresh_planner_from_the_newest_map():
    maps = [None]
    make = planner_maker(lambda: maps[0], dogs=('dog1', 'dog2'))
    assert make() is None
    maps[0] = room(5.0, 4.0) + (1,)
    first, second = make(), make()
    first.photographed('dog1', first.next_view('dog1', (1.0, 1.0, 0.0)))
    assert first.coverage() > 0.0 and second.coverage() == 0.0
