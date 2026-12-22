import math

import numpy as np
import pytest

from robot_dog_agent import places, tools
from robot_dog_agent.map_view import load_saved_map
from robot_dog_agent.robot import FakeRobot, NavResult, turn_in_place
from robot_dog_agent.tools import Toolbox
from robot_dog_agent.viewpoints import planner_maker

TRUTH = places.load_body_truth()


def box(robot):
    return Toolbox(robot, TRUTH)


def test_declarations_match_the_place_table():
    by_name = {d['name']: d for d in tools.DECLARATIONS}
    assert set(by_name) == {'get_pose', 'go_to_place', 'go_to_pose', 'move_relative'}
    assert all(d['type'] == 'function' and d['description'] for d in tools.DECLARATIONS)
    assert by_name['go_to_place']['parameters']['properties']['place']['enum'] == [p.id for p in places.PLACES]
    assert by_name['go_to_pose']['parameters']['required'] == ['x', 'y']
    text = tools.system_instruction()
    assert all(p.id in text and p.name in text for p in places.PLACES) and 'Traditional Chinese' in text


def test_get_pose():
    r = box(FakeRobot((2.4, -0.6, math.pi))).call('get_pose', {})
    assert r == {'status': 'ok', 'x': 2.4, 'y': -0.6, 'yaw_deg': 180, 'area': 'living, dining and kitchen area',
                 'nearest_place': 'kitchen', 'distance_to_place': 0.1}


def test_go_to_place_uses_the_table():
    robot = FakeRobot()
    r = box(robot).call('go_to_place', {'place': 'master_bedroom'})
    assert robot.goals == [(-1.5, 3.0, math.pi / 2)]
    assert r == {'status': 'reached', 'x': -1.5, 'y': 3.0, 'yaw_deg': 90, 'seconds': 1.0}


def test_go_to_pose_faces_the_direction_of_travel():
    robot = FakeRobot()
    box(robot).call('go_to_pose', {'x': 0.0, 'y': 0.3})
    box(robot).call('go_to_pose', {'x': 0.05, 'y': 0.3})           # closer than 0.1 m: keep the heading
    box(robot).call('go_to_pose', {'x': -0.5, 'y': 0.3, 'yaw_deg': 0})
    assert [round(g[2], 6) for g in robot.goals] == [round(math.pi / 2, 6), round(math.pi / 2, 6), 0.0]


def test_move_relative_starts_from_the_current_pose():
    robot = FakeRobot((0.0, 0.0, math.pi / 2))
    box(robot).call('move_relative', {'forward_m': 0.3, 'turn_left_deg': 90})
    x, y, yaw = robot.goals[0]
    assert abs(x) < 1e-9 and abs(y - 0.3) < 1e-9 and abs(abs(yaw) - math.pi) < 1e-9


def test_blocked_target_never_reaches_the_robot():
    robot = FakeRobot()
    r = box(robot).call('go_to_pose', {'x': 0.4, 'y': 2.7})        # the middle of the bed
    assert r['status'] == 'blocked' and r['reason'].startswith('not connected') and (r['x'], r['y']) == (0.0, 0.0)
    assert robot.goals == []


def test_navigation_failure_is_reported_with_the_final_pose():
    robot = FakeRobot(results=[NavResult('timeout', 'no arrival within 120 s', 120.0)])
    r = box(robot).call('go_to_place', {'place': 'kitchen'})
    assert r == {'status': 'timeout', 'reason': 'no arrival within 120 s', 'x': 0.0, 'y': 0.0, 'yaw_deg': 0,
                 'seconds': 120.0}


def test_bad_arguments_return_error():
    robot = FakeRobot()
    for name, args in [('go_to_place', {}), ('go_to_place', {'place': 'fridge'}), ('go_to_pose', {'x': '1', 'y': 0}),
                       ('go_to_pose', {'x': 1.0}), ('go_to_pose', {'x': float('nan'), 'y': 0.0}),
                       ('go_to_pose', {'x': True, 'y': 0.0}), ('move_relative', {}),
                       ('move_relative', {'forward_m': 6.0}), ('fly', {}), ('go_to_pose', None)]:
        r = box(robot).call(name, args)
        assert r['status'] == 'error' and r['reason'], (name, args)
    assert robot.goals == []
    assert box(robot).call('move_relative', {'forward_m': 0.2, 'speed': 9})['status'] == 'reached'   # extras ignored


def test_robot_without_a_pose():
    robot = FakeRobot()
    robot.pose_error = 'no transform from map to base_footprint yet'
    for name, args in [('get_pose', {}), ('move_relative', {'forward_m': 0.2}), ('go_to_place', {'place': 'kitchen'})]:
        assert box(robot).call(name, args) == {'status': 'error',
                                               'reason': 'no transform from map to base_footprint yet'}
    assert robot.goals == []


def test_progress_is_passed_on():
    seen = []
    robot = FakeRobot()
    Toolbox(robot, TRUTH, on_progress=seen.append).call('go_to_place', {'place': 'kitchen'})
    assert robot.progress_callbacks == [seen.append]


def test_turn_in_place_is_a_target_on_the_spot():
    assert turn_in_place((1.0, 2.0, 0.0), 1.05, 2.0, math.pi / 2) == pytest.approx(math.pi / 2)
    assert turn_in_place((1.0, 2.0, 3.0), 1.0, 2.0, -3.0) == pytest.approx(2 * math.pi - 6.0)   # the short way round
    assert turn_in_place((1.0, 2.0, 0.0), 1.0, 2.0, 0.0) == 0.0
    assert turn_in_place((1.0, 2.0, 0.0), 1.2, 2.0, 1.0) is None                                # a walk, not a turn


# --- plan 6: cancel from another thread ---

def test_fake_robot_cancel_holds_until_it_is_cleared():
    robot = FakeRobot()
    robot.cancel()
    assert robot.go_to(1.0, 0.0, 0.0) == NavResult('canceled', 'canceled by the user', 0.0)
    assert robot.go_to(2.0, 0.0, 0.0).status == 'canceled'           # a model that tries the next step anyway
    assert robot.goals == [] and robot.pose() == (0.0, 0.0, 0.0)
    robot.clear_cancel()
    assert robot.go_to(1.0, 0.0, 0.0).status == 'reached'


def test_fake_robot_clear_cancel():
    robot = FakeRobot()
    robot.cancel()
    robot.clear_cancel()
    assert robot.go_to(1.0, 0.0, 0.0).status == 'reached'


def test_fake_robot_pose_takes_a_wait_and_close_is_recorded():
    robot = FakeRobot((1.0, 2.0, 0.5))
    assert robot.pose(wait=0) == (1.0, 2.0, 0.5) and robot.closed is False
    robot.close()
    assert robot.closed is True


def test_a_canceled_navigation_is_reported_by_the_toolbox():
    robot = FakeRobot()
    robot.cancel()
    r = box(robot).call('go_to_place', {'place': 'kitchen'})
    assert r['status'] == 'canceled' and (r['x'], r['y']) == (0.0, 0.0)


# --- plan 7 ---

def test_tool_line():
    assert tools.tool_line('go_to_pose', {'x': 1.2, 'y': 0.5}, {'status': 'reached'}) == \
        '  [工具] go_to_pose {"x": 1.2, "y": 0.5} → reached'
    assert tools.tool_line('go_to_place', {'place': 'kitchen'}, {'status': 'blocked', 'reason': 'on an obstacle'}) == \
        '  [工具] go_to_place {"place": "kitchen"} → blocked（on an obstacle）'


# --- plan 8: eyes and the six tools ---

from robot_dog_agent.objects import ObjectMemory  # noqa: E402
from robot_dog_agent.vision import Seen  # noqa: E402

EYE_TOOLS = {'list_objects', 'go_to_object', 'find_object', 'look_around', 'survey', 'forget_objects'}


class FakeEyes:
    """look() hands out the scripted sightings in turn (or raises one), remembering them like the real Eyes."""

    def __init__(self, memory, script=(), on_look=None):
        self.memory, self.script, self.targets, self.on_look = memory, list(script), [], on_look

    def look(self, target=None):
        self.targets.append(target)
        if self.on_look:
            self.on_look(len(self.targets))
        found = self.script.pop(0) if self.script else []
        if isinstance(found, BaseException):
            raise found
        for s in found:
            self.memory.add(s)
        return found


def eye_box(tmp_path, robot=None, script=(), on_look=None):
    robot = robot or FakeRobot()
    eyes = FakeEyes(ObjectMemory(str(tmp_path / 'objects.json')), script, on_look)
    notes = []
    return Toolbox(robot, TRUTH, eyes=eyes, on_note=notes.append), robot, eyes, notes


def test_without_eyes_nothing_changes():
    assert tools.declarations() == tools.DECLARATIONS and tools.system_instruction() == tools.system_instruction(False)
    assert {d['name'] for d in tools.declarations()} == {'get_pose', 'go_to_place', 'go_to_pose', 'move_relative'}
    assert 'list_objects' not in tools.system_instruction()


def test_with_eyes_six_more_tools():
    names = {d['name'] for d in tools.declarations(True)}
    assert names == {'get_pose', 'go_to_place', 'go_to_pose', 'move_relative'} | EYE_TOOLS
    assert all(d['type'] == 'function' and d['description'] for d in tools.declarations(True))
    assert 'list_objects' in tools.system_instruction(True) and 'find_object' in tools.system_instruction(True)


def test_eye_tools_without_eyes_are_errors():
    for name in EYE_TOOLS:
        r = box(FakeRobot()).call(name, {'object_id': 'obj_1', 'name': '沙發'})
        assert r == {'status': 'error', 'reason': 'no camera on this robot'}, name


def test_list_objects(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path)
    eyes.memory.add(Seen('沙發', 0.0, -0.754, 1.0, 1.8))
    assert t.call('list_objects', {}) == {'status': 'ok', 'objects': [
        {'id': 'obj_1', 'name': '沙發', 'x': 0.0, 'y': -0.75, 'area': 'living, dining and kitchen area'}]}


def test_go_to_an_object(tmp_path):
    t, robot, eyes, _ = eye_box(tmp_path)
    eyes.memory.add(Seen('沙發', 0.0, -0.75, 1.0, 1.8))
    r = t.call('go_to_object', {'object_id': 'obj_1'})
    x, y, yaw = robot.pose()
    assert r['status'] == 'reached' and r['object'] == 'obj_1'
    assert 0.5 - 1e-9 <= math.hypot(x, y + 0.75) <= 1.0 + 1e-9
    assert abs(places.wrap(yaw - math.atan2(-0.75 - y, -x))) < 1e-9


def test_go_to_an_unknown_object(tmp_path):
    t, robot, _, _ = eye_box(tmp_path)
    for args in ({'object_id': 'obj_9'}, {}, {'object_id': 3}):
        assert t.call('go_to_object', args)['status'] == 'error', args
    assert robot.goals == []


def test_go_to_an_object_with_nowhere_to_stand(tmp_path):
    t, robot, eyes, _ = eye_box(tmp_path)
    eyes.memory.add(Seen('窗外的樹', 20.0, 0.0, 3.0, 1.0))
    r = t.call('go_to_object', {'object_id': 'obj_1'})
    assert r['status'] == 'blocked' and r['reason'] == 'no reachable place to stand near it' and robot.goals == []


def test_survey_visits_every_point_and_looks_four_ways(tmp_path):
    t, robot, eyes, notes = eye_box(tmp_path)
    eyes.memory.add(Seen('舊的', 1.0, 1.0, 1.0, 1.0))
    r = t.call('survey', {})
    visits = [g[:2] for g in robot.goals if g[:2] in {(p.x, p.y) for p in places.PLACES}]
    assert [v for i, v in enumerate(visits) if i == 0 or v != visits[i - 1]] == [(p.x, p.y) for p in places.PLACES]
    assert len(eyes.targets) == 32 and eyes.targets == [None] * 32
    assert notes == ['巡邏中 %d/8' % i for i in range(1, 9)]
    assert r == {'status': 'ok', 'remembered': 0, 'looks': 32, 'failed_looks': 0, 'skipped': []}


def test_survey_remembers_what_it_sees(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path, script=[[Seen('沙發', 0.0, -0.75, 1.0, 1.8)]])
    assert t.call('survey', {})['remembered'] == 1 and eyes.memory.items[0].name == '沙發'


def test_survey_skips_unreachable_points(tmp_path):
    robot = FakeRobot(results=[NavResult('failed', 'Nav2 status FAILED', 3.0)])
    t, _, eyes, _ = eye_box(tmp_path, robot=robot)
    r = t.call('survey', {})
    assert r['status'] == 'ok' and r['skipped'] == ['start'] and r['looks'] == 28


def test_survey_counts_failed_looks(tmp_path):
    t, _, _, _ = eye_box(tmp_path, script=[ValueError('quota')])
    r = t.call('survey', {})
    assert r['status'] == 'ok' and r['failed_looks'] == 1 and r['looks'] == 32


def test_survey_stops_on_cancel(tmp_path):
    robot = FakeRobot()
    t, _, eyes, _ = eye_box(tmp_path, robot=robot, on_look=lambda n: n == 8 and robot.cancel())
    r = t.call('survey', {})
    assert r['status'] == 'canceled' and len(eyes.targets) == 8 and 'remembered' in r


def test_find_goes_to_what_it_finds(tmp_path):
    washer = Seen('洗衣機', 2.5, -0.6, 1.5, 0.6)
    t, robot, eyes, _ = eye_box(tmp_path, script=[[], [], [], [], [washer]])
    r = t.call('find_object', {'name': '洗衣機'})
    assert r['status'] == 'reached' and r['object'] == 'obj_1' and r['found_at'] in {p.id for p in places.PLACES}
    assert eyes.targets == ['洗衣機'] * 5
    x, y, _ = robot.pose()
    assert 0.5 - 1e-9 <= math.hypot(x - 2.5, y + 0.6) <= 1.0 + 1e-9


def test_find_starts_at_the_nearest_point(tmp_path):
    robot = FakeRobot((3.5, 0.3, 0.0))                     # at the dining table
    t, _, _, _ = eye_box(tmp_path, robot=robot, script=[[Seen('洗衣機', 2.5, -0.6, 1.5, 0.6)]])
    assert t.call('find_object', {'name': '洗衣機'})['found_at'] == 'dining_table'


def test_find_gives_up_after_every_point(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path)
    r = t.call('find_object', {'name': '鋼琴'})
    assert r == {'status': 'not_found', 'reason': 'looked from every observation point', 'looks': 32}


def test_find_stops_on_cancel(tmp_path):
    robot = FakeRobot()
    t, _, eyes, _ = eye_box(tmp_path, robot=robot, on_look=lambda n: n == 3 and robot.cancel())
    assert t.call('find_object', {'name': '鋼琴'})['status'] == 'canceled' and len(eyes.targets) == 3


def test_find_needs_a_name(tmp_path):
    t, robot, _, _ = eye_box(tmp_path)
    for args in ({'name': ''}, {'name': '  '}, {'name': 3}, {}):
        assert t.call('find_object', args)['status'] == 'error', args
    assert robot.goals == []


def test_look_around(tmp_path):
    t, robot, eyes, _ = eye_box(tmp_path, script=[[Seen('沙發', 0.0, -0.75, 1.0, 1.8)], [], [Seen('餐桌', 2.0, 0.5, 2.0, 1.0)]])
    r = t.call('look_around', {})
    assert r == {'status': 'ok', 'seen': ['沙發', '餐桌'], 'remembered': 2} and len(eyes.targets) == 4
    assert all(g[:2] == (0.0, 0.0) for g in robot.goals)  # turns on the spot only


def test_forget_objects(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path)
    eyes.memory.add(Seen('沙發', 0.0, -0.75, 1.0, 1.8))
    assert t.call('forget_objects', {}) == {'status': 'ok'} and eyes.memory.items == []


def test_find_stops_when_the_pictures_keep_failing(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path, script=[RuntimeError('quota used up')] * 40)
    r = t.call('find_object', {'name': '洗衣機'})
    assert r['status'] == 'error' and 'quota used up' in r['reason'] and len(eyes.targets) == 3


def test_survey_stops_and_keeps_the_memory_when_the_pictures_keep_failing(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path, script=[RuntimeError('no camera image yet')] * 40)
    eyes.memory.add(Seen('沙發', 0.0, -0.75, 1.0, 1.8))
    r = t.call('survey', {})
    assert r['status'] == 'error' and 'no camera image yet' in r['reason'] and len(eyes.targets) == 3
    assert [i.name for i in eyes.memory.items] == ['沙發']


def test_a_failure_now_and_then_does_not_stop_a_survey(tmp_path):
    t, _, _, _ = eye_box(tmp_path, script=[RuntimeError('x'), [], RuntimeError('x'), RuntimeError('x'), []])
    r = t.call('survey', {})
    assert r['status'] == 'ok' and r['failed_looks'] == 3


def test_search_only_given_points_near_first(tmp_path):
    robot = FakeRobot((3.5, 0.3, 0.0))                     # at the dining table
    t, _, eyes, _ = eye_box(tmp_path, robot=robot)
    r = t.search('鋼琴', ['start', 'kitchen', 'dining_table'])
    assert r['status'] == 'not_found' and r['checked'] == ['dining_table', 'kitchen', 'start']
    assert r['unreachable'] == [] and r['looks'] == 12 and eyes.targets == ['鋼琴'] * 12


def test_search_stops_before_next_point(tmp_path):
    t, robot, eyes, _ = eye_box(tmp_path)
    stop = []
    r = t.search('鋼琴', ['start', 'kitchen', 'dining_table'], should_stop=lambda: bool(stop),
                 on_point=lambda point, outcome: stop.append(point))
    assert r['status'] == 'stopped' and r['checked'] == ['start'] and len(eyes.targets) == 4


def test_search_reports_each_point(tmp_path):
    washer = Seen('洗衣機', 3.4, 2.6, 1.5, 0.6)
    # going to start, three turns there, then the way to the kitchen fails
    robot = FakeRobot(results=[NavResult('reached', '', 1.0)] * 4 + [NavResult('failed', 'no path', 1.0)])
    t, _, _, _ = eye_box(tmp_path, robot=robot, script=[[], [], [], [], [washer]])
    seen = []
    r = t.search('洗衣機', ['start', 'second_bedroom', 'kitchen'], on_point=lambda p, o: seen.append((p, o)))
    assert seen == [('start', 'not_here'), ('kitchen', 'unreachable'), ('second_bedroom', 'found')]
    assert r['status'] == 'reached' and r['name'] == '洗衣機' and r['unreachable'] == ['kitchen']
    assert r['checked'] == ['start', 'second_bedroom'] and (r['object_x'], r['object_y']) == (3.4, 2.6)


def test_search_four_looks_per_point(tmp_path):
    t, _, eyes, _ = eye_box(tmp_path)
    r = t.search('鋼琴', ['start', 'kitchen'], looks_per_point=4)
    assert r['looks'] == 8 and len(eyes.targets) == 8


def test_search_tells_each_picture(tmp_path):
    t, _, _, _ = eye_box(tmp_path)
    looks = []
    t.search('鋼琴', ['start', 'kitchen'], on_look=lambda point, n: looks.append((point, n)))
    assert looks == [('start', 1), ('start', 2), ('start', 3), ('start', 4),
                     ('kitchen', 1), ('kitchen', 2), ('kitchen', 3), ('kitchen', 4)]


def test_find_canceled_on_the_way_to_it_keeps_the_whole_result(tmp_path):
    washer = Seen('洗衣機', 2.5, -0.6, 1.5, 0.6)
    robot = FakeRobot()
    t, _, _, _ = eye_box(tmp_path, robot=robot, script=[[washer]], on_look=lambda n: robot.cancel())
    r = t.call('find_object', {'name': '洗衣機'})
    assert r['status'] == 'canceled' and r['object'] == 'obj_1' and r['found_at'] == 'start'
    assert {'x', 'y', 'yaw_deg'} <= set(r) or {'x', 'y'} <= set(r)


# --- step_aside: a dog that is done leaves a spot where it is in the other dog's way (2026-12-18) ---

def test_step_aside_leaves_the_kitchen_aisle():
    robot = FakeRobot((2.5, -0.6, -math.pi / 2))
    r = box(robot).step_aside()
    assert r['status'] == 'reached' and r['moved'] is True
    x, y, _ = robot.pose()
    assert not places.blocks_a_way(TRUTH, x, y) and robot.goals == [robot.pose()]


def test_step_aside_stays_where_it_cuts_no_way():
    robot = FakeRobot((-2.5, -0.3, math.pi))
    r = box(robot).step_aside()
    assert r == {'status': 'ok', 'moved': False} and robot.goals == []


def test_step_aside_keeps_away_from_the_points_still_to_visit():
    robot = FakeRobot((2.5, -0.6, -math.pi / 2))
    ahead = [(p.x, p.y) for p in places.PLACES if p.id in ('living_room', 'entrance')]
    box(robot).step_aside(keep_away=ahead)
    x, y, _ = robot.pose()
    assert all(math.hypot(x - ax, y - ay) >= places.KEEP_AWAY - 1e-9 for ax, ay in ahead)


def test_step_aside_with_no_room_stays_and_says_so():
    robot = FakeRobot((2.5, -0.6, -math.pi / 2))
    everywhere = [(float(x), float(y)) for x in range(-5, 10) for y in range(-4, 6)]
    r = box(robot).step_aside(keep_away=everywhere)
    assert r['status'] == 'blocked' and r['moved'] is False and robot.goals == []


def test_step_aside_reports_a_walk_that_fails():
    robot = FakeRobot((2.5, -0.6, -math.pi / 2), results=[NavResult('failed', 'no path', 1.0)])
    r = box(robot).step_aside()
    assert r['status'] == 'failed' and r['moved'] is False and len(robot.goals) == 1


# --- searching without preset points (spec 2026-12-22) ---

SAVED_MAP = load_saved_map()
WASHER_XY = (5.75, 0.8)   # the front of the washing machine; it is seen well only from the dining table
PLACE_XY = {(p.x, p.y) for p in places.PLACES}


class ConeEyes:
    """Sees `thing` when the camera points at it from at most 3 m with no wall between; remembers it."""

    def __init__(self, memory, robot, thing=None, fail=()):
        self.memory, self.robot, self.thing, self.fail, self.poses = memory, robot, thing, set(fail), []

    def look(self, target=None):
        x, y, yaw = self.robot.pose()
        self.poses.append((x, y, yaw))
        if len(self.poses) in self.fail:
            raise RuntimeError('no picture')
        if self.thing is None or (target and target != self.thing.name):
            return []
        dx, dy = self.thing.x - x, self.thing.y - y
        if math.hypot(dx, dy) > 3.0 or abs(places.wrap(math.atan2(dy, dx) - yaw)) > 0.5 or \
                not places.clear_line(TRUTH, (x, y), (self.thing.x, self.thing.y)):
            return []
        self.memory.add(self.thing)
        return [self.thing]


def explorer(tmp_path, thing=Seen('洗衣機', WASHER_XY[0], WASHER_XY[1], 1.0, 0.6), robot=None, fail=(),
             latest_map=lambda: SAVED_MAP + (1,)):
    robot = robot or FakeRobot()
    eyes = ConeEyes(ObjectMemory(str(tmp_path / 'objects.json')), robot, thing, fail)
    notes = []
    return Toolbox(robot, TRUTH, eyes=eyes, on_note=notes.append, make_planner=planner_maker(latest_map)), robot, eyes, notes


def test_finds_a_thing_without_preset_points(tmp_path):
    t, robot, eyes, notes = explorer(tmp_path)
    r = t.call('find_object', {'name': '洗衣機'})
    x, y, _ = robot.pose()
    assert r['status'] == 'reached' and r['object'] == 'obj_1' and math.hypot(x - WASHER_XY[0], y - WASHER_XY[1]) <= 1.1
    assert len(eyes.poses) <= 20 and not PLACE_XY & {g[:2] for g in robot.goals}


def test_one_picture_per_view_and_never_the_same_view_twice(tmp_path):
    t, robot, eyes, _ = explorer(tmp_path, thing=None)
    r = t.call('find_object', {'name': '腳踏車'})
    assert r['status'] == 'not_found' and r['looks'] == len(eyes.poses) <= tools.MAX_LOOKS
    assert len({tuple(round(v, 3) for v in p) for p in eyes.poses}) == len(eyes.poses)


def test_not_found_says_whether_the_pictures_ran_out(tmp_path, monkeypatch):
    t, _, _, _ = explorer(tmp_path, thing=None)
    monkeypatch.setattr(tools, 'MAX_LOOKS', 5)
    r = t.call('find_object', {'name': '腳踏車'})
    assert r['looks'] == 5 and 'limit' in r['reason'] and 'not looked at' in r['reason']
    monkeypatch.setattr(tools, 'MAX_LOOKS', 100)
    r = t.call('find_object', {'name': '腳踏車'})
    assert 5 < r['looks'] < 100 and 'limit' not in r['reason']


def test_a_turn_on_the_spot_is_not_a_walk(tmp_path):
    """Nav2 stops up to 0.1 m off: the next heading at the same spot must not send the dog back to its middle."""
    t, robot, eyes, _ = explorer(tmp_path, thing=None)
    went = []

    def go_to(x, y, yaw, on_progress=None):
        here = robot.pose()
        went.append((math.hypot(x - here[0], y - here[1]), yaw))
        robot._pose = (x, y, yaw) if went[-1][0] == 0.0 else (x + 0.05, y - 0.03, yaw)
        return NavResult('reached', '', 1.0)
    robot.go_to = go_to
    t.call('find_object', {'name': '腳踏車'})
    assert any(d == 0.0 for d, _ in went) and all(d == 0.0 or d >= 0.1 for d, _ in went)


def test_a_spot_that_cannot_be_reached_is_skipped(tmp_path):
    robot = FakeRobot(results=[NavResult('failed', 'no path', 1.0)] * 2)
    t, _, eyes, _ = explorer(tmp_path, robot=robot)
    r = t.call('find_object', {'name': '洗衣機'})
    first, second, third = robot.goals[:3]
    assert r['status'] == 'reached'
    assert math.hypot(second[0] - first[0], second[1] - first[1]) >= 0.35 and third[:2] not in (first[:2], second[:2])


def test_stops_when_nothing_can_be_reached(tmp_path):
    robot = FakeRobot(results=[NavResult('failed', 'no path', 1.0)] * 50)
    t, _, eyes, _ = explorer(tmp_path, robot=robot)
    r = t.call('find_object', {'name': '洗衣機'})
    assert r['status'] == 'error' and 'no path' in r['reason'] and len(robot.goals) == 4 and eyes.poses == []


def test_a_failed_picture_is_tried_from_another_spot(tmp_path):
    t, _, eyes, _ = explorer(tmp_path, fail=[1, 2])
    assert t.call('find_object', {'name': '洗衣機'})['status'] == 'reached'
    assert len({p[:2] for p in eyes.poses[:3]}) == 3


def test_three_failed_pictures_in_a_row_end_the_search(tmp_path):
    t, _, eyes, _ = explorer(tmp_path, fail=range(1, 50))
    r = t.call('find_object', {'name': '洗衣機'})
    assert r['status'] == 'error' and 'no picture' in r['reason'] and len(eyes.poses) == 3


def test_stop_ends_the_search_without_a_picture(tmp_path):
    t, robot, eyes, _ = explorer(tmp_path)
    robot.cancel()
    assert t.call('find_object', {'name': '洗衣機'}) == {'status': 'canceled', 'reason': 'canceled by the user'}
    assert eyes.poses == []


def test_without_a_map_yet_the_preset_points_are_used_and_it_says_so(tmp_path):
    t, robot, _, notes = explorer(tmp_path, thing=None, latest_map=lambda: None)
    t.call('find_object', {'name': '腳踏車'})
    assert PLACE_XY <= {g[:2] for g in robot.goals} and any('預設' in n for n in notes)


def test_a_map_with_no_floor_is_an_error_not_a_search(tmp_path):
    nothing = (np.full((40, 40), -1, np.int8), 0.05, (0.0, 0.0), 1)
    t, _, _, _ = explorer(tmp_path, latest_map=lambda: nothing)
    for name, args in (('find_object', {'name': '洗衣機'}), ('survey', {})):
        r = t.call(name, args)
        assert r['status'] == 'error' and 'map' in r['reason'], name


def test_survey_without_preset_points(tmp_path):
    t, robot, eyes, notes = explorer(tmp_path)
    eyes.memory.add(Seen('舊的', 1.0, 1.0, 1.0, 1.0))
    r = t.call('survey', {})
    assert r['status'] == 'ok' and r['looks'] == len(eyes.poses) > 16 and r['remembered'] == 1  # the old one is gone
    assert not PLACE_XY & {g[:2] for g in robot.goals} and len(notes) >= r['looks'] and '巡邏中' in notes[0]


def test_survey_gives_the_memory_back_when_no_picture_works(tmp_path):
    t, _, eyes, _ = explorer(tmp_path, fail=range(1, 50))
    eyes.memory.add(Seen('舊的', 1.0, 1.0, 1.0, 1.0))
    assert t.call('survey', {})['status'] == 'error' and [i.name for i in eyes.memory.items] == ['舊的']
