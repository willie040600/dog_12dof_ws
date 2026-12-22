"""The tools the model can call and what it is told about them (spec 2026-11-10, 5.1). Plain Python."""
import json
import math
import time

from robot_dog_agent import places
from robot_dog_agent.budget import Budget
from robot_dog_agent.objects import MERGE_DISTANCE
from robot_dog_agent.robot import SAME_SPOT
from robot_dog_agent.viewpoints import WAIT

NUMBER = {'type': 'number'}
DECLARATIONS = [
    {'type': 'function', 'name': 'get_pose',
     'description': 'Where the robot is now: position, heading, area and nearest named place. '
                    'Does not move the robot.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'type': 'function', 'name': 'go_to_place',
     'description': 'Walk to a named place and face the way listed for it.',
     'parameters': {'type': 'object',
                    'properties': {'place': {'type': 'string', 'enum': [p.id for p in places.PLACES]}},
                    'required': ['place']}},
    {'type': 'function', 'name': 'go_to_pose',
     'description': 'Walk to map coordinates in metres. Without yaw_deg the robot ends facing its direction '
                    'of travel.',
     'parameters': {'type': 'object', 'properties': {'x': NUMBER, 'y': NUMBER, 'yaw_deg': NUMBER},
                    'required': ['x', 'y']}},
    {'type': 'function', 'name': 'move_relative',
     'description': 'Move relative to the current pose: forward_m (negative = back), left_m (negative = right), '
                    'turn_left_deg (negative = right turn).',
     'parameters': {'type': 'object',
                    'properties': {'forward_m': NUMBER, 'left_m': NUMBER, 'turn_left_deg': NUMBER}}},
]
EYE_DECLARATIONS = [
    {'type': 'function', 'name': 'list_objects',
     'description': 'The things the robot has seen and remembered: id, name, map position and area.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'type': 'function', 'name': 'go_to_object',
     'description': 'Walk next to a remembered thing and face it.',
     'parameters': {'type': 'object', 'properties': {'object_id': {'type': 'string'}}, 'required': ['object_id']}},
    {'type': 'function', 'name': 'find_object',
     'description': 'Search the apartment with the camera for a thing that is not remembered yet, then walk next '
                    'to it. name: what to look for, in Traditional Chinese.',
     'parameters': {'type': 'object', 'properties': {'name': {'type': 'string'}}, 'required': ['name']}},
    {'type': 'function', 'name': 'look_around',
     'description': 'Turn on the spot and look in four directions; remembers what is seen.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'type': 'function', 'name': 'survey',
     'description': 'Walk through the apartment and look everywhere, to remember where things are. '
                    'Forgets what was remembered before.',
     'parameters': {'type': 'object', 'properties': {}}},
    {'type': 'function', 'name': 'forget_objects',
     'description': 'Forget every remembered thing.',
     'parameters': {'type': 'object', 'properties': {}}},
]
MAX_RELATIVE = 5.0   # m, per axis of move_relative
TURNS = 4            # looks per spot, a quarter turn apart
MAX_LOOKS = 32       # pictures one survey or one search may send to the model
EYE_TOOLS = {d['name'] for d in EYE_DECLARATIONS}
MAX_FAILED_IN_A_ROW = 3  # pictures that failed one after another: stop instead of walking on blind
MAX_LOST_IN_A_ROW = 4    # spots Nav2 could not reach one after another: each may take its 120 s timeout
WAIT_POLL = 0.5          # s between two questions whether the partner has moved out of the way
NO_MAP = '還沒收到地圖，改用 8 個預設地點'
NOWHERE = 'the map shows no spot this robot can walk to and look from'

INSTRUCTION = """\
You control a quadruped robot dog in a simulated apartment through the tools. The user types commands in Chinese.

Coordinates: map frame, metres. The dog started at (0, 0) facing +x; +y is to its left when it faces +x.
Angles are degrees, counter-clockwise (a left turn) positive.

Places (id: name, x, y):
%s

Rules:
- For a named place always call go_to_place with its id. Never guess coordinates for a place or an object that is
  not in the list; say you do not know where it is.
- For forward / back / left / right / turn commands call move_relative.
- For several steps in one command, call the tools in the order the user gave.
- When a tool returns status "blocked", tell the user the reason. Do not try a nearby point unless the user asks.
- When a tool returns any status other than "ok" or "reached", stop and tell the user what happened.
- Do not call a navigation tool for a question that needs no movement. Use get_pose to answer where the dog is.
- Reply in Traditional Chinese (Taiwan), in one or two short sentences.
"""
EYE_INSTRUCTION = """\
- The robot has a camera and remembers things it has seen. When the user names a thing (a sofa, the fridge...),
  call list_objects first. If it is there, call go_to_object with its id; if not, call find_object with its name.
  Never guess coordinates for a thing. survey walks around and remembers everything; forget_objects forgets.
"""


def declarations(with_eyes=False):
    """The tools the model is told about; the camera tools only for a robot with eyes."""
    return DECLARATIONS + (EYE_DECLARATIONS if with_eyes else [])


def system_instruction(with_eyes=False):
    text = INSTRUCTION % '\n'.join('- %s: %s, (%s, %s)' % (p.id, p.name, p.x, p.y) for p in places.PLACES)
    return text + (EYE_INSTRUCTION if with_eyes else '')


def tool_line(name, args, result):
    """How a tool call and its result are shown to the user (terminal chat and window alike)."""
    reason = '（%s）' % result['reason'] if result.get('reason') else ''
    return '  [工具] %s %s → %s%s' % (name, json.dumps(args, ensure_ascii=False), result.get('status'), reason)


class BadArguments(Exception):
    pass


def number(args, name, default=None):
    """args[name] as a finite float; `default` when it is absent (no default: required)."""
    value = args.get(name)
    if value is None:
        if default is None:
            raise BadArguments('%s is required' % name)
        return default
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise BadArguments('%s must be a finite number' % name)
    return float(value)


def pose_fields(pose):
    return {'x': round(pose[0], 2) + 0.0, 'y': round(pose[1], 2) + 0.0, 'yaw_deg': round(math.degrees(pose[2]))}


class Toolbox:
    """Runs the tool calls against a robot (robot.py) and the truth floor plan. call() always returns a dict."""

    def __init__(self, robot, truth, on_progress=None, eyes=None, on_note=None, make_planner=None):
        """make_planner() -> a new viewpoints.ViewPlanner, or None while there is no map: find_object and survey then
        choose where to look themselves (spec 2026-12-22). Without it they walk to the preset places."""
        self.robot, self.truth, self.on_progress, self.eyes = robot, truth, on_progress, eyes
        self.make_planner = make_planner
        self.on_note = on_note or (lambda text: None)
        self._failed_in_a_row, self._last_failure = 0, ''

    def call(self, name, args):
        handler = {'get_pose': self._get_pose, 'go_to_place': self._go_to_place, 'go_to_pose': self._go_to_pose,
                   'move_relative': self._move_relative, 'list_objects': self._list_objects,
                   'go_to_object': self._go_to_object, 'find_object': self._find_object,
                   'look_around': self._look_around, 'survey': self._survey,
                   'forget_objects': self._forget_objects}.get(name)
        try:
            if handler is None:
                raise BadArguments('no tool named %s' % name)
            if not isinstance(args, dict):
                raise BadArguments('the arguments must be an object')
            if name in EYE_TOOLS and self.eyes is None:
                raise BadArguments('no camera on this robot')
            return handler(args, self.robot.pose())
        except (BadArguments, RuntimeError) as e:  # RuntimeError: the robot does not know its pose
            return {'status': 'error', 'reason': str(e)}

    def _get_pose(self, args, pose):
        place, distance = places.nearest_place(pose[0], pose[1])
        return {'status': 'ok', **pose_fields(pose), 'area': places.area_of(pose[0], pose[1]),
                'nearest_place': place.id, 'distance_to_place': round(distance, 2)}

    def _go_to_place(self, args, pose):
        place = places.find_place(args.get('place'))
        if place is None:
            raise BadArguments('place must be one of %s' % ', '.join(p.id for p in places.PLACES))
        return self._navigate(pose, (place.x, place.y, place.yaw))

    def _go_to_pose(self, args, pose):
        x, y = number(args, 'x'), number(args, 'y')
        if args.get('yaw_deg') is not None:
            yaw = places.wrap(math.radians(number(args, 'yaw_deg')))
        elif math.hypot(x - pose[0], y - pose[1]) < SAME_SPOT:
            yaw = pose[2]
        else:
            yaw = math.atan2(y - pose[1], x - pose[0])
        return self._navigate(pose, (x, y, yaw))

    def _move_relative(self, args, pose):
        forward, left = number(args, 'forward_m', 0.0), number(args, 'left_m', 0.0)
        turn = number(args, 'turn_left_deg', 0.0)
        if forward == 0.0 and left == 0.0 and turn == 0.0:
            raise BadArguments('nothing to do: give forward_m, left_m or turn_left_deg')
        if abs(forward) > MAX_RELATIVE or abs(left) > MAX_RELATIVE:
            raise BadArguments('forward_m and left_m are limited to %.0f m' % MAX_RELATIVE)
        return self._navigate(pose, places.relative_target(pose, forward, left, turn))

    def _navigate(self, pose, target):
        reason = places.check_target(self.truth, target[0], target[1])
        if reason:
            return {'status': 'blocked', 'reason': reason, **pose_fields(pose)}
        result = self.robot.go_to(*target, on_progress=self.on_progress)
        out = {'status': result.status}
        if result.reason:
            out['reason'] = result.reason
        return {**out, **pose_fields(self.robot.pose()), 'seconds': round(result.seconds, 1)}

    # --- the camera tools (spec 2026-11-18, 4.3-4.5) ---

    def _list_objects(self, args, pose):
        return {'status': 'ok', 'objects': [
            {'id': i.id, 'name': i.name, 'x': round(i.x, 2) + 0.0, 'y': round(i.y, 2) + 0.0,
             'area': places.area_of(i.x, i.y)} for i in self.eyes.memory.items]}

    def _go_to_object(self, args, pose):
        item = self.eyes.memory.find(args.get('object_id')) if isinstance(args.get('object_id'), str) else None
        if item is None:
            raise BadArguments('object_id must be one of the ids from list_objects')
        return self._go_near(pose, item)

    def _go_near(self, pose, item):
        spot = places.stand_near(self.truth, (item.x, item.y), pose[:2])
        if spot is None:
            return {'status': 'blocked', 'reason': 'no reachable place to stand near it', **pose_fields(pose)}
        return {**self._navigate(pose, spot), 'object': item.id}

    def _turn(self):
        """A quarter turn left on the spot; the NavResult status."""
        x, y, yaw = self.robot.pose()
        return self.robot.go_to(x, y, places.wrap(yaw + math.pi / 2.0), on_progress=self.on_progress).status

    def _look_four_ways(self, target, budget, after_look=None):
        """(sightings of each look, status): looks and turns until something is seen (with a target), the budget is
        spent, or a turn is canceled; a look that fails counts as nothing seen and as a failure (None)."""
        looks = []
        for k in range(TURNS):
            if len(looks) >= budget:
                break
            try:
                seen = self.eyes.look(target)
                self._failed_in_a_row = 0
            except Exception as e:  # the model or the camera failed for this picture; the next one may work
                seen, self._failed_in_a_row = None, self._failed_in_a_row + 1
                self._last_failure = str(e) or type(e).__name__
            looks.append(seen)
            if after_look:
                after_look(len(looks))
            if self._failed_in_a_row >= MAX_FAILED_IN_A_ROW:
                return looks, 'failing'
            if target and seen:
                return looks, 'found'
            if k < TURNS - 1 or not target:
                status = self._turn()
                if status == 'canceled':
                    return looks, 'canceled'
        return looks, 'done'

    def _failing(self):
        return {'status': 'error', 'reason': 'the camera pictures keep failing: %s' % self._last_failure}

    def _look_around(self, args, pose):
        self._failed_in_a_row = 0
        looks, status = self._look_four_ways(None, TURNS)
        if status == 'failing':
            return self._failing()
        if status == 'canceled':
            return {'status': 'canceled', 'reason': 'canceled by the user'}
        names = []
        for seen in looks:
            names += [s.name for s in seen or [] if s.name not in names]
        return {'status': 'ok', 'seen': names, 'remembered': len(self.eyes.memory.items)}

    def _planner(self):
        planner = self.make_planner() if self.make_planner else None
        if self.make_planner and planner is None:
            self.on_note(NO_MAP)
        return planner

    def _survey(self, args, pose):
        planner = self._planner()
        before = self.eyes.memory.snapshot()  # put back when no picture works at all
        self.eyes.memory.clear()
        if planner is not None:
            return self._survey_views(planner, before)
        looks = failed = 0
        self._failed_in_a_row = 0
        skipped = []
        for i, place in enumerate(places.PLACES, 1):
            self.on_note('巡邏中 %d/%d' % (i, len(places.PLACES)))
            here = self.robot.pose()
            went = self._navigate(here, (place.x, place.y, place.yaw))
            if went['status'] == 'canceled':
                return {'status': 'canceled', 'reason': 'canceled by the user',
                        'remembered': len(self.eyes.memory.items)}
            if went['status'] != 'reached':
                skipped.append(place.id)
                continue
            seen, status = self._look_four_ways(None, MAX_LOOKS - looks)
            looks += len(seen)
            failed += sum(s is None for s in seen)
            if status == 'failing':
                if failed == looks:
                    self.eyes.memory.restore(before)
                return self._failing()
            if status == 'canceled':
                return {'status': 'canceled', 'reason': 'canceled by the user',
                        'remembered': len(self.eyes.memory.items)}
        return {'status': 'ok', 'remembered': len(self.eyes.memory.items), 'looks': looks, 'failed_looks': failed,
                'skipped': skipped}

    def _survey_views(self, planner, before):
        count = [0]

        def on_view(place_id):
            count[0] += 1
            self.on_note('巡邏中：第 %d 張，%s' % (count[0], places.around(place_id)))
        r = self.explore(None, planner, photos=Budget(MAX_LOOKS), on_view=on_view)
        if r['failed_looks'] == r['looks']:
            self.eyes.memory.restore(before)
        if r['status'] == 'canceled':
            return {'status': 'canceled', 'reason': r['reason'], 'remembered': len(self.eyes.memory.items)}
        if r['status'] == 'error':
            return {'status': 'error', 'reason': r['reason']}
        if not r['looks']:
            return {'status': 'error', 'reason': NOWHERE}
        return {'status': 'ok', 'remembered': len(self.eyes.memory.items), 'looks': r['looks'],
                'failed_looks': r['failed_looks'], 'unreachable_spots': r['unreachable']}

    def _find_object(self, args, pose):
        name = args.get('name')
        if not isinstance(name, str) or not name.strip():
            raise BadArguments('name must be the thing to look for')
        planner = self._planner()
        if planner is not None:
            r = self.explore(name.strip(), planner, photos=Budget(MAX_LOOKS))
            if r['status'] == 'not_found' and not r['looks']:
                return {'status': 'error', 'reason': NOWHERE}
            reason = 'reached the limit of %d pictures; parts of the apartment were not looked at' % MAX_LOOKS \
                if r['out_of_photos'] else 'looked at everything that can be seen from the floor it can walk to'
        else:
            r = self.search(name.strip(), [p.id for p in places.PLACES], max_looks=MAX_LOOKS)
            reason = 'looked from every observation point'
        if r['status'] == 'not_found':
            return {'status': 'not_found', 'reason': reason, 'looks': r['looks']}
        if r['status'] in ('canceled', 'error') and 'object' not in r:  # stopped while searching, not on the way
            return {k: v for k, v in r.items() if k in ('status', 'reason')}
        return {k: v for k, v in r.items() if k not in ('checked', 'unreachable', 'looks', 'name', 'object_x',
                                                        'object_y', 'failed_looks', 'out_of_photos')}

    def _walk_to_seen(self, seen):
        """Walk next to the nearest of the things in a picture; the walk's result and which thing it is."""
        here = self.robot.pose()
        nearest = min(seen, key=lambda s: math.hypot(s.x - here[0], s.y - here[1]))
        item = next(i for i in self.eyes.memory.items if i.name == nearest.name
                    and math.hypot(i.x - nearest.x, i.y - nearest.y) <= MERGE_DISTANCE)
        return {**self._go_near(here, item), 'name': item.name, 'object_x': item.x, 'object_y': item.y}

    def _go_to_view(self, view):
        here = self.robot.pose()
        if math.hypot(view.x - here[0], view.y - here[1]) < SAME_SPOT:  # only another heading: turn where it stands
            return {'status': self.robot.go_to(here[0], here[1], view.yaw, on_progress=self.on_progress).status}
        return self._navigate(here, tuple(view))

    def explore(self, target, planner, photos, key='dog1', partner=lambda: None, should_stop=lambda: False,
                on_view=None, on_look=None, on_found=None):
        """Look for target (None: just remember everything) from the views the planner chooses, one picture at each,
        then walk next to it (spec 2026-12-22). photos: the Budget of pictures, shared by the two dogs. partner():
        where the other dog stands, or None. should_stop() is asked before each view. on_view(place_id) comes before
        the walk to a view near that named place, on_view(None) when the dog starts to wait for its partner;
        on_look(place_id, n) after the n-th picture; on_found() as soon as the target is in a picture.
        Returns the fields of search() with 'checked' = the named places near its pictures, 'unreachable' = the number
        of spots it could not get to, 'failed_looks' and 'out_of_photos' (there was more to see). Two dogs: call
        planner.finish(key) when this dog is out of the way for good."""
        self._failed_in_a_row = 0
        checked, looks, failed, lost, lost_in_a_row = [], 0, 0, 0, 0
        waiting = out_of_photos = False

        def tally(**extra):
            return {**extra, 'checked': checked, 'unreachable': lost, 'looks': looks, 'failed_looks': failed,
                    'out_of_photos': out_of_photos}
        try:
            while True:
                if should_stop():
                    return tally(status='stopped')
                view = planner.next_view(key, self.robot.pose(), partner())
                if view is None:
                    return tally(status='not_found')
                if view is WAIT:
                    if on_view and not waiting:
                        on_view(None)
                    waiting = True
                    time.sleep(WAIT_POLL)
                    continue
                waiting = False
                if not photos.spend():
                    out_of_photos = True
                    return tally(status='not_found')
                near = places.place_near(view.x, view.y).id
                if on_view:
                    on_view(near)
                went = self._go_to_view(view)
                if went['status'] != 'reached':
                    photos.refund()
                if went['status'] == 'canceled':
                    return tally(status='canceled', reason='canceled by the user')
                if went['status'] == 'blocked':  # refused before a step was made: only this spot is no good
                    planner.unreachable(key, view, radius=SAME_SPOT)
                    lost += 1
                    continue
                if went['status'] != 'reached':
                    planner.unreachable(key, view)
                    lost, lost_in_a_row = lost + 1, lost_in_a_row + 1
                    if lost_in_a_row >= MAX_LOST_IN_A_ROW:
                        return tally(status='error', reason='could not get to %d spots in a row: %s' % (
                            lost_in_a_row, went.get('reason') or went['status']))
                    continue
                lost_in_a_row = 0
                pose = self.robot.pose()
                try:
                    seen = self.eyes.look(target)
                    self._failed_in_a_row = 0
                except Exception as e:  # the model or the camera failed for this picture; the next one may work
                    seen, self._failed_in_a_row = None, self._failed_in_a_row + 1
                    self._last_failure = str(e) or type(e).__name__
                looks += 1
                if on_look:
                    on_look(near, looks)
                if seen is None:
                    failed += 1
                    planner.failed(key)
                    if self._failed_in_a_row >= MAX_FAILED_IN_A_ROW:
                        return tally(**self._failing())
                    continue
                planner.photographed(key, pose)
                if near not in checked:
                    checked.append(near)
                if target and seen:
                    if on_found:
                        on_found()
                    return tally(**self._walk_to_seen(seen), found_at=near)
        finally:
            planner.release(key)

    def search(self, target, point_ids, should_stop=lambda: False, on_point=None, looks_per_point=TURNS,
               max_looks=None, on_look=None):
        """Look for target from the given observation points, nearest first, then walk next to it (spec 2026-12-05,
        3.4). should_stop() is asked before each next point (the partner found it); on_point(point_id, outcome)
        follows each point with 'not_here', 'unreachable' or 'found'. Returns a dict with 'status' (the walk's
        status when found, 'not_found', 'stopped', 'canceled' or 'error'), 'checked', 'unreachable', 'looks'."""
        self._failed_in_a_row = 0
        start = self.robot.pose()
        order = sorted((places.find_place(p) for p in point_ids),
                       key=lambda p: math.hypot(p.x - start[0], p.y - start[1]))
        checked, unreachable, looks = [], [], 0
        def tally(**extra):
            return {**extra, 'checked': checked, 'unreachable': unreachable, 'looks': looks}
        for place in order:
            if max_looks is not None and looks >= max_looks:
                break
            if should_stop():
                return tally(status='stopped')
            went = self._navigate(self.robot.pose(), (place.x, place.y, place.yaw))
            if went['status'] == 'canceled':
                return tally(status='canceled', reason='canceled by the user')
            if went['status'] != 'reached':
                unreachable.append(place.id)
                if on_point:
                    on_point(place.id, 'unreachable')
                continue
            budget = looks_per_point if max_looks is None else min(looks_per_point, max_looks - looks)
            seen, status = self._look_four_ways(target, budget,
                                                (lambda n, p=place.id: on_look(p, n)) if on_look else None)
            looks += len(seen)
            if status == 'failing':
                return tally(**self._failing())
            if status == 'canceled':
                return tally(status='canceled', reason='canceled by the user')
            checked.append(place.id)
            if status == 'found':
                if on_point:
                    on_point(place.id, 'found')
                return tally(**self._walk_to_seen(seen[-1]), found_at=place.id)
            if on_point:
                on_point(place.id, 'not_here')
        return tally(status='not_found')

    def step_aside(self, keep_away=()):
        """Leave the spot where this dog stands when it cuts the way for the other dog (a dog that is done searching
        waits in the kitchen aisle and the other one cannot pass): walk to the nearest spot that cuts no way and keeps
        away from the points in keep_away. Returns a dict with 'status' ('ok' when it stays, else the walk's status or
        'blocked' when there is no such spot) and 'moved'."""
        here = self.robot.pose()
        if not places.blocks_a_way(self.truth, here[0], here[1]):
            return {'status': 'ok', 'moved': False}
        spot = places.waiting_spot(self.truth, here, keep_away)
        if spot is None:
            return {'status': 'blocked', 'moved': False, 'reason': 'no spot to wait where it is out of the way',
                    **pose_fields(here)}
        went = self._navigate(here, (spot[0], spot[1], math.atan2(spot[1] - here[1], spot[0] - here[0])))
        return {**went, 'moved': went['status'] == 'reached'}

    def _forget_objects(self, args, pose):
        self.eyes.memory.clear()
        return {'status': 'ok'}
