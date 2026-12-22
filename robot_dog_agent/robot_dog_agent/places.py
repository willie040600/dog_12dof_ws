"""Named places in the apartment, relative-move geometry and the target check (spec 2026-11-10, 4). Plain Python.

Coordinates are the map frame = world frame = apartment coordinates - (3.5, 1.8): the dog spawns at the origin
facing +x, with +y to its left.
"""
import math
from collections import namedtuple

import numpy as np
from scipy import ndimage

from robot_dog_navigation.map_check import reachable_free, to_cell
from robot_dog_navigation.nav_goals import clearance, load_truth, reachable

Place = namedtuple('Place', 'id name x y yaw')  # yaw in rad

PLACES = (
    Place('start', '起點（客廳中央，沙發和電視櫃之間）', 0.0, 0.0, 0.0),
    Place('living_room', '客廳西側', -2.5, -0.3, math.pi),
    Place('master_bedroom', '主臥室', -1.5, 3.0, math.pi / 2),
    Place('second_bedroom', '次臥室', 3.0, 2.2, 0.0),
    Place('dining_table', '餐桌旁（餐桌東側，面向餐桌）', 3.6, 0.3, math.pi),
    Place('kitchen', '廚房（流理台前，面向流理台）', 2.5, -0.6, -math.pi / 2),
    Place('entrance', '玄關（面向大門）', -2.0, -0.9, -math.pi / 2),
    Place('bathroom_door', '浴室門口（門外，面向浴室）', 3.6, -0.5, 0.0),
)
MIN_CLEARANCE = 0.30         # m; half the body's diagonal is 0.27 m
BLOCK_RADIUS = 0.6           # m; a parked dog as the other dog plans around it: its 0.30 m disc plus the 0.30 m body
KEEP_AWAY = 1.0              # m; a parked dog stays this far from the points the other dog still has to visit
WAIT_CLEARANCE = 0.45        # m; a parked dog stands this far from the furniture
WAIT_STEP = 0.25             # m; spacing of the spots tried when a dog looks for a place to park
APARTMENT_OFFSET = (3.5, 1.8)  # apartment coordinates = world + this (robot_dog_sim.apartment.SPAWN_XY)


def load_body_truth():
    """The truth floor plan of everything that blocks the dog's body: (grid, resolution, origin)."""
    return load_truth('apartment_body')


def find_place(place_id):
    for place in PLACES:
        if place.id == place_id:
            return place
    return None


def wrap(angle):
    """Angle in (-pi, pi]."""
    return math.pi - (math.pi - angle) % (2.0 * math.pi)


def relative_target(pose, forward=0.0, left=0.0, turn_left_deg=0.0):
    """(x, y, yaw) reached from pose = (x, y, yaw) by moving forward/left in the body frame and turning left."""
    x, y, yaw = pose
    return (x + forward * math.cos(yaw) - left * math.sin(yaw),
            y + forward * math.sin(yaw) + left * math.cos(yaw),
            wrap(yaw + math.radians(turn_left_deg)))


def check_target(truth, x, y):
    """None when the dog can stand at (x, y), else the reason why not."""
    grid, res, origin = truth
    r, c = to_cell(res, origin, x, y)
    if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
        return 'outside the map'
    if grid[r, c] == 100:
        return 'on an obstacle'
    if not reachable(truth, x, y):
        return 'not connected to the free space the robot is in (inside furniture or a closed-off area)'
    gap = clearance(truth, x, y)
    if gap < MIN_CLEARANCE - 1e-9:
        return 'the target point is only %.2f m from an obstacle; the robot needs %.2f m of room' % (gap, MIN_CLEARANCE)
    return None


def area_of(x, y):
    """The part of the apartment (x, y) is in."""
    ax, ay = x + APARTMENT_OFFSET[0], y + APARTMENT_OFFSET[1]
    if ax >= 7.8 and ay <= 2.1:
        return 'bathroom'
    if ay < 3.0:
        return 'living, dining and kitchen area'
    return 'master bedroom' if ax < 5.0 else 'second bedroom'


def nearest_place(x, y):
    """(place, distance in m) of the named place closest to (x, y)."""
    place = min(PLACES, key=lambda p: math.hypot(p.x - x, p.y - y))
    return place, math.hypot(place.x - x, place.y - y)


def short_name(place_id):
    """The place's name without what is in brackets."""
    return find_place(place_id).name.split('（')[0]


def around(place_id):
    """Somewhere near the place, in words."""
    return short_name(place_id).rstrip('旁') + '附近'


def place_near(x, y):
    """The named place closest to (x, y) in the same part of the apartment: one behind a wall would mislead."""
    same = [p for p in PLACES if area_of(p.x, p.y) == area_of(x, y)]
    return min(same or PLACES, key=lambda p: math.hypot(p.x - x, p.y - y))


STAND_RADII = (0.5, 0.6, 0.7, 0.8, 0.9, 1.0)  # m from the thing
STAND_ANGLES = 24                             # candidates per radius
SIGHT_STEP = 0.05                             # m between the checked points of a line of sight
SIGHT_SHORT = 0.15                            # m before the thing where the line of sight may end (its surface)


def clear_line(truth, start, end):
    """True when nothing blocks the way from start to within SIGHT_SHORT of end (no wall between them)."""
    grid, res, origin = truth
    length = math.hypot(end[0] - start[0], end[1] - start[1])
    steps = max(int((length - SIGHT_SHORT) / SIGHT_STEP), 0)
    for k in range(steps + 1):
        t = k * SIGHT_STEP / length if length else 0.0
        r, c = to_cell(res, origin, start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1]))
        if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]) or grid[r, c] == 100:
            return False
    return True


def stand_near(truth, target, robot_xy):
    """(x, y, yaw) to stop at near the point target, facing it: the reachable candidate with nothing between it and
    the target that is nearest the robot, or None."""
    best = None
    for radius in STAND_RADII:
        for k in range(STAND_ANGLES):
            a = 2.0 * math.pi * k / STAND_ANGLES
            x, y = target[0] + radius * math.cos(a), target[1] + radius * math.sin(a)
            if check_target(truth, x, y) is not None or not clear_line(truth, (x, y), target):
                continue
            d = math.hypot(x - robot_xy[0], y - robot_xy[1])
            if best is None or d < best[0]:
                best = (d, x, y)
    if best is None:
        return None
    _, x, y = best
    return x, y, math.atan2(target[1] - y, target[0] - x)


def blocks_a_way(truth, x, y, radius=BLOCK_RADIUS):
    """True when a dog parked at (x, y), taken as a disc of this radius, cuts the apartment so that the named places
    outside the disc no longer all connect (the kitchen aisle is the one way between the two halves)."""
    grid, res, origin = truth
    free = (grid == 0) & (ndimage.distance_transform_edt(grid != 100) * res >= MIN_CLEARANCE - 1e-9)
    rows, cols = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]
    inside = (origin[0] + (cols + 0.5) * res - x) ** 2 + (origin[1] + (rows + 0.5) * res - y) ** 2 < radius ** 2
    labels, _ = ndimage.label(free & ~inside)
    groups = set()
    for p in PLACES:
        if math.hypot(p.x - x, p.y - y) < radius:
            continue
        r, c = to_cell(res, origin, p.x, p.y)
        groups.add(int(labels[r, c]))
    return len(groups) > 1 or 0 in groups


def waiting_spot(truth, near, keep_away=()):
    """(x, y) of the spot nearest to the point `near` where a dog can park without cutting the apartment in two, with
    room around it and KEEP_AWAY from every point of keep_away; None when there is no such spot."""
    grid, res, origin = truth
    room = reachable_free(truth) & (ndimage.distance_transform_edt(grid != 100) * res >= WAIT_CLEARANCE)
    spots = []
    for x in np.arange(origin[0], origin[0] + grid.shape[1] * res, WAIT_STEP):
        for y in np.arange(origin[1], origin[1] + grid.shape[0] * res, WAIT_STEP):
            r, c = to_cell(res, origin, x, y)
            if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] and room[r, c]:
                spots.append((math.hypot(x - near[0], y - near[1]), float(x), float(y)))
    for _, x, y in sorted(spots):
        if all(math.hypot(x - ax, y - ay) >= KEEP_AWAY - 1e-9 for ax, ay in keep_away) and not blocks_a_way(truth, x, y):
            return x, y
    return None
