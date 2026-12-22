"""Where a dog looks next: the best place and heading on its own map, no preset points (spec 2026-12-22).

numpy and scipy only: no ROS, no Qt. The next view is the one that shows the most surface (walls, furniture) better than
any picture so far, for the time it costs to walk there, turn and take the picture: first the rooms nobody has looked
at, then a closer look at what was only seen from far away. Two dogs share one planner: what one is about to look at is
not new for the other.
"""
import math
import threading
from collections import namedtuple

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse.csgraph import dijkstra

View = namedtuple('View', 'x y yaw')  # map frame, rad
WAIT = 'wait'   # next_view: what is left is behind the partner, or the partner is about to look at it

HALF_VIEW = 1.204 / 2.0    # rad; half the camera's horizontal field of view (robot_spec.CAMERA_HFOV)
VIEW_RANGE = 4.0           # m; a surface farther off is not seen well enough to name what it belongs to
CLEAR_RANGE = 2.0          # m; up to here a look counts in full, then less and less, down to nothing at VIEW_RANGE
CAMERA_FORWARD = 0.178     # m from the dog's centre to the camera (robot_spec.CAMERA_XYZ)
STAND_CLEARANCE = 0.35     # m from a spot to anything not known to be free; Nav2's inflation radius
WALK_CLEARANCE = 0.25      # m, for the length of a walk (the doorways are 0.8 m wide)
SPOT_STEP = 0.3            # m between the spots tried
YAWS = 24                  # headings tried per spot
RAYS = 720                 # rays all around a spot: 0.5 deg, 3.5 cm apart at VIEW_RANGE (the map has 5 cm cells)
MIN_NEW = 0.4              # m of surface, times how much better it would be seen, that is worth a picture
UNREACHABLE_RADIUS = 0.35  # m around a spot Nav2 could not reach that is left out: a failed walk may take 120 s
PARTNER_RADIUS = 0.6       # m; the partner as the dog plans around it: its 0.30 m disc plus the 0.30 m body
MIN_APART = 0.8            # m between the spots of the two dogs
PICTURE_TIME, WALK_SPEED, TURN_SPEED = 10.0, 0.3, 0.5  # s, m/s, rad/s: only their ratios matter for the choice


class ViewPlanner:
    """grid: int8 [rows, cols], 100 occupied, 0 free, anything else unknown, row 0 = smallest y (map_check.load_map,
    MapFeed.latest_map). dogs: the keys of the dogs that search with it. Every method may be called from any thread."""

    def __init__(self, grid, resolution, origin, dogs=('dog1',)):
        self.grid, self.res, self.origin = np.asarray(grid), float(resolution), (float(origin[0]), float(origin[1]))
        self._lock = threading.RLock()
        self._active, self._waiting = set(dogs), set()
        self._claims = {}  # {dog: (spot, yaw index, (cells, clearness) of its picture, the way there: [n, 2] in m)}
        free = np.pad(self.grid == 0, 1)  # off the map is unknown too
        gap = ndimage.distance_transform_edt(free)[1:-1, 1:-1] * self.res
        self._walk = gap >= WALK_CLEARANCE
        step = max(int(round(SPOT_STEP / self.res)), 1)
        rows, cols = np.nonzero(gap >= STAND_CLEARANCE - 1e-9)
        on_lattice = (rows % step == 0) & (cols % step == 0)
        self._rows, self._cols = rows[on_lattice], cols[on_lattice]
        self._x = self.origin[0] + (self._cols + 0.5) * self.res
        self._y = self.origin[1] + (self._rows + 0.5) * self.res
        self._at = self._rows * self.grid.shape[1] + self._cols  # the cell of each spot
        n = len(self._x)
        angles = 2.0 * math.pi * np.arange(RAYS) / RAYS
        self._hits = np.empty((n, RAYS), np.int64)
        self._clear = np.empty((n, RAYS), np.float32)  # how clearly each ray's cell is seen from the spot, 0-1
        for i in range(n):
            self._hits[i], self._clear[i] = self._cast(self._x[i], self._y[i], angles)
            again = np.ones(RAYS, bool)
            again[np.unique(self._hits[i], return_index=True)[1]] = False
            self._clear[i, again | (self._hits[i] < 0)] = 0.0  # a near cell, hit by many rays, counts once
        self._seen = np.zeros(self.grid.size, np.float32)  # how clearly each cell is in the best picture of it, 0-1
        self._dead = {key: np.zeros(n, bool) for key in dogs}  # where that dog could not get to
        self._used = np.zeros((n, YAWS), bool)  # a view is never taken twice
        self._yaws = 2.0 * math.pi * np.arange(YAWS) / YAWS
        self._half = int(HALF_VIEW / (2.0 * math.pi) * RAYS)
        self._goal = None  # the surface that can be seen from where the dogs can walk, for coverage()
        self._edges = self._neighbours()

    # --- geometry ---

    def _cast(self, x, y, angles):
        """(cell, clearness) for each ray from (x, y): the index of the occupied cell it hits first within VIEW_RANGE,
        or -1 (none, or unknown floor), and how clearly a camera there sees it (0-1)."""
        reach = np.arange(0.0, VIEW_RANGE, self.res / 2.0)
        cols = np.floor((x + np.outer(np.cos(angles), reach) - self.origin[0]) / self.res).astype(int)
        rows = np.floor((y + np.outer(np.sin(angles), reach) - self.origin[1]) / self.res).astype(int)
        height, width = self.grid.shape
        inside = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
        cells = np.clip(rows, 0, height - 1) * width + np.clip(cols, 0, width - 1)
        values = np.where(inside, self.grid.ravel()[cells], -1)
        stop = values != 0
        at = np.where(stop.any(axis=1), stop.argmax(axis=1), values.shape[1] - 1)
        ray = np.arange(len(angles))
        clear = np.clip((VIEW_RANGE - reach[at]) / (VIEW_RANGE - CLEAR_RANGE), 0.0, 1.0)
        return np.where(values[ray, at] == 100, cells[ray, at], -1), clear

    def _neighbours(self):
        """(from, to, length) of the steps between neighbouring cells a dog can walk on."""
        height, width = self._walk.shape
        rows, cols = np.nonzero(self._walk)
        parts = []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            r, c = rows + dr, cols + dc
            ok = (r < height) & (c >= 0) & (c < width)
            ok[ok] = self._walk[r[ok], c[ok]]
            parts.append((rows[ok] * width + cols[ok], r[ok] * width + c[ok],
                          np.full(ok.sum(), math.hypot(dr, dc) * self.res)))
        return tuple(np.concatenate(p) for p in zip(*parts))

    def _ways(self, pose, partner):
        """(metres to walk from pose to every cell (inf: no way), the cell before it on that way (< 0: none)), around
        the partner."""
        walk = self._walk
        if partner is not None:
            rows, cols = np.ogrid[0:walk.shape[0], 0:walk.shape[1]]
            away = np.hypot(self.origin[0] + (cols + 0.5) * self.res - partner[0],
                            self.origin[1] + (rows + 0.5) * self.res - partner[1])
            apart = math.hypot(pose[0] - partner[0], pose[1] - partner[1])
            walk = walk & (away >= min(PARTNER_RADIUS, apart - 2.0 * self.res))
        rows, cols = np.nonzero(walk)
        if not len(rows):
            return np.full(walk.size, np.inf), np.full(walk.size, -1)
        nearest = np.argmin(np.hypot(self.origin[0] + (cols + 0.5) * self.res - pose[0],
                                     self.origin[1] + (rows + 0.5) * self.res - pose[1]))
        start = rows[nearest] * walk.shape[1] + cols[nearest]
        a, b, length = self._edges
        flat = walk.ravel()
        ok = flat[a] & flat[b]
        graph = sparse.csr_matrix((length[ok], (a[ok], b[ok])), shape=(walk.size, walk.size))
        return dijkstra(graph, directed=False, indices=start, return_predecessors=True)

    def _centres(self, cells):
        width = self.grid.shape[1]
        return np.stack([self.origin[0] + (cells % width + 0.5) * self.res,
                         self.origin[1] + (cells // width + 0.5) * self.res], axis=-1)

    def _passing(self, before, x, y):
        """How near (m) the way to each spot comes to the point (x, y)."""
        near = np.hypot(*(self._centres(np.arange(before.size)) - (x, y)).T)
        before = np.where(before < 0, np.arange(before.size), before)
        while True:  # each round looks twice as far back along the ways
            further = before[before]
            near = np.minimum(near, near[before])
            if np.array_equal(further, before):
                return near[self._at]
            before = further

    def _way(self, before, spot):
        cells = [self._at[spot]]
        while before[cells[-1]] >= 0:
            cells.append(before[cells[-1]])
        return self._centres(np.array(cells[::-1]))

    def _spot_view(self, spot, yaw):
        """(cells, clearness) of what is seen from a spot (its own rays) with the camera turned to yaw."""
        rays = (int(round(yaw / (2.0 * math.pi) * RAYS)) + np.arange(-self._half, self._half + 1)) % RAYS
        rays = rays[self._clear[spot][rays] > 0.0]
        return self._hits[spot][rays], self._clear[spot][rays]

    def _best(self, key, pose, partner, others):
        """(spot, yaw index, the way there) of the best view for the dog at pose, or None; others: the claims of the
        other dogs. Nav2 knows where the partner stands, not where it is going: a way that passes the partner's goal, or
        a spot on the partner's way, is left out here."""
        if not len(self._x):
            return None
        distance, before = self._ways(pose, partner)
        distance = distance[self._at]
        if self._goal is None:
            self._goal = self._reachable_surface(distance)
        open_ = np.isfinite(distance) & ~self._dead[key]
        known = self._seen
        if others:
            known = known.copy()
            for spot, _, (cells, clear), way in others:
                np.maximum.at(known, cells, clear)
                x, y = self._x[spot], self._y[spot]
                open_ &= np.hypot(self._x - x, self._y - y) >= MIN_APART
                open_ &= self._passing(before, x, y) >= self._room(pose, np.array([[x, y]]))
                if partner is not None:  # what it has walked already is free again
                    way = way[np.argmin(np.hypot(*(way - partner[:2]).T)):]
                off = np.hypot(self._x[:, None] - way[None, :, 0], self._y[:, None] - way[None, :, 1]).min(axis=1)
                open_ &= off >= self._room(pose, way)
        if partner is not None:
            open_ &= np.hypot(self._x - partner[0], self._y - partner[1]) >= MIN_APART
        new = np.maximum(self._clear - known[self._hits], 0.0)  # a hit of -1 reads the last cell, but is not clear
        new = np.hstack([new[:, RAYS - self._half:], new, new[:, :self._half]])
        total = np.hstack([np.zeros((len(new), 1)), np.cumsum(new, axis=1, dtype=float)])
        low = np.arange(YAWS) * RAYS // YAWS
        gain = total[:, low + 2 * self._half + 1] - total[:, low]
        gain[~open_] = 0.0
        gain[self._used] = 0.0
        gain[gain * self.res < MIN_NEW] = 0.0
        if not gain.any():
            return None
        ahead = np.where(distance < 0.1, pose[2], np.arctan2(self._y - pose[1], self._x - pose[0]))
        turn = np.abs(_wrap(ahead - pose[2]))[:, None] + np.abs(_wrap(self._yaws[None] - ahead[:, None]))
        seconds = PICTURE_TIME + np.where(open_, distance, 0.0)[:, None] / WALK_SPEED + turn / TURN_SPEED
        spot, yaw = np.unravel_index(np.argmax(gain / seconds), gain.shape)
        return int(spot), int(yaw), self._way(before, spot)

    def _room(self, pose, points):
        """The distance (m) to keep from the points: less when the dog at pose is that near already."""
        return min(MIN_APART, float(np.hypot(points[:, 0] - pose[0], points[:, 1] - pose[1]).min()) - 2.0 * self.res)

    def _reachable_surface(self, distance):
        cells = self._hits[np.isfinite(distance)].ravel()
        surface = np.zeros(self.grid.size, bool)
        surface[cells[cells >= 0]] = True
        return surface

    # --- what the dogs call ---

    def next_view(self, key, pose, partner=None):
        """The View the dog `key` at pose = (x, y, yaw) should take next; it is the dog's until photographed(),
        unreachable() or release(). partner: where the other dog stands, or None. WAIT: ask again in a while.
        None: nothing is left that is worth a picture."""
        with self._lock:
            self._claims.pop(key, None)
            self._waiting.discard(key)
            partners = self._active - {key}
            best = self._best(key, pose, partner, [c for k, c in self._claims.items() if k != key])
            if best is None:
                # what would be left without the partner in the way? If both dogs wait, nothing would ever change
                if not partners or partners <= self._waiting or self._best(key, pose, None, []) is None:
                    return None
                self._waiting.add(key)
                return WAIT
            spot, yaw, way = best
            self._claims[key] = (spot, yaw, self._spot_view(spot, self._yaws[yaw]), way)
            return View(float(self._x[spot]), float(self._y[spot]), float(_wrap(self._yaws[yaw])))

    def photographed(self, key, pose):
        """A picture was taken from pose, where the dog really stood: Nav2 may stop 0.1 m and 14 deg off."""
        with self._lock:
            x, y, yaw = pose
            camera = x + CAMERA_FORWARD * math.cos(yaw), y + CAMERA_FORWARD * math.sin(yaw)
            hits, clear = self._cast(*camera, yaw + np.linspace(-HALF_VIEW, HALF_VIEW, 2 * self._half + 1))
            np.maximum.at(self._seen, hits[hits >= 0], clear[hits >= 0])
            claim = self._claims.pop(key, None)
            if claim is not None:
                self._used[claim[0], claim[1]] = True  # what it still misses must be looked at from somewhere else

    def unreachable(self, key, view, radius=UNREACHABLE_RADIUS):
        """The dog could not walk to the view: it does not try there or within radius (m) of it again. The other dog
        may: often it was just in the way itself."""
        with self._lock:
            self._claims.pop(key, None)
            self._dead[key] |= np.hypot(self._x - view.x, self._y - view.y) < radius

    def failed(self, key):
        """The picture of the dog's view failed: what it should have shown is still to be seen, from another spot."""
        with self._lock:
            claim = self._claims.pop(key, None)
            if claim is not None:
                self._used[claim[0]] = True

    def release(self, key):
        """The dog gives its view back without a picture."""
        with self._lock:
            self._claims.pop(key, None)

    def finish(self, key):
        """The dog takes no more views: the other one need not wait for it."""
        with self._lock:
            self._claims.pop(key, None)
            self._waiting.discard(key)
            self._active.discard(key)

    def claimed(self, key):
        """(x, y) of the view the dog is on its way to, or None."""
        with self._lock:
            claim = self._claims.get(key)
            return None if claim is None else (float(self._x[claim[0]]), float(self._y[claim[0]]))

    def coverage(self):
        """Share (0-1) of the surface that can be seen from the floor the dogs can walk to that is in a picture."""
        with self._lock:
            if self._goal is None or not self._goal.any():
                return 0.0
            return float(((self._seen > 0.0) & self._goal).sum() / self._goal.sum())


def planner_maker(latest_map, dogs=('dog1',)):
    """A function that makes a new ViewPlanner (nothing seen yet) from latest_map() = (grid, resolution, origin, ...),
    or returns None while there is no map."""
    def make():
        latest = latest_map()
        return None if latest is None else ViewPlanner(*latest[:3], dogs=dogs)
    return make


def _wrap(angle):
    return (np.asarray(angle) + math.pi) % (2.0 * math.pi) - math.pi
