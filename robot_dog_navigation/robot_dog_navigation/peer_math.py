"""The other dog as a virtual LiDAR scan, and how old its pose is (spec 2026-12-02, 4). Plain Python.

The dogs' LiDARs scan above each other's bodies, so each dog gets a 360-degree LaserScan computed from where the
other one is: beams that hit a circle around the other dog have its distance, every other beam is inf. With
inf_is_valid the costmap's raytracing clears along the inf beams, so the old position goes as the other dog moves.
"""
import math

BEAMS = 360        # one per degree, angle_min = -pi, angle_increment = 2 pi / BEAMS
RANGE_MAX = 3.0    # m; the farthest hit, and the peer layer's obstacle (marking) range
SCAN_RANGE_MAX = 3.5  # m; the scan's range_max and the layer's raytrace (clearing) range. Nav2 turns an inf beam into
                      # range_max - eps: above the marking range it only clears (at 3.0 it marked a 3 m ring)
RADIUS = 0.30      # m; the dog's footprint (0.44 x 0.32 m) needs a 0.272 m circle
STALE_AFTER = 1.0  # s without an update before the last pose is called stale
MIN_HIT = 0.30     # m; no hit nearer than this: just outside the dog's own footprint (0.272 m to its corners). A point
                   # inside it makes collision_monitor stop the dog whichever way it moves, so two dogs that came
                   # this close would hold each other for good; outside it, moving away is allowed, moving closer not


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def virtual_scan(observer, peer, radius=RADIUS, beams=BEAMS, range_max=RANGE_MAX):
    """Ranges of a scan from observer = (x, y, yaw) of a circle of radius around peer = (x, y) or None."""
    ranges = [math.inf] * beams
    if peer is None:
        return ranges
    ox, oy, yaw = observer
    dx, dy = peer[0] - ox, peer[1] - oy
    dist = math.hypot(dx, dy)
    if dist > range_max + radius:
        return ranges
    if dist <= radius:  # touching or overlapping: mark the half facing the other dog
        bearing = math.atan2(dy, dx) if dist > 1e-9 else yaw
        for i in range(beams):
            if abs(_wrap(yaw - math.pi + i * 2.0 * math.pi / beams - bearing)) <= math.pi / 2:
                ranges[i] = MIN_HIT
        return ranges
    for i in range(beams):
        a = yaw - math.pi + i * 2.0 * math.pi / beams
        ux, uy = math.cos(a), math.sin(a)
        along = dx * ux + dy * uy
        across2 = dist * dist - along * along
        if along <= 0.0 or across2 > radius * radius:
            continue
        r = along - math.sqrt(radius * radius - across2)
        if r <= range_max:
            ranges[i] = max(r, MIN_HIT)
    return ranges


class PeerTracker:
    """The other dog's last known (x, y) and whether it is current. Last pose kept when stale (user's choice)."""

    def __init__(self, stale_after=STALE_AFTER):
        self.stale_after = stale_after
        self._pose, self._t, self._reported = None, None, 'never'

    def update(self, pose_xy, t):
        self._pose, self._t = tuple(pose_xy), t

    def current(self, t):
        """(pose or None, 'never' | 'fresh' | 'stale')."""
        if self._pose is None:
            return None, 'never'
        return self._pose, 'fresh' if t - self._t <= self.stale_after else 'stale'

    def change(self, t):
        """A line for the log when the pose turned stale or current again, once each time; else None."""
        state = self.current(t)[1]
        if state == self._reported:
            return None
        before, self._reported = self._reported, state
        if state == 'stale':
            return '對方的位置超過 1 秒沒更新，改用最後看到的位置'
        if state == 'fresh' and before == 'stale':
            return '對方的位置恢復更新'
        return None
