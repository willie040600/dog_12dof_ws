"""Which dog is which (spec 2026-12-02, 3 and 5): prim, topic prefix, OmniGraph root, spawn point. Plain Python.

The first dog keeps today's names so every existing tool still drives it; the second lives under /dog2. Its
odom starts at its spawn point, facing its spawn heading, as a real robot's odometry starts where it was switched on.
"""
import math
from collections import namedtuple

Dog = namedtuple('Dog', 'index prim topic_prefix graph_root spawn_xy spawn_yaw')

DOG2_SPAWN = (-1.5, 2.0, -math.pi / 2)  # world x, y (m), yaw (rad): the master bedroom, 0.81 m from any obstacle

_DOGS = (Dog(1, '/World/robot_dog', '', '/ROS', (0.0, 0.0), 0.0),
         Dog(2, '/World/robot_dog_2', '/dog2', '/ROS/dog2', DOG2_SPAWN[:2], DOG2_SPAWN[2]))


def dogs(n):
    """The first n dogs; n is 1 or 2."""
    if n not in (1, 2):
        raise ValueError('only 1 or 2 dogs, not %r' % (n,))
    return list(_DOGS[:n])


def topic(dog, name):
    """The dog's name for an absolute topic such as '/scan'."""
    return dog.topic_prefix + name


def yaw_quat_wxyz(yaw):
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def _quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def to_spawn_frame(pos_xyz, quat_wxyz, spawn_xy, spawn_yaw):
    """World pose -> the frame with its origin at spawn_xy and +x along spawn_yaw (z unchanged)."""
    dx, dy = pos_xyz[0] - spawn_xy[0], pos_xyz[1] - spawn_xy[1]
    c, s = math.cos(spawn_yaw), math.sin(spawn_yaw)
    pos = (c * dx + s * dy, -s * dx + c * dy, pos_xyz[2])
    return pos, _quat_mul(yaw_quat_wxyz(-spawn_yaw), tuple(quat_wxyz))
