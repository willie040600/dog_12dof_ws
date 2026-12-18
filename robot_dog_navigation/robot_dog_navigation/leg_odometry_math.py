"""Leg odometry: the body's velocity from the feet that stand on the ground, the heading from the IMU (spec 2026-12-17).

A foot on the ground does not move, so the body moves the opposite way the foot moves relative to the body:
v_body = -(v_foot + w x p_foot) (body frame; p_foot, v_foot from the forward kinematics, w the gyro). Which feet
stand is read from the joint torque: the calf (the last joint of a leg) of a foot on the ground carries load, one in
the air does not. (The height and vertical speed of the foot cannot tell them apart: this dog's swing foot clears
the ground by 0.4 cm; see the README's milestone result.) The velocity is low-passed, turned into the odom frame
with the IMU's orientation and integrated (with no foot standing the last velocity is held for `hold_time`, then forgotten); a speed below `min_speed` counts as standing still (a zero-velocity update).
Plain Python plus numpy, no ROS.
"""
import math
from dataclasses import dataclass

import numpy as np

from robot_dog_navigation.footprint_math import quat_to_rpy
from robot_dog_navigation.leg_kinematics_math import rotation_rpy
from robot_dog_navigation.odom_drift_math import Sample, wrap


@dataclass(frozen=True)
class LegConfig:
    """Defaults match config/leg_odometry.yaml (a test keeps them equal); they are first guesses tuned on one simulator recording."""
    stance_load_fraction: float = 0.5   # a foot stands when its calf load is at least this share of the heaviest of the four
    min_load: float = 1.5               # N.m, ... and at least this much: above ~5x the effort noise (0.3) and below a walking foot's calf load (p1 1.45)
    velocity_tau: float = 0.1           # s, first-order low pass on the body velocity
    min_speed: float = 0.02             # m/s, a (filtered) planar speed below this is treated as standing still
    hold_time: float = 0.3              # s, with no foot standing the last velocity is held this long, then the odometry stops (lost_contact)
    max_gap: float = 0.5                # s, a longer pause between messages is not integrated; a clock that jumps back by more re-anchors


def truth_is_fresh(truth_t, t, max_gap):
    """True when the true pose stamped truth_t can start the odometry at message time t: within max_gap of it.
    A pose from before a clock restart (the stamps jumped back) is the old world and must not be used."""
    return abs(t - truth_t) <= max_gap


def stale_input(t, truth_t, imu_t, max_gap, truth_needed=True):
    """None when the inputs read next to a joint message at time t are usable; else the name of the one that is not
    ('odom_gt' first): the latest /imu_noisy (stamped imu_t) must be within max_gap of t (a stopped sensor, or one from before a
    clock restart); the latest /odom_gt (stamped truth_t, None if never received) only when truth_needed, i.e. when the odometry
    is about to (re)start from it (LegOdometry.needs_truth)."""
    if truth_needed and (truth_t is None or not truth_is_fresh(truth_t, t, max_gap)):
        return 'odom_gt'
    if not truth_is_fresh(imu_t, t, max_gap):       # the same rule: a stamp within max_gap of the message time
        return 'imu'
    return None


class LegOdometry:
    def __init__(self, legs, config):
        self.legs = legs
        self.config = config
        self.contacts = {name: 0.0 for name in legs}   # weight of each foot in the last update, 0 = not standing
        self.body_velocity = (0.0, 0.0, 0.0)           # body-frame velocity of the last update
        self.restarts = 0                              # how many times the clock jumped back and the odometry started over
        self.lost_contact = False                      # True when no foot has stood for longer than hold_time: the velocity is unknown, nothing is integrated
        self._t = None
        self._last = None
        self._velocity = None                          # filtered body velocity, None until the first standing foot
        self._last_stance_t = None                     # message time when a foot last stood

    def needs_truth(self, t):
        """True when update(t, ...) would start the odometry from truth_pose: the first call, or a clock that went back by more than max_gap."""
        return self._last is None or t - self._t < -self.config.max_gap

    def update(self, t, joint_pos, joint_vel, joint_effort, quat_xyzw, gyro, truth_pose):
        """t: message time (s); joint_pos / joint_vel / joint_effort: dicts by joint name (rad, rad/s, N.m); quat_xyzw, gyro: the IMU (body frame);
        truth_pose: (x, y, yaw) the odometry starts from, used only on the first call and after a clock restart.

        A message with the same stamp, or a little out of order (up to max_gap back), is ignored. A clock that went
        back by more than max_gap means the simulator restarted: start over from truth_pose. Raises KeyError when a
        leg's joint (or its calf's effort) is missing.
        """
        c = self.config
        if self._last is not None:
            dt = t - self._t
            if dt < -c.max_gap:
                self.restarts += 1
                self._last = None
            elif dt <= 0.0:
                return self._last
        roll, pitch, imu_yaw = quat_to_rpy(*quat_xyzw)
        if self._last is None:
            self._t, self._velocity, self._last_stance_t, self.lost_contact = t, None, t, False
            self._x, self._y, self._yaw0 = float(truth_pose[0]), float(truth_pose[1]), wrap(truth_pose[2])
            self._imu_yaw0 = imu_yaw
            self.contacts = {name: 0.0 for name in self.legs}
            self.body_velocity = (0.0, 0.0, 0.0)
            self._last = Sample(self._x, self._y, self._yaw0, 0.0, 0.0, float(gyro[2]))
            return self._last
        if dt > c.max_gap:
            self._t, self._velocity, self._last_stance_t = t, None, t     # a pause: the velocity from before it says nothing about now
            return self._last
        yaw = wrap(self._yaw0 + wrap(imu_yaw - self._imu_yaw0))
        rotation = rotation_rpy(roll, pitch, yaw)
        w = np.asarray(gyro, float)
        loads, rates = {}, {}
        for name, leg in self.legs.items():
            q = [joint_pos[j] for j in leg.joint_names]
            qd = [joint_vel[j] for j in leg.joint_names]
            p, jac = leg.foot(q)
            rates[name] = jac @ np.asarray(qd, float) + np.cross(w, p)   # the foot's velocity seen from a body that stands still
            loads[name] = abs(joint_effort[leg.joint_names[-1]])
        needed = max(c.min_load, c.stance_load_fraction * max(loads.values()))
        weights = {name: 1.0 if loads[name] >= needed else 0.0 for name in self.legs}
        total = sum(weights.values())
        if total > 0.0:
            measured = -sum(weights[name] * rates[name] for name in self.legs) / total
            if self._velocity is None:
                self._velocity = measured
            else:
                self._velocity = self._velocity + dt / (c.velocity_tau + dt) * (measured - self._velocity)
            self._last_stance_t = t
            self.lost_contact = False
        elif t - self._last_stance_t > c.hold_time:
            self._velocity = None                       # nobody stood for too long: the old velocity says nothing about now
            self.lost_contact = True
        velocity = self._velocity if self._velocity is not None else np.zeros(3)
        if math.hypot(velocity[0], velocity[1]) < c.min_speed:
            velocity = np.zeros(3)
        world = rotation @ velocity
        mid_yaw = wrap(self._last.yaw + 0.5 * wrap(yaw - self._last.yaw))      # the midpoint rule: the heading in the middle of the step
        mid = rotation_rpy(roll, pitch, mid_yaw) @ velocity
        self._x += float(mid[0]) * dt
        self._y += float(mid[1]) * dt
        self._t = t
        self.contacts = weights
        self.body_velocity = tuple(float(v) for v in velocity)
        cy, sy = math.cos(yaw), math.sin(yaw)
        self._last = Sample(self._x, self._y, yaw, float(cy * world[0] + sy * world[1]),
                            float(-sy * world[0] + cy * world[1]), float(gyro[2]))
        return self._last
