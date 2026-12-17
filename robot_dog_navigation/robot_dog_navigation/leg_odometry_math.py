"""Leg odometry: the body's velocity from the feet that stand on the ground, the heading from the IMU (spec 2026-12-17).

A foot on the ground does not move, so the body moves the opposite way the foot moves relative to the body:
v_body = -(v_foot + w x p_foot) (body frame; p_foot, v_foot from the forward kinematics, w the gyro). The standing feet
are the ones within `stance_height` of the lowest foot that are not moving up or down. The velocity is turned into
the odom frame with the IMU's orientation and integrated. Plain Python plus numpy, no ROS.
"""
import math
from dataclasses import dataclass

import numpy as np

from robot_dog_navigation.footprint_math import quat_to_rpy
from robot_dog_navigation.leg_kinematics_math import rotation_rpy
from robot_dog_navigation.odom_drift_math import Sample, wrap


@dataclass(frozen=True)
class LegConfig:
    """Defaults match config/leg_odometry.yaml (a test keeps them equal); they are first guesses to tune against the simulator."""
    stance_height: float = 0.02   # m, a foot at most this far above the lowest foot can be standing (its weight falls to 0 there)
    stance_speed: float = 0.2     # m/s, and its up-down speed in the horizontal frame must be below this
    velocity_tau: float = 0.1     # s, first-order low pass on the body velocity
    max_gap: float = 0.5          # s, a longer pause between messages is not integrated; a clock that jumps back by more re-anchors


class LegOdometry:
    def __init__(self, legs, config):
        self.legs = legs
        self.config = config
        self.contacts = {name: 0.0 for name in legs}   # weight of each foot in the last update, 0 = not standing
        self.body_velocity = (0.0, 0.0, 0.0)           # body-frame velocity of the last update
        self.restarts = 0                              # how many times the clock jumped back and the odometry started over
        self._t = None
        self._last = None
        self._velocity = None                          # filtered body velocity, None until the first standing foot

    def update(self, t, joint_pos, joint_vel, quat_xyzw, gyro, truth_pose):
        """t: message time (s); joint_pos / joint_vel: dicts by joint name; quat_xyzw, gyro: the IMU (body frame);
        truth_pose: (x, y, yaw) the odometry starts from, used only on the first call and after a clock restart.

        A message with the same stamp, or a little out of order (up to max_gap back), is ignored. A clock that went
        back by more than max_gap means the simulator restarted: start over from truth_pose. Raises KeyError when a
        leg's joint is missing from joint_pos / joint_vel.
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
            self._t, self._velocity = t, None
            self._x, self._y, self._yaw0 = float(truth_pose[0]), float(truth_pose[1]), wrap(truth_pose[2])
            self._imu_yaw0 = imu_yaw
            self.contacts = {name: 0.0 for name in self.legs}
            self.body_velocity = (0.0, 0.0, 0.0)
            self._last = Sample(self._x, self._y, self._yaw0, 0.0, 0.0, float(gyro[2]))
            return self._last
        if dt > c.max_gap:
            self._t = t
            return self._last
        yaw = wrap(self._yaw0 + wrap(imu_yaw - self._imu_yaw0))
        rotation = rotation_rpy(roll, pitch, yaw)
        w = np.asarray(gyro, float)
        heights, rates, speeds = {}, {}, {}
        for name, leg in self.legs.items():
            q = [joint_pos[j] for j in leg.joint_names]
            qd = [joint_vel[j] for j in leg.joint_names]
            p, jac = leg.foot(q)
            u = jac @ np.asarray(qd, float) + np.cross(w, p)   # the foot's velocity seen from a body that stands still
            rates[name] = u
            heights[name] = (rotation @ p)[2]
            speeds[name] = (rotation @ u)[2]
        lowest = min(heights.values())
        weights = {name: 0.0 if abs(speeds[name]) >= c.stance_speed
                   else max(0.0, 1.0 - (heights[name] - lowest) / c.stance_height) for name in self.legs}
        total = sum(weights.values())
        if total > 0.0:
            measured = -sum(weights[name] * rates[name] for name in self.legs) / total
            if self._velocity is None:
                self._velocity = measured
            else:
                self._velocity = self._velocity + dt / (c.velocity_tau + dt) * (measured - self._velocity)
        velocity = self._velocity if self._velocity is not None else np.zeros(3)
        world = rotation @ velocity
        self._x += float(world[0]) * dt
        self._y += float(world[1]) * dt
        self._t = t
        self.contacts = weights
        self.body_velocity = tuple(float(v) for v in velocity)
        cy, sy = math.cos(yaw), math.sin(yaw)
        self._last = Sample(self._x, self._y, yaw, float(cy * world[0] + sy * world[1]),
                            float(-sy * world[0] + cy * world[1]), float(gyro[2]))
        return self._last
