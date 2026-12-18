"""Noise for the simulator's perfect IMU and joint states (spec 2026-12-17, leg odometry). Plain Python, no ROS.

A real IMU has noisy angular rate and a gyro bias that wanders; without a magnetometer the yaw it reports
drifts with that bias. Real encoders are noisy too. The leg odometry reads these noisy versions only, so what
it gets wrong in the simulator is what a real dog's estimator would get wrong. A fixed seed makes a run repeatable.
"""
import math
import random
from dataclasses import dataclass

from robot_dog_navigation.footprint_math import quat_to_rpy, rpy_to_quat
from robot_dog_navigation.odom_drift_math import wrap


@dataclass(frozen=True)
class NoiseConfig:
    """Defaults match config/sensor_noise.yaml (a test keeps them equal); they are guesses until measured on the real sensors."""
    seed: int = 1
    gyro_noise: float = 0.005           # rad/s, white noise on each gyro axis at every message
    gyro_bias_sigma: float = 3.0e-4     # rad/s, the z gyro bias at the start is drawn from N(0, sigma)
    gyro_bias_walk: float = 1.0e-5      # rad/s per sqrt(s), how fast the bias wanders
    tilt_noise: float = 0.005           # rad, white noise on the reported roll and pitch
    joint_position_noise: float = 0.002  # rad
    joint_velocity_noise: float = 0.05   # rad/s
    joint_effort_noise: float = 0.3      # N.m, on every joint effort (torque); a guess like the rest
    max_gap: float = 0.5                # s, a longer pause between IMU messages is not integrated


class SensorNoise:
    def __init__(self, config):
        self.config = config
        self._rng = random.Random(config.seed)
        self._joint_rng = random.Random(config.seed + 2000)        # one stream each for the IMU, the joint position/velocity and the efforts:
        self._effort_rng = random.Random(config.seed + 1000)       # /imu and /joint_states callbacks run in a different order every run
        self.bias = self._rng.gauss(0.0, config.gyro_bias_sigma)   # z gyro bias, rad/s
        self.yaw_error = 0.0                                       # rad, the reported yaw minus the true yaw
        self._t = None

    def imu(self, t, quat_xyzw, gyro):
        """(noisy quaternion xyzw, noisy gyro (x, y, z)) for the true ones at message time t (s)."""
        c, rng = self.config, self._rng
        gx = gyro[0] + rng.gauss(0.0, c.gyro_noise)
        gy = gyro[1] + rng.gauss(0.0, c.gyro_noise)
        err_z = self.bias + rng.gauss(0.0, c.gyro_noise)
        roll, pitch, yaw = quat_to_rpy(*quat_xyzw)
        roll += rng.gauss(0.0, c.tilt_noise)
        pitch += rng.gauss(0.0, c.tilt_noise)
        self._advance(t, err_z)
        return rpy_to_quat(roll, pitch, wrap(yaw + self.yaw_error)), (gx, gy, gyro[2] + err_z)

    def _advance(self, t, err_z):
        """The yaw error integrates the gyro error; same stamps and slightly late messages are ignored, pauses and restarts only reset the clock."""
        c = self.config
        if self._t is None:
            self._t = t
            return
        dt = t - self._t
        if -c.max_gap <= dt <= 0.0:
            return
        self._t = t
        if abs(dt) > c.max_gap:
            return
        self.yaw_error += err_z * dt
        self.bias += self._rng.gauss(0.0, c.gyro_bias_walk * math.sqrt(dt))

    def joints(self, positions, velocities):
        c, rng = self.config, self._joint_rng
        return ([p + rng.gauss(0.0, c.joint_position_noise) for p in positions],
                [v + rng.gauss(0.0, c.joint_velocity_noise) for v in velocities])

    def efforts(self, efforts):
        """The joint efforts (N.m) with noise; a separate call and random stream from joints()."""
        return [e + self._effort_rng.gauss(0.0, self.config.joint_effort_noise) for e in efforts]
