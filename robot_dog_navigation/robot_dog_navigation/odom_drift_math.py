"""A drifting odometry made from the true planar body velocity (spec 2026-12-17). Plain Python, no ROS.

Real leg odometry has a scale error per axis, noise on the measured velocity, and a yaw rate bias that
wanders. DriftIntegrator applies those to the simulator's true velocity and integrates the result, so
the pose it returns drifts from the truth the way a real dog's odometry would. A fixed seed makes a
run repeatable.
"""
import math
import random
from collections import namedtuple
from dataclasses import dataclass

# The drifting pose in the odom frame, and the body velocity the odometry "measured".
Sample = namedtuple('Sample', 'x y yaw vx vy wz')


@dataclass(frozen=True)
class DriftConfig:
    """Defaults match config/odom_drift.yaml (a test keeps them equal); they are guesses until measured on the real dog."""
    seed: int = 1
    scale_sigma: float = 0.03       # vx, vy, wz are each scaled by one factor drawn from N(1, sigma), cut at +-2 sigma, fixed per run
    velocity_noise: float = 0.02    # m/s, white noise on vx and vy at every update
    yaw_rate_noise: float = 0.005   # rad/s, white noise on wz at every update
    yaw_bias_sigma: float = 3e-4    # rad/s, the yaw rate bias at the start is drawn from N(0, sigma) (about 1 degree a minute)
    yaw_bias_walk: float = 1e-5     # rad/s per sqrt(s), how fast the bias wanders
    max_gap: float = 0.5            # s, a longer pause between messages is not integrated; a clock that jumps back by more re-anchors


def wrap(angle):
    """angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class DriftIntegrator:
    def __init__(self, config):
        self.config = config
        self._rng = random.Random(config.seed)
        sigma = config.scale_sigma
        # The order of the draws is part of the seed's meaning: scales first, then the starting bias.
        self.scale_x = self._scale(sigma)
        self.scale_y = self._scale(sigma)
        self.scale_yaw = self._scale(sigma)
        self.bias = self._rng.gauss(0.0, config.yaw_bias_sigma)
        self._t = None
        self._last = None
        self.restarts = 0   # how many times the clock jumped back (the simulator restarted) and the odometry re-anchored

    def _scale(self, sigma):
        return 1.0 + max(-2 * sigma, min(2 * sigma, self._rng.gauss(0.0, sigma)))

    def _measure(self, vx, vy, wz):
        c = self.config
        return (vx * self.scale_x + self._rng.gauss(0.0, c.velocity_noise),
                vy * self.scale_y + self._rng.gauss(0.0, c.velocity_noise),
                wz * self.scale_yaw + self.bias + self._rng.gauss(0.0, c.yaw_rate_noise))

    def update(self, t, x, y, yaw, vx, vy, wz):
        """t: message time (s); (x, y, yaw): the true pose, the start on the first call (and again after a clock restart); (vx, vy, wz): true body-frame velocity.

        A message with the same stamp, or a little out of order (up to max_gap back), is ignored. A clock that went
        back by more than max_gap means the simulator restarted: start over from the true pose, as on the first call.
        """
        if self._last is not None and t - self._t < -self.config.max_gap:
            self.restarts += 1
            self._last = None
        if self._last is None:
            self._t = t
            self._last = Sample(x, y, wrap(yaw), *self._measure(vx, vy, wz))
            return self._last
        dt = t - self._t
        if dt <= 0.0:
            return self._last
        mx, my, mw = self._measure(vx, vy, wz)
        self._t = t
        if dt > self.config.max_gap:
            self._last = Sample(self._last.x, self._last.y, self._last.yaw, mx, my, mw)
            return self._last
        mid = self._last.yaw + 0.5 * mw * dt
        self._last = Sample(self._last.x + (mx * math.cos(mid) - my * math.sin(mid)) * dt,
                            self._last.y + (mx * math.sin(mid) + my * math.cos(mid)) * dt,
                            wrap(self._last.yaw + mw * dt), mx, my, mw)
        self.bias += self._rng.gauss(0.0, self.config.yaw_bias_walk * math.sqrt(dt))
        return self._last
