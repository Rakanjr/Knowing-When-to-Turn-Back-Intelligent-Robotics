"""Wheel encoder odometry for a differential-drive TurtleBot3 Burger.

Owner: Jidnyesh Pawar.

The inputs are *cumulative* wheel angles in radians. The output is motion
since the previous sample, in metres and radians. This is intentionally
independent of Webots and PyBullet so both can use the same implementation.
"""

import math

from robot import config as cfg
from robot.interfaces import OdometryDelta, OdometryModule


class Odometry(OdometryModule):
    def __init__(self):
        self.prev_left = 0.0
        self.prev_right = 0.0
        self._initialised = False

    def reset(self, left_wheel_rad: float, right_wheel_rad: float) -> None:
        """Store an encoder baseline, without reporting motion."""
        if not math.isfinite(left_wheel_rad) or not math.isfinite(right_wheel_rad):
            raise ValueError("Encoder readings must be finite angles in radians")
        self.prev_left = float(left_wheel_rad)
        self.prev_right = float(right_wheel_rad)
        self._initialised = True

    def update(self, left_wheel_rad: float, right_wheel_rad: float) -> OdometryDelta:
        """Return a (forward, rotation) OdometryDelta since the last call."""
        if not math.isfinite(left_wheel_rad) or not math.isfinite(right_wheel_rad):
            raise ValueError("Encoder readings must be finite angles in radians")
        if not self._initialised:
            # The team calls reset() at startup, but make first-call behaviour safe.
            self.reset(left_wheel_rad, right_wheel_rad)
            return OdometryDelta(forward=0.0, rotation=0.0)

        change_left = float(left_wheel_rad) - self.prev_left
        change_right = float(right_wheel_rad) - self.prev_right
        self.prev_left = float(left_wheel_rad)
        self.prev_right = float(right_wheel_rad)

        distance_left = change_left * cfg.WHEEL_RADIUS_M
        distance_right = change_right * cfg.WHEEL_RADIUS_M

        forward = (distance_left + distance_right) / 2.0
        rotation = (distance_right - distance_left) / cfg.AXLE_LENGTH_M
        return OdometryDelta(forward=forward, rotation=rotation)
