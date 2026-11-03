"""
Odometry from the wheel encoders.

Owner: Jidnyesh.
Starter version: the standard differential-drive formula. Replace or extend
as needed, but keep the OdometryModule interface.
"""

from robot import config as cfg
from robot.interfaces import OdometryDelta, OdometryModule


class Odometry(OdometryModule):
    def __init__(self):
        self.prev_left = 0.0
        self.prev_right = 0.0

    def reset(self, left_wheel_rad: float, right_wheel_rad: float) -> None:
        self.prev_left = left_wheel_rad
        self.prev_right = right_wheel_rad

    def update(self, left_wheel_rad: float, right_wheel_rad: float) -> OdometryDelta:
        d_left = (left_wheel_rad - self.prev_left) * cfg.WHEEL_RADIUS_M
        d_right = (right_wheel_rad - self.prev_right) * cfg.WHEEL_RADIUS_M
        self.prev_left, self.prev_right = left_wheel_rad, right_wheel_rad

        forward = (d_left + d_right) / 2.0
        rotation = (d_right - d_left) / cfg.AXLE_LENGTH_M
        return OdometryDelta(forward=forward, rotation=rotation)
