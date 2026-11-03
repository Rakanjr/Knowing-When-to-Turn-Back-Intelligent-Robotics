"""
Path following and obstacle avoidance.

Owner: Jidnyesh.
DUMMY VERSION: this is a placeholder so the loop runs from day one.
    - With a path: turns towards the first waypoint and drives at it.
    - Without a path: wanders, turning left whenever something is ahead.
To do: pure pursuit with LOOKAHEAD_M, proper obstacle avoidance.
"""

import math

import numpy as np

from robot import config as cfg
from robot.interfaces import ControlModule, LidarScan, Path, Pose, WheelSpeeds, wrap_angle


def to_wheel_speeds(v: float, w: float) -> WheelSpeeds:
    """Forward speed v (m/s) and turn rate w (rad/s) -> wheel speeds (rad/s)."""
    half_axle = cfg.AXLE_LENGTH_M / 2.0
    left = (v - w * half_axle) / cfg.WHEEL_RADIUS_M
    right = (v + w * half_axle) / cfg.WHEEL_RADIUS_M
    return WheelSpeeds(left, right)


def closest_ahead(scan: LidarScan, half_width_rad: float = math.radians(30)) -> float:
    """Nearest lidar hit within +/- half_width of straight ahead."""
    ahead = np.abs(scan.angles) <= half_width_rad
    ranges = scan.ranges[ahead]
    ranges = ranges[ranges >= scan.min_range]
    return float(ranges.min()) if ranges.size else math.inf


class Controller(ControlModule):
    def update(self, pose: Pose, path: Path, scan: LidarScan) -> WheelSpeeds:
        clearance = closest_ahead(scan)

        if not path:
            # Wander: drive forward, turn left on the spot if blocked.
            if clearance < cfg.WANDER_TURN_M:
                return to_wheel_speeds(0.0, cfg.MAX_TURN_RATE)
            return to_wheel_speeds(cfg.CRUISE_SPEED_MPS, 0.0)

        # Head for the first waypoint (placeholder for pure pursuit).
        tx, ty = path[0]
        heading_error = wrap_angle(math.atan2(ty - pose.y, tx - pose.x) - pose.theta)
        w = max(-cfg.MAX_TURN_RATE, min(cfg.MAX_TURN_RATE, 2.0 * heading_error))

        if clearance < cfg.OBSTACLE_STOP_M:
            return to_wheel_speeds(0.0, cfg.MAX_TURN_RATE)  # blocked: turn in place
        # Slow down while turning; don't drive forward when facing away.
        v = cfg.CRUISE_SPEED_MPS * max(0.0, math.cos(heading_error))
        return to_wheel_speeds(v, w)
