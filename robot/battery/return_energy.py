"""Nominal extra return energy for stop-and-turn traversal of a home polyline.

A route distance alone contains no heading information. Include the current
heading and every nonzero remaining segment, ignoring already-reached leading
waypoints. This is a geometric approximation, not a guarantee: pure pursuit
can round corners, while avoidance/recovery can add turns and waiting.
"""
import math

from robot import config as cfg
from robot.interfaces import Pose, Path, wrap_angle


def planned_turn_radians(pose: Pose, path: Path) -> float:
    values = [pose.x, pose.y, pose.theta, *(v for point in path for v in point)]
    if not all(math.isfinite(v) for v in values):
        return math.inf
    x, y, heading = pose.x, pose.y, pose.theta
    total = 0.0
    started = False
    for px, py in path:
        dx, dy = px - x, py - y
        if not started and math.hypot(dx, dy) <= cfg.WAYPOINT_REACHED_M:
            continue
        if dx == 0.0 and dy == 0.0:
            continue
        direction = math.atan2(dy, dx)
        total += abs(wrap_angle(direction - heading))
        x, y, heading = px, py, direction
        started = True
    return total


def turn_energy(angle: float) -> float:
    """Wheel travel and nominal elapsed time for angle radians of pivot turns.

    Use existing shared axle, motor and angular-speed settings, not a fitted
    surcharge. Turns are treated as separate from straight translation. This
    can overestimate rounded corners and underestimate recovery manoeuvres.
    """
    if not math.isfinite(angle):
        return math.inf
    if angle < 0:
        raise ValueError('Turn angle must be non-negative')
    if angle == 0:
        return 0.0
    positive = (cfg.AXLE_LENGTH_M, cfg.WHEEL_RADIUS_M,
                cfg.MAX_WHEEL_SPEED, cfg.MAX_TURN_RATE)
    if any(not math.isfinite(x) or x <= 0 for x in positive):
        raise ValueError('Turn geometry and speed limits must be finite and positive')
    angular_speed = min(cfg.MAX_TURN_RATE,
                        2 * cfg.MAX_WHEEL_SPEED * cfg.WHEEL_RADIUS_M / cfg.AXLE_LENGTH_M)
    return (cfg.DRAIN_PER_METRE * cfg.AXLE_LENGTH_M * angle / 2
            + cfg.DRAIN_PER_SECOND * angle / angular_speed)
