"""Pure-pursuit path following with LiDAR-based reactive safety.

Owner: Jidnyesh Pawar.

Receives a world-frame Pose, a list of (x,y) waypoints, and a robot-relative
LidarScan. Returns WheelSpeeds in rad/s. No simulator imports: this exact file
is used by Webots' explorer.py and by the standalone development harness.
"""

import math
from collections import deque

import numpy as np

from robot import config as cfg
from robot.interfaces import ControlModule, LidarScan, Path, Pose, WheelSpeeds, wrap_angle


def clamp(number: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, number))


def to_wheel_speeds(v: float, w: float) -> WheelSpeeds:
    """Convert forward speed (m/s) and turn rate (rad/s) to wheel rad/s."""
    half_axle = cfg.AXLE_LENGTH_M / 2.0
    left = (v - w * half_axle) / cfg.WHEEL_RADIUS_M
    right = (v + w * half_axle) / cfg.WHEEL_RADIUS_M

    # Uniform scaling keeps the commanded turning radius intact.
    peak = max(abs(left), abs(right))
    if peak > cfg.MAX_WHEEL_SPEED:
        factor = cfg.MAX_WHEEL_SPEED / peak
        left *= factor
        right *= factor
    return WheelSpeeds(left=float(left), right=float(right))


def closest_in_sector(scan: LidarScan, middle: float, half_width: float) -> float:
    """Nearest usable LiDAR range in a robot-relative angular sector.

    Zero is forward; positive angles point left. +inf (no hit) means free
    up to max_range, while nan or invalid short readings are ignored.
    """
    angles = np.asarray(scan.angles, dtype=float).ravel()
    distances = np.asarray(scan.ranges, dtype=float).ravel()
    if angles.size == 0 or angles.shape != distances.shape:
        return float(scan.max_range)

    difference = np.arctan2(np.sin(angles - middle), np.cos(angles - middle))
    inside = np.abs(difference) <= half_width
    valid = inside & np.isfinite(angles) & ~np.isnan(distances)
    valid &= distances >= scan.min_range
    if not np.any(valid):
        return float(scan.max_range)

    valid_distances = np.minimum(distances[valid], scan.max_range)
    return float(np.min(valid_distances))


def closest_ahead(scan: LidarScan) -> float:
    """Compatibility helper: nearest obstacle within 30 degrees of forward."""
    return closest_in_sector(scan, 0.0, math.pi / 6.0)


def pure_pursuit_target(pose: Pose, path: Path):
    """Project onto the path and return a point LOOKAHEAD_M along it.

    This avoids repeatedly chasing the *first* waypoint when the planner
    supplies the whole route every few timesteps. It also works for paths
    containing one point, or containing duplicate waypoints.
    """
    if not path:
        return None
    if len(path) == 1:
        return (float(path[0][0]), float(path[0][1]))

    # Find the closest projection on any nonzero-length segment.
    nearest_distance_sq = math.inf
    best_segment = 0
    best_t = 0.0
    segments = []
    for i in range(len(path) - 1):
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        length = math.sqrt(length_sq)
        segments.append(length)
        if length_sq == 0.0:
            t = 0.0
            near_x, near_y = ax, ay
        else:
            t = clamp(
                ((pose.x - ax) * dx + (pose.y - ay) * dy) / length_sq,
                0.0, 1.0,
            )
            near_x, near_y = ax + t * dx, ay + t * dy
        distance_sq = (pose.x - near_x) ** 2 + (pose.y - near_y) ** 2
        if distance_sq <= nearest_distance_sq:
            nearest_distance_sq = distance_sq
            best_segment, best_t = i, t

    # Measure forward from the closest path projection.
    remaining = float(cfg.LOOKAHEAD_M)
    for i in range(best_segment, len(segments)):
        length = segments[i]
        start_fraction = best_t if i == best_segment else 0.0
        available = length * (1.0 - start_fraction)
        if available >= remaining and length > 0.0:
            t = start_fraction + remaining / length
            ax, ay = path[i]
            bx, by = path[i + 1]
            return (float(ax + (bx - ax) * t), float(ay + (by - ay) * t))
        remaining -= available

    return (float(path[-1][0]), float(path[-1][1]))


class Controller(ControlModule):
    def __init__(self):
        self.recovery_started = False
        self._motion_history = deque(maxlen=cfg.STUCK_WINDOW_STEPS)
        self._recovery_steps = 0
        self._avoiding = False
        self._avoid_direction = 1.0  # +1 is left, -1 is right.

    def reset_after_tracking_recovery(self):
        """Do not reuse stale avoidance/progress history after relocalisation."""
        self._motion_history.clear()
        self._recovery_steps = 0
        self.recovery_started = False
        self._avoiding = False

    def _clearance_side(self, scan: LidarScan) -> float:
        """Prefer the side with more space; keep direction on ties."""
        left = closest_in_sector(scan, math.pi / 2.0, math.pi / 4.0)
        right = closest_in_sector(scan, -math.pi / 2.0, math.pi / 4.0)
        if left > right:
            return 1.0
        if right > left:
            return -1.0
        return self._avoid_direction

    def update(self, pose: Pose, path: Path, scan: LidarScan) -> WheelSpeeds:
        self.recovery_started = False
        speeds = self._follow_path(pose, path, scan)
        forward = (speeds.left + speeds.right) * cfg.WHEEL_RADIUS_M / 2.
        self._motion_history.append((pose.x, pose.y, forward))
        if self._recovery_steps:
            self._recovery_steps -= 1
            return to_wheel_speeds(0., self._avoid_direction * cfg.MAX_TURN_RATE)
        if len(self._motion_history) == cfg.STUCK_WINDOW_STEPS:
            first = self._motion_history[0]
            progress = math.hypot(pose.x - first[0], pose.y - first[1])
            requested = sum(item[2] for item in self._motion_history) / len(self._motion_history)
            if progress < cfg.STUCK_DISTANCE_M and requested > cfg.STUCK_COMMAND_MPS:
                self._avoid_direction = self._clearance_side(scan)
                self.recovery_started = True
                self._recovery_steps = cfg.RECOVERY_TURN_STEPS
                self._motion_history.clear()
                return to_wheel_speeds(0., self._avoid_direction * cfg.MAX_TURN_RATE)
        return speeds

    def _follow_path(self, pose: Pose, path: Path, scan: LidarScan) -> WheelSpeeds:
        """Return safe wheel angular velocities for the next timestep."""
        front = closest_ahead(scan)

        # OBSTACLE_STOP_M is the hard stop, WANDER_TURN_M is an early
        # avoidance threshold. Continue the same turn until the front clears.
        if not self._avoiding and front < cfg.WANDER_TURN_M:
            self._avoid_direction = self._clearance_side(scan)
            self._avoiding = True
        elif self._avoiding and front >= cfg.WANDER_TURN_M:
            self._avoiding = False

        if self._avoiding:
            if front <= cfg.OBSTACLE_STOP_M:
                forward = 0.0
            else:
                # Slow, curved motion with room ahead, turn-in-place if near.
                forward = cfg.CRUISE_SPEED_MPS * (
                    (front - cfg.OBSTACLE_STOP_M)
                    / max(cfg.WANDER_TURN_M - cfg.OBSTACLE_STOP_M, 1e-9)
                )
            return to_wheel_speeds(
                forward,
                self._avoid_direction * cfg.MAX_TURN_RATE,
            )

        # The team's interface explicitly specifies wandering on empty path.
        if not path:
            return to_wheel_speeds(cfg.CRUISE_SPEED_MPS, 0.0)

        # Stop once at the FINAL goal, even if the earlier waypoints are behind.
        goal_x, goal_y = path[-1]
        final_distance = math.hypot(goal_x - pose.x, goal_y - pose.y)
        if final_distance <= cfg.WAYPOINT_REACHED_M:
            return WheelSpeeds(left=0.0, right=0.0)

        target = pure_pursuit_target(pose, path)
        tx, ty = target
        dx, dy = tx - pose.x, ty - pose.y
        target_distance = math.hypot(dx, dy)
        heading_error = wrap_angle(math.atan2(dy, dx) - pose.theta)

        # Align before translating on sharp turns. Pure pursuit otherwise
        # approaches zero forward AND angular speed for a sideways target.
        if abs(heading_error) > math.radians(cfg.PATH_ALIGN_ANGLE_DEG):
            return to_wheel_speeds(
                0.0,
                math.copysign(cfg.MAX_TURN_RATE, heading_error),
            )

        # Reduce forward velocity on sharp bends and when reaching the goal.
        forward = cfg.CRUISE_SPEED_MPS * max(0.0, math.cos(heading_error))
        if final_distance < cfg.LOOKAHEAD_M:
            forward *= clamp(
                final_distance / cfg.LOOKAHEAD_M, 0.0, 1.0
            )
        length = max(target_distance, cfg.WAYPOINT_REACHED_M)
        curvature = 2.0 * math.sin(heading_error) / length
        turn = clamp(
            forward * curvature, -cfg.MAX_TURN_RATE, cfg.MAX_TURN_RATE
        )
        return to_wheel_speeds(forward, turn)
