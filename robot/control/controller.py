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


def closest_in_path(scan: LidarScan, half_width: float) -> float:
    """Distance ahead of the robot's centre to the nearest return in a strip
    `half_width` either side of its centre line: what it would hit driving straight.

    A 30-degree cone also catches door frames beside the robot, so near a
    doorway it keeps turning away from a gap it would fit through.
    """
    angles = np.asarray(scan.angles, dtype=float).ravel()
    ranges = np.asarray(scan.ranges, dtype=float).ravel()
    valid = np.isfinite(ranges) & np.isfinite(angles) & (ranges >= scan.min_range)
    x = ranges[valid] * np.cos(angles[valid]) + cfg.LIDAR_OFFSET_X_M
    y = ranges[valid] * np.sin(angles[valid]) + cfg.LIDAR_OFFSET_Y_M
    ahead = (x > 0.0) & (np.abs(y) <= half_width)
    return float(np.min(x[ahead])) if np.any(ahead) else float(scan.max_range)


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
        self._reversing = False      # recovery backs away instead of turning
        self._spin_history = deque(maxlen=cfg.STUCK_SPIN_STEPS)   # (x, y, turn since last step)
        self._spin_turned = 0.0      # total turn in _spin_history
        self._avoiding = False
        self._avoid_direction = 1.0  # +1 is left, -1 is right.
        self._blocked = False        # something within OBSTACLE_STOP_M in the strip ahead
        self._blocked_steps = 0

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
            if self._reversing:
                return to_wheel_speeds(-cfg.CRUISE_SPEED_MPS / 2., 0.)
            return to_wheel_speeds(0., self._avoid_direction * cfg.MAX_TURN_RATE)
        # Turning on the spot without getting anywhere (squeezed against a wall,
        # turning towards the path and back): the check below never sees it,
        # because no forward speed is asked for. Back away from the wall instead.
        last = self._spin_history[-1] if self._spin_history else None
        turn = abs(wrap_angle(pose.theta - last[2])) if last else 0.
        if len(self._spin_history) == self._spin_history.maxlen:
            self._spin_turned -= self._spin_history[0][3]
        self._spin_history.append((pose.x, pose.y, pose.theta, turn))
        self._spin_turned += turn
        if len(self._spin_history) == self._spin_history.maxlen:
            first = self._spin_history[0]
            if (self._spin_turned > cfg.STUCK_SPIN_TURN_RAD
                    and math.hypot(pose.x - first[0], pose.y - first[1]) < cfg.STUCK_SPIN_DISTANCE_M):
                return self._back_away(scan)
        # Facing the path with something right in front: it turns a little each way
        # for ever, too little for the check above and with no forward speed for the one below.
        # Only if it hasn't moved: squeezing slowly through a doorway also counts as blocked.
        self._blocked_steps = self._blocked_steps + 1 if self._blocked else 0
        if (self._blocked_steps >= cfg.STUCK_WINDOW_STEPS
                and len(self._motion_history) == cfg.STUCK_WINDOW_STEPS
                and math.hypot(pose.x - self._motion_history[0][0],
                               pose.y - self._motion_history[0][1]) < cfg.STUCK_DISTANCE_M):
            return self._back_away(scan)
        if len(self._motion_history) == cfg.STUCK_WINDOW_STEPS:
            first = self._motion_history[0]
            progress = math.hypot(pose.x - first[0], pose.y - first[1])
            requested = sum(item[2] for item in self._motion_history) / len(self._motion_history)
            if progress < cfg.STUCK_DISTANCE_M and requested > cfg.STUCK_COMMAND_MPS:
                self._reversing = False
                self._avoid_direction = self._clearance_side(scan)
                self.recovery_started = True
                self._recovery_steps = cfg.RECOVERY_TURN_STEPS
                self._motion_history.clear()
                return to_wheel_speeds(0., self._avoid_direction * cfg.MAX_TURN_RATE)
        return speeds

    def _back_away(self, scan: LidarScan) -> WheelSpeeds:
        """Start a recovery: reverse if there is room behind, otherwise turn to the clearer side."""
        behind = closest_in_sector(scan, math.pi, math.pi / 4.)
        self._reversing = behind > cfg.OBSTACLE_STOP_M + cfg.STUCK_REVERSE_M
        self._avoid_direction = self._clearance_side(scan)
        self.recovery_started = True
        self._recovery_steps = cfg.RECOVERY_TURN_STEPS
        self._spin_history.clear()
        self._spin_turned = 0.
        self._motion_history.clear()
        self._blocked_steps = 0
        return to_wheel_speeds(-cfg.CRUISE_SPEED_MPS / 2., 0.) if self._reversing \
            else to_wheel_speeds(0., self._avoid_direction * cfg.MAX_TURN_RATE)

    def _follow_path(self, pose: Pose, path: Path, scan: LidarScan) -> WheelSpeeds:
        """Return safe wheel angular velocities for the next timestep."""
        self._blocked = False
        if path:
            return self._follow_planned_path(pose, path, scan)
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
        return to_wheel_speeds(cfg.CRUISE_SPEED_MPS, 0.0)

    def _follow_planned_path(self, pose: Pose, path: Path, scan: LidarScan) -> WheelSpeeds:
        """Pure pursuit along a planned path, with obstacle safety.

        The planner has already kept the path clear of mapped walls, so only
        what is actually in the robot's way counts (a strip as wide as the
        robot), and it slows the robot rather than steering it off the path.
        Turning away from a wall just past a corner, then back to the path,
        can otherwise repeat for ever without the robot ever moving.
        """
        self._avoiding = False
        front = closest_in_path(scan, cfg.CONTROL_PATH_HALF_WIDTH_M)

        # Stop once at the FINAL goal, even if the earlier waypoints are behind.
        goal_x, goal_y = path[-1]
        final_distance = math.hypot(goal_x - pose.x, goal_y - pose.y)
        if final_distance <= cfg.WAYPOINT_REACHED_M:
            return WheelSpeeds(left=0.0, right=0.0)
        self._blocked = front <= cfg.OBSTACLE_STOP_M

        target = pure_pursuit_target(pose, path)
        tx, ty = target
        dx, dy = tx - pose.x, ty - pose.y
        target_distance = math.hypot(dx, dy)
        heading_error = wrap_angle(math.atan2(dy, dx) - pose.theta)

        # Align before translating on sharp turns. Pure pursuit otherwise
        # approaches zero forward AND angular speed for a sideways target.
        # Also turn on the spot (towards the path) if something is right in front.
        if abs(heading_error) > math.radians(cfg.PATH_ALIGN_ANGLE_DEG) or front <= cfg.OBSTACLE_STOP_M:
            if abs(heading_error) < 1e-3:
                turn = self._clearance_side(scan)   # straight at it: go round the clearer side
            else:
                turn = math.copysign(1.0, heading_error)
            return to_wheel_speeds(0.0, turn * cfg.MAX_TURN_RATE)

        # Reduce forward velocity on sharp bends and when reaching the goal.
        forward = cfg.CRUISE_SPEED_MPS * max(0.0, math.cos(heading_error))
        # ...and when something is in the way before the next bit of path.
        if front < min(cfg.WANDER_TURN_M, target_distance + cfg.OBSTACLE_STOP_M):
            forward *= clamp((front - cfg.OBSTACLE_STOP_M)
                             / max(cfg.WANDER_TURN_M - cfg.OBSTACLE_STOP_M, 1e-9), 0.2, 1.0)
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
