"""Bounded tracking/route recovery using encoders and current LiDAR only."""
import math
import numpy as np
from robot import config as cfg
from robot.interfaces import WheelSpeeds, Pose, wrap_angle
from robot.control.controller import to_wheel_speeds


class TrackingRecovery:
    def __init__(self):
        self.phase = "tracking"
        self.elapsed = 0.
        self.phase_elapsed = 0.
        self.angle = 0.
        self.distance = 0.
        self.good = 0
        self.last_sequence = None
        self.exhausted = False
        self.reason = ""
        self.request_return = False
        self.just_recovered = False
        self.episodes = 0
        self.total_elapsed = 0.
        self.normal_seconds = 0.
        self.normal_travel = 0.
        self.last_trusted_pose = None
        self.normal_origin = None
        self.retrace_pose = None
        self.retrace_target = None

    def _phase(self, phase):
        self.phase = phase
        self.phase_elapsed = 0.
        self.angle = 0.
        self.distance = 0.

    def _stop(self, reason):
        self.exhausted = True
        self.reason = reason
        self.phase = "stopped"
        return WheelSpeeds(0., 0.)

    @staticmethod
    def sector_clearance(scan, centre):
        angles = np.asarray(scan.angles)
        ranges = np.asarray(scan.ranges)
        sector = np.abs(np.arctan2(np.sin(angles - centre), np.cos(angles - centre))) <= cfg.RECOVERY_SECTOR_HALF_ANGLE_RAD
        valid = sector & np.isfinite(angles) & ~np.isnan(ranges) & (ranges >= scan.min_range)
        # A single good ray cannot stand in for an unreadable rear sector.
        if not sector.any() or valid.sum() < sector.sum() * cfg.RECOVERY_MIN_REAR_VALID_FRACTION:
            return 0.
        return float(np.min(np.minimum(ranges[valid], scan.max_range)))

    @staticmethod
    def rear_clearance(scan):
        return TrackingRecovery.sector_clearance(scan, math.pi)

    def update(self, ready, odom, scan, dt, sequence, battery_level, reserve=0., trusted_pose=None,
               estimated_pose=None, retrace_target=None, heading_available=False):
        self.just_recovered = False
        started = False
        if self.exhausted:
            return WheelSpeeds(0., 0.)
        if self.phase == "tracking":
            if ready:
                self.normal_seconds += dt
                if trusted_pose is not None:
                    if self.normal_origin is None:
                        self.normal_origin = trusted_pose
                    self.normal_travel = trusted_pose.distance_to(self.normal_origin.x, self.normal_origin.y)
                self.last_trusted_pose = trusted_pose
                if self.normal_seconds >= cfg.RECOVERY_RESET_NORMAL_S and self.normal_travel >= cfg.RECOVERY_RESET_TRAVEL_M:
                    self.total_elapsed = 0.
                    self.episodes = 0
                return None
            started = True
            self.episodes += 1
            self.normal_origin = None
            self.normal_seconds = 0.
            self.normal_travel = 0.
            self.last_trusted_pose = None
            self.elapsed = 0.
            self.good = 0
            self._phase("settle")
            self.retrace_pose = estimated_pose if heading_available else None
            self.retrace_target = retrace_target if heading_available else None
            if self.retrace_pose is not None and self.retrace_target is not None:
                if self.retrace_pose.distance_to(self.retrace_target.x, self.retrace_target.y) <= cfg.RECOVERY_RETRACE_REACHED_M:
                    self.retrace_target = None
        if self.retrace_pose is not None and not started:
            heading = self.retrace_pose.theta + odom.rotation / 2
            self.retrace_pose = Pose(self.retrace_pose.x + odom.forward * math.cos(heading),
                                     self.retrace_pose.y + odom.forward * math.sin(heading),
                                     wrap_angle(self.retrace_pose.theta + odom.rotation))
        self.elapsed += dt
        self.total_elapsed += dt
        self.phase_elapsed += dt
        self.angle += abs(odom.rotation)
        self.distance += abs(odom.forward)
        if self.elapsed >= cfg.RECOVERY_RETURN_AFTER_S:
            self.request_return = True
        if self.total_elapsed >= cfg.RECOVERY_TOTAL_SECONDS:
            return self._stop("recovery_total_budget")
        if self.elapsed >= cfg.RECOVERY_MAX_SECONDS:
            return self._stop("recovery_timeout")
        if battery_level <= max(reserve, cfg.RECOVERY_MIN_BATTERY):
            return self._stop("recovery_battery_limit")
        if not ready:
            self.good = 0
        if sequence != self.last_sequence:
            self.good = self.good + 1 if ready else 0
            self.last_sequence = sequence
        if ready:
            if self.good >= cfg.RECOVERY_STABLE_MATCHES:
                self.just_recovered = True
                self._phase("tracking")
                return WheelSpeeds(0., 0.)
            return WheelSpeeds(0., 0.)
        if self.phase == "settle":
            if self.phase_elapsed >= cfg.RECOVERY_SETTLE_S:
                self._phase("retrace_view" if self.retrace_target is not None else "sweep_left")
                if self.retrace_target is not None:
                    # Do not drive back into the same unobservable frontier
                    # after an active retreat has recovered tracking.
                    self.request_return = True
            return WheelSpeeds(0., 0.)
        if self.phase == "retrace_view":
            pose, target = self.retrace_pose, self.retrace_target
            if pose.distance_to(target.x, target.y) <= cfg.RECOVERY_RETRACE_REACHED_M or self.distance >= cfg.RECOVERY_RETRACE_MAX_M:
                self._phase("verify")
                return WheelSpeeds(0., 0.)
            error = wrap_angle(math.atan2(target.y - pose.y, target.x - pose.x) - pose.theta)
            reverse = abs(error) > math.pi / 2
            if reverse:
                error = wrap_angle(error - math.pi)
            turn = max(-cfg.RECOVERY_TURN_RAD_S, min(cfg.RECOVERY_TURN_RAD_S, cfg.RECOVERY_RETRACE_TURN_GAIN * error))
            if abs(error) > cfg.RECOVERY_RETRACE_ALIGN_RAD:
                return to_wheel_speeds(0., turn)
            clearance = self.sector_clearance(scan, math.pi if reverse else 0.)
            if clearance <= cfg.RECOVERY_REAR_CLEARANCE_M:
                return self._stop("recovery_retrace_blocked")
            return to_wheel_speeds((-1 if reverse else 1) * cfg.RECOVERY_RETRACE_MPS, turn)
        if self.phase in ("sweep_left", "sweep_right", "sweep_center"):
            limit = cfg.RECOVERY_SWEEP_RAD * (2 if self.phase == "sweep_right" else 1)
            if self.angle >= limit:
                following = {"sweep_left": "sweep_right", "sweep_right": "sweep_center", "sweep_center": "backtrack"}
                self._phase(following[self.phase])
                return WheelSpeeds(0., 0.)
            sign = -1. if self.phase == "sweep_right" else 1.
            return to_wheel_speeds(0., sign * cfg.RECOVERY_TURN_RAD_S)
        if self.phase == "backtrack":
            if self.distance >= cfg.RECOVERY_BACKTRACK_M:
                self._phase("verify")
                return WheelSpeeds(0., 0.)
            if self.rear_clearance(scan) <= cfg.RECOVERY_REAR_CLEARANCE_M:
                return self._stop("recovery_rear_blocked")
            return to_wheel_speeds(-cfg.RECOVERY_BACKTRACK_MPS, 0.)
        if self.phase == "verify":
            if self.phase_elapsed >= cfg.RECOVERY_VERIFY_SECONDS:
                return self._stop("recovery_failed")
            return WheelSpeeds(0., 0.)
        return self._stop("invalid_recovery_phase")
