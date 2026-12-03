"""Opt-in Webots validation faults; never installed in normal runs."""
import numpy as np
from robot.interfaces import LidarScan, Pose, wrap_angle
from robot.slam.slam import Slam


def install(kind, at_s, duration_s):
    original = Slam.update

    def update(self, odom, scan, *args, **kwargs):
        if self.sim_time_s >= at_s:
            if not getattr(self, "_test_fault_started", False):
                print(f"[test-fault] {kind} at {self.sim_time_s:.3f}s")
                self._test_fault_started = True
                if kind == "pose_jump":
                    pose = self.registration.pose
                    self.registration.pose = Pose(pose.x + .38, pose.y, wrap_angle(pose.theta + .34))
            if kind == "blackout" and self.sim_time_s < at_s + duration_s:
                scan = LidarScan(np.full_like(scan.ranges, np.nan), scan.angles,
                                 scan.min_range, scan.max_range)
        return original(self, odom, scan, *args, **kwargs)

    Slam.update = update
