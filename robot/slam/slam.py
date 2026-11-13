"""
Particle filter SLAM.

Owners: Bhavan (localisation: moving and scoring the particles),
        Kangbo (mapping: building the map, measuring uncertainty).
Connects Bhavan's ParticleFilter localization with Kangbo's grid mapping.
"""

import csv
import math
from pathlib import Path

from robot import config as cfg
from robot.interfaces import (
    LidarScan, OccupancyMap, OdometryDelta, Pose, SlamModule, SlamOutput,
)
from robot.slam.localisation import ParticleFilter

ROOT = Path(__file__).resolve().parents[2]


class Slam(SlamModule):
    def __init__(self):
        # The robot starts on the charger facing +x.
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.0)
        self.map = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M,
                                      cfg.MAP_RESOLUTION_M,
                                      cfg.CHARGER_X, cfg.CHARGER_Y)
        self.localiser = ParticleFilter(num_particles=cfg.NUM_PARTICLES, init_pose=self.pose)

        # Simulation tracking and periodic logging
        self.step = 0
        self.sim_time_s = 0.0
        self.dt = 0.032  # standard basicTimeStep (32 ms)
        self.next_log_s = 0.0
        self.log_every_s = getattr(cfg, "LOG_EVERY_S", 5.0)

        # Trajectory file logger: results/slam_trajectory.csv
        self.log_path = ROOT / "results" / "slam_trajectory.csv"
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            self.log_file = open(self.log_path, "w", newline="")
            self.fieldnames = [
                "sim_time_s", "est_x", "est_y", "est_theta_rad", "est_theta_deg",
                "pos_std_m", "heading_std_rad", "n_eff"
            ]
            self.writer = csv.DictWriter(self.log_file, fieldnames=self.fieldnames)
            self.writer.writeheader()
            self.log_file.flush()
        except Exception:
            self.log_file = None
            self.writer = None

        print(f"[SLAM] ParticleFilter active with {cfg.NUM_PARTICLES} particles at "
              f"({self.pose.x:.2f}, {self.pose.y:.2f}) -> Logging to results/slam_trajectory.csv")

    def update(self, odom: OdometryDelta, scan: LidarScan) -> SlamOutput:
        self.step += 1
        self.sim_time_s += self.dt

        # Localisation: predict with odometry, score lidar against map, resample
        self.pose, uncertainty = self.localiser.update(odom, scan, self.map)

        # Mapping: Kangbo's mapping update will integrate here to update self.map

        # Periodic console status output
        if self.sim_time_s >= self.next_log_s:
            deg = math.degrees(self.pose.theta)
            print(f"[SLAM] t={self.sim_time_s:6.1f}s  pose=({self.pose.x:+.2f}, {self.pose.y:+.2f}, {deg:+.0f}°)  "
                  f"pos_std={uncertainty.position_std:.3f}m  N_eff={uncertainty.effective_particles:.1f}")
            self.next_log_s = self.sim_time_s + self.log_every_s

        # Record trajectory row every 10 steps (~0.32 s)
        if self.writer is not None and (self.step % 10 == 0):
            try:
                self.writer.writerow({
                    "sim_time_s": round(self.sim_time_s, 2),
                    "est_x": round(self.pose.x, 3),
                    "est_y": round(self.pose.y, 3),
                    "est_theta_rad": round(self.pose.theta, 3),
                    "est_theta_deg": round(math.degrees(self.pose.theta), 1),
                    "pos_std_m": round(uncertainty.position_std, 4),
                    "heading_std_rad": round(uncertainty.heading_std, 4),
                    "n_eff": round(uncertainty.effective_particles, 1),
                })
                self.log_file.flush()
            except Exception:
                pass

        return SlamOutput(pose=self.pose, map=self.map, uncertainty=uncertainty)


