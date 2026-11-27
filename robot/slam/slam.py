"""Integrated SLAM module: Bhavan's particle-filter localisation and
Kangbo's weighted occupancy-grid mapping and pose-uncertainty summary.

This is the single runtime SLAM entry point used by controllers/explorer.py:
    Slam.update(odom, scan) -> SlamOutput(pose, map, uncertainty)

Localisation order in each timestep:
    1. Bhavan's ParticleFilter predicts particles from odometry.
    2. It scores particles against the map built up to the previous timestep.
    3. It resamples if the effective particle count is low.
    4. Kangbo's uncertainty module summarises the resulting particle cloud.
    5. Kangbo's mapper integrates the current LiDAR scan from that same
       weighted particle cloud and updates the occupancy map.

The shared contract in robot/interfaces.py is unchanged.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Optional

from robot import config as cfg
from robot.interfaces import (
    LidarScan,
    OdometryDelta,
    Pose,
    SlamModule,
    SlamOutput,
    Uncertainty,
)
from robot.slam.localisation import ParticleFilter
from robot.slam.mapping import OccupancyGridMapper
from robot.slam.uncertainty import summarise_particles


# robot/slam/slam.py -> project root
ROOT = Path(__file__).resolve().parents[2]


class Slam(SlamModule):
    """Connect Bhavan's localisation output to Kangbo's occupancy mapper."""

    def __init__(self) -> None:
        # The robot starts on the charger facing +x (project world-frame rule).
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.0)

        # Kangbo's mapper owns the map object. The same object is supplied to
        # the particle filter for scan matching and updated by the mapper.
        self.mapper = OccupancyGridMapper()
        self.map = self.mapper.get_map()

        # Bhavan's actual constructor API (from localisation.py).
        self.localiser = ParticleFilter(
            num_particles=cfg.NUM_PARTICLES,
            init_pose=self.pose,
        )

        self.distance = 0.0
        self.last_covariance = None

        # Keep Bhavan's estimates for optional debugging/comparison. The final
        # SlamOutput pose/uncertainty are summarised by Kangbo's module below.
        self.last_localiser_pose: Optional[Pose] = None
        self.last_localiser_uncertainty: Optional[Uncertainty] = None

        # Bhavan's trajectory logger. The world basicTimeStep is 32 ms.
        self.step = 0
        self.sim_time_s = 0.0
        self.dt = 0.032
        self.next_log_s = 0.0
        self.log_every_s = float(getattr(cfg, "LOG_EVERY_S", 5.0))

        self.log_path = ROOT / "results" / "slam_trajectory.csv"
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_file = None
        self.writer = None
        self.fieldnames = [
            "sim_time_s",
            "est_x",
            "est_y",
            "est_theta_rad",
            "est_theta_deg",
            "pos_std_m",
            "heading_std_rad",
            "n_eff",
            "scan_match_quality",
        ]
        try:
            self.log_file = self.log_path.open("w", newline="", encoding="utf-8")
            self.writer = csv.DictWriter(self.log_file, fieldnames=self.fieldnames)
            self.writer.writeheader()
            self.log_file.flush()
        except OSError as exc:
            # Logging is auxiliary: a read-only/missing results directory must
            # not prevent the robot's SLAM loop from running.
            self.log_file = None
            self.writer = None
            print(f"[SLAM][WARNING] Could not open trajectory log: {exc}")

        print(
            f"[SLAM] ParticleFilter active with {cfg.NUM_PARTICLES} particles "
            f"at ({self.pose.x:.2f}, {self.pose.y:.2f}); "
            f"trajectory log: {self.log_path}"
        )

    def update_with_particles(
        self,
        particles,
        weights,
        scan: LidarScan,
        scan_match_quality: Optional[float] = None,
        mapping_pose: Optional[Pose] = None,
    ) -> SlamOutput:
        """Update pose, pose uncertainty and map from one particle cloud.

        Particle contract from Bhavan's ParticleFilter:
            particles: array with shape (N, 3), columns [x, y, theta]
            weights:   array with shape (N,), non-negative probabilities

        This method is also kept as a direct test hook for Kangbo's weighted
        particle mapper. The particle filter's own update() calls it through
        Slam.update() during the normal Webots run.
        """
        self.pose, uncertainty, self.last_covariance = summarise_particles(
            particles,
            weights,
            scan_match_quality=scan_match_quality,
        )

        # Use ground-truth pose for mapping in True-pose mode.
        # Otherwise, retain weighted particle mapping.
        if mapping_pose is None:
            self.map = self.mapper.update_with_particles(
                scan,
                particles,
                weights,
            )
        else:
            self.map = self.mapper.update(
                scan,
                mapping_pose,
            )

    def _log_status(self, output: SlamOutput) -> None:
        """Print periodic status and append the trajectory CSV row."""
        uncertainty = output.uncertainty

        if self.sim_time_s >= self.next_log_s:
            heading_deg = math.degrees(output.pose.theta)
            print(
                f"[SLAM] t={self.sim_time_s:6.1f}s  "
                f"pose=({output.pose.x:+.2f}, {output.pose.y:+.2f}, "
                f"{heading_deg:+.0f} deg)  "
                f"pos_std={uncertainty.position_std:.3f}m  "
                f"N_eff={uncertainty.effective_particles:.1f}"
            )
            self.next_log_s = self.sim_time_s + self.log_every_s

        if self.writer is not None and self.step % 10 == 0:
            try:
                self.writer.writerow(
                    {
                        "sim_time_s": round(self.sim_time_s, 2),
                        "est_x": round(output.pose.x, 3),
                        "est_y": round(output.pose.y, 3),
                        "est_theta_rad": round(output.pose.theta, 3),
                        "est_theta_deg": round(
                            math.degrees(output.pose.theta), 1
                        ),
                        "pos_std_m": round(uncertainty.position_std, 4),
                        "heading_std_rad": round(uncertainty.heading_std, 4),
                        "n_eff": round(uncertainty.effective_particles, 1),
                        "scan_match_quality": (
                            round(uncertainty.scan_match_quality, 4)
                            if uncertainty.scan_match_quality is not None
                            else None
                            ),
                    }
                )
                # 降低强制刷盘频率，避免 I/O 阻塞 Webots 主循环
                if self.step % 200 == 0:
                    self.log_file.flush()
            except (OSError, ValueError) as exc:
                print(f"[SLAM][WARNING] Could not write trajectory row: {exc}")
                self.writer = None

    def update(
        self,
        odom: OdometryDelta,
        scan: LidarScan,
        mapping_pose: Optional[Pose] = None,
    ) -> SlamOutput:
        """Run one PF localisation step followed by throttled occupancy-map update.

        This signature exactly matches SlamModule.update(odom, scan), so
        controllers/explorer.py does not need to change.
        """
        self.step += 1
        self.sim_time_s += self.dt
        self.distance += abs(float(odom.forward))

        # 1. 每一步都执行粒子滤波定位，保证高频位姿跟踪精度
        self.last_localiser_pose, self.last_localiser_uncertainty = (
            self.localiser.update(odom, scan, self.map)
        )

        # 2. 建图降频：第 1 步必建图，之后每 3 步（约 0.1s）建图一次；其余步仅更新位姿与不确定度
        map_interval = max(1, int(getattr(cfg, "MAP_UPDATE_INTERVAL", 3)))
        if self.step == 1 or self.step % map_interval == 0:
            output = self.update_with_particles(
                self.localiser.particles,
                self.localiser.weights,
                scan,
            )
        else:
            self.pose, uncertainty, self.last_covariance = summarise_particles(
                self.localiser.particles, self.localiser.weights
            )
            output = SlamOutput(
                pose=self.pose,
                map=self.map,
                uncertainty=uncertainty,
            )

        self._log_status(output)
        return output

    def update(self, odom: OdometryDelta, scan: LidarScan) -> SlamOutput:
        """Run one PF localisation step followed by one occupancy-map update.

        This signature exactly matches SlamModule.update(odom, scan), so
        controllers/explorer.py does not need to change.
        """
        self.step += 1
        self.sim_time_s += self.dt
        self.distance += abs(float(odom.forward))

        # Bhavan's real API takes the previous occupancy map as the third
        # argument and returns (Pose, Uncertainty), NOT (particles, weights).
        # The current particle cloud and weights are exposed as attributes on
        # the ParticleFilter instance and are consumed immediately below.
        self.last_localiser_pose, self.last_localiser_uncertainty = (
            self.localiser.update(odom, scan, self.map)
        )

        # Crucial integration: pose statistics and map evidence are both
        # computed from the same post-update/post-resampling particle cloud.
        output = self.update_with_particles(
            self.localiser.particles,
            self.localiser.weights,
            scan,
            scan_match_quality=getattr(
                self.localiser,
                "last_scan_match_quality",
                None,
            ),
            mapping_pose=mapping_pose,
        )

        self._log_status(output)
        return output

    def close(self) -> None:
        """Flush and close the optional trajectory log file."""
        if self.log_file is not None and not self.log_file.closed:
            self.log_file.flush()
            self.log_file.close()
