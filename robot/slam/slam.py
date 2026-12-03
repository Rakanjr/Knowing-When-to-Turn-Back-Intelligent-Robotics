"""Particle-filter SLAM with registration against retained LiDAR keyframes.

Owners: Bhavan (localisation), Kangbo (mapping and uncertainty).
Wheel motion predicts pose and particles. Accepted scan registration provides
an observation-informed particle proposal and one consistent map insertion
pose. Failed tracking freezes map insertion. All references come from onboard
scans; generated-world geometry and true poses never enter this module.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Optional

import numpy as np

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
from robot.slam.registration import ScanRegistration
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

        self.registration = ScanRegistration()
        self.tracking_ok = True
        self.match_rmse = 0.
        self.match_inliers = 1.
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

        # Trajectory file logger: results/slam_trajectory.csv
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
    ) -> SlamOutput:
        """Update pose, pose uncertainty and map from one particle cloud.

        Particle contract from Bhavan's ParticleFilter:
            particles: array with shape (N, 3), columns [x, y, theta]
            weights:   array with shape (N,), non-negative probabilities

        Kept as an isolated contract test hook for the weighted mapper.
        Runtime update() inserts each accepted registered scan only once.
        """
        self.pose, uncertainty, self.last_covariance = summarise_particles(
            particles, weights
        )
        self.map = self.mapper.update_with_particles(scan, particles, weights)
        return SlamOutput(
            pose=self.pose,
            map=self.map,
            uncertainty=uncertainty,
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
                    }
                )
                # 降低强制刷盘频率，避免 I/O 阻塞 Webots 主循环
                if self.step % 200 == 0:
                    self.log_file.flush()
            except (OSError, ValueError) as exc:
                print(f"[SLAM][WARNING] Could not write trajectory row: {exc}")
                self.writer = None

    def update(self, odom: OdometryDelta, scan: LidarScan,
            mapping_pose: Optional[Pose] = None) -> SlamOutput:
        """Run one PF localisation step followed by throttled occupancy-map update.

        This signature exactly matches SlamModule.update(odom, scan), so
        controllers/explorer.py does not need to change.
        """
        self.step += 1
        self.sim_time_s += self.dt
        self.distance += abs(float(odom.forward))

        # Wheel prediction alone never commits observations to the global map.
        self.registration.predict(odom)
        particle_pose, _ = self.localiser.update(odom, scan, self.map)
        map_interval = max(1, int(getattr(cfg, "MAP_UPDATE_INTERVAL", 3)))
        if self.step == 1 or self.step % map_interval == 0:
            # Start every match from the particle filter's estimate, not from a
            # separate wheel-only track: with nothing to match for a while that track
            # can drift metres while the particles (also scored against the map)
            # stay right, and the next match would then drag the particles to it.
            # Not for the very first scan: the start pose on the charger is exact,
            # and that scan is the landmark the docking check matches against.
            if self.registration.initialised:
                self.registration.pose = particle_pose
            alignment = self.registration.align(scan)
            # Too little to match (open space) is not lost: the wheels carry on, and
            # rotating on the spot to "rescan" would only add heading error.
            self.tracking_ok = alignment.accepted or not alignment.informative
            self.match_rmse = alignment.rmse
            self.match_inliers = alignment.inlier_ratio
            if alignment.accepted:
                self.localiser.observe_alignment(alignment.pose, alignment.covariance)
                # One registered pose per scan: integrating alternative particle
                # poses into a shared map paints multiple copies of the same wall.
                if mapping_pose is None:
                    self.map = self.mapper.update(scan, alignment.pose)
            elif alignment.extends and mapping_pose is None:
                # A new area: nothing mapped to match yet. Map it from the current
                # estimate so the next scans have something to match against
                # (but don't pull the particles to this uncertain pose).
                self.map = self.mapper.update(scan, alignment.pose)
            # True-pose runs build the map from the true position instead.
            if mapping_pose is not None:
                self.map = self.mapper.update(scan, mapping_pose)
        self.pose, uncertainty, self.last_covariance = summarise_particles(
            self.localiser.particles, self.localiser.weights)
        # The particle spread stays at about a centimetre, because every accepted
        # alignment pulls the particles together, so it can't warn that the map
        # itself has drifted. Report the registration's accumulated uncertainty
        # instead: it grows with wheel motion and only comes down when the robot
        # recognises somewhere it has been before with more certainty.
        accumulated = self.registration.covariance
        uncertainty = Uncertainty(
            position_std=math.sqrt(max(float(np.trace(accumulated[:2, :2])), 0.)),
            heading_std=math.sqrt(max(float(accumulated[2, 2]), 0.)),
            effective_particles=uncertainty.effective_particles)
        self.last_localiser_pose = self.pose
        self.last_localiser_uncertainty = uncertainty
        output = SlamOutput(self.pose, self.map, uncertainty)

        self._log_status(output)
        return output

    def close(self) -> None:
        """Flush and close the optional trajectory log file."""
        if self.log_file is not None and not self.log_file.closed:
            self.log_file.flush()
            self.log_file.close()
