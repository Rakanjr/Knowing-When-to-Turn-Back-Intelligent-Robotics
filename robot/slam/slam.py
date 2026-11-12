"""SLAM integration point for Bhavan's particle filter and Kangbo's mapper.

The normal update(odom, scan) path remains a dead-reckoning fallback until the
particle-filter owner connects the real filter. The update_with_particles()
path is already implemented: it uses the weighted particle cloud both to
estimate the robot pose/uncertainty and to update the occupancy grid.
"""

import math

from robot import config as cfg
from robot.interfaces import (
    LidarScan, OdometryDelta, Pose, SlamModule, SlamOutput, Uncertainty,
)
from robot.slam.mapping import OccupancyGridMapper
from robot.slam.uncertainty import summarise_particles


class Slam(SlamModule):
    def __init__(self):
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.0)
        self.mapper = OccupancyGridMapper()
        self.map = self.mapper.get_map()
        self.distance = 0.0
        self.last_covariance = None
        self.particle_filter = ParticleFilter()


    def update_with_particles(self, particles, weights, scan: LidarScan) -> SlamOutput:
        """Fuse a real particle cloud into the pose estimate and occupancy map.

        Required Bhavan interface:
          particles: NumPy array (N, 3), columns [x, y, theta]
          weights:   NumPy array (N,), non-negative particle probabilities

        Weights are normalised in both the pose summariser and mapper. The map
        is updated from every particle; it is NOT updated only from the mean
        pose. The mean pose is returned for navigation/display consumers.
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

    def update(self, odom: OdometryDelta, scan: LidarScan) -> SlamOutput:
        
        particles, weights = self.particle_filter.update(odom, scan)

        return self.update_with_particles(
        particles, weights, scan
        )
    
        """Temporary compatibility path before the particle filter is ready."""
        mid_theta = self.pose.theta + odom.rotation / 2.0
        self.pose = Pose(
            self.pose.x + odom.forward * math.cos(mid_theta),
            self.pose.y + odom.forward * math.sin(mid_theta),
            self.pose.theta + odom.rotation,
        )
        self.distance += abs(odom.forward)
        self.map = self.mapper.update(scan, self.pose)
        uncertainty = Uncertainty(
            position_std=0.02 * self.distance,
            heading_std=0.01 * self.distance,
            effective_particles=float(cfg.NUM_PARTICLES),
        )
        return SlamOutput(pose=self.pose, map=self.map, uncertainty=uncertainty)
