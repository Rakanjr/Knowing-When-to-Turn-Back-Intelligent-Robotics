"""
Particle filter SLAM.

Owners: Bhavan (localisation: moving and scoring the particles),
        Kangbo (mapping: building the map, measuring uncertainty).
DUMMY VERSION: a placeholder so the loop runs from day one.
    - Pose: dead reckoning from odometry (no particles yet).
    - Map: stays all unknown.
    - Uncertainty: grows with distance driven, as a stand-in.
DECIDE (Bhavan, Kangbo): how localisation and mapping connect inside this
folder, e.g. localisation.py and mapping.py, with this class combining them.
"""

import math

from robot import config as cfg
from robot.interfaces import (
    LidarScan, OccupancyMap, OdometryDelta, Pose, SlamModule, SlamOutput,
    Uncertainty, wrap_angle,
)


class Slam(SlamModule):
    def __init__(self):
        # The robot starts on the charger facing +x.
        self.pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.0)
        self.map = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M,
                                      cfg.MAP_RESOLUTION_M,
                                      cfg.CHARGER_X, cfg.CHARGER_Y)
        self.distance = 0.0

    def update(self, odom: OdometryDelta, scan: LidarScan) -> SlamOutput:
        # Dead reckoning: move along the average heading for this step.
        mid_theta = self.pose.theta + odom.rotation / 2.0
        self.pose = Pose(
            self.pose.x + odom.forward * math.cos(mid_theta),
            self.pose.y + odom.forward * math.sin(mid_theta),
            wrap_angle(self.pose.theta + odom.rotation),
        )
        self.distance += abs(odom.forward)

        uncertainty = Uncertainty(
            position_std=0.02 * self.distance,  # placeholder: 2 cm per metre
            heading_std=0.01 * self.distance,
            effective_particles=float(cfg.NUM_PARTICLES),
        )
        return SlamOutput(pose=self.pose, map=self.map, uncertainty=uncertainty)
