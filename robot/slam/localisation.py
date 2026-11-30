"""
Particle Filter Localisation.

Owner: Bhavan Thota (robot/slam/localisation.py).
Provides the ParticleFilter class for tracking the robot's pose and estimating
pose uncertainty using an odometry motion model, likelihood field sensor model,
and low-variance resampling.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from robot import config as cfg
from robot.interfaces import (
    LidarScan, OccupancyMap, OdometryDelta, Pose, Uncertainty, wrap_angle,
)


class ParticleFilter:
    """Monte Carlo Localization (MCL) particle filter for differential-drive robot.

    Tracks 2D pose (x, y, theta) and maintains an ensemble of weighted particles.
    """

    def __init__(
        self,
        num_particles: int = cfg.NUM_PARTICLES,
        init_pose: Optional[Pose] = None,
        alpha: Tuple[float, float, float, float] = (0.05, 0.02, 0.02, 0.05),
    ):
        """Initialize the particle filter.

        Args:
            num_particles: Number of particles to maintain.
            init_pose: Initial robot pose (defaults to charger location).
            alpha: Odometry noise coefficients (alpha1, alpha2, alpha3, alpha4).
                   alpha1: trans noise from trans
                   alpha2: trans noise from rot
                   alpha3: rot noise from trans
                   alpha4: rot noise from rot
        """
        self.num_particles = num_particles
        self.alpha = alpha

        # State matrix: shape (N, 3) where columns are [x, y, theta]
        self.particles = np.zeros((self.num_particles, 3), dtype=np.float64)
        self.weights = np.full(self.num_particles, 1.0 / self.num_particles, dtype=np.float64)
        self._has_obstacles = False

        if init_pose is None:
            init_pose = Pose(cfg.CHARGER_X, cfg.CHARGER_Y, 0.0)

        # Initialize particles tightly around starting pose
        self.reset(init_pose)

    def reset(self, pose: Pose, pos_noise: float = 0.01, theta_noise: float = 0.01) -> None:
        """Reset all particles around a specified pose with small initial jitter."""
        self.particles[:, 0] = pose.x + np.random.normal(0.0, pos_noise, self.num_particles)
        self.particles[:, 1] = pose.y + np.random.normal(0.0, pos_noise, self.num_particles)
        thetas = pose.theta + np.random.normal(0.0, theta_noise, self.num_particles)
        self.particles[:, 2] = np.arctan2(np.sin(thetas), np.cos(thetas))
        self.weights.fill(1.0 / self.num_particles)
        self._has_obstacles = False

    def predict(self, odom: OdometryDelta) -> None:
        """Sample odometry motion model to propagate particles.

        Uses differential-drive motion kinematics with noise proportional
        to forward translation and rotation.
        """
        d = odom.forward
        rot = odom.rotation

        # If robot hasn't moved, skip motion update
        if abs(d) < 1e-6 and abs(rot) < 1e-6:
            return

        a1, a2, a3, a4 = self.alpha
        std_d = math.sqrt(a1 * (d ** 2) + a2 * (rot ** 2) + 1e-8)
        std_rot = math.sqrt(a3 * (d ** 2) + a4 * (rot ** 2) + 1e-8)

        # Perturbed movements per particle
        noisy_d = d + np.random.normal(0.0, std_d, self.num_particles)
        noisy_rot = rot + np.random.normal(0.0, std_rot, self.num_particles)

        # Propagate using mid-heading kinematics
        mid_theta = self.particles[:, 2] + noisy_rot / 2.0
        self.particles[:, 0] += noisy_d * np.cos(mid_theta)
        self.particles[:, 1] += noisy_d * np.sin(mid_theta)

        new_theta = self.particles[:, 2] + noisy_rot
        self.particles[:, 2] = np.arctan2(np.sin(new_theta), np.cos(new_theta))

    def update_weights(self, scan: LidarScan, occ_map: OccupancyMap) -> None:
        """Score particles against the OccupancyMap using a Likelihood Field model.

        Subsamples lidar beams using cfg.SCAN_BEAM_STEP and checks hit cells.
        If the map has no mapped obstacles yet, weighting is skipped to prevent
        premature particle collapse.
        """
        # Downsample lidar beams
        step = getattr(cfg, "SCAN_BEAM_STEP", 4)
        ranges = scan.ranges[::step]
        angles = scan.angles[::step]

        # Valid range mask
        valid = np.isfinite(ranges) & (ranges >= scan.min_range) & (ranges <= scan.max_range)
        if not np.any(valid):
            return

        ranges = ranges[valid]
        angles = angles[valid]

        occupied_threshold = getattr(cfg, "OCC_OCCUPIED_MIN", 0.65)

        # Check if the map has at least some mapped occupied cells (cached once true)
        if occ_map.grid is None:
            return
        if not self._has_obstacles:
            if np.sum(occ_map.grid >= occupied_threshold) < 5:
                return
            self._has_obstacles = True

        grid = occ_map.grid
        rows, cols = grid.shape
        res = occ_map.resolution
        origin_x = occ_map.origin_x
        origin_y = occ_map.origin_y

        # Vectorized endpoint projection:
        # shape of particles: (N, 3), shape of beams: (K,)
        # p_theta: (N, 1), angles: (1, K)
        # total_angles: (N, K)
        p_x = self.particles[:, 0:1]
        p_y = self.particles[:, 1:2]
        p_theta = self.particles[:, 2:3]

        offset_x = cfg.LIDAR_OFFSET_X_M
        offset_y = cfg.LIDAR_OFFSET_Y_M
        sensor_x = p_x + offset_x * np.cos(p_theta) - offset_y * np.sin(p_theta)
        sensor_y = p_y + offset_x * np.sin(p_theta) + offset_y * np.cos(p_theta)
        total_angles = p_theta + cfg.LIDAR_YAW_RAD + angles[None, :]
        endpoints_x = sensor_x + ranges[None, :] * np.cos(total_angles)
        endpoints_y = sensor_y + ranges[None, :] * np.sin(total_angles)

        # Convert endpoints to cell indices
        cell_cols = np.floor((endpoints_x - origin_x) / res).astype(np.int32)
        cell_rows = np.floor((endpoints_y - origin_y) / res).astype(np.int32)

        in_bounds = (cell_rows >= 0) & (cell_rows < rows) & (cell_cols >= 0) & (cell_cols < cols)

        # Safe indexing into grid (clip out-of-bound coords for array indexing)
        safe_rows = np.clip(cell_rows, 0, rows - 1)
        safe_cols = np.clip(cell_cols, 0, cols - 1)
        sampled_cells = grid[safe_rows, safe_cols]

        # Likelihood field scoring:
        # Direct hit on occupied cell: high probability
        # Out-of-bounds or free/unknown cell: lower baseline
        z_hit = 0.90
        z_rand = 0.10

        # Hits where cell is occupied and in bounds
        is_hit = in_bounds & (sampled_cells >= occupied_threshold)

        # Fast 1-cell neighbor check (3x3 dilation approximation for slightly offset endpoints)
        # Check adjacent cells: up, down, left, right
        is_near = np.zeros_like(is_hit, dtype=bool)
        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr = np.clip(cell_rows + dr, 0, rows - 1)
            nc = np.clip(cell_cols + dc, 0, cols - 1)
            is_near |= (grid[nr, nc] >= occupied_threshold)
        is_near &= in_bounds & (~is_hit)

        probs = np.full(is_hit.shape, z_rand, dtype=np.float64)
        probs[is_near] = 0.5 * z_hit + z_rand
        probs[is_hit] = z_hit + z_rand

        # Adjacent beams are correlated. Average their log scores so changing
        # beam count cannot arbitrarily sharpen the posterior and collapse it.
        log_scores = np.mean(np.log(probs), axis=1)

        # Combine with current particle weights
        log_weights = np.log(self.weights + 1e-300) + log_scores
        log_weights -= np.max(log_weights)  # numeric stability
        weights = np.exp(log_weights)
        total_w = np.sum(weights)

        if total_w > 0 and np.isfinite(total_w):
            self.weights = weights / total_w
        else:
            self.weights.fill(1.0 / self.num_particles)

    def observe_alignment(self, pose: Pose, covariance: np.ndarray) -> None:
        """Fuse an accepted scan-registration pose with the particle cloud.

        A measurement proposal keeps support near a recovered scan pose after
        wheel slip; the remaining particles retain the motion/map hypothesis.
        """
        count = max(1, round(self.num_particles * cfg.REG_PROPOSAL_FRACTION))
        proposal = np.random.multivariate_normal(
            [pose.x, pose.y, pose.theta], covariance, size=count)
        self.particles[:count] = proposal
        self.particles[:, 2] = np.arctan2(np.sin(self.particles[:, 2]),
                                         np.cos(self.particles[:, 2]))
        self.weights *= 1. - cfg.REG_PROPOSAL_FRACTION
        self.weights[:count] = cfg.REG_PROPOSAL_FRACTION / count
        error = self.particles - [pose.x, pose.y, pose.theta]
        error[:, 2] = np.arctan2(np.sin(error[:, 2]), np.cos(error[:, 2]))
        squared = np.einsum('ni,ij,nj->n', error, np.linalg.inv(covariance), error)
        likelihood = np.exp(-.5 * (squared - squared.min()))
        self.weights *= likelihood
        self.weights /= self.weights.sum()
        self.resample()

    def resample(self) -> None:
        """Low-variance (systematic) resampling when effective particles is low."""
        n_eff = self.effective_particles()
        if n_eff >= self.num_particles / 2.0:
            return

        n = self.num_particles
        positions = (np.random.rand() + np.arange(n)) / n
        indexes = np.zeros(n, dtype=np.int32)
        cumsum = np.cumsum(self.weights)

        i, j = 0, 0
        while i < n:
            if positions[i] < cumsum[j]:
                indexes[i] = j
                i += 1
            else:
                j += 1

        self.particles = self.particles[indexes].copy()
        self.weights.fill(1.0 / n)

    def effective_particles(self) -> float:
        """Compute effective particle count N_eff = 1 / sum(w_i^2)."""
        sq_sum = np.sum(self.weights ** 2)
        if sq_sum <= 0 or not np.isfinite(sq_sum):
            return 1.0
        return float(1.0 / sq_sum)

    def get_estimate(self) -> Tuple[Pose, Uncertainty]:
        """Compute the estimated pose and uncertainty from the particle ensemble.

        Returns:
            Pose: Weighted mean position and circular mean heading.
            Uncertainty: Position std (m), heading std (rad), and effective particles.
        """
        w = self.weights

        # Weighted spatial mean
        mean_x = float(np.sum(w * self.particles[:, 0]))
        mean_y = float(np.sum(w * self.particles[:, 1]))

        # Weighted circular mean for heading
        sin_sum = np.sum(w * np.sin(self.particles[:, 2]))
        cos_sum = np.sum(w * np.cos(self.particles[:, 2]))
        mean_theta = float(math.atan2(sin_sum, cos_sum))

        # Position spread (standard deviation in metres)
        dx = self.particles[:, 0] - mean_x
        dy = self.particles[:, 1] - mean_y
        pos_var = float(np.sum(w * (dx ** 2 + dy ** 2)))
        pos_std = math.sqrt(max(0.0, pos_var))

        # Heading spread (circular standard deviation in radians)
        r = math.hypot(cos_sum, sin_sum)
        r = min(1.0, max(0.0, r))
        # Mardia & Jupp circular dispersion measure sqrt(2 * (1 - R))
        heading_std = math.sqrt(max(0.0, 2.0 * (1.0 - r)))

        uncertainty = Uncertainty(
            position_std=pos_std,
            heading_std=heading_std,
            effective_particles=self.effective_particles(),
        )
        return Pose(x=mean_x, y=mean_y, theta=mean_theta), uncertainty

    def update(
        self,
        odom: OdometryDelta,
        scan: LidarScan,
        occ_map: OccupancyMap,
    ) -> Tuple[Pose, Uncertainty]:
        """Full localization update step: predict -> update weights -> resample -> estimate."""
        self.predict(odom)
        self.update_weights(scan, occ_map)
        self.resample()
        return self.get_estimate()

