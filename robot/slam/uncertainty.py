"""Particle-based pose estimate and uncertainty (Kangbo Han).

Expected Bhavan particle format:
    particles: ndarray (N, 3), columns [x, y, theta]
    weights:   ndarray (N,), non-negative; need not already sum to one

This module is independent of Bhavan's not-yet-finished filter. It consumes
its output once available and returns the exact Pose / Uncertainty dataclasses
used by robot/interfaces.py.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from robot.interfaces import OdometryDelta, Pose, Uncertainty


class OdometryCovarianceTracker:
    """Propagate a dead-reckoning covariance independently of particle spread.

    This is a conservative motion-risk indicator, not a calibrated estimate of
    the true global pose error. It deliberately is not reset by particle
    resampling or a locally accepted scan registration.
    """

    def __init__(self) -> None:
        self.covariance = np.zeros((3, 3), dtype=float)

    def reset(self) -> None:
        self.covariance.fill(0.0)

    def predict(
        self, pose: Pose, odom: OdometryDelta, alpha
    ) -> np.ndarray:
        d = float(odom.forward)
        rotation = float(odom.rotation)
        if not math.isfinite(d) or not math.isfinite(rotation):
            raise ValueError("Odometry values must be finite")
        if abs(d) < 1e-6 and abs(rotation) < 1e-6:
            return self.covariance.copy()

        coefficients = np.asarray(alpha, dtype=float)
        if (coefficients.shape != (4,)
                or not np.all(np.isfinite(coefficients))
                or np.any(coefficients < 0.0)):
            raise ValueError("alpha must contain four finite non-negative values")
        a1, a2, a3, a4 = coefficients

        theta_mid = float(pose.theta) + rotation / 2.0
        c, sn = math.cos(theta_mid), math.sin(theta_mid)
        F = np.array([
            [1.0, 0.0, -d * sn],
            [0.0, 1.0,  d * c],
            [0.0, 0.0,  1.0],
        ])
        G = np.array([
            [c, -0.5 * d * sn],
            [sn, 0.5 * d * c],
            [0.0, 1.0],
        ])
        var_d = a1 * d**2 + a2 * rotation**2 + 1e-8
        var_theta = a3 * d**2 + a4 * rotation**2 + 1e-8
        Q = np.diag([var_d, var_theta])

        self.covariance = F @ self.covariance @ F.T + G @ Q @ G.T
        self.covariance = 0.5 * (self.covariance + self.covariance.T)
        return self.covariance.copy()


def normalise_weights(weights: Optional[np.ndarray], count: int) -> np.ndarray:
    if count <= 0:
        raise ValueError("At least one particle is required")
    if weights is None:
        return np.full(count, 1.0 / count, dtype=float)

    w = np.asarray(weights, dtype=float)
    if w.shape != (count,):
        raise ValueError(f"weights must have shape ({count},), got {w.shape}")
    if not np.all(np.isfinite(w)) or np.any(w < 0.0):
        raise ValueError("Particle weights must be finite and non-negative")
    total = float(np.sum(w))
    if total <= 0.0:
        raise ValueError("Particle weights must have a positive sum")
    return w / total


def summarise_particles(
    particles: np.ndarray,
    weights: Optional[np.ndarray],
    scan_match_quality: Optional[float] = None,
    motion_covariance: Optional[np.ndarray] = None,
) -> Tuple[Pose, Uncertainty, np.ndarray]:
    """Return weighted pose, uncertainty and 2x2 position covariance.

    position_std is the larger of particle spread and accumulated odometry spread.
    heading_std is the circular standard deviation, in radians.
    effective_particles = 1 / sum(normalised_weight**2).
    """
    p = np.asarray(particles, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or p.shape[0] == 0:
        raise ValueError("particles must have shape (N, 3), with N > 0")
    if not np.all(np.isfinite(p)):
        raise ValueError("Particle array contains NaN or infinity")

    w = normalise_weights(weights, p.shape[0])

    mean_x = float(np.sum(w * p[:, 0]))
    mean_y = float(np.sum(w * p[:, 1]))

    sin_mean = float(np.sum(w * np.sin(p[:, 2])))
    cos_mean = float(np.sum(w * np.cos(p[:, 2])))
    mean_theta = math.atan2(sin_mean, cos_mean)

    positions = p[:, :2]
    mean_xy = np.array([mean_x, mean_y], dtype=float)
    delta = positions - mean_xy
    covariance = (delta * w[:, None]).T @ delta
    particle_position_std = math.sqrt(max(float(np.trace(covariance)), 0.0))
    odometry_position_std = None
    odometry_heading_std = 0.0
    if motion_covariance is not None:
        motion_cov = np.asarray(motion_covariance, dtype=float)
        if motion_cov.shape != (3, 3) or not np.all(np.isfinite(motion_cov)):
            raise ValueError("motion_covariance must be a finite (3, 3) array")
        motion_cov = 0.5 * (motion_cov + motion_cov.T)
        if np.min(np.linalg.eigvalsh(motion_cov)) < -1e-8:
            raise ValueError("motion_covariance must be positive semi-definite")
        odometry_position_std = math.sqrt(
            max(float(np.trace(motion_cov[:2, :2])), 0.0)
        )
        odometry_heading_std = math.sqrt(max(float(motion_cov[2, 2]), 0.0))

    # Use the larger of the particle-cloud spread and dead-reckoning spread.
    # The two estimates share the same odometry noise source, so summing their
    # variances would double-count correlated uncertainty.
    position_std = max(
        particle_position_std, odometry_position_std or 0.0
    )

    # Circular standard deviation. Clamp resultant length away from zero to
    # avoid log(0); the cap at pi is an interpretable maximum heading spread.
    resultant = min(1.0, max(1e-12, math.hypot(sin_mean, cos_mean)))
    particle_heading_std = min(math.pi, math.sqrt(max(0.0, -2.0 * math.log(resultant))))
    heading_std = min(math.pi, max(particle_heading_std, odometry_heading_std))
    effective_particles = float(1.0 / np.sum(w * w))

    return (
        Pose(mean_x, mean_y, mean_theta),
        Uncertainty(
            position_std=position_std,
            heading_std=heading_std,
            effective_particles=effective_particles,
            scan_match_quality=scan_match_quality,
            odometry_position_std=odometry_position_std,
        ),
        covariance,
    )


def effective_sample_size(weights: np.ndarray) -> float:
    w = np.asarray(weights, dtype=float)
    if w.ndim != 1 or w.size == 0:
        raise ValueError("weights must be a non-empty one-dimensional array")
    normalised = normalise_weights(w, w.size)
    return float(1.0 / np.sum(normalised * normalised))
