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

from robot.interfaces import Pose, Uncertainty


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
) -> Tuple[Pose, Uncertainty, np.ndarray]:
    """Return weighted pose, uncertainty and 2x2 position covariance.

    position_std = sqrt(trace(covariance_xy)), in metres.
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
    position_std = math.sqrt(max(float(np.trace(covariance)), 0.0))

    # Circular standard deviation. Clamp resultant length away from zero to
    # avoid log(0); the cap at pi is an interpretable maximum heading spread.
    resultant = min(1.0, max(1e-12, math.hypot(sin_mean, cos_mean)))
    heading_std = min(math.pi, math.sqrt(max(0.0, -2.0 * math.log(resultant))))
    effective_particles = float(1.0 / np.sum(w * w))

    return (
    Pose(mean_x, mean_y, mean_theta),
    Uncertainty(
        position_std=position_std,
        heading_std=heading_std,
        effective_particles=effective_particles,
        scan_match_quality=scan_match_quality,
    ),
    covariance,
)


def effective_sample_size(weights: np.ndarray) -> float:
    w = np.asarray(weights, dtype=float)
    if w.ndim != 1 or w.size == 0:
        raise ValueError("weights must be a non-empty one-dimensional array")
    normalised = normalise_weights(w, w.size)
    return float(1.0 / np.sum(normalised * normalised))
