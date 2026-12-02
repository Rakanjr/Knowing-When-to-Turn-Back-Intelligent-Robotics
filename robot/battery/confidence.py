"""Convert SLAM position spread into a return reserve, not a probability.

SLAM owns uncertainty summarisation. position_std is the conservative maximum
of particle spread and accumulated odometry spread; when available, a
scan-to-map likelihood quality penalty is also applied. The quality
score is experimental and is not a calibrated confidence percentage.
"""
import math

from robot import config as cfg
from robot.interfaces import Uncertainty


def reserve_from_slam(uncertainty: Uncertainty) -> float:
    """Return charge reserve using the selected policy.

    Invalid position spread requests RETURN via an infinite reserve in adaptive
    mode. This cannot establish route availability or guarantee safe docking.
    Fixed mode deliberately ignores SLAM spread to preserve the baseline.
    """
    if cfg.RESERVE_MODE == 'fixed':
        reserve = cfg.FIXED_RESERVE
        if not math.isfinite(reserve) or reserve < 0:
            raise ValueError('FIXED_RESERVE must be finite and non-negative')
        return reserve
    if cfg.RESERVE_MODE != 'uncertainty':
        raise ValueError('RESERVE_MODE must be fixed or uncertainty')
    base, gain = cfg.UNCERTAINTY_BASE_RESERVE, cfg.UNCERTAINTY_GAIN
    if any(not math.isfinite(value) or value < 0 for value in (base, gain)):
        raise ValueError('Uncertainty reserve base and gain must be finite and non-negative')
    spread = uncertainty.position_std
    odometry_spread = uncertainty.odometry_position_std
    if odometry_spread is not None:
        if not math.isfinite(odometry_spread) or odometry_spread < 0:
            return math.inf
        spread = max(spread, odometry_spread)
    if not math.isfinite(spread) or spread < 0:
        return math.inf

    reserve = base + gain * spread
    scan_quality = uncertainty.scan_match_quality
    if scan_quality is None:
        return reserve
    if not math.isfinite(scan_quality) or not 0.0 <= scan_quality <= 1.0:
        return math.inf

    threshold = float(cfg.SCAN_MATCH_BAD_THRESHOLD)
    quality_gain = float(cfg.SCAN_MATCH_RESERVE_GAIN)
    if not math.isfinite(threshold) or not 0.0 < threshold <= 1.0:
        raise ValueError('SCAN_MATCH_BAD_THRESHOLD must be finite and in (0, 1]')
    if not math.isfinite(quality_gain) or quality_gain < 0.0:
        raise ValueError('SCAN_MATCH_RESERVE_GAIN must be finite and non-negative')

    bad_match = max(0.0, (threshold - scan_quality) / threshold)
    return reserve + quality_gain * bad_match
