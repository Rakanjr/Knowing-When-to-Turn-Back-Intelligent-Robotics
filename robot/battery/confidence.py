"""Convert SLAM position spread into a return reserve, not a probability.

SLAM owns particle summarisation. This battery-side policy consumes its
position_std in metres; it does not invent a calibrated confidence percentage.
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
    if not math.isfinite(spread) or spread < 0:
        return math.inf
    scan_quality = uncertainty.scan_match_quality
    if scan_quality is None:
        return base + gain * spread
    if not math.isfinite(scan_quality):
        return math.inf
    bad_match = max(
        0.0,
        (cfg.SCAN_MATCH_BAD_THRESHOLD - scan_quality)
        / cfg.SCAN_MATCH_BAD_THRESHOLD,
        )
    return (
        base
        + gain * spread
        + cfg.SCAN_MATCH_RESERVE_GAIN * bad_match
        )
