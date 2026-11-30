"""Encoder wheel travel for the abstract battery model, including turns."""
from robot import config as cfg


def equivalent_wheel_travel(odom):
    """Mean absolute distance travelled by the two wheels, in metres.

    Differential-drive wheel distances are d +/- rotation * axle / 2.
    Their mean absolute value is max(abs(d), abs(rotation * axle / 2)).
    This counts motor work during in-place turns and encoder slip.
    """
    return max(abs(odom.forward), abs(odom.rotation) * cfg.AXLE_LENGTH_M / 2.)
