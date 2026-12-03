"""Integrate the robot's onboard body angular rates without a world pose."""
import math
import numpy as np
from robot.interfaces import wrap_angle


class InertialHeading:
    def __init__(self):
        self.orientation = np.eye(3)
        self.heading = 0.
        self.rotation = 0.
        self.valid = False
        self.requires_reanchor = False

    def update(self, angular_rate, dt, fallback_rotation=0.):
        rate = np.asarray(angular_rate, dtype=float)
        self.valid = rate.shape == (3,) and bool(np.all(np.isfinite(rate)))
        if self.valid:
            # Webots exposes the angular rate for the completed physics step.
            # Averaging again with the previous sample adds a half-step lag.
            increment = rate * dt
        else:
            self.requires_reanchor = True
            increment = np.array([0., 0., fallback_rotation])
        angle = float(np.linalg.norm(increment))
        if angle > np.finfo(float).eps:
            x, y, z = increment / angle
            skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
            delta = np.eye(3) + math.sin(angle) * skew + (1. - math.cos(angle)) * (skew @ skew)
            self.orientation = self.orientation @ delta
        heading = math.atan2(self.orientation[1, 0], self.orientation[0, 0])
        self.rotation = wrap_angle(heading - self.heading)
        self.heading = heading
        return heading

    def reanchor(self, heading):
        """After an outage, use a trusted scan pose to resume relative heading."""
        correction = wrap_angle(heading - self.heading)
        c, s = math.cos(correction), math.sin(correction)
        self.orientation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ self.orientation
        self.heading = wrap_angle(heading)
        self.requires_reanchor = False
