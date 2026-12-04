"""Bound temporary map disconnections without inventing a drivable home path."""
import math
from robot import config as cfg


class ReturnRouteGuard:
    def __init__(self):
        self.last_route = math.inf
        self.missing_s = 0.
        self.waiting = False

    def update(self, route_m, wheel_distance_m, dt):
        if math.isfinite(route_m):
            self.last_route = route_m
            self.missing_s = 0.
            self.waiting = False
            return route_m
        self.missing_s += dt
        self.last_route += abs(wheel_distance_m)
        # Rescan (rotate for fresh observations) only for a short while: a robot
        # that spins until the route reappears can spin until the battery dies.
        self.waiting = self.missing_s <= cfg.HOME_ROUTE_RESCAN_S
        # For the energy estimate only: the robot can always get home by going
        # back the way it came, so the last route plus everything driven since
        # is a safe upper bound, however long the planner has no route.
        return self.last_route
