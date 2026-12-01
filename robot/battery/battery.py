"""
Battery model and the turn-back decision.

Owner: Yuhao.
DRAFT VERSION: a simple working placeholder so the loop runs from day one.
    - Drains with distance driven and with time.
    - Turns back when: level <= energy needed to get home + reserve.
    - Reserve is fixed (baseline) or grows with position uncertainty (ours).
To do: decide units and values, refine the "energy needed to get home"
estimate, and anything else the method needs.
"""

import math

from robot import config as cfg
from robot.battery.confidence import reserve_from_slam
from robot.battery.return_energy import planned_turn_radians, turn_energy
from robot.interfaces import BatteryModule, BatteryState, BatteryStatus, Pose, Uncertainty


class Battery(BatteryModule):
    def __init__(self):
        fraction = cfg.PRESETS[cfg.PRESET]["battery_fraction"]
        self.level = cfg.BATTERY_CAPACITY * fraction
        self.state = BatteryState.EXPLORE
        self.return_turn_radians = 0.0

    def reserve(self, uncertainty: Uncertainty) -> float:
        return reserve_from_slam(uncertainty)

    def set_return_path(self, pose: Pose, path_home) -> None:
        """Refresh turn prediction without changing the shared update interface.

        Preserve the last angular estimate during a missing-route rescan, just
        as the controller's route guard preserves its last distance estimate.
        A missing route is not made navigable by this energy estimate.
        """
        if path_home:
            self.return_turn_radians = planned_turn_radians(pose, path_home)

    def needed_to_get_home(self, route_home_m: float) -> float:
        if math.isinf(route_home_m):
            return math.inf  # DECIDE: no route found -> head back now?
        time_home = route_home_m / cfg.CRUISE_SPEED_MPS
        return (route_home_m * cfg.DRAIN_PER_METRE + time_home * cfg.DRAIN_PER_SECOND
                + turn_energy(self.return_turn_radians))

    def update(self, distance_m: float, dt: float, route_home_m: float,
               uncertainty: Uncertainty, pose: Pose) -> BatteryStatus:
        reserve = self.reserve(uncertainty)

        if self.state in (BatteryState.DOCKED, BatteryState.DEAD):
            return BatteryStatus(self.state, self.level, reserve)

        self.level -= distance_m * cfg.DRAIN_PER_METRE + dt * cfg.DRAIN_PER_SECOND

        if self.level <= 0.0:
            self.level = 0.0
            self.state = BatteryState.DEAD
        elif (self.state == BatteryState.RETURN
              and pose.distance_to(cfg.CHARGER_X, cfg.CHARGER_Y) <= cfg.DOCK_DECISION_RADIUS_M):
            self.state = BatteryState.DOCKED
        elif (self.state == BatteryState.EXPLORE
              and self.level <= self.needed_to_get_home(route_home_m) + reserve):
            self.state = BatteryState.RETURN

        return BatteryStatus(self.state, self.level, reserve)
