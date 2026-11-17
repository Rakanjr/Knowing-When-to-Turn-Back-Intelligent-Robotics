"""Compare battery decisions on controlled inputs using current configuration.

Run from the repository root with python -m robot.battery.compare_reserves.
This experiment changes RESERVE_MODE only in memory and restores it on exit.
"""

from unittest.mock import patch

from robot import config as cfg
from robot.battery.battery import Battery
from robot.interfaces import Pose, Uncertainty


def main():
    # Experimental inputs, rather than proposed production settings.
    initial_level = 8.0
    route_home_m = 3.0
    spreads_m = (0.0, 0.1, 0.3, 0.5, 1.0)
    pose = Pose(cfg.CHARGER_X + route_home_m, cfg.CHARGER_Y, 0.0)
    print("# Controlled reserve comparison")
    print()
    print(f"Charge before decision: {initial_level} units. Route home: {route_home_m} m.")
    print("Distance and elapsed time for each decision are zero. Each row uses a new battery.")
    print(f"Drain: {cfg.DRAIN_PER_METRE} units/m and {cfg.DRAIN_PER_SECOND} units/s.")
    print(f"Return speed: {cfg.CRUISE_SPEED_MPS} m/s. Fixed reserve: {cfg.FIXED_RESERVE} units.")
    print(f"Uncertainty reserve: {cfg.UNCERTAINTY_BASE_RESERVE} + {cfg.UNCERTAINTY_GAIN} * position_std.")
    print()
    print("| Position spread (m) | Mode | Return cost | Reserve | Threshold | Decision |")
    print("|---|---|---|---|---|---|")
    for spread in spreads_m:
        uncertainty = Uncertainty(spread, 0.0, 100.0)
        for mode in ("fixed", "uncertainty"):
            with patch.object(cfg, "RESERVE_MODE", mode):
                battery = Battery()
                battery.level = initial_level
                cost = battery.needed_to_get_home(route_home_m)
                status = battery.update(0.0, 0.0, route_home_m, uncertainty, pose)
                print(
                    f"| {spread:.1f} | {mode} | {cost:.3f} | {status.reserve:.3f} | "
                    f"{cost + status.reserve:.3f} | {status.state.value} |"
                )
    print()
    print("These controlled inputs demonstrate decision sensitivity. Navigation success and")
    print("exploration coverage require integrated experiments with real planner and SLAM outputs.")


if __name__ == "__main__":
    main()
