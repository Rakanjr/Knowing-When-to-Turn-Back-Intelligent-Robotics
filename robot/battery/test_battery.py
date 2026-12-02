"""Hand-calculated battery checks. Run from the repository root:

python -m unittest robot.battery.test_battery -v

The fixture pins example values so tuning config.py cannot change the expected
answers silently. patch.multiple restores configuration after every test.
"""

import math
import unittest
from unittest.mock import patch

from robot import config as cfg
from robot.battery.battery import Battery
from robot.interfaces import BatteryState, Pose, Uncertainty


class BatteryTests(unittest.TestCase):
    def setUp(self):
        settings = patch.multiple(
            cfg, PRESET="small", BATTERY_CAPACITY=100.0,
            DRAIN_PER_METRE=0.5, DRAIN_PER_SECOND=0.01,
            CRUISE_SPEED_MPS=0.15, RESERVE_MODE="fixed",
            FIXED_RESERVE=5.0, UNCERTAINTY_BASE_RESERVE=2.0,
            UNCERTAINTY_GAIN=10.0, CHARGER_X=0.0, CHARGER_Y=0.0,
            DOCK_RADIUS_M=0.25, DOCK_DECISION_RADIUS_M=0.20,
        )
        settings.start()
        self.addCleanup(settings.stop)
        self.battery = Battery()
        self.away = Pose(3.0, 0.0, 0.0)
        self.low_uncertainty = Uncertainty(0.1, 0.0, 100.0)

    def test_initial_charge_and_low_battery_preset(self):
        self.assertEqual(self.battery.level, 100.0)
        with patch.object(cfg, "PRESET", "large_low"):
            self.assertEqual(Battery().level, 60.0)

    def test_waiting_ten_seconds_uses_point_one(self):
        status = self.battery.update(0.0, 10.0, 3.0, self.low_uncertainty, self.away)
        self.assertAlmostEqual(status.level, 99.9)

    def test_two_metres_and_ten_seconds_use_one_point_one(self):
        status = self.battery.update(2.0, 10.0, 3.0, self.low_uncertainty, self.away)
        self.assertAlmostEqual(status.level, 98.9)

    def test_splitting_motion_into_steps_preserves_drain(self):
        for _ in range(10):
            self.battery.update(0.2, 1.0, 3.0, self.low_uncertainty, self.away)
        self.assertAlmostEqual(self.battery.level, 98.9)

    def test_three_metre_return_cost_is_one_point_seven(self):
        # 3 metres costs 1.5 units; 20 seconds costs another 0.2.
        self.assertAlmostEqual(self.battery.needed_to_get_home(3.0), 1.7)
        self.assertEqual(self.battery.needed_to_get_home(0.0), 0.0)

    def test_fixed_reserve_ignores_uncertainty(self):
        for spread in (0.0, 0.1, 0.3, 0.5, 1.0):
            with self.subTest(position_std=spread):
                self.assertEqual(self.battery.reserve(Uncertainty(spread, 0.0, 100.0)), 5.0)

    def test_uncertainty_reserve_matches_hand_calculations(self):
        with patch.object(cfg, "RESERVE_MODE", "uncertainty"):
            for spread, expected in ((0.0, 2.0), (0.1, 3.0), (0.3, 5.0), (0.5, 7.0)):
                with self.subTest(position_std=spread):
                    self.assertAlmostEqual(
                        self.battery.reserve(Uncertainty(spread, 0.0, 100.0)), expected
                    )

    def test_equal_threshold_returns_and_above_explores(self):
        # Route 0 gives an exactly representable threshold of 5 units.
        for level, expected in ((5.001, BatteryState.EXPLORE), (5.0, BatteryState.RETURN)):
            with self.subTest(level=level):
                battery = Battery()
                battery.level = level
                status = battery.update(0.0, 0.0, 0.0, self.low_uncertainty, self.away)
                self.assertEqual(status.state, expected)

    def test_drain_is_applied_before_return_decision(self):
        self.battery.level = 5.1
        status = self.battery.update(0.0, 20.0, 0.0, self.low_uncertainty, self.away)
        self.assertAlmostEqual(status.level, 4.9)
        self.assertEqual(status.state, BatteryState.RETURN)

    def test_uncertainty_changes_decision_at_same_charge_and_route(self):
        high_uncertainty = Uncertainty(0.5, 0.0, 100.0)
        for mode, expected in (("fixed", BatteryState.EXPLORE), ("uncertainty", BatteryState.RETURN)):
            with self.subTest(mode=mode), patch.object(cfg, "RESERVE_MODE", mode):
                battery = Battery()
                battery.level = 8.0
                status = battery.update(0.0, 0.0, 3.0, high_uncertainty, self.away)
                self.assertEqual(status.state, expected)

    def test_return_state_persists_when_reserve_drops(self):
        self.battery.state = BatteryState.RETURN
        status = self.battery.update(0.0, 0.0, 3.0, self.low_uncertainty, self.away)
        self.assertEqual(status.state, BatteryState.RETURN)

    def test_docking_radius_boundary(self):
        for x, expected in ((0.251, BatteryState.RETURN), (0.25, BatteryState.RETURN),
                            (0.201, BatteryState.RETURN), (0.20, BatteryState.DOCKED),
                            (0.19, BatteryState.DOCKED)):
            with self.subTest(x=x):
                battery = Battery()
                battery.state = BatteryState.RETURN
                status = battery.update(0.0, 0.0, x, self.low_uncertainty, Pose(x, 0.0, 0.0))
                self.assertEqual(status.state, expected)

    def test_physical_radius_does_not_control_docking_decision(self):
        # Evaluation may check true position at 0.25 m, but the battery only
        # receives the navigation pose and must continue from 0.23 m.
        for mode in ('fixed', 'uncertainty'):
            with self.subTest(mode=mode), patch.multiple(
                    cfg, RESERVE_MODE=mode, DOCK_RADIUS_M=0.50):
                battery = Battery()
                battery.state = BatteryState.RETURN
                status = battery.update(0., 0., .23, self.low_uncertainty, Pose(.23, 0., 0.))
                self.assertEqual(status.state, BatteryState.RETURN)

    def test_decision_radius_is_configurable(self):
        for radius, expected in ((.18, BatteryState.RETURN), (.21, BatteryState.DOCKED)):
            with self.subTest(radius=radius), patch.object(cfg, 'DOCK_DECISION_RADIUS_M', radius):
                battery = Battery()
                battery.state = BatteryState.RETURN
                status = battery.update(0., 0., .19, self.low_uncertainty, Pose(.19, 0., 0.))
                self.assertEqual(status.state, expected)

    def test_empty_battery_is_clamped_to_zero(self):
        self.battery.level = 0.05
        status = self.battery.update(0.0, 10.0, 3.0, self.low_uncertainty, self.away)
        self.assertEqual(status.level, 0.0)
        self.assertEqual(status.state, BatteryState.DEAD)

    def test_terminal_states_stop_drain(self):
        for state, level in ((BatteryState.DOCKED, 4.0), (BatteryState.DEAD, 0.0)):
            with self.subTest(state=state):
                battery = Battery()
                battery.state, battery.level = state, level
                status = battery.update(2.0, 10.0, 3.0, self.low_uncertainty, self.away)
                self.assertEqual((status.state, status.level), (state, level))

    def test_missing_route_triggers_return(self):
        # Documents the current battery policy; navigation recovery needs integration testing.
        self.assertEqual(self.battery.needed_to_get_home(math.inf), math.inf)
        status = self.battery.update(0.0, 0.0, math.inf, self.low_uncertainty, self.away)
        self.assertEqual(status.state, BatteryState.RETURN)


if __name__ == "__main__":
    unittest.main(verbosity=2)
