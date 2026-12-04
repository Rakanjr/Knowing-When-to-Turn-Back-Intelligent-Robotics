"""Failure-mode checks for the SLAM-to-reserve policy."""
import math
import unittest
from unittest.mock import patch
from robot import config as cfg
from robot.battery.battery import Battery
from robot.battery.confidence import reserve_from_slam
from robot.interfaces import BatteryState, Pose, Uncertainty


class ConfidenceTests(unittest.TestCase):
    def setUp(self):
        settings = patch.multiple(cfg, RESERVE_MODE='uncertainty',
            UNCERTAINTY_BASE_RESERVE=2., UNCERTAINTY_GAIN=10., FIXED_RESERVE=5.,
            PRESET='small', BATTERY_CAPACITY=100., CHARGER_X=0., CHARGER_Y=0.)
        settings.start()
        self.addCleanup(settings.stop)

    def test_valid_spread_preserves_existing_formula(self):
        for spread, reserve in [(0., 2.), (0.1, 3.), (0.5, 7.)]:
            self.assertAlmostEqual(reserve_from_slam(Uncertainty(spread, 0., 100.)), reserve)

    def test_invalid_spread_requests_return_without_corrupting_charge(self):
        for spread in (math.nan, math.inf, -math.inf, -0.1):
            with self.subTest(spread=spread):
                battery = Battery()
                status = battery.update(0., 0., 3., Uncertainty(spread, 0., 100.), Pose(3., 0., 0.))
                self.assertEqual(status.state, BatteryState.RETURN)
                self.assertEqual(status.level, 100.)
                self.assertEqual(status.reserve, math.inf)

    def test_fixed_baseline_ignores_invalid_spread(self):
        with patch.object(cfg, 'RESERVE_MODE', 'fixed'):
            self.assertEqual(reserve_from_slam(Uncertainty(math.nan, 0., 100.)), 5.)

    def test_invalid_settings_raise_clear_error(self):
        for name in ('UNCERTAINTY_BASE_RESERVE', 'UNCERTAINTY_GAIN'):
            for value in (-1., math.nan, math.inf):
                with self.subTest(name=name, value=value), patch.object(cfg, name, value):
                    with self.assertRaises(ValueError):
                        reserve_from_slam(Uncertainty(0.1, 0., 100.))
        with patch.object(cfg, 'RESERVE_MODE', 'typo'):
            with self.assertRaises(ValueError):
                reserve_from_slam(Uncertainty(0.1, 0., 100.))
        with patch.multiple(cfg, RESERVE_MODE='fixed', FIXED_RESERVE=-1.):
            with self.assertRaises(ValueError):
                reserve_from_slam(Uncertainty(0.1, 0., 100.))

    def test_terminal_state_persists_with_invalid_spread(self):
        for state in (BatteryState.DOCKED, BatteryState.DEAD):
            battery = Battery()
            battery.state = state
            battery.level = 0. if state == BatteryState.DEAD else 5.
            before = battery.level
            status = battery.update(1., 1., 3., Uncertainty(math.nan, 0., 100.), Pose(3., 0., 0.))
            self.assertEqual(status.state, state)
            self.assertEqual(status.level, before)


if __name__ == '__main__':
    unittest.main(verbosity=2)
