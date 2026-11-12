"""Cross-module contract checks against Kangbo's reviewed uncertainty snapshot.

Run: python -m unittest robot.battery.test_particle_battery -v
Requires Git and the pinned commit (git fetch origin dev/kangbo).
Only uncertainty.py is loaded; the unfinished Slam constructor is not invoked.
All particle clouds are synthetic fixtures, not localisation measurements.
"""

from pathlib import Path
import subprocess
import types
import unittest
from unittest.mock import patch

import numpy as np

from robot import config as cfg
from robot.battery.battery import Battery
from robot.interfaces import BatteryState


UNCERTAINTY_COMMIT = "452af3ae74a8c05f836b5655006f7125db3cef23"


class ParticleBatteryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[2]
        source_path = f"{UNCERTAINTY_COMMIT}:robot/slam/uncertainty.py"
        try:
            result = subprocess.run(
                ["git", "-C", str(root), "show", source_path],
                check=True, capture_output=True, text=True, encoding="utf-8",
            )
        except (OSError, subprocess.CalledProcessError) as error:
            raise RuntimeError(
                "Cannot read the pinned uncertainty implementation. Install Git "
                "and run 'git fetch origin dev/kangbo' before these checks."
            ) from error
        # Execute the actual, pinned teammate implementation, not a copied formula.
        module = types.ModuleType("kangbo_uncertainty_snapshot")
        exec(compile(result.stdout, source_path, "exec"), module.__dict__)
        cls.summarise = staticmethod(module.summarise_particles)

    def setUp(self):
        settings = patch.multiple(
            cfg, PRESET="small", BATTERY_CAPACITY=100.0,
            DRAIN_PER_METRE=0.5, DRAIN_PER_SECOND=0.01,
            CRUISE_SPEED_MPS=0.15, RESERVE_MODE="uncertainty",
            FIXED_RESERVE=5.0, UNCERTAINTY_BASE_RESERVE=2.0,
            UNCERTAINTY_GAIN=10.0, CHARGER_X=0.0, CHARGER_Y=0.0,
            DOCK_RADIUS_M=0.25,
        )
        settings.start()
        self.addCleanup(settings.stop)

    def cloud(self, radius):
        # Four equally weighted points, all radius metres from mean (3, 0).
        return np.array([[3-radius, 0, 0], [3+radius, 0, 0],
                         [3, -radius, 0], [3, radius, 0]], dtype=float)

    def decide(self, particles, weights=None, battery=None):
        pose, uncertainty, covariance = self.summarise(particles, weights)
        if battery is None:
            battery = Battery()
            battery.level = 8.0
        status = battery.update(0.0, 0.0, 3.0, uncertainty, pose)
        return uncertainty, status

    def test_spread_increases_reserve_and_changes_decision(self):
        # Return cost is 1.7. Thresholds are 4.7 and 8.7 at charge 8.
        for radius, reserve, state in (
            (0.1, 3.0, BatteryState.EXPLORE),
            (0.5, 7.0, BatteryState.RETURN),
        ):
            with self.subTest(radius=radius):
                uncertainty, status = self.decide(self.cloud(radius))
                self.assertAlmostEqual(uncertainty.position_std, radius)
                self.assertAlmostEqual(status.reserve, reserve)
                self.assertEqual(status.state, state)

    def test_fixed_reserve_ignores_particle_spread(self):
        with patch.object(cfg, "RESERVE_MODE", "fixed"):
            for radius in (0.1, 0.5, 1.0):
                with self.subTest(radius=radius):
                    _, status = self.decide(self.cloud(radius))
                    self.assertEqual(status.reserve, 5.0)
                    self.assertEqual(status.state, BatteryState.EXPLORE)

    def test_nonuniform_weights_change_battery_decision(self):
        # Positions 2 and 4: weights 1:1 give variance 1; 9:1 give 0.36.
        particles = np.array([[2., 0., 0.], [4., 0., 0.]])
        for weights, spread, reserve, state in (
            ([1, 1], 1.0, 12.0, BatteryState.RETURN),
            ([9, 1], 0.6, 8.0, BatteryState.EXPLORE),
            ([90, 10], 0.6, 8.0, BatteryState.EXPLORE),
        ):
            with self.subTest(weights=weights):
                battery = Battery()
                battery.level = 10.0
                uncertainty, status = self.decide(particles, weights, battery)
                self.assertAlmostEqual(uncertainty.position_std, spread)
                self.assertAlmostEqual(status.reserve, reserve)
                self.assertEqual(status.state, state)

    def test_translation_preserves_spread_and_reserve(self):
        particles = self.cloud(0.5)
        translated = particles + np.array([10., -7., 0.])
        # Hold route length fixed to isolate coordinate translation from planning.
        for cloud in (particles, translated):
            uncertainty, status = self.decide(cloud)
            self.assertAlmostEqual(uncertainty.position_std, 0.5)
            self.assertAlmostEqual(status.reserve, 7.0)
            self.assertEqual(status.state, BatteryState.RETURN)

    def test_collapsed_cloud_uses_base_reserve(self):
        uncertainty, status = self.decide(self.cloud(0.0))
        self.assertEqual(uncertainty.position_std, 0.0)
        self.assertEqual(status.reserve, 2.0)
        self.assertEqual(status.state, BatteryState.EXPLORE)

    def test_return_persists_after_particle_cloud_contracts(self):
        battery = Battery()
        battery.level = 8.0
        _, first = self.decide(self.cloud(0.5), battery=battery)
        _, second = self.decide(self.cloud(0.1), battery=battery)
        self.assertEqual(first.state, BatteryState.RETURN)
        self.assertAlmostEqual(second.reserve, 3.0)
        self.assertEqual(second.state, BatteryState.RETURN)


if __name__ == "__main__":
    unittest.main(verbosity=2)
