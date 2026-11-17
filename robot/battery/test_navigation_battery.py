"""Pinned teammate modules with synthetic scans/maps; no Webots required.

Run: python -m unittest robot.battery.test_navigation_battery -v
Fetch origin first. These historical contract tests do not test live SLAM.
"""
import math
from pathlib import Path
import subprocess
import types
import unittest
from unittest.mock import patch

import numpy as np
from robot import config as cfg
from robot.battery.battery import Battery
from robot.interfaces import BatteryState, Pose, Uncertainty, OccupancyMap, LidarScan, OdometryDelta


def snapshot(commit, path):
    root = Path(__file__).resolve().parents[2]
    try:
        source = subprocess.run(['git', '-C', str(root), 'show', f'{commit}:{path}'],
                                capture_output=True, text=True, encoding='utf-8', check=True).stdout
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError('Git and pinned teammate history required; run git fetch origin') from exc
    module = types.ModuleType('battery_contract_snapshot')
    exec(compile(source, f'{commit}:{path}', 'exec'), module.__dict__)
    return module


def route_length(cmap, path):
    # Test-only adapter: empty search output means unavailable, not zero metres.
    if not path:
        return math.inf
    return sum(math.dist(a, b) for a, b in zip(path, path[1:])) * cmap.resolution


class NavigationBatteryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pf_class = snapshot('8d133a5', 'robot/slam/localisation.py').ParticleFilter
        cls.summarise = staticmethod(snapshot('d5f17eb', 'robot/slam/uncertainty.py').summarise_particles)
        cls.search = staticmethod(snapshot('d22daf7', 'robot/planning/search.py').search)

    def setUp(self):
        settings = patch.multiple(cfg, PRESET='small', BATTERY_CAPACITY=100.,
            DRAIN_PER_METRE=0.5, DRAIN_PER_SECOND=0.01, CRUISE_SPEED_MPS=0.15,
            RESERVE_MODE='fixed', FIXED_RESERVE=5., UNCERTAINTY_BASE_RESERVE=2.,
            UNCERTAINTY_GAIN=10., CHARGER_X=0., CHARGER_Y=0., DOCK_RADIUS_M=0.25)
        settings.start()
        self.addCleanup(settings.stop)
        rng = np.random.get_state()
        self.addCleanup(np.random.set_state, rng)
        np.random.seed(100)

    def decide(self, length, charge=8., uncertainty=None, pose=None):
        battery = Battery()
        battery.level = charge
        return battery.update(0., 0., length, uncertainty or Uncertainty(0., 0., 100.),
                              pose or Pose(3., 0., 0.))

    def test_particle_filter_motion_output_drives_reserve(self):
        pf = self.pf_class(num_particles=64, init_pose=Pose(3., 0., 0.))
        scan = LidarScan(np.full(8, np.inf), np.linspace(-math.pi, math.pi, 8), 0.1, 3.5)
        grid = OccupancyMap.blank(10., 10., 0.1)
        with patch.object(cfg, 'RESERVE_MODE', 'uncertainty'):
            for _ in range(10):
                pf_pose, pf_uncertainty = pf.update(OdometryDelta(0.1, 0.01), scan, grid)
                pose, uncertainty, _ = self.summarise(pf.particles, pf.weights)
                self.assertTrue(math.isfinite(uncertainty.position_std))
                self.assertGreater(uncertainty.position_std, 0.)
                self.assertAlmostEqual(uncertainty.position_std, pf_uncertainty.position_std)
                self.assertAlmostEqual(pose.x, pf_pose.x)
                reserve = 2. + 10. * uncertainty.position_std
                for delta, expected in ((-0.01, BatteryState.RETURN), (0.01, BatteryState.EXPLORE)):
                    status = self.decide(3., 1.7 + reserve + delta, uncertainty, pose)
                    self.assertAlmostEqual(status.reserve, reserve)
                    self.assertEqual(status.state, expected)

    def test_particle_filter_scan_scoring_reaches_battery(self):
        pf = self.pf_class(num_particles=4, init_pose=Pose(3., 0., 0.))
        # Controlled two-cluster hypothesis: only x=2 aligns a 1 m beam with wall x=3.
        pf.particles = np.array([[2., 0., 0.], [2., 0., 0.], [4., 0., 0.], [4., 0., 0.]])
        grid = OccupancyMap(np.zeros((9, 9)), 1., -0.5, -4.5)
        grid.grid[:, 3] = 1.
        scan = LidarScan(np.array([1.]), np.array([0.]), 0.1, 3.5)
        pf.update(OdometryDelta(0., 0.), scan, grid)
        self.assertGreater(pf.weights[:2].sum(), pf.weights[2:].sum())
        pose, uncertainty, _ = self.summarise(pf.particles, pf.weights)
        # Likelihoods 1 and 0.1 give cluster weights 10/11 and 1/11.
        spread = math.sqrt(40.) / 11.
        self.assertAlmostEqual(uncertainty.position_std, spread)
        with patch.object(cfg, 'RESERVE_MODE', 'uncertainty'):
            status = self.decide(3., 9., uncertainty, pose)
            self.assertAlmostEqual(status.reserve, 2. + 10. * spread)
            self.assertEqual(status.state, BatteryState.RETURN)

    def test_astar_detour_changes_return_decision(self):
        cmap = OccupancyMap(np.zeros((7, 7)), 1., 0., 0.)
        cost = np.ones((7, 7))
        cost[:5, 3] = np.inf
        start, home = (1, 1), (1, 5)
        path, _ = self.search(cmap, cost, start, {home}, target=home)
        self.assertEqual((path[0], path[-1]), (start, home))
        self.assertTrue(all(np.isfinite(cost[cell]) for cell in path))
        length = route_length(cmap, path)
        self.assertGreater(length, 8.)
        self.assertEqual(self.decide(4.).state, BatteryState.EXPLORE)
        self.assertEqual(self.decide(length).state, BatteryState.RETURN)

    def test_search_penalty_is_not_physical_distance(self):
        cmap = OccupancyMap(np.zeros((1, 5)), 0.5, 0., 0.)
        path, score = self.search(cmap, np.full((1, 5), 3.), (0, 0), {(0, 4)}, target=(0, 4))
        length = route_length(cmap, path)
        self.assertAlmostEqual(length, 2.)
        self.assertAlmostEqual(score, 6.)
        self.assertAlmostEqual(Battery().needed_to_get_home(length), 17. / 15.)
        self.assertEqual(self.decide(length, 7.).state, BatteryState.EXPLORE)
        self.assertEqual(self.decide(score, 7.).state, BatteryState.RETURN)

    def test_unreachable_and_already_home_are_distinct(self):
        cmap = OccupancyMap(np.zeros((3, 3)), 1., 0., 0.)
        cost = np.ones((3, 3))
        cost[1, :] = np.inf
        path, score = self.search(cmap, cost, (0, 0), {(2, 0)}, target=(2, 0))
        self.assertEqual(path, [])
        self.assertTrue(math.isinf(score))
        self.assertTrue(math.isinf(route_length(cmap, path)))
        self.assertEqual(self.decide(route_length(cmap, path), 100.).state, BatteryState.RETURN)
        path, _ = self.search(cmap, cost, (0, 0), {(0, 0)}, target=(0, 0))
        self.assertEqual(route_length(cmap, path), 0.)


if __name__ == '__main__':
    unittest.main(verbosity=2)
