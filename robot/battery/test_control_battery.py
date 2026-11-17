"""Offline control/odometry/battery contracts using ideal wheel integration.

Run with python -m unittest robot.battery.test_control_battery -v.
Requires fetched Git history. No Webots physics, slip or localisation is tested.
"""
import math
import unittest
from unittest.mock import patch

import numpy as np
from robot import config as cfg
from robot.battery.battery import Battery
from robot.battery.test_navigation_battery import snapshot
from robot.interfaces import BatteryState, LidarScan, Pose, Uncertainty

CONTROL_COMMIT = 'aab189426f1afe9ff646c467d71653027f2aef60'


class ControlBatteryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.controller_class = snapshot(CONTROL_COMMIT, 'robot/control/controller.py').Controller
        cls.odometry_class = snapshot(CONTROL_COMMIT, 'robot/control/odometry.py').Odometry

    def setUp(self):
        settings = patch.multiple(cfg, PRESET='small', BATTERY_CAPACITY=100.,
            DRAIN_PER_METRE=0.5, DRAIN_PER_SECOND=0.01, CRUISE_SPEED_MPS=0.15,
            RESERVE_MODE='fixed', FIXED_RESERVE=5., CHARGER_X=0., CHARGER_Y=0.,
            DOCK_RADIUS_M=0.25, WHEEL_RADIUS_M=0.033, AXLE_LENGTH_M=0.160,
            MAX_WHEEL_SPEED=6.67, MAX_TURN_RATE=1.5, WAYPOINT_REACHED_M=0.15,
            LOOKAHEAD_M=0.30, OBSTACLE_STOP_M=0.20, WANDER_TURN_M=0.40)
        settings.start()
        self.addCleanup(settings.stop)
        self.uncertainty = Uncertainty(0.1, 0., 100.)
        self.pose = Pose(3., 0., 0.)

    def scan(self, front=math.inf):
        return LidarScan(np.array([front, math.inf, math.inf]),
                         np.array([0., math.pi/2, -math.pi/2]), 0.1, 3.5)

    def move(self, speeds, dt):
        # Ideal synthetic encoder increments, not measured robot motion.
        odom = self.odometry_class()
        odom.reset(0., 0.)
        return odom.update(speeds.left * dt, speeds.right * dt)

    def test_forward_control_to_distance_and_time_drain(self):
        speeds = self.controller_class().update(self.pose, [(4., 0.)], self.scan())
        delta = self.move(speeds, 10.)
        self.assertAlmostEqual(delta.forward, 1.5)
        self.assertAlmostEqual(delta.rotation, 0.)
        status = Battery().update(abs(delta.forward), 10., 3., self.uncertainty, self.pose)
        self.assertAlmostEqual(status.level, 99.15)

    def test_reverse_encoder_motion_still_consumes_charge(self):
        odom = self.odometry_class()
        odom.reset(7., 7.)
        delta = odom.update(7. - 1./0.033, 7. - 1./0.033)
        self.assertAlmostEqual(delta.forward, -1.)
        # Match explorer.py's abs(odom.forward) contract, not signed travel.
        status = Battery().update(abs(delta.forward), 10., 3., self.uncertainty, self.pose)
        self.assertAlmostEqual(status.level, 99.4)

    def test_target_behind_turns_in_place_and_uses_time_charge(self):
        speeds = self.controller_class().update(self.pose, [(0., 0.)], self.scan())
        delta = self.move(speeds, 2.)
        self.assertAlmostEqual(delta.forward, 0.)
        self.assertGreater(abs(delta.rotation), 0.)
        status = Battery().update(abs(delta.forward), 2., 3., self.uncertainty, self.pose)
        self.assertAlmostEqual(status.level, 99.98)

    def test_close_obstacle_turns_without_distance_charge(self):
        speeds = self.controller_class().update(self.pose, [(4., 0.)], self.scan(0.15))
        delta = self.move(speeds, 2.)
        self.assertAlmostEqual(delta.forward, 0.)
        self.assertGreater(abs(delta.rotation), 0.)
        status = Battery().update(abs(delta.forward), 2., 3., self.uncertainty, self.pose)
        self.assertAlmostEqual(status.level, 99.98)

    def test_slow_approach_costs_more_time_for_same_distance(self):
        speeds = self.controller_class().update(Pose(0.2, 0., math.pi), [(0., 0.)], self.scan())
        delta = self.move(speeds, 1.)
        self.assertAlmostEqual(delta.forward, 0.1)
        battery = Battery()
        predicted = battery.needed_to_get_home(delta.forward)
        status = battery.update(abs(delta.forward), 1., 3., self.uncertainty, self.pose)
        actual = 100. - status.level
        self.assertAlmostEqual(actual, 0.06)
        self.assertGreater(actual, predicted)

    def test_missing_route_returns_but_controller_still_moves(self):
        # Regression record of an unresolved integration hazard, NOT desired recovery.
        battery = Battery()
        first = battery.update(0., 0., math.inf, self.uncertainty, self.pose)
        self.assertEqual(first.state, BatteryState.RETURN)
        speeds = self.controller_class().update(self.pose, [], self.scan())
        delta = self.move(speeds, 1.)
        self.assertGreater(delta.forward, 0.)
        second = battery.update(abs(delta.forward), 1., math.inf, self.uncertainty, self.pose)
        self.assertEqual(second.state, BatteryState.RETURN)
        self.assertAlmostEqual(second.level, 99.915)

    def test_docking_radius_precedes_controller_final_stop(self):
        battery = Battery()
        battery.state = BatteryState.RETURN
        pose = Pose(0.2, 0., math.pi)
        status = battery.update(0., 0., 0.2, self.uncertainty, pose)
        self.assertEqual(status.state, BatteryState.DOCKED)
        # Controller alone would still move: explorer must override terminal states.
        speeds = self.controller_class().update(pose, [(0., 0.)], self.scan())
        self.assertGreater(speeds.left + speeds.right, 0.)
        # This check documents the boundary; it does not execute explorer.py.


if __name__ == '__main__':
    unittest.main(verbosity=2)
