"""Tests for Jidnyesh's exact shared odometry/controller interfaces.

Run from the repository root:
    python -m unittest discover -s team/jidnyesh/tests -v
"""

import math
import unittest

import numpy as np

from robot import config as cfg
from robot.control.controller import Controller, closest_ahead, pure_pursuit_target, to_wheel_speeds
from robot.control.odometry import Odometry
from robot.interfaces import LidarScan, Pose


def scan(front=math.inf, left=math.inf, right=math.inf):
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    ranges = np.full(360, math.inf)
    ranges[np.abs(angles) < math.radians(20)] = front
    ranges[np.abs(angles - math.pi / 2) < math.radians(30)] = left
    ranges[np.abs(angles + math.pi / 2) < math.radians(30)] = right
    return LidarScan(ranges, angles, 0.05, 3.5)


class OdometryTests(unittest.TestCase):
    def test_first_reading_is_baseline(self):
        o = Odometry()
        d = o.update(2.0, 2.0)
        self.assertEqual(d.forward, 0.0)
        self.assertEqual(d.rotation, 0.0)

    def test_no_movement_after_reset(self):
        o = Odometry()
        o.reset(1.1, 3.2)
        d = o.update(1.1, 3.2)
        self.assertAlmostEqual(d.forward, 0.0)
        self.assertAlmostEqual(d.rotation, 0.0)

    def test_straight_motion(self):
        o = Odometry()
        o.reset(0, 0)
        d = o.update(3.0, 3.0)
        self.assertAlmostEqual(d.forward, 3.0 * cfg.WHEEL_RADIUS_M)
        self.assertAlmostEqual(d.rotation, 0.0)

    def test_counterclockwise(self):
        o = Odometry()
        o.reset(0, 0)
        d = o.update(0, 2.0)
        self.assertGreater(d.rotation, 0.0)
        self.assertAlmostEqual(d.rotation, 2 * cfg.WHEEL_RADIUS_M / cfg.AXLE_LENGTH_M)

    def test_reverse(self):
        o = Odometry()
        o.reset(0, 0)
        d = o.update(-2.0, -2.0)
        self.assertLess(d.forward, 0.0)


class ControllerTests(unittest.TestCase):
    def test_wheel_limit(self):
        c = to_wheel_speeds(99, 99)
        self.assertLessEqual(max(abs(c.left), abs(c.right)), cfg.MAX_WHEEL_SPEED + 1e-8)

    def test_forward(self):
        c = Controller().update(Pose(0, 0, 0), [(0, 0), (2, 0)], scan())
        self.assertGreater(c.left, 0)
        self.assertAlmostEqual(c.left, c.right)

    def test_left_target(self):
        c = Controller().update(Pose(0, 0, 0), [(0, 0), (1, 0.8)], scan())
        self.assertGreater(c.right, c.left)

    def test_target_behind(self):
        c = Controller().update(Pose(0, 0, 0), [(-2, 0.01)], scan())
        self.assertAlmostEqual(c.left, -c.right)

    def test_goal_reached(self):
        c = Controller().update(Pose(0.01, 0, 0), [(0.0, 0.0)], scan())
        self.assertEqual((c.left, c.right), (0.0, 0.0))

    def test_empty_path_wander(self):
        c = Controller().update(Pose(0, 0, 0), [], scan())
        self.assertAlmostEqual(c.left, c.right)
        self.assertGreater(c.left, 0)

    def test_hard_obstacle_stops_forward_and_turns(self):
        c = Controller().update(Pose(0, 0, 0), [(3, 0)], scan(front=0.12))
        self.assertAlmostEqual(c.left, -c.right)

    def test_wall_right_beside_the_robot_does_not_stop_it(self):
        # A wall 14 cm to the left, parallel to the path: not in the robot's way.
        angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        sines = np.sin(angles)
        ranges = np.full(360, math.inf)
        ranges[sines > 0.05] = 0.14 / sines[sines > 0.05]
        ranges[ranges > 3.5] = math.inf
        c = Controller().update(Pose(0, 0, 0), [(0, 0), (2, 0)], LidarScan(ranges, angles, 0.12, 3.5))
        self.assertGreater(c.left + c.right, 0)

    def test_turning_on_the_spot_without_moving_backs_away(self):
        controller = Controller()
        for step in range(cfg.STUCK_SPIN_STEPS + 1):
            c = controller.update(Pose(0, 0, 0.05 * step), [(2, 0)], scan(front=0.12))
            if controller.recovery_started:
                break
        self.assertTrue(controller.recovery_started)
        self.assertLess(c.left, 0)
        self.assertAlmostEqual(c.left, c.right)

    def test_open_left_prefers_left(self):
        c = Controller().update(Pose(0, 0, 0), [], scan(front=0.1, left=3.0, right=0.25))
        self.assertGreater(c.right, c.left)

    def test_open_right_prefers_right(self):
        c = Controller().update(Pose(0, 0, 0), [], scan(front=0.1, left=0.25, right=3.0))
        self.assertLess(c.right, c.left)

    def test_no_hit_inf_is_clear(self):
        self.assertEqual(closest_ahead(scan()), 3.5)

    def test_pure_pursuit_lookahead_skips_behind_waypoints(self):
        target = pure_pursuit_target(Pose(1.4, 0.0, 0), [(0, 0), (1, 0), (2, 0), (3, 0)])
        self.assertAlmostEqual(target[0], 1.4 + cfg.LOOKAHEAD_M)
        self.assertAlmostEqual(target[1], 0.0)

    def test_lookahead_handles_duplicate_waypoints(self):
        target = pure_pursuit_target(Pose(0, 0, 0), [(0, 0), (0, 0), (2, 0)])
        self.assertAlmostEqual(target[0], cfg.LOOKAHEAD_M)


if __name__ == "__main__":
    unittest.main()
