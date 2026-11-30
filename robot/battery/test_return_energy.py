"""Hand-calculated route-turn checks, independent of Webots."""
import math
import unittest
from unittest.mock import patch
from robot import config as cfg
from robot.interfaces import Pose, Uncertainty, BatteryState
from robot.battery.battery import Battery
from robot.battery.return_energy import planned_turn_radians, turn_energy


class ReturnEnergyTests(unittest.TestCase):
    def setUp(self):
        context = patch.multiple(cfg, WAYPOINT_REACHED_M=.15, AXLE_LENGTH_M=.16,
            WHEEL_RADIUS_M=.033, MAX_WHEEL_SPEED=10., MAX_TURN_RATE=1.,
            DRAIN_PER_METRE=.5, DRAIN_PER_SECOND=.01, CRUISE_SPEED_MPS=.15,
            FIXED_RESERVE=5., UNCERTAINTY_BASE_RESERVE=5., UNCERTAINTY_GAIN=0.)
        context.start()
        self.addCleanup(context.stop)

    def test_right_angle_hand_calculation(self):
        angle = planned_turn_radians(Pose(0,0,0), [(0,0),(1,0),(1,1)])
        self.assertAlmostEqual(angle, math.pi/2)
        self.assertAlmostEqual(turn_energy(angle), (.5*.08+.01)*math.pi/2)

    def test_initial_heading_is_counted(self):
        self.assertAlmostEqual(planned_turn_radians(Pose(0,0,math.pi/2),[(1,0),(1,1)]), math.pi)

    def test_wrap_uses_short_rotation(self):
        angle = planned_turn_radians(Pose(0,0,math.pi-.1),[(-math.cos(.1),-math.sin(.1))])
        self.assertAlmostEqual(angle,.2)

    def test_duplicates_and_reached_leading_points(self):
        self.assertEqual(planned_turn_radians(Pose(0,0,0),[(-.05,0),(0,0),(1,0),(1,0),(2,0)]),0.)
        self.assertEqual(planned_turn_radians(Pose(0,0,0),[(.05,0)]),0.)

    def test_replanning_refreshes_and_route_gap_preserves(self):
        b=Battery();b.set_return_path(Pose(0,0,0),[(0,1)])
        self.assertAlmostEqual(b.return_turn_radians,math.pi/2)
        b.set_return_path(Pose(0,0,0),[])
        self.assertAlmostEqual(b.return_turn_radians,math.pi/2)
        b.set_return_path(Pose(0,0,0),[(1,0)])
        self.assertEqual(b.return_turn_radians,0.)
        self.assertTrue(math.isinf(b.needed_to_get_home(math.inf)))

    def test_motor_cap_limits_nominal_turn_speed(self):
        with patch.object(cfg,'MAX_WHEEL_SPEED',1.):
            expected=.5*.08 + .01/(2*.033/.16)
            self.assertAlmostEqual(turn_energy(1.),expected)

    def test_bad_geometry_and_nonfinite_path(self):
        with patch.object(cfg,'MAX_TURN_RATE',0.):
            with self.assertRaises(ValueError): turn_energy(1.)
        self.assertTrue(math.isinf(planned_turn_radians(Pose(0,0,0),[(math.nan,1)])))

    def test_surcharge_changes_both_policies_equally(self):
        for mode in ['fixed','uncertainty']:
            with self.subTest(mode=mode),patch.object(cfg,'RESERVE_MODE',mode):
                b=Battery(); old=b.needed_to_get_home(3.)
                b.level=old+5.+turn_energy(math.pi/2)/2
                b.set_return_path(Pose(3,0,0),[(3,1)])
                result=b.update(0.,0.,3.,Uncertainty(.1,0.,100.),Pose(3,0,0))
                self.assertEqual(result.state,BatteryState.RETURN)
                self.assertAlmostEqual(b.needed_to_get_home(3.)-old,turn_energy(math.pi/2))

if __name__=='__main__': unittest.main()
