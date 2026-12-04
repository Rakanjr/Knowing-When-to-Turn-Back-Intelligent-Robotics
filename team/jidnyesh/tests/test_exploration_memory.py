"""Exploration and changed-obstacle regressions using sensor data only."""
import math
import numpy as np
from robot import config as cfg
from robot.interfaces import LidarScan, OccupancyMap, Pose
from robot.slam.mapping import OccupancyGridMapper
from robot.planning.planner import Planner
from robot.control.controller import Controller


def test_removed_object_clears_only_after_repeated_observations(monkeypatch):
    monkeypatch.setattr(cfg, "MAP_CHANGE_RETENTION", 1.)
    monkeypatch.setattr(cfg, "MAP_CHANGE_CONFIRMATIONS", 3.)
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    wall = mapper.map.world_to_cell(.8, 0.)
    mapper.log_odds[wall] = 5.
    mapper.get_map()
    scan = LidarScan(np.array([3.]), np.array([0.]), .05, 3.5)
    mapper.update(scan, Pose(0., 0., 0.))
    assert mapper.map.grid[wall] > .9
    for _ in range(5):
        mapper.update(scan, Pose(0., 0., 0.))
    assert mapper.map.grid[wall] < cfg.OCC_FREE_MAX
    assert mapper.map.grid[mapper.map.world_to_cell(1.5, 0.)] < .5


def test_consistent_wall_remains_occupied():
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    scan = LidarScan(np.array([.8]), np.array([0.]), .05, 3.5)
    for _ in range(30):
        mapper.update(scan, Pose(0., 0., 0.))
    assert mapper.map.grid[mapper.map.world_to_cell(.8, 0.)] > .9


def test_unknown_map_does_not_invent_straight_route_home():
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    plan = Planner().update(m, Pose(1., 0., 0.))
    assert plan.path_home == []
    assert math.isinf(plan.route_home_m)
    assert not plan.exploration_done


def test_actual_robot_trail_is_remembered():
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    planner = Planner()
    planner.update(m, Pose(0., 0., 0.))
    planner.update(m, Pose(.6, 0., 0.))
    assert planner.trail == [(0., 0.), (.6, 0.)]


def test_requested_cruise_speed_is_achievable():
    scan = LidarScan(np.full(360, math.inf), np.linspace(-math.pi, math.pi, 360), .05, 3.5)
    wheels = Controller().update(Pose(0., 0., 0.), [(0., 0.), (4., 0.)], scan)
    speed = (wheels.left + wheels.right) * cfg.WHEEL_RADIUS_M / 2.
    assert math.isclose(speed, .15 * 1.75)
    assert max(abs(wheels.left), abs(wheels.right)) <= cfg.MAX_WHEEL_SPEED



def test_stuck_robot_recovers_using_estimated_progress():
    from robot.control.controller import Controller
    from robot.interfaces import LidarScan, Pose
    scan = LidarScan(np.full(360, np.inf), np.linspace(-np.pi, np.pi, 360), .05, 3.5)
    controller = Controller()
    for _ in range(cfg.STUCK_WINDOW_STEPS):
        command = controller.update(Pose(0., 0., 0.), [(0., 0.), (3., 0.)], scan)
    assert command.left * command.right < 0

def test_remembered_route_rejects_new_obstacle():
    from robot.planning.planner import remembered_home
    from robot.interfaces import OccupancyMap
    grid = OccupancyMap.blank(4., 4., .1)
    trail = [(0., 0.), (.4, 0.), (.8, 0.)]
    assert remembered_home(grid, (1., 0.), trail, (0., 0.))
    grid.grid[grid.world_to_cell(.5, 0.)] = 1.
    assert remembered_home(grid, (1., 0.), trail, (0., 0.)) == []


def test_occluded_wall_does_not_accumulate_removal_evidence(monkeypatch):
    monkeypatch.setattr(cfg, "MAP_CHANGE_CONFIRMATIONS", 3.)
    monkeypatch.setattr(cfg, "MAP_CHANGE_RETENTION", 1.)
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    front = mapper.map.world_to_cell(.8, 0.)
    behind = mapper.map.world_to_cell(1.6, 0.)
    mapper.log_odds[front] = mapper.log_odds[behind] = 5.
    mapper.get_map()
    miss = LidarScan(np.array([3.]), np.array([0.]), .05, 3.5)
    for _ in range(3):
        mapper.update(miss, Pose(0., 0., 0.))
    assert mapper.map.grid[front] < .5
    assert mapper.map.grid[behind] > .9
    assert mapper.pending_clear[behind] == 0.


def test_wall_hits_reset_false_movement_evidence():
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    cell = mapper.map.world_to_cell(.8, 0.)
    mapper.log_odds[cell] = 5.
    mapper.get_map()
    miss = LidarScan(np.array([math.inf]), np.array([0.]), .05, 3.5)
    hit = LidarScan(np.array([.8]), np.array([0.]), .05, 3.5)
    for _ in range(20):
        mapper.update(miss, Pose(0., 0., 0.))
        mapper.update(hit, Pose(0., 0., 0.))
    assert mapper.map.grid[cell] > .9
    assert mapper.pending_clear[cell] == 0.




def test_missing_route_rescans_then_restores_or_times_out():
    from robot.control.route_guard import ReturnRouteGuard
    guard = ReturnRouteGuard()
    assert math.isinf(guard.update(math.inf, 0., .1))
    assert guard.waiting
    assert guard.update(4., 0., .1) == 4.
    assert guard.update(math.inf, .05, .1) == 4.05
    assert guard.waiting
    assert guard.update(4.2, 0., .1) == 4.2
    assert not guard.waiting
    # After the rescan time it stops rotating, and the energy estimate stays the
    # last route plus the distance driven since (it can always go back that way).
    assert guard.update(math.inf, .1, cfg.HOME_ROUTE_RESCAN_S + .1) == 4.3
    assert not guard.waiting


def test_repeated_no_returns_cannot_erase_established_wall():
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    cell = mapper.map.world_to_cell(.8, 0.)
    mapper.log_odds[cell] = 5.
    mapper.get_map()
    miss = LidarScan(np.array([math.inf]), np.array([0.]), .05, 3.5)
    for _ in range(30):
        mapper.update(miss, Pose(0., 0., 0.))
    assert mapper.map.grid[cell] > .9
    assert mapper.map.grid[mapper.map.world_to_cell(1.5, 0.)] == .5


def test_recovery_deferral_does_not_mark_exploration_complete():
    from robot.planning.planner import Planner
    from robot.interfaces import OccupancyMap
    grid = OccupancyMap.blank(4., 4., .1)
    grid.grid[10:30, 10:30] = 0.
    planner = Planner()
    first = planner.update(grid, Pose(0., 0., 0.))
    assert first.path_to_frontier
    target = planner.target
    planner.defer_target()
    assert planner.deferred[0][0] == target
    assert planner.target is None
    following = planner.update(grid, Pose(0., 0., 0.))
    assert not following.exploration_done
    assert following.path_to_frontier


def test_new_obstacle_is_added_to_previously_free_space():
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    cell = mapper.map.world_to_cell(.8, 0.)
    mapper.log_odds[cell] = mapper.log_min
    mapper.get_map()
    hit = LidarScan(np.array([.8]), np.array([0.]), .05, 3.5)
    for _ in range(12):
        mapper.update(hit, Pose(0., 0., 0.))
    assert mapper.map.grid[cell] > cfg.OCC_OCCUPIED_MIN


def test_battery_wheel_travel_includes_in_place_turns():
    from robot.control.energy import equivalent_wheel_travel
    from robot.interfaces import OdometryDelta
    assert equivalent_wheel_travel(OdometryDelta(.1, 0.)) == .1
    assert equivalent_wheel_travel(OdometryDelta(0., 1.)) == cfg.AXLE_LENGTH_M / 2
    assert equivalent_wheel_travel(OdometryDelta(-.1, .5)) == .1
