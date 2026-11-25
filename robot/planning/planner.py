"""
The planner: turns SLAM's map and the robot's pose into a path to explore
and a route home. Each update:
    1. cost map from SLAM's map                                (costmap.py)
    2. route home to the charger with A*, every update          (search.py)
    3. nearest frontier with Dijkstra, keeping the current one
       unless another is FRONTIER_SWITCH_M closer               (frontiers.py, search.py)
"""

import math

import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap, PlannerModule, PlanOutput, Pose
from robot.planning.costmap import FREE, coarse_map, step_costs
from robot.planning.frontiers import find_frontiers
from robot.planning.search import search


class Planner(PlannerModule):
    def __init__(self):
        self.target = None  # (x, y) of the frontier we are heading for
        self.visited = []    # (x, y) of targets we reached, never chosen again

    def update(self, occ_map: OccupancyMap, pose: Pose) -> PlanOutput:
        robot = (pose.x, pose.y)
        home = (cfg.CHARGER_X, cfg.CHARGER_Y)

        # 1. Cost map, with a way out if the robot or the charger is too close to a wall.
        cmap = coarse_map(occ_map, keep=[robot, home])
        cost = step_costs(cmap)
        start = cmap.world_to_cell(*robot)
        goal = cmap.world_to_cell(*home)
        open_around(cmap, cost, start)
        open_around(cmap, cost, goal)

        # 2. Route home (A*). If there is none yet, use the straight line, never inf:
        #    the battery treats inf as "go home now".
        cells, _ = search(cmap, cost, start, {goal}, target=goal)
        path_home = waypoints(cmap, cells)[:-1] + [home] if cells else [home]
        route_home_m = length([robot] + path_home)

        # 3. Frontier (Dijkstra). Only "done" once the robot can see its own square:
        #    on an unexplored map there are no frontiers either, but it has only just started.
        path_to_frontier = self.frontier_path(cmap, cost, start,robot)
        exploration_done = self.target is None and cmap.grid[start] == FREE

        return PlanOutput(path_to_frontier, path_home, route_home_m, bool(exploration_done))

    def frontier_path(self, cmap, cost, start, robot):
        # Reached the target but the lidar couldn't clear it (e.g. a "not sure" patch):
        # remember it, or the robot waits there forever.
        if self.target is not None and math.dist(robot, self.target) <= cfg.WAYPOINT_REACHED_M:
            self.visited.append(self.target)
            self.target = None
        goals = {cell for f in find_frontiers(cmap) for cell in f
                 if all(math.dist(cmap.cell_to_world(*cell), v) > cfg.MIN_FRONTIER_SIZE_M
                        for v in self.visited)}
        cells, cost_new = search(cmap, cost, start, goals)  # nearest frontier
        if not cells:
            self.target = None
            return []
        # Keep the old target while it is still a frontier, unless the new one is
        # FRONTIER_SWITCH_M closer. Stops the robot flipping between two frontiers.
        if self.target is not None:
            old = cmap.world_to_cell(*self.target)
            if old in goals and old != cells[-1]:
                old_cells, cost_old = search(cmap, cost, start, {old}, target=old)
                if old_cells and cost_new > cost_old - cfg.FRONTIER_SWITCH_M:
                    cells = old_cells
        self.target = cmap.cell_to_world(*cells[-1])
        return waypoints(cmap, cells)


def open_around(cmap, cost, cell):
    """If `cell` is in the forbidden strip next to a wall, open the free squares
    within SAFE_DISTANCE_M of it, at the highest normal cost, so the search can
    drive out of the strip (the shortest way out is cheapest)."""
    if np.isfinite(cost[cell]):
        return
    n = math.ceil(cfg.SAFE_DISTANCE_M / cmap.resolution)
    r, c = cell
    near = (slice(max(r - n, 0), r + n + 1), slice(max(c - n, 0), c + n + 1))
    stuck = np.isinf(cost[near]) & (cmap.grid[near] == FREE)
    cost[near][stuck] = cfg.SAFE_DISTANCE_M / cfg.ROBOT_RADIUS_M


def waypoints(cmap, cells):
    """Cell path -> (x, y) waypoints. Drops the robot's own square and every square
    where the path goes straight on, keeping only the turns and the end."""
    turns = [b for a, b, c in zip(cells, cells[1:], cells[2:])
             if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1])]
    return [cmap.cell_to_world(r, c) for r, c in turns + [cells[-1]]]


def length(points):
    """Length in metres of a line through the points."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))