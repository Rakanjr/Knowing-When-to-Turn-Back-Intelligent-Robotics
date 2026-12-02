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
from robot.planning.costmap import FREE, OCCUPIED, coarse_map, step_costs
from robot.planning.frontiers import find_frontiers
from robot.planning.search import search


class Planner(PlannerModule):
    def __init__(self):
        self.target = None  # (x, y) of the frontier we are heading for
        self.trail = []
        self.deferred = []
        self.updates = 0
        self.pending_goals = False
        self.visited = []    # (x, y) of targets we reached, never chosen again

    def update(self, occ_map: OccupancyMap, pose: Pose) -> PlanOutput:
        self.updates += 1
        self.deferred = [(point, until) for point, until in self.deferred if until > self.updates]
        robot = (pose.x, pose.y)
        home = (cfg.CHARGER_X, cfg.CHARGER_Y)
        if not self.trail or math.dist(robot, self.trail[-1]) >= cfg.MIN_FRONTIER_SIZE_M:
            self.trail.append(robot)

        # 1. Cost map, with a way out if the robot or the charger is too close to a wall.
        cmap = coarse_map(occ_map, keep=[robot, home])
        cost = step_costs(cmap)
        start = cmap.world_to_cell(*robot)
        goal = cmap.world_to_cell(*home)
        open_around(cmap, cost, start)
        open_around(cmap, cost, goal)

        # 2. Route home through observed free cells only. Missing routes are
        # explicitly unavailable so return control can stop and rescan.
        cells, _ = search(cmap, cost, start, {goal}, target=goal)
        if not cells:
            # SLAM drift can narrow or block the way on the map: also allow driven squares.
            trail_cost = open_trail(cmap, cost, self.trail + [robot])
            cells, _ = search(cmap, trail_cost, start, {goal}, target=goal)
        path_home = waypoints(cmap, cells)[:-1] + [home] if cells else []
        if not path_home and math.dist(robot, home) <= cfg.WAYPOINT_REACHED_M:
            path_home = [home]
        route_home_m = length([robot] + path_home) if path_home else math.inf

        # 3. Frontier (Dijkstra). Only "done" once the robot can see its own square:
        #    on an unexplored map there are no frontiers either, but it has only just started.
        path_to_frontier = self.frontier_path(cmap, cost, start,robot)
        exploration_done = not self.pending_goals and cmap.grid[start] == FREE

        return PlanOutput(path_to_frontier, path_home, route_home_m, bool(exploration_done))

    def defer_target(self):
        """Temporarily avoid a viewpoint that produced physical recovery."""
        if self.target is not None:
            self.deferred.append((self.target, self.updates + cfg.FRONTIER_RETRY_UPDATES))
            self.target = None

    def frontier_path(self, cmap, cost, start, robot):
        # Reached the target but the lidar couldn't clear it (e.g. a "not sure" patch):
        # remember it, or the robot waits there forever.
        if self.target is not None and math.dist(robot, self.target) <= cfg.WAYPOINT_REACHED_M:
            self.visited.append(self.target)
            self.target = None
        goals = {cell for f in find_frontiers(cmap) for cell in f
                 if all(math.dist(cmap.cell_to_world(*cell), v) > cfg.MIN_FRONTIER_SIZE_M
                        for v in self.visited)}
        all_goals = goals
        goals = {cell for cell in goals
                 if all(math.dist(cmap.cell_to_world(*cell), point) > cfg.MIN_FRONTIER_SIZE_M
                        for point, _ in self.deferred)}
        # Previously travelled corridors remain usable, but new viewpoints
        # have a lower exploration cost. Return routing uses the original cost.
        cost = cost.copy()
        revisited = np.zeros(cost.shape, dtype=bool)
        radius = cfg.MIN_FRONTIER_SIZE_M / cmap.resolution
        for point in self.trail:
            r, c = cmap.world_to_cell(*point)
            n = math.ceil(radius)
            r0, r1 = max(0, r - n), min(cost.shape[0], r + n + 1)
            c0, c1 = max(0, c - n), min(cost.shape[1], c + n + 1)
            rr, cc = np.ogrid[r0:r1, c0:c1]
            revisited[r0:r1, c0:c1] |= (rr - r) ** 2 + (cc - c) ** 2 <= radius ** 2
        cost[revisited] += cfg.FRONTIER_REVISIT_PENALTY
        cells, cost_new = search(cmap, cost, start, goals)  # nearest frontier
         # Not finished while a frontier can be reached, even one skipped for now.
        self.pending_goals = bool(cells or search(cmap, cost, start, all_goals)[0])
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

def open_trail(cmap, cost, trail):
    """Copy of `cost` where the squares the robot has driven on, and the ones next
    to them, can be used even if they are now unknown or too close to a wall, at
    the highest normal cost. Walls stay closed."""
    cost = cost.copy()
    for a, b in zip(trail, trail[1:]):
        steps = math.ceil(2 * math.dist(a, b) / cmap.resolution) + 2
        for x, y in np.linspace(a, b, steps):
            r, c = cmap.world_to_cell(x, y)
            # max(..., 0): the trail can leave the cropped map, and a negative
            # index would wrap round to the other side.
            near = (slice(max(r - 1, 0), max(r + 2, 0)), slice(max(c - 1, 0), max(c + 2, 0)))
            closed = np.isinf(cost[near]) & (cmap.grid[near] != OCCUPIED)
            cost[near][closed] = cfg.SAFE_DISTANCE_M / cfg.ROBOT_RADIUS_M
    return cost


def waypoints(cmap, cells):
    """Cell path -> (x, y) waypoints. Drops the robot's own square and every square
    where the path goes straight on, keeping only the turns and the end."""
    turns = [b for a, b, c in zip(cells, cells[1:], cells[2:])
             if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1])]
    return [cmap.cell_to_world(r, c) for r, c in turns + [cells[-1]]]


def length(points):
    """Length in metres of a line through the points."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

def remembered_home(cmap, robot, trail, home):
    """Use driven segments only while current observations do not block them."""
    points = [robot] + list(reversed(trail)) + [home]
    for a, b in zip(points, points[1:]):
        samples = max(2, math.ceil(math.dist(a, b) / cmap.resolution) + 1)
        for x, y in np.linspace(a, b, samples):
            row, col = cmap.world_to_cell(x, y)
            if not (0 <= row < cmap.grid.shape[0] and 0 <= col < cmap.grid.shape[1]):
                return []
            if cmap.grid[row, col] == OCCUPIED:
                return []
    return points[1:]
