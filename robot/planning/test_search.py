"""Run from the repo root:  .venv/bin/python -m robot.planning.test_search"""

import math
import time

import matplotlib.pyplot as plt
import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap
from robot.planning.costmap import coarse_map, step_costs
from robot.planning.frontiers import find_frontiers
from robot.planning.search import search


def two_room_map():
    """A known 4 x 3 m room around the charger, split by an inside wall at
    x = 1 with a 0.9 m opening at the top, and a 1 m door in the right wall.
    Everything outside is unknown."""
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    r0, c0 = m.world_to_cell(-1.0, -1.5)
    r1, c1 = m.world_to_cell(3.0, 1.5)
    m.grid[r0:r1 + 1, c0:c1 + 1] = 1.0          # walls (outer box)...
    m.grid[r0 + 1:r1, c0 + 1:c1] = 0.0          # ...hollowed out = free inside
    dr0, _ = m.world_to_cell(0, -0.5)
    dr1, _ = m.world_to_cell(0, 0.5)
    m.grid[dr0:dr1, c1] = 0.0                    # door in the right wall
    wr1, wc = m.world_to_cell(1.0, 0.6)
    m.grid[r0:wr1, wc:wc + 2] = 1.0              # inside wall, open above y = 0.6
    return m


def length_m(cmap, path):
    """Length of a path of cells, in metres."""
    return sum(math.hypot(r2 - r1, c2 - c1)
               for (r1, c1), (r2, c2) in zip(path, path[1:])) * cmap.resolution


cmap = coarse_map(two_room_map(), keep=[(0.0, 0.0)])
cost = step_costs(cmap)
robot = cmap.world_to_cell(2.0, -1.0)
home = cmap.world_to_cell(0.0, 0.0)

# 1. Route home: A* must go round the inside wall, through the opening at the top.
t = time.perf_counter()
path_home, cost_home = search(cmap, cost, robot, {home}, target=home)
ms = (time.perf_counter() - t) * 1000
straight = math.dist(cmap.cell_to_world(*robot), (0.0, 0.0))
route = length_m(cmap, path_home)
print(f"route home: {route:.2f} m (straight line {straight:.2f} m), found in {ms:.1f} ms")
assert path_home[0] == robot and path_home[-1] == home
assert route > straight + 1.0, "the route should go round the inside wall"
assert all(np.isfinite(cost[r, c]) for r, c in path_home[1:]), "never through a no-go cell"
assert max(cmap.cell_to_world(r, c)[1] for r, c in path_home) > 0.6, "should use the opening"

# 2. Dijkstra (no guess) finds the same best route as A*: the guess only makes it faster.
_, cost_dijkstra = search(cmap, cost, robot, {home})
assert abs(cost_dijkstra - cost_home) < 1e-9

# 3. Nearest frontier: Dijkstra to all frontier cells at once reaches the door.
frontier_goals = {cell for f in find_frontiers(cmap) for cell in f}
path_frontier, _ = search(cmap, cost, robot, frontier_goals)
gx, gy = cmap.cell_to_world(*path_frontier[-1])
print(f"nearest frontier reached at ({gx:.2f}, {gy:.2f})")
assert gx > 2.5 and abs(gy) < 0.5, "the frontier is the door on the right"

# 4. A goal that can't be reached gives an empty path and infinite cost.
assert search(cmap, cost, robot, set()) == ([], math.inf)
walled_in = cost.copy()
walled_in[home[0] - 2:home[0] + 3, home[1] - 2:home[1] + 3] = np.inf
walled_in[home] = 1.0  # the charger cell itself is free, but boxed in
assert search(cmap, walled_in, robot, {home}, target=home) == ([], math.inf)
print("all search checks passed")

# Plot: grey = unknown, white = free, black = wall; the two paths on top.
extent = [cmap.origin_x, cmap.origin_x + cmap.grid.shape[1] * cmap.resolution,
          cmap.origin_y, cmap.origin_y + cmap.grid.shape[0] * cmap.resolution]
plt.imshow(cmap.grid, origin="lower", extent=extent, cmap="gray_r", vmin=0, vmax=1)
for path, style, label in [(path_home, "b-", "route home (A*)"),
                           (path_frontier, "g--", "to nearest frontier (Dijkstra)")]:
    px, py = zip(*(cmap.cell_to_world(r, c) for r, c in path))
    plt.plot(px, py, style, linewidth=2, label=label)
plt.plot(*cmap.cell_to_world(*robot), "ko", markersize=8, label="robot")
plt.plot(0, 0, "r*", markersize=12, label="charger")
plt.legend(loc="lower left", fontsize=8)
plt.title("Path search")
plt.savefig("team/rakan/images/search.png", dpi=120, bbox_inches="tight")
plt.show()