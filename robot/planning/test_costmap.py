"""Run from the repo root:  python -m robot.planning.test_costmap"""

import time

import matplotlib.pyplot as plt
import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap
from robot.planning.costmap import coarse_map, step_costs


def room_map():
    """Full-size 5 cm map: a known 4 x 3 m room around the charger, walls on
    every side except a 1 m door on the right; everything else unknown."""
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    r0, c0 = m.world_to_cell(-1.0, -1.5)
    r1, c1 = m.world_to_cell(3.0, 1.5)
    m.grid[r0:r1 + 1, c0:c1 + 1] = 1.0          # walls (outer box)...
    m.grid[r0 + 1:r1, c0 + 1:c1] = 0.0          # ...hollowed out = free inside
    dr0, _ = m.world_to_cell(0, -0.5)
    dr1, _ = m.world_to_cell(0, 0.5)
    m.grid[dr0:dr1, c1] = 0.0                    # door in the right wall
    return m


m = room_map()
t = time.perf_counter()
cmap = coarse_map(m, keep=[(0.0, 0.0)])
cost = step_costs(cmap)
ms = (time.perf_counter() - t) * 1000

print(f"coarse grid {cmap.grid.shape}, built in {ms:.1f} ms")
r, c = cmap.world_to_cell(0.0, 0.0)
assert cost[r, c] == 1.0, "room centre should be plain free space"
r, c = cmap.world_to_cell(-0.95, 0.0)
assert np.isinf(cost[r, c]), "cell next to the wall should be no-go"
r, c = cmap.world_to_cell(-0.75, 0.0)
assert 1.0 < cost[r, c] < np.inf, "cell 0.25 m from the wall should cost extra"
r, c = cmap.world_to_cell(3.0, 0.0)
assert np.isfinite(cost[r, c]), "door centre should be passable"
r, _ = cmap.world_to_cell(0.0, 0.0)
assert np.isinf(cost[r, -1]), "unknown space past the door is never driven through"
print("all costmap checks passed")

shown = np.where(np.isinf(cost), np.nan, cost)
extent = [cmap.origin_x, cmap.origin_x + cmap.grid.shape[1] * cmap.resolution,
          cmap.origin_y, cmap.origin_y + cmap.grid.shape[0] * cmap.resolution]
plt.imshow(shown, origin="lower", extent=extent, cmap="viridis_r")
plt.colorbar(label="cost per metre (blank = no-go / unknown)")
plt.plot(0, 0, "r*", markersize=12, label="charger")
plt.legend()
plt.title("Cost map")
plt.savefig("team/rakan/images/costmap.png", dpi=120, bbox_inches="tight")
plt.show()