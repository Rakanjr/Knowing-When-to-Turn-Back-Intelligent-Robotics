"""Run from the repo root:  .venv/bin/python -m robot.planning.test_frontiers"""

import matplotlib.pyplot as plt
import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap
from robot.planning.costmap import coarse_map
from robot.planning.frontiers import find_frontiers


def room_map(door_m, gap_m):
    """A known 4 x 3 m room around the charger, everything else unknown.
    A door of width door_m in the right wall, and a gap of width gap_m
    in the top wall (0 = no gap)."""
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    r0, c0 = m.world_to_cell(-1.0, -1.5)
    r1, c1 = m.world_to_cell(3.0, 1.5)
    m.grid[r0:r1 + 1, c0:c1 + 1] = 1.0          # walls (outer box)...
    m.grid[r0 + 1:r1, c0 + 1:c1] = 0.0          # ...hollowed out = free inside
    if door_m:
        dr0, _ = m.world_to_cell(0, -door_m / 2)
        dr1, _ = m.world_to_cell(0, door_m / 2)
        m.grid[dr0:dr1, c1] = 0.0               # door in the right wall
    if gap_m:
        _, gc0 = m.world_to_cell(0.0, 0)
        _, gc1 = m.world_to_cell(gap_m, 0)
        m.grid[r1, gc0:gc1] = 0.0               # gap in the top wall
    return m


# 1. A 1 m door and a 20 cm gap: only the door is a frontier.
cmap = coarse_map(room_map(door_m=1.0, gap_m=0.2), keep=[(0.0, 0.0)])
frontiers = find_frontiers(cmap)
assert len(frontiers) == 1, f"expected 1 frontier (the door), got {len(frontiers)}"
xs, ys = zip(*(cmap.cell_to_world(r, c) for r, c in frontiers[0]))
assert np.mean(xs) > 2.5 and abs(np.mean(ys)) < 0.2, "the frontier should be at the door"
print(f"door frontier: {len(frontiers[0])} cells, centre ({np.mean(xs):.2f}, {np.mean(ys):.2f})")

# 2. A closed room: nothing left to explore.
assert find_frontiers(coarse_map(room_map(door_m=0, gap_m=0), keep=[(0.0, 0.0)])) == []

# 3. Nothing known yet (what the dummy SLAM gives): no frontiers, no crash.
blank = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
assert find_frontiers(coarse_map(blank, keep=[(0.0, 0.0)])) == []
print("all frontier checks passed")

# Plot: grey = unknown, white = free, black = wall, coloured dots = frontiers.
extent = [cmap.origin_x, cmap.origin_x + cmap.grid.shape[1] * cmap.resolution,
          cmap.origin_y, cmap.origin_y + cmap.grid.shape[0] * cmap.resolution]
plt.imshow(cmap.grid, origin="lower", extent=extent, cmap="gray_r", vmin=0, vmax=1)
for f in frontiers:
    fx, fy = zip(*(cmap.cell_to_world(r, c) for r, c in f))
    plt.plot(fx, fy, "o", markersize=4)
plt.plot(0, 0, "r*", markersize=12, label="charger")
plt.legend()
plt.title("Frontiers")
plt.savefig("team/rakan/images/frontiers.png", dpi=120, bbox_inches="tight")
plt.show()