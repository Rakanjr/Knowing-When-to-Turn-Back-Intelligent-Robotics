"""
Cost map: turns SLAM's 5 cm probability map into the 10 cm grid the planner searches.
"""

import math

import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap

FREE, OCCUPIED = 0.0, 1.0


def coarse_map(occ_map: OccupancyMap, keep) -> OccupancyMap:
    """Downsample to PLAN_RESOLUTION_M with clean 0 / 0.5 / 1 cells, cropped
    to the known area plus every (x, y) point in `keep` (robot, charger)."""
    k = round(cfg.PLAN_RESOLUTION_M / occ_map.resolution)
    rows, cols = occ_map.grid.shape[0] // k, occ_map.grid.shape[1] // k
    blocks = occ_map.grid[:rows * k, :cols * k].reshape(rows, k, cols, k)

    # Occupied if ANY small cell is occupied (walls never vanish),
    # free only if ALL small cells are free.
    occupied = (blocks > cfg.OCC_OCCUPIED_MIN).any(axis=(1, 3))
    free = (blocks < cfg.OCC_FREE_MAX).all(axis=(1, 3))
    grid = np.full((rows, cols), OccupancyMap.UNKNOWN, dtype=np.float32)
    grid[free] = FREE
    grid[occupied] = OCCUPIED

    res = k * occ_map.resolution
    full = OccupancyMap(grid, res, occ_map.origin_x, occ_map.origin_y)

    # Crop to the known cells plus the keep points, with 1 cell of margin so
    # free cells on the edge still have their unknown neighbours (frontiers).
    r, c = np.nonzero(grid != OccupancyMap.UNKNOWN)
    for x, y in keep:
        pr, pc = full.world_to_cell(x, y)
        r, c = np.append(r, pr), np.append(c, pc)
    r0, r1 = max(r.min() - 1, 0), min(r.max() + 2, rows)
    c0, c1 = max(c.min() - 1, 0), min(c.max() + 2, cols)
    return OccupancyMap(grid[r0:r1, c0:c1].copy(), res,
                        occ_map.origin_x + c0 * res, occ_map.origin_y + r0 * res)


def obstacle_distance(cmap: OccupancyMap) -> np.ndarray:
    """Metres from each cell to the nearest occupied cell, up to SAFE_DISTANCE_M
    (inf beyond that). Done as one array shift per nearby offset, no scipy."""
    occupied = cmap.grid == OCCUPIED
    h, w = occupied.shape
    n = math.ceil(cfg.SAFE_DISTANCE_M / cmap.resolution)
    padded = np.pad(occupied, n)
    dist = np.full((h, w), np.inf)
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            d = math.hypot(dr, dc) * cmap.resolution
            if d > cfg.SAFE_DISTANCE_M:
                continue
            # True where the cell at offset (dr, dc) is occupied
            hit = padded[n + dr:n + dr + h, n + dc:n + dc + w]
            dist[hit] = np.minimum(dist[hit], d)
    return dist


def step_costs(cmap: OccupancyMap) -> np.ndarray:
    """Cost per metre of driving through each cell. inf = never enter.

    - not known free, or too close to a wall (no-go zone): inf
    - inside SAFE_DISTANCE_M: SAFE_DISTANCE_M / distance, so cost rises
      smoothly as the path nears a wall (1 at the edge of the zone)
    - everywhere else: 1
    """
    dist = obstacle_distance(cmap)
    # Distances are between cell centres; a wall can be half a cell nearer.
    no_go = cfg.ROBOT_RADIUS_M + cmap.resolution / 2
    with np.errstate(divide="ignore"):
        cost = np.maximum(1.0, cfg.SAFE_DISTANCE_M / dist)
    cost[dist < no_go] = np.inf
    cost[cmap.grid != FREE] = np.inf
    return cost