"""
Frontiers: the edges between explored free space and unexplored space.
"""

from collections import deque

import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap
from robot.planning.costmap import FREE


def frontier_cells(cmap: OccupancyMap) -> np.ndarray:
    """True for free cells that touch an unknown cell (up, down, left or right)."""
    # Padding with False: the edge of the map is not "unexplored".
    unknown = np.pad(cmap.grid == OccupancyMap.UNKNOWN, 1)
    touches = (unknown[:-2, 1:-1] | unknown[2:, 1:-1]
               | unknown[1:-1, :-2] | unknown[1:-1, 2:])
    return (cmap.grid == FREE) & touches


def find_frontiers(cmap: OccupancyMap):
    """Group touching frontier cells into frontiers and drop the small ones.

    Returns a list of frontiers, each a list of (row, col) cells.
    """
    todo = set(map(tuple, np.argwhere(frontier_cells(cmap)).tolist()))
    min_cells = round(cfg.MIN_FRONTIER_SIZE_M / cmap.resolution)
    frontiers = []
    while todo:
        # Flood fill: start from any frontier cell, collect every cell touching it
        # (including diagonally), then the cells touching those, and so on.
        start = todo.pop()
        group, queue = [start], deque([start])
        while queue:
            r, c = queue.popleft()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, c + dc)
                    if n in todo:
                        todo.remove(n)
                        group.append(n)
                        queue.append(n)
        if len(group) >= min_cells:
            frontiers.append(group)
    return frontiers