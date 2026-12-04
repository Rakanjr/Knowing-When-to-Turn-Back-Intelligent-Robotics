"""
Path search on the cost map: A* to one place, or Dijkstra to the nearest of many.
"""

import heapq
import math

# The 8 neighbours of a cell (straight and diagonal) and how far away each one is, in cells.
NEIGHBOURS = [(dr, dc, math.hypot(dr, dc))
              for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]


def search(cmap, cost, start, goals, target=None):
    """A* search from `start` to whichever cell in `goals` is cheapest to reach.

    cmap:   the coarse OccupancyMap (for its resolution)
    cost:   cost per metre of each cell, from step_costs(); inf = not traversable
    start:  (row, col) of the robot. Its own cost is never checked, so the
            robot's own cell may be a no-go cell.
    goals:  set of (row, col) cells; reaching any one of them is enough
    target: (row, col) the h_cost aims at, when there is one goal.
            None = h_cost is always 0, which turns A* into Dijkstra
            (used when there are many goals, e.g. all the frontier cells).

    Returns (path, g_cost): path is a list of (row, col) from start to the
    goal, or ([], inf) if no goal can be reached.

    g_cost = cost of the best path found so far from start to a cell
    h_cost = guessed cost from a cell to the target (straight-line distance)
    f_cost = g_cost + h_cost
    """
    rows, cols = cost.shape
    c = cost.tolist()  # plain lists are much faster than NumPy for one cell at a time
    res = cmap.resolution

    def h_cost(cell):
        # Straight-line distance to the target. Never more than the real cost
        # (every cell costs at least 1 per metre), so A* still finds the best path.
        if target is None:
            return 0.0
        return math.hypot(cell[0] - target[0], cell[1] - target[1]) * res

    # OPEN: cells to be evaluated, kept as a heap so the lowest f_cost comes out first.
    # CLOSED: cells already evaluated.
    open_heap = []
    closed = set()
    g_cost = {start: 0.0}
    parent = {start: None}

    # add the start node to OPEN
    heapq.heappush(open_heap, (h_cost(start), start))

    while open_heap:
        # current = node in OPEN with the lowest f_cost; remove it from OPEN
        _, current = heapq.heappop(open_heap)
        if current in closed:
            continue  # an old copy of a cell we already evaluated (see note below)
        # add current to CLOSED
        closed.add(current)

        # if current is the target node: path has been found
        if current in goals:
            path = []
            cell = current
            while cell is not None:  # follow the parents back to the start
                path.append(cell)
                cell = parent[cell]
            return path[::-1], g_cost[current]

        # for each neighbour of the current node (8 neighbours)
        r, col = current
        for dr, dc, distance in NEIGHBOURS:
            nr, nc = r + dr, col + dc
            neighbour = (nr, nc)

            # if neighbour is not traversable or neighbour is in CLOSED: skip it
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if c[nr][nc] == math.inf or neighbour in closed:
                continue
            # Not traversable either: cutting diagonally past the corner of a no-go cell.
            if dr and dc and (c[r][nc] == math.inf or c[nr][col] == math.inf):
                continue

            # if new path to neighbour is shorter OR neighbour is not in OPEN
            new_g = g_cost[current] + distance * res * c[nr][nc]
            if new_g < g_cost.get(neighbour, math.inf):
                # set f_cost of neighbour, set parent of neighbour to current
                g_cost[neighbour] = new_g
                parent[neighbour] = current
                # add neighbour to OPEN (with its new f_cost)
                heapq.heappush(open_heap, (new_g + h_cost(neighbour), neighbour))

    return [], math.inf  # OPEN is empty: no path exists

# Note: Python's heap can't change the f_cost of a cell already inside it.
# So when a shorter path to a cell is found, we push it again with the new,
# lower f_cost. The old copy is left behind and skipped later, because by the
# time it comes out of the heap the cell is already in CLOSED.