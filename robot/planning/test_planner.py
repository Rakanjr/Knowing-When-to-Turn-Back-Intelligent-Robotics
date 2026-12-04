"""Run from the repo root:  .venv/bin/python -m robot.planning.test_planner"""

import math
import time

import matplotlib.pyplot as plt

from robot import config as cfg
from robot.interfaces import OccupancyMap, Pose
from robot.planning.planner import Planner


def room(right_door=True, left_door=False, inside_wall=False):
    """A known 4 x 3 m room from (-1, -1.5) to (3, 1.5) around the charger,
    everything outside unknown. Optional 1 m doors in the right and left walls,
    and an inside wall at x = 1 with an opening above y = 0.6."""
    m = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
    r0, c0 = m.world_to_cell(-1.0, -1.5)
    r1, c1 = m.world_to_cell(3.0, 1.5)
    m.grid[r0:r1 + 1, c0:c1 + 1] = 1.0          # walls (outer box)...
    m.grid[r0 + 1:r1, c0 + 1:c1] = 0.0          # ...hollowed out = free inside
    dr0, _ = m.world_to_cell(0, -0.5)
    dr1, _ = m.world_to_cell(0, 0.5)
    if right_door:
        m.grid[dr0:dr1, c1] = 0.0
    if left_door:
        m.grid[dr0:dr1, c0] = 0.0
    if inside_wall:
        wr1, wc = m.world_to_cell(1.0, 0.6)
        m.grid[r0:wr1, wc:wc + 2] = 1.0
    return m


# 1. Normal case: route home goes round the inside wall, frontier is the door.
m = room(inside_wall=True)
t = time.perf_counter()
out = Planner().update(m, Pose(2.0, -1.0, 0.0))
ms = (time.perf_counter() - t) * 1000
fx, fy = out.path_to_frontier[-1]
print(f"route home {out.route_home_m:.2f} m in {len(out.path_home)} waypoints, "
      f"frontier at ({fx:.2f}, {fy:.2f}), update took {ms:.1f} ms")
assert out.path_home[-1] == (0.0, 0.0), "the route home ends exactly on the charger"
assert out.route_home_m > math.dist((2.0, -1.0), (0.0, 0.0)) + 1.0, "goes round the wall"
assert out.path_to_frontier[-1][0] > 2.5, "the frontier is the door on the right"
assert not out.exploration_done

# 2. Unseen terrain supplies no verified home route.
blank = OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M)
out = Planner().update(blank, Pose(1.0, 1.0, 0.0))
assert not out.exploration_done, "an unexplored map is not a finished one"
assert out.path_to_frontier == []
assert out.path_home == [] and math.isinf(out.route_home_m)

# 3. Robot pressed against the left wall (inside the forbidden strip): it still gets out.
out = Planner().update(m, Pose(-0.88, -1.0, 0.0))
assert out.path_to_frontier, "should find the door"
assert out.route_home_m < 2.0, "should find a short route home, not get stuck"

# 4. A closed room with the robot inside: exploration is done.
out = Planner().update(room(right_door=False), Pose(0.0, 0.0, 0.0))
assert out.exploration_done and out.path_to_frontier == []

# 5. Two doors: keep the current target unless the other is FRONTIER_SWITCH_M closer.
two = room(left_door=True)
p = Planner()
first = p.update(two, Pose(-0.3, 0.0, 0.0)).path_to_frontier[-1]   # left door is nearest
kept = p.update(two, Pose(1.2, 0.0, 0.0)).path_to_frontier[-1]     # right is only ~0.4 m closer
switched = p.update(two, Pose(2.3, 0.0, 0.0)).path_to_frontier[-1] # right is much closer
assert first[0] < 0 and kept[0] < 0, "keeps the left door"
assert switched[0] > 2.5, "switches to the right door"

# 6. A "not sure" patch the lidar can never clear (Yuhao's stall): once the robot
#    reaches a target it moves on, and finishes instead of waiting there forever.
patchy = room(right_door=False)
pr0, pc0 = patchy.world_to_cell(1.0, 0.5)
pr1, pc1 = patchy.world_to_cell(1.3, 0.8)
patchy.grid[pr0:pr1, pc0:pc1] = 0.45
p = Planner()
pose = Pose(0.0, 0.0, 0.0)
targets = []
for _ in range(20):
    out = p.update(patchy, pose)
    if out.exploration_done:
        break
    targets.append(out.path_to_frontier[-1])
    pose = Pose(*targets[-1], 0.0)   # drive straight onto the target, like the controller
assert out.exploration_done, "finishes instead of waiting at the patch"
assert len(set(targets)) == len(targets), "never sent back to a target it already reached"
print(f"stuck patch: {len(targets)} targets visited, then done")

# 7. The only frontier left can't be reached: finished, instead of wandering.
sealed = room(right_door=False)
ur0, uc0 = sealed.world_to_cell(4.0, -1.0)
ur1, uc1 = sealed.world_to_cell(5.0, 1.0)
sealed.grid[ur0:ur1, uc0:uc1] = 0.0          # free floor outside the closed room
out = Planner().update(sealed, Pose(0.0, 0.0, 0.0))
assert out.exploration_done, "an unreachable frontier doesn't keep exploration going"

# 8. The only frontier is skipped for now: not finished, and tried again later.
p = Planner()
p.deferred = [((2.95, y / 10), 5) for y in range(-5, 6)]   # skip the whole door until update 5
out = p.update(room(), Pose(0.0, 0.0, 0.0))
assert out.path_to_frontier == [] and not out.exploration_done, "a skipped door is not finished"
p.updates = 5
assert p.update(room(), Pose(0.0, 0.0, 0.0)).path_to_frontier, "tries the door again"

# 9. SLAM drift blocks the normal way home with a "not sure" strip, and puts a wall on
#    an old part of the trip that isn't on the way: still gets a short route home.
drift = room()
p = Planner()
for x, y in [(0.0, 0.0), (2.5, 0.0), (2.5, 1.0), (2.0, 0.0)]:
    p.update(drift, Pose(x, y, 0.0))
sr0, sc0 = drift.world_to_cell(1.0, -1.5)
sr1, sc1 = drift.world_to_cell(1.2, 1.5)
drift.grid[sr0:sr1, sc0:sc1] = 0.45          # the "not sure" strip, right across the room
wr, wc = drift.world_to_cell(2.5, 0.5)
drift.grid[wr - 2:wr + 2, wc - 2:wc + 2] = 1.0   # a wall on the trip, away from the way home
out = p.update(drift, Pose(2.0, 0.0, 0.0))
assert out.route_home_m < 2.5, "uses the squares it drove on, not the whole trip"

# 10. A wall right across the way home: no route, so it never drives through walls.
drift.grid[sr0:sr1, sc0:sc1] = 1.0
out = p.update(drift, Pose(2.0, 0.0, 0.0))
assert out.path_home == [] and math.isinf(out.route_home_m), "never goes through a wall"

# 11. A doorway seen from far away at an angle looks too narrow to drive through,
#     with free floor mapped beyond it: go and look from nearby instead of finishing,
#     and still finish (without visiting the same place twice) if it never opens up.
narrow = room()                                   # 1 m door in the right wall, y -0.5..0.5
nr0, nc = narrow.world_to_cell(3.0, -0.5)
nr1, _ = narrow.world_to_cell(3.0, 0.4)
narrow.grid[nr0:nr1, nc] = 1.0                    # only a 10 cm gap is left at the top
br0, bc0 = narrow.world_to_cell(3.1, -1.0)       # starts clear of the wall's column
br1, bc1 = narrow.world_to_cell(4.5, 1.0)
narrow.grid[br0:br1, bc0:bc1] = 0.0               # the floor seen through the gap
p = Planner()
pose = Pose(0.0, 0.0, 0.0)
looked = []
for _ in range(20):
    out = p.update(narrow, pose)
    if out.exploration_done:
        break
    looked.append(out.path_to_frontier[-1])
    pose = Pose(*looked[-1], 0.0)
assert looked and looked[0][0] < 3.0, "goes for a closer look from inside the room"
assert out.exploration_done and len(looked) <= 6, "finishes if the doorway never opens up"
assert len(set(looked)) == len(looked), "never sent back to the same spot"
print(f"narrow doorway: looked from {len(looked)} spots, then done")

# 12. The robot never gets closer to its target (e.g. turning back and forth in
#     front of an obstacle): give up on it for a while, then for good.
p = Planner()
targets = []
for _ in range(2000):
    out = p.update(room(), Pose(0.0, 0.0, 0.0))
    targets.append(p.target)
    if out.exploration_done:
        break
first_change = next(i for i, t in enumerate(targets) if t != targets[0])
assert cfg.FRONTIER_PROGRESS_UPDATES <= first_change <= cfg.FRONTIER_PROGRESS_UPDATES + 2, \
    "gives up on a target after about 30 s without progress"
assert out.exploration_done, "targets it never gets closer to are given up for good"
print(f"no progress: gave up on the door after {len(targets)} updates")

print("all planner checks passed")

# Plot case 1: the planner's waypoints (dots) on the map.
out = Planner().update(m, Pose(2.0, -1.0, 0.0))
plt.imshow(m.grid, origin="lower", cmap="gray_r", vmin=0, vmax=1,
           extent=[m.origin_x, m.origin_x + m.grid.shape[1] * m.resolution,
                   m.origin_y, m.origin_y + m.grid.shape[0] * m.resolution])
for path, style, label in [(out.path_home, "bo-", "route home"),
                           (out.path_to_frontier, "go--", "to frontier")]:
    px, py = zip(*([(2.0, -1.0)] + path))
    plt.plot(px, py, style, linewidth=2, label=label)
plt.plot(2.0, -1.0, "ko", markersize=8, label="robot")
plt.plot(0, 0, "r*", markersize=12, label="charger")
plt.xlim(-1.5, 3.5)
plt.ylim(-2.0, 2.0)
plt.legend(loc="lower left", fontsize=8)
plt.title(f"Planner output (route home {out.route_home_m:.2f} m)")
plt.savefig("team/rakan/images/planner.png", dpi=120, bbox_inches="tight")
plt.show()