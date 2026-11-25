# Rakan: Cost map, frontiers and the A* route home

## My part in one paragraph
The planner takes the map from SLAM and the robot's position, and works out where to explore next and how to get back to the charger.
- **In:** the occupancy map from SLAM and the robot's pose.
- **Out (`PlanOutput`, defined in `robot/interfaces.py`):** a path to the next unexplored area, a path home, the length of the route home in metres (the battery module uses it to decide when to turn back), and whether exploration is finished.

Tests for every part, with pictures, are in [TESTS.md](TESTS.md).

---

## 8 Nov: planner settings

### What I did
Added six planner settings to `config.py`: robot radius, free/wall thresholds, a 10 cm planning grid, a minimum frontier size and a frontier switch margin. PR #2, reviewed and merged.

### Decisions and why
- **Shared settings went through a pull request.** `config.py` is shared by the whole team, so my new numbers went in with a pull request (PR #2) that everyone could see, and not straight into my branch.

### Problems and how I solved them
- **Branches had split apart** (`git pull` refused). Merged instead of rebasing, because the branch was already on GitHub.

---

## 10 Nov: cost map

### What I did
Built the **cost map** (`robot/planning/costmap.py`). It turns SLAM's map into a grid that says where the robot may drive and how much each cell "costs" to drive through. Tested on a hand-drawn room with a door: all checks pass, and it builds in about 10 ms.

### How it works
SLAM's map says, for every 5 cm cell, how likely it is to be a wall. The cost map:
1. Groups the cells into 10 cm cells and labels each one free, wall or unknown.
2. Keeps only the part of the map that has been explored, plus the robot and the charger.
3. Gives each cell a cost: walls, unknown space and a strip right next to walls are forbidden; cells near a wall are allowed but cost more; open space costs the least.

A* will then find paths that stay away from walls but can still fit through doors.

### Decisions and why
- **Bigger squares.** SLAM's map is made of tiny 5 cm squares. I join them into 10 cm squares, so there are 4 times fewer squares to check. This makes planning faster, and 10 cm is still small compared to the robot.
- **When in doubt, it's a wall.** When I join the small squares, if any of them is a wall, the big square counts as a wall. A square only counts as free if all of it is free. This way a thin wall can never get lost.
- **Only trust a square once we're fairly sure.** SLAM gives each square a "how likely is this a wall" number from 0 to 1. Below 0.35 counts as free, above 0.65 counts as a wall, and anything in between counts as "not sure yet". So one bad sensor reading can't fool the planner.
- **Two safety zones around walls.**
  - *Forbidden zone (11 cm):* the robot is about this big, so its centre can never come this close to a wall.
  - *Careful zone (up to 25 cm):* the robot can drive here, but it costs a bit more, so it prefers the middle of the room.
  - Why not make all 25 cm forbidden? Then narrow doors would look blocked.
- **Only drive where we've already seen.** Paths never go through unexplored space. That way the distance home is a real, safe route, which matters because the battery uses that distance to decide when to turn back.
- **No extra libraries.** Everything uses NumPy, which the team already has, so nobody needs to install anything new.

### Problems and how I solved them
- **numpy wouldn't load on Python 3.15.** Made a project environment on Python 3.13 (`.venv`), which is git-ignored.

---

## 11 Nov: frontiers

### What I did
Built **frontier finding** (`robot/planning/frontiers.py`). It finds the edges between explored and unexplored space, which are the places worth exploring next. Started a test log with pictures in [TESTS.md](TESTS.md).

### How it works
This idea comes from Yamauchi (1997), the paper our project builds on.
1. A frontier square is a free square right next to an unexplored square. From there, the robot's lidar can see into the unknown.
2. Frontier squares that touch each other are joined into one frontier (like the paint-bucket tool in Paint), so a doorway counts as one place to visit.
3. Frontiers that are too small are thrown away.

### Decisions and why
- **Ignore tiny frontiers.** A frontier shorter than 30 cm is ignored. Gaps that small are usually sensor noise or too narrow for the robot, and chasing them would waste battery.
- **"No frontiers" doesn't always mean "done".** It can mean the robot has explored everything, or that it hasn't seen anything yet (right at the start). The planner has to tell these apart, or the robot would go straight home at the start.

### Tests
Tested on three maps: a room with a door and a small crack (only the door counts), a closed room (nothing left to explore), and an unexplored map (no crash). All passed. Details and pictures in [TESTS.md](TESTS.md).

---

## 13 Nov: path search (A* and Dijkstra)

### What I did
Built **path search** (`robot/planning/search.py`). It finds the cheapest path across the cost map, either home to the charger or to the nearest frontier. I wrote it to follow the standard A* steps (OPEN list, CLOSED list, f_cost = g_cost + h_cost), so each step matches the textbook version.

### How it works
- **g_cost** = how far the robot has actually travelled to reach a square. **h_cost** = a straight-line guess of how far is left. **f_cost** = g_cost + h_cost.
- The search keeps a list of squares to look at (OPEN) and squares already done (CLOSED). Each time, it picks the square in OPEN with the lowest f_cost, checks its 8 neighbours, and remembers which square it came from. When it reaches the goal, it follows those back to get the path.
- **A\* for the route home:** one known destination, so the guess steers the search towards the charger. That makes it fast.
- **Dijkstra for frontiers:** many possible destinations. With the guess set to 0, the search spreads out evenly from the robot, and the first frontier it reaches is the nearest by real driving distance.

### Decisions and why
- **One function for both.** Dijkstra is just A* with the guess switched off. One function means one piece of code to test and trust.
- **Nearest by driving distance, not as the crow flies.** A frontier behind a wall can be close in a straight line but far to drive. Frontiers the robot can't reach are skipped automatically.
- **The guess never overestimates.** A straight line is never longer than the real route, so A* always finds the best path. The test checks that A* and Dijkstra give exactly the same answer.
- **8 directions, but no cutting corners.** The robot can move diagonally, but not squeeze diagonally past the corner of a forbidden square.

### Problems and how I solved them
- **A robot pressed right against a wall can get stuck,** because every square around it is forbidden. Found while testing. The fix (letting the robot drive out of the forbidden strip it's standing in) goes in `planner.py`.
- **Big maps are slower:** about 160 ms per search on a 30 x 20 m office. Planned fix in `planner.py`: plan the route home every time (the battery needs it), but search for frontiers less often.

### Tests
Tested the route home around an inside wall, A* vs Dijkstra giving the same answer, finding the door as the nearest frontier, and unreachable goals. All passed. Details and picture in [TESTS.md](TESTS.md).

---

## 15 Nov: the planner, and the first run in Webots

### What I did
Built the real **planner** (`robot/planning/planner.py`), which replaces the placeholder. It joins the cost map, frontiers and path search into the `Planner` that the main loop calls, and keeps the class name and `update()` exactly as in `interfaces.py`. Tested it on hand-drawn maps (`test_planner.py`), then ran it in Webots for the first time.

### How it works
Every 0.32 s the planner:
1. Builds the cost map from SLAM's map.
2. Finds the route home with A*, every time, because the battery needs a fresh distance.
3. Finds the nearest frontier with Dijkstra, and keeps its current target unless another one is clearly closer.
4. Thins both paths down to a few waypoints and sends them out, with the route home's length in metres and whether exploration is finished.

### Decisions and why
- **Never send "infinity" for the route home.** If there is no route yet (at the start, nothing is mapped), the planner sends the straight-line distance to the charger. Infinity would make the battery turn back straight away. The placeholder planner already did this, so nothing changed for the team.
- **"Finished" only when the robot can see the floor under it.** No frontiers counts as finished only if the robot's own square is mapped as free. On a blank map even that square is unknown, so the robot knows it has only just started.
- **Stick with a frontier unless another is 1 m closer.** Stops the robot flipping between two frontiers at about the same distance and wasting battery.
- **A small exit when stuck next to a wall.** If the robot is inside the forbidden strip, only the free squares right around it are opened (at a high cost), so it drives out the shortest way. Every other path stays safe. Same around the charger.
- **Few waypoints, same length.** Only the corners of the path are kept, so the controller gets a clean path (in the test, 32 squares became 5 waypoints). The distance sent to the battery is still the full route.
- **Searching for frontiers less often: not needed yet.** I measured it: about 10 ms per update in a room, and about 130 ms in the worst case (a 30 x 20 m office fully mapped, with the only frontier on the far side). Usually the nearest frontier is close and the search stops early. I'll add it only if Webots gets slow on big maps.

### Problems and how I solved them
- **The robot stuck against a wall** (found on 13 Nov): fixed with the small exit above.
- **"No frontiers" at the start looked like "finished"** (found on 11 Nov): fixed with the "floor under me" rule above.

### Tests
- **Hand-drawn maps:** the normal route, an unexplored map, a robot pressed against a wall, a closed room, and two doors. All passed.
- **Webots (Stage 1):** with the placeholder SLAM, the robot stayed in `explore`, the route home was always a real number matching the straight-line distance, and nothing crashed.

Details and picture in [TESTS.md](TESTS.md).

### Still to check
How it behaves on a real map once Kangbo's mapping is merged (16 to 17 Nov), and its speed on a big office.

---

## 25 Nov: fixing the "stuck at a frontier" stall, and the first run with real SLAM

### What I did
Fixed a stall Yuhao found in his true-pose test: the robot stopped next to a frontier and waited there forever. Added a test for it (`test_planner.py`, test 6), then ran the full system in Webots with the real SLAM to check the fix.

### The problem
- Normally, when the robot reaches a frontier, the lidar sees the unknown space behind it, the frontier disappears, and the planner picks a new one.
- Some frontiers never disappear. For example, a patch of the map that SLAM keeps reading as "not sure" counts as unknown forever.
- The robot drove up to such a frontier, the controller stopped it (within 15 cm counts as "arrived"), and the planner sent it to the same spot on every update. `exploration_done` stayed False, so the robot never moved on or went home.
- The root cause: the planner had no memory of the targets it had already reached.

### How the fix works
1. If the robot is within 15 cm of its current target, the planner remembers that spot as "visited" and drops the target.
2. When looking for the nearest frontier, it skips any frontier square within 30 cm of a visited spot.
3. If only visited frontiers are left, there is no target, so exploration counts as finished and the robot can go home.

### Decisions and why
- **"Reached" uses the controller's own distance (`WAYPOINT_REACHED_M`, 15 cm).** The planner and the controller then agree on what "arrived" means. If the planner used a smaller number, the controller would stop while the planner was still waiting.
- **The skip distance reuses `MIN_FRONTIER_SIZE_M` (30 cm).** A leftover piece of frontier smaller than that is ignored anyway, and reusing an existing setting meant no change to the shared `config.py`.
- **Trade-off:** a skipped frontier is never visited again, even if it would later have become a real one. But a frontier the robot stood right next to and still couldn't clear is almost always a map artefact, so this is the usual approach in frontier exploration.

### Tests
- **Hand-drawn map (test 6):** a closed room with a "not sure" patch the lidar can never clear. Before the fix, the planner kept the same target forever. After it, the robot visits 4 targets around the patch and then finishes. The test fails without the fix and passes with it. All earlier planner tests still pass.
- **Webots, true pose, small office seed 100:** the robot no longer froze where Yuhao's run did. It kept exploring until the battery ran out.

Details and the map picture in [TESTS.md](TESTS.md) (sections 6 and 7).

### Problems found (not in my part)
The Webots run showed that **SLAM got lost early and didn't know it**. Its heading suddenly went wrong by about 66 degrees and never recovered, so by the end it was several metres off. Its uncertainty (`pos_std`) still said a few millimetres the whole time. This matters for the whole project:
- "Ours" only grows the reserve when the uncertainty grows, so it never did.
- In true-pose mode, the map is still built from SLAM's wrong position, so the planner got a correct position on a scrambled map. That is probably why the robot looped in a corner, sat still with no route home, and ran out of battery near the charger.

I sent the evidence to the team (Bhavan: particles too tightly bunched to recover; Jidnyesh: odometry during turns; Kangbo: an uncertainty measure that can notice being lost) and suggested a small PR so true-pose mode also builds the map from the true position.

### Still to check
How the planner behaves on a correct map. Once true-pose mode builds the map from the true position, rerun this test and check the corner loop and the "no route home" are gone.
