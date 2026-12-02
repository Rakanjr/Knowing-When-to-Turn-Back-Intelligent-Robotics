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

---

## 30 Nov: combining the fixes, and knowing when exploration is finished

### What I did
- Tested Jidnyesh's update before using it. It changed SLAM, control, the main loop and my planner, so I brought it into my branch and checked how it affected my part.
- Fixed a planner bug in the update that could stop exploration from finishing, and added two tests (`test_planner.py`, tests 7 and 8).
- Fixed true-pose mode and made the changes Yuhao's battery test tool needed, then merged everything into `development` (PR #12).

### The planner bug
- **The problem:** exploration only finished when there were no unvisited frontiers left, **even if the robot couldn't reach the ones that were left**. It would wander until the battery sent it home.
- **Why the check had changed:** when the robot gets stuck, the planner now skips that target for a while. With the old check, it could think it was finished while its targets were only being skipped. The new check avoided that, but it also counted frontiers the robot could never reach.
- **The fix:** if there is no path to a frontier, search again with the skipped ones included. If it can reach one, it isn't finished. If it can't reach any, it is.

### Changes outside the planner
- **True-pose mode builds its map from the true position,** so a wrong SLAM position can't scramble the map. It also keeps driving if SLAM loses tracking. The reserve still uses SLAM's uncertainty.
- **The true position is read in every run,** to record position error and let Yuhao's tool check that the robot really docked. Normal runs still use SLAM to drive.
- **Yuhao's tool:** it can't read a formula, so `DRAIN_PER_METRE` is now a plain number with the same value (0.875). I also stopped the main loop drawing on the tool's stand-in map window, which would have crashed the run.

### Decisions and why
- **Search twice only when needed.** The second search only runs if the first finds no path, so it usually adds no extra work.
- **Test both sides.** Test 7 checks that an unreachable frontier doesn't keep exploration going. Test 8 checks that a skipped frontier is tried again. The original check fails test 8, and the updated one fails test 7.
- **Merged without waiting for a teammate's review,** so Yuhao could start testing sooner. The trade-off is that nobody else had checked the changes to the shared files.

### Tests
- **Planner tests:** all pass, including tests 7 and 8.
- **SLAM, mapping and control tests:** all 53 that run without `pytest` pass. The other 5 weren't run.
- **Yuhao's tool:** its checks pass. Just before a final spacing cleanup, it also completed all three versions on small seed 100 with 1.5 times the normal battery drain, and all three really docked.
- **Webots with the planner fix:** small offices, using SLAM and the fixed reserve. These runs didn't check the finish bug itself; test 7 does that.

| Seed | Outcome | Time | Battery left | Area mapped | Average position error |
|---|---|---|---|---|---|
| 100 | Docked | 307 s | 41% | 94.7% | 0.105 m |
| 101 | Docked | 417 s | 22.6% | 95.1% | 0.058 m |

### Problems found
- **A line I forgot to delete crashed true-pose mode.** The planner tests passed because they don't run `explorer.py`. Comparing my files with the tested version found it, and a short Webots run confirmed the crash. **Lesson:** run Webots after changing the main loop.
- **The same seed can give different results.** Seed 100 later took 564 s and finished with 4% battery, using the same code. I don't know why, so we shouldn't rely on single runs.
- **The reserve barely changed.** In the small office, fixed and adaptive gave the same result because the robot finished exploring before the battery mattered. The adaptive reserve only ranged from 2.07 to 2.34.
- **SLAM isn't reliable in the medium office.** On seed 100, it was 1.06 m off on average. The robot reported docking but was really 0.82 m from the charger (the limit is 0.25 m).
- **The robot is faster than a real Burger.** The update raised its speed to 0.26 m/s, above the Burger's 0.22 m/s limit. The report needs to explain this if we keep it.

---

## 1 Dec: reviewing PR #13, and why the route home disappears

### What I did
- Reviewed and merged Yuhao's PR #13, which adds turns to the estimate of the battery needed to get home.
- Went through Yuhao's seed 100 results. All four true-pose runs docked. With SLAM, the small office worked, but both reserves failed in the other three. Five of those six failed runs ended with the robot spinning after SLAM lost tracking.
- Looked into why the route home disappears in the large office.
- Added a better backup route home to the planner, and two tests for it (`test_planner.py`, tests 9 and 10).

### How I tested it
I ran large seed 100 in Webots and saved the map whenever the route disappeared. I couldn't repeat Yuhao's exact run, so I used four different sets of SLAM random numbers to get different paths. **In 2 of the 4 runs, the route disappeared on the way home** and the battery ran out before the robot could dock. Yuhao's run may have the same cause, but I'd need its map to check.

### What I found
1. **The main cause is SLAM drift, mostly along the corridor.** The overall left-right error changed by 2.10 m and 1.51 m in the corridor, but only 0.14 m elsewhere in each run. Some errors outside the corridor may have cancelled out. SLAM then drew the corridor's end wall in the wrong place, **between the robot and the charger**. In one run, it put the robot 2.2 m from the charger when it was really 0.63 m away.
2. **SLAM didn't notice.** The scans still matched to about 1 cm, and the uncertainty stayed at about 1.5 cm. Corridor walls look much the same as the robot drives past them, so the lidar may not be able to tell how far along it is. **We still need to prove this is the cause.**
3. **The planner's backup route was too strict.** It tried to retrace the whole trip, so one wall square anywhere along it cancelled the route. On the saved maps, the full trip was 31-96 m long, although the charger was less than 6 m away.

![Maps from two runs where a false wall blocked the way home](images/route_lost.png)

*How to read it:* these are the maps when the route was lost, **using a trial version of the new backup route**. White = free, black = walls, grey = unknown. Blue = where SLAM thinks the robot is, green = where it really is, red star = charger, orange line = where SLAM thinks it has driven. In both maps, a wall drawn in the wrong place separates the robot's SLAM position from the charger.

### The new backup route
It keeps Jidnyesh's idea of using where the robot has already driven, but it doesn't have to retrace the whole trip:
1. The planner tries the normal route home first. If it finds one, it doesn't use the backup.
2. If there's no normal route, `open_trail` also allows the squares the robot has driven on and the ones next to them, **but never walls**. These squares can be "not sure" or close to a wall.
3. A* searches again. It can combine driven squares with open floor, so it can take shortcuts and avoid blocked parts of the old path.

### Decisions and why
- **Trust driven squares, but only as a backup.** The robot has been there before, so SLAM drift may be why they now look blocked. But drift can also put the trail in the wrong place, so the normal route always comes first.
- **Include the squares next to the trail.** A* can't cut diagonally past a closed square, so a trail only one square wide could be blocked at its turns.
- **Use the highest normal cost.** A* prefers normal floor when the routes are similar.
- **Never go through walls,** because they could be real. If walls block every way home, there's still no route.
- **Use a copy of the costs,** so the backup squares are only used to get home and never for exploring.
- **Leave `remembered_home` in the file.** The planner no longer uses it, but one of Jidnyesh's tests does. We can remove both together later.
- **Trade-off:** the backup can go closer to walls than the normal route. The controller still avoids obstacles, but this is less safe.

### Tests
- **Test 9:** a "not sure" strip blocks the normal route, and there's a wall on an old part of the trip. The old backup gives up; the new one finds a route under 2.5 m.
- **Test 10:** a wall blocks the whole way home, so there must be no route. This test fails if the backup is allowed to go through walls.
- **All tests:** the planner, cost map, frontier and search tests pass. So do the 53 SLAM, mapping and control tests that run without `pytest`. The other 5 weren't run.
- **4 saved maps:** the old backup was blocked on all four. The new one found a 4.2-6.9 m route on each.
- **Webots, when the route was lost:** in the two large seed 100 runs that lost it for good, the robot got about 1.6 m and 0.2 m closer by SLAM's position. A false wall then blocked the route, and the battery still ran out. On large seed 102, a 0.6 s gap disappeared, but tracking problems still left the robot stuck until the time limit.
- **Webots, when the route was never lost:** small seed 100 (normal random numbers) and two large seed 100 runs gave the same results as before. The small run really docked. One large run ran out of battery; the other reported docking but was really 0.59 m away.

### What this means
The new backup can help with small map errors, but **it didn't change how any of these runs ended**. It can't help when a false wall blocks the whole way home, and driving through it isn't safe because the robot could hit a real wall. The main fix has to come from SLAM.

### Still to check
- Whether scan matching causes the corridor drift, and whether fixing SLAM keeps the route home open.
- Whether the same problem caused Yuhao's missing route. I'd need the map from that run.
- What the robot should do when there's no safe route, so it doesn't spin until the battery runs out.
