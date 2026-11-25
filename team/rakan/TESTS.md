# Rakan: test log

Each part of the planner is tested on its own first, on maps drawn by hand, before it runs in Webots. Each test checks the results automatically and saves the picture shown here.

To re-run a test (from the repo root):

```bash
.venv/bin/python -m robot.planning.test_costmap
.venv/bin/python -m robot.planning.test_frontiers
.venv/bin/python -m robot.planning.test_search
.venv/bin/python -m robot.planning.test_planner
```

---

## 1. Cost map (10 Nov)

**What we tested:** a 4 x 3 m room around the charger with a 1 m door in the right wall. Everything outside the room is unexplored.

**What should happen:**
- Walls, a strip right next to the walls, and unexplored space are all forbidden.
- Squares a little further from the walls are allowed but cost a bit more.
- The middle of the room is cheapest.
- The door must stay open, even after the safety zones are added.

**What happened:** all checks passed. Building the cost map took about 10 ms.

![Cost map of the test room](images/costmap.png)

*How to read it:* white = forbidden (walls, the strip next to them, and unexplored space). Yellow = normal cost. Dark purple = near a wall, allowed but 25% more expensive. The gap on the right is the door, still open. The red star is the charger.

**What it means:** the robot will keep away from walls when it can, but can still get through doors.

---

## 2. Frontiers (11 Nov)

**What we tested:** three maps.
1. The same room, with a 1 m door on the right and a 20 cm crack in the top wall.
2. A closed room with no openings.
3. A map where nothing has been explored yet (what the placeholder SLAM gives for now).

**What should happen:**
1. Only the door counts as a frontier. The crack is too small to be worth visiting.
2. No frontiers: nothing left to explore.
3. No frontiers, and no crash.

**What happened:** all three passed. Test 1 found one frontier of 10 squares, centred on the door at (2.95, 0.00).

![Frontiers in the test room](images/frontiers.png)

*How to read it:* white = explored free space, black = walls, grey = unexplored. The blue dots are the frontier: the edge where explored space meets unexplored space. The crack at the top (grey notch at x = 0 to 0.2) has no dots, because it is under the 30 cm minimum.

**What it means:** the robot will only head for openings big enough to matter, so it won't waste battery chasing gaps and sensor noise.

**Note for later:** "no frontiers" can mean *finished exploring* (test 2) or *nothing seen yet* (test 3). The planner must tell these apart, so the robot doesn't go home at the very start. This is handled in `planner.py`.

---

## 3. Path search: A* and Dijkstra (13 Nov)

**What we tested:** the same room, now split by an inside wall with an opening at the top. The robot starts on the far side of that wall from the charger.

**What should happen:**
1. The route home (A*) goes around the inside wall, through the opening, and never through a forbidden square.
2. Dijkstra finds exactly the same best route as A*, which shows the A* guess only speeds things up and never changes the answer.
3. The search for the nearest frontier (Dijkstra) ends at the door.
4. If the goal can't be reached (charger boxed in, or no goals at all), the search says "no route" and doesn't crash.

**What happened:** all four passed. The route home is 3.72 m (the straight line is 2.21 m), found in about 1 ms. The frontier search reached the door at (2.95, -0.35).

![Route home and route to the nearest frontier](images/search.png)

*How to read it:* white = free, black = walls, grey = unexplored. The black dot is the robot and the red star is the charger. Blue line = route home (A*), going over the inside wall through the opening. Green dashed line = route to the nearest frontier (Dijkstra), ending at the door.

**What it means:** the robot can find its way home around obstacles, and always picks the frontier that is nearest by real driving distance, not as the crow flies.

**Notes for later:**
- The paths are zig-zaggy because they move square by square. `planner.py` will thin them into a few clean waypoints, while still measuring the full length for the battery.
- On a 30 x 20 m office, one search took about 160 ms. To keep the simulation fast, the frontier search will run less often than the route home.

---

## 4. The whole planner (15 Nov)

**What we tested:** the full planner, the way Webots uses it: a map and the robot's position go in, and out come a path to a frontier, a path home, the distance home, and "finished or not". Five cases:
1. The room with the inside wall, robot on the far side from the charger.
2. A map where nothing has been explored yet.
3. The robot pressed against a wall, inside the forbidden strip.
4. A closed room with the robot inside.
5. A room with two doors, the robot moving from one side to the other.

**What should happen:**
1. The route home goes round the inside wall and ends exactly on the charger; the frontier is the door.
2. Not finished; no frontier; the distance home is the straight line, never infinity.
3. The robot still gets a route home and a path to the door.
4. Finished.
5. The robot keeps its first door when the other is only a bit closer (0.4 m), and switches when the other is much closer.

**What happened:** all five passed. The route home is 3.64 m in 5 waypoints, and one planner update took about 10 ms.

![The planner's output](images/planner.png)

*How to read it:* white = free, black = walls, grey = unexplored. The black dot is the robot and the red star is the charger. Blue = route home and green dashed = route to the frontier; **each dot is a waypoint** the controller gets. Compare with section 3: the 32-square zig-zag home is now 5 clean points.

**What it means:** the planner gives the controller simple paths and the battery a real distance, and it copes with the awkward cases: nothing mapped yet, stuck next to a wall, and two frontiers at about the same distance.

---

## 5. First run in Webots (15 Nov)

**What we tested:** the real planner inside the full Webots loop (`worlds/test_office.wbt`), with the placeholder SLAM (its map stays all unexplored) and the true position (`USE_TRUE_POSE = True`). About 45 seconds of simulated time.

**What should happen:**
- No crash.
- The robot stays in `explore`, and doesn't go home at the start.
- The distance home is never infinity, and matches the straight line to the charger (nothing is mapped, so there is no other route).

**What happened:** all three. Part of the console:

```
[explorer] t=    0.1s  state=explore  battery= 100.0  reserve=  5.0  pose=(-0.00, +0.00, +0 deg)  home=0.0 m
[explorer] t=   30.2s  state=explore  battery=  97.4  reserve=  5.0  pose=(+4.52, -0.00, -0 deg)  home=4.5 m
[explorer] t=   45.3s  state=explore  battery=  96.2  reserve=  5.0  pose=(+4.75, +1.97, +92 deg)  home=5.1 m
```

*How to read it:* `home` is the distance my planner sends the battery. At (4.75, 1.97) the straight line to the charger is 5.14 m, and the planner sent 5.1 m. The robot just wanders (forward, turning left at obstacles), because with an empty map there is no frontier to drive to. That's expected.

**What it means:** the planner works inside the real loop. The proper test, with the robot driving to frontiers, comes when Kangbo's mapping is merged (16 to 17 Nov).

---

## 6. A frontier the robot can never clear (25 Nov)

**Why:** in Yuhao's true-pose test, the robot stopped next to a frontier and waited there forever. The lidar could never clear that frontier, and the planner kept sending the robot back to it.

**What we tested:** a closed room (no doors) with a small 30 x 30 cm patch the map reads as "not sure" (probability 0.45), like a patch SLAM can't make up its mind about. The test "drives" the robot straight onto each target it is given, the way the controller would, for up to 20 updates.

**What should happen:**
1. The robot finishes (`exploration_done` becomes True) instead of waiting at the patch forever.
2. It is never sent back to a target it has already reached.

**What happened:** both passed. The robot visited 4 targets around the patch, then finished. **Without the fix the same test fails**: the planner keeps the same target forever, so the test checks the right thing.

**What it means:** a frontier that can't be cleared no longer traps the robot. Once it has stood there, the planner moves on to the next one, or finishes if there are none left.

---

## 7. First run with the real SLAM in Webots (25 Nov)

**What we tested:** the full system in Webots on the small office, seed 100 (`worlds/gen_small_seed100.wbt`), in true-pose mode, with the battery draining 1.5 times faster (Yuhao's test settings, changed in `config.py` only for this run).

**What should happen:** the robot no longer freezes at a frontier where Yuhao's run did.

**What happened:**
- **The fix worked.** The robot didn't freeze, and kept finding new frontiers until the battery ran out.
- **But SLAM got lost.** Early in the run, SLAM's heading suddenly went wrong by about 66 degrees and never recovered. By the end, SLAM's position was several metres from the real one, while its uncertainty (`pos_std`) still said a few millimetres.
- Because the map is built from SLAM's position, it came out scrambled: the office appears several times, overlapping and rotated.

![SLAM map from the seed 100 run](images/webots_seed100_map.png)

*How to read it:* white = free, black = walls, grey = unexplored. The rooms should be straight and appear once. Instead, the same walls appear several times at different angles, because SLAM's idea of where the robot was (and which way it faced) went wrong.

**What it means:**
- The planner fix works in the real loop.
- In true-pose mode, the planner gets the real position but a map built from SLAM's wrong one. That is probably why the robot looped in a corner, sat still with no route home, and ran out of battery near the charger. These look like planner problems but come from the map.
- The planner needs one more check on a correct map, once true-pose mode builds the map from the true position. Sent to the team: Bhavan (particles too bunched to recover), Jidnyesh (odometry during turns), Kangbo (uncertainty that can notice being lost).
