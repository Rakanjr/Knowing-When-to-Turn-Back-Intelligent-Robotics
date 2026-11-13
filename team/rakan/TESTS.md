# Rakan: test log

Each part of the planner is tested on its own first, on maps drawn by hand, before it runs in Webots. Each test checks the results automatically and saves the picture shown here.

To re-run a test (from the repo root):

```bash
.venv/bin/python -m robot.planning.test_costmap
.venv/bin/python -m robot.planning.test_frontiers
.venv/bin/python -m robot.planning.test_search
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
