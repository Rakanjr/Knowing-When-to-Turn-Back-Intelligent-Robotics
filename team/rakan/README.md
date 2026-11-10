# Rakan: Cost map, frontiers and the A* route home

## What I built
- **Cost map** (`robot/planning/costmap.py`): turns SLAM's map into a grid that says where the robot may drive and how much each cell "costs" to drive through.

## How it works
**Cost map.** SLAM's map says, for every 5 cm cell, how likely it is to be a wall. The cost map:
1. Groups the cells into 10 cm cells and labels each one free, wall or unknown.
2. Keeps only the part of the map that has been explored, plus the robot and the charger.
3. Gives each cell a cost: walls, unknown space and a strip right next to walls are forbidden; cells near a wall are allowed but cost more; open space costs the least.

A* will then find paths that stay away from walls but can still fit through doors.

## Inputs and outputs
(What my module takes in and gives out, as defined in `robot/interfaces.py`.)
- **In:** the occupancy map from SLAM and the robot's pose.
- **Out (`PlanOutput`):** a path to the next unexplored area, a path home, the length of the route home in metres (the battery module uses it to decide when to turn back), and whether exploration is finished.

## Decisions and why
- **Bigger squares.** SLAM's map is made of tiny 5 cm squares. I join them into 10 cm squares, so there are 4 times fewer squares to check. This makes planning faster, and 10 cm is still small compared to the robot.
- **When in doubt, it's a wall.** When I join the small squares, if any of them is a wall, the big square counts as a wall. A square only counts as free if all of it is free. This way a thin wall can never get lost.
- **Only trust a square once we're fairly sure.** SLAM gives each square a "how likely is this a wall" number from 0 to 1. Below 0.35 counts as free, above 0.65 counts as a wall, and anything in between counts as "not sure yet". So one bad sensor reading can't fool the planner.
- **Two safety zones around walls.**
  - *Forbidden zone (11 cm):* the robot is about this big, so its centre can never come this close to a wall.
  - *Careful zone (up to 25 cm):* the robot can drive here, but it costs a bit more, so it prefers the middle of the room.
  - Why not make all 25 cm forbidden? Then narrow doors would look blocked.
- **Only drive where we've already seen.** Paths never go through unexplored space. That way the distance home is a real, safe route, which matters because the battery uses that distance to decide when to turn back.
- **No extra libraries.** Everything uses NumPy, which the team already has, so nobody needs to install anything new.
- **Shared settings went through a pull request.** My new numbers were added to `config.py` with a pull request (PR #2), so the whole team could see them.

## Problems and how I solved them
- **Branches had split apart** (`git pull` refused). Merged instead of rebasing, because the branch was already on GitHub.
- **numpy wouldn't load on Python 3.15.** Made a project environment on Python 3.13 (`.venv`), which is git-ignored.

## Log
| Date | What I did |
|---|---|
| 8 Nov | Added six planner settings to `config.py` (robot radius, free/wall thresholds, 10 cm planning grid, minimum frontier size, frontier switch margin). PR #2, reviewed and merged. |
| 10 Nov | Built the cost map and a test on a hand-drawn room with a door. All checks pass, builds in ~10 ms. Set up a Python 3.13 environment. |
