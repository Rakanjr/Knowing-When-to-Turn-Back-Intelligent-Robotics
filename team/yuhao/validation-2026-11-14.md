# Navigation and battery contract validation

Date: 14 November 2026. Owner: Yuhao Huang.

## Scope

Five new tests execute teammate implementations directly from pinned Git
snapshots, without merging their incomplete runtime branches:

- Bhavan localisation: 8d133a579d9abfbaf3e60745c6072f6a005dee7c.
- Kangbo uncertainty: d5f17eb9e3acce5d0a067b9a18332c24e4668389.
- Rakan search: d22daf70776e7135c30fddd64df3b5016a05622f.

These are offline contract tests with synthetic scans, maps and odometry.
The particle filter and search algorithms are real teammate code; this is not
a Webots run, a mapping integration test or measured localisation accuracy.
The Git snapshots are executed as Python modules, so run only the reviewed
repository history. A normal Git checkout with fetched teammate history is
required; a source ZIP alone is insufficient. After team integration, replace
snapshot loading with production imports and rerun against the integrated code.

## Checks and observed results

All 26 tests passed: 15 original battery checks, 6 particle summary checks and
5 new navigation checks.

1. Ten particle-filter motion updates on an unknown map with no finite lidar
   returns produce finite position spread. Kangbo's summary agrees with
   Bhavan's position spread, and charge just below/above the reserve-plus-return
   threshold produces RETURN/EXPLORE respectively. This case does not exercise
   scan scoring; the next case does.
2. A controlled two-cluster particle hypothesis and a finite lidar beam against
   a known wall exercise scan scoring. The aligned cluster receives more weight.
   Expected spread is sqrt(40)/11 m; the corresponding adaptive reserve triggers
   RETURN at charge 9 with a 3 m route. This case does not require resampling.
3. A* routes around a wall: physical path length exceeds 8 m versus a 4 m straight
   line. At charge 8 with fixed reserve 5, the detour triggers RETURN while the
   straight-line estimate would continue exploring.
4. A five-cell corridor at 0.5 m resolution with cost multiplier 3 returns search
   cost 6 but physical length 2 m. Expected return consumption is 17/15 charge
   units. Passing search cost as metres changes the decision incorrectly.
5. A blocked route returns an empty path and infinity, which triggers RETURN.
   A singleton path (already at the goal cell) has zero length. These cases
   must not both be converted to zero by summing an empty set of segments.

Test settings and NumPy random state are restored after each test. Seed 100
controls only synthetic particle sampling, not a generated-world experiment.
The path-length adapter lives only in the test file. It assumes grid-centre
endpoints; the production planner must account for any extra robot-to-waypoint
or final-waypoint-to-charger segments in the path it actually supplies.

## Reproduction

From the project root:

```powershell
git fetch origin
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m unittest robot.battery.test_battery robot.battery.test_particle_battery robot.battery.test_navigation_battery -v
```

## Remaining work

Kangbo's latest SLAM entry point imports localisation.py, but that file is still
only in Bhavan's branch. Rakan's Planner.update() still returns a straight-line
route despite the new search module. These branches need team integration.
The search g_cost is a weighted traversal objective, not route_home_m.
Missing-route navigation recovery still requires planning/control agreement.

No production runtime code or reserve parameters changed. Full-loop return,
actual position_std ranges, physical docking, coverage and tuning remain pending
for the 16-18 November integration/tuning stages. The 18 November reserve choice
must use practice worlds, not these unit-test fixtures.

AI assistance was used to prepare, run and document these checks.
