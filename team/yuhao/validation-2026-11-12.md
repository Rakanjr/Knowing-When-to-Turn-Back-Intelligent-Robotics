# Particle uncertainty and battery contract validation

Date: 12 November 2026. Owner: Yuhao Huang.

## Scope and provenance

Six new checks call Kangbo's actual `summarise_particles()` implementation from
commit `452af3ae74a8c05f836b5655006f7125db3cef23`, then pass its returned Pose and
Uncertainty into the existing Battery.update(). They use synthetic particles.
They do not run a particle filter, mapping, path planning or Webots.

The test reads only `robot/slam/uncertainty.py` from the pinned Git object and
executes that reviewed Python source in an isolated module namespace. It does
not merge the teammate branch, duplicate the uncertainty formula, or import
the unfinished Slam constructor. Git and that commit must be available locally.
This is a historical contract check: after integration, change the test to
import the agreed production uncertainty function and rerun it against that
version. Passing this snapshot does not validate subsequent teammate changes.

## Reproduction

From the repository root, with the project Python environment:

```powershell
git fetch origin dev/kangbo
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m unittest robot.battery.test_battery robot.battery.test_particle_battery -v
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m robot.battery.compare_reserves
```

Observed: 21 tests passed (15 existing battery checks and 6 new contract checks).
The controlled comparison also completed and produced the same ten decisions
as the previous record. Fixture settings are restored after every test.

## Hand-calculated expectations

Return route is held at 3 m: predicted cost is 1.7 charge units. Step distance
and time are zero to isolate the decision. Each case starts a new battery
unless the test explicitly checks persistence.

| Synthetic cloud / policy | Charge | Position spread (m) | Reserve | Expected decision |
|---|---|---|---|---|
| Four equal-weight points, radius 0.1 m / uncertainty | 8 | 0.1 | 3 | EXPLORE |
| Four equal-weight points, radius 0.5 m / uncertainty | 8 | 0.5 | 7 | RETURN |
| Radius 0.1, 0.5 or 1.0 m / fixed | 8 | varies | 5 | EXPLORE |
| Two x positions 2 and 4 m, weights 1:1 / uncertainty | 10 | 1.0 | 12 | RETURN |
| Same positions, weights 9:1 or 90:10 / uncertainty | 10 | 0.6 | 8 | EXPLORE |
| Coincident points / uncertainty | 8 | 0 | 2 | EXPLORE |

The two-point weighted example has mean x = 2.2 m and variance
`0.9 * 0.2^2 + 0.1 * 1.8^2 = 0.36 m^2`. It checks both weight handling and
the resulting battery decision. Additional checks translate the entire cloud
without changing spread/reserve, and verify that RETURN persists after spread
decreases from 0.5 to 0.1 m.

## Remaining integration work

- In the reviewed Kangbo snapshot, `Slam.__init__` calls ParticleFilter without
  a definition/import, and the old fallback follows an unconditional return.
  This was identified by source inspection, not by a Webots run of that branch.
  The SLAM owners need to resolve this before full-loop integration.
- The local planner still supplies straight-line distance, not an A* route.
- Actual position_std ranges, physical return success, coverage and parameter
  selection need integrated experiments. See [tuning plan](tuning-plan.md).
- No production parameters or runtime code were changed by this work. The
  earlier 12 November migration smoke test completed DOCKED at 1136.13 s with
  final charge 5.13 using fixed reserve and true position. It is a separate
  run of the starter modules, not validation of Kangbo's full branch.

AI assistance was used to prepare the checks, run them and document results.
