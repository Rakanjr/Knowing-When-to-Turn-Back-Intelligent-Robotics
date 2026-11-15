# Yuhao Huang: Battery model and the turn-back decision

## What I built

Added `robot/battery/test_battery.py` to verify the existing draft battery
implementation. The first run passed all 15 tests on 2026-11-10. The battery
algorithm was already present in the repository; this contribution establishes
repeatable checks before refinement and tuning.

Added a runnable controlled comparison in `robot/battery/compare_reserves.py`.
See [validation record](validation-2026-11-11.md),
[comparison output](reserve-comparison.md), and [method draft](method-draft.md).
The full starter-world run completed with outcome DOCKED and 5.13 charge units
remaining. This used fixed reserve and true position.

## How it works

Charge uses abstract units with a normal starting capacity of 100. Each update
subtracts `0.5 * distance_m + 0.01 * dt`. Estimated return cost is
`0.5 * route_home_m + 0.01 * (route_home_m / 0.15)`.
The robot starts returning when the charge after this step's drain is at or below
the return cost plus reserve. Fixed reserve is 5 units. Uncertainty reserve is
`2 + 10 * position_std`, with position spread in metres. These are current draft
parameters awaiting tuning. At 0.3 m spread both reserves equal 5 units.

## Inputs and outputs
(What my module takes in and gives out, as defined in `robot/interfaces.py`.)

Inputs are per-step wheel travel in metres, elapsed simulation seconds, planned
return length in metres, `Uncertainty`, and `Pose`. Output is `BatteryStatus`
containing state, remaining charge and reserve. The main loop supplies
`abs(odom.forward)` as travel. RETURN persists until docking or depletion;
DOCKED and DEAD stop further drain.

## Decisions and why

- Use standard-library `unittest` and hand-calculated expectations so checks can
  run outside Webots with the existing project Python environment.
- Tests pin example configuration values in memory and restore them after each
  test. This keeps the numerical examples reproducible when production values
  are tuned later.
- Tune on seeds 100-104 when real world generation and navigation are ready.
  Keep seeds 0-9 for reported evaluation.

Run from the repository root in PowerShell:

```powershell
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -m unittest robot.battery.test_battery -v
```

Checks cover initial capacity, time and distance drain, time-step splitting,
return cost, both reserve modes, threshold equality, drain-before-decision,
different decisions under identical conditions, persistent return state,
docking radius, depletion, terminal states, and missing-route behavior.

## Problems and how I solved them

- The saved world contained a moved robot and runtime state. It was backed up
  outside the repository and restored to the committed scene before startup
  verification. Webots reported 32 ms steps and 360 lidar beams. Charge fell
  from 100.0 at 0.1 s to 94.2 at 70.4 s, with changing robot positions.
  The run was paused at approximately 73 simulation seconds. Console output is
  in the local ignored file `results/startup-check-2026-11-10.log`.
- Integration with completed modules remains to be verified: the current
  planner uses straight-line distance home and SLAM uses distance-based
  placeholder uncertainty. The 11 November run established return success for
  one starter-world run with fixed reserve and true position. Comparative
  exploration performance remains pending.
- Missing routes currently trigger RETURN. With an empty path, the draft
  controller wanders. Agree recovery behavior with planning/control owners.
- Confirm the particle-based definition of `position_std` with the SLAM owner.
  The interface specifies metres, but the current implementation is a stand-in.

## Log
| Date | What I did |
|---|---|
| 2026-11-10 | Restored and verified the startup scene, added and ran 15 battery unit tests (all passed), documented hand calculations and outstanding integration questions. Full-trip and method-comparison experiments remain pending. |
| 2026-11-11 | Completed a full starter-world run (DOCKED at 1136.13 s, final charge 5.13), saved console evidence, analysed sampled return consumption, ran ten controlled reserve decisions, reran all 15 unit tests successfully, and prepared an English method draft. Real-module integration and final reserve tuning remain pending. |
| 2026-11-11 | Merged latest origin/development (e822bfb) into dev/yuhao without conflicts. Reran all 15 battery tests successfully and reproduced all ten reserve-comparison decisions. Incoming changes cover timeline/setup documentation and a planner comment, so the full simulation was not repeated. Local saved world state was excluded from the commit. |

## 12 November: particle-to-battery contract checks

Added six synthetic-particle checks in `robot/battery/test_particle_battery.py`.
They call Kangbo's uncertainty implementation at pinned commit `452af3a` and
feed its output into Battery.update(). All 21 checks passed (15 existing + 6
new); the ten-case controlled comparison also completed successfully.

The position-spread definition is now available in code: sqrt(trace of the
weighted XY covariance), in metres. Real operating ranges and full SLAM
integration are still pending. Earlier notes about an unconfirmed definition
refer to the state before this update.

See [validation and reproduction](validation-2026-11-12.md) and
[practice tuning plan and record template](tuning-plan.md). No runtime code,
shared configuration or teammate files were modified. The pinned-source test
requires Git history; fetch origin/dev/kangbo before running it. After team
integration, migrate this check to the agreed production import.

| Date | What I did |
|---|---|
| 2026-11-12 | Verified the particle uncertainty-to-battery contract with six new tests, reran all 21 tests and ten comparison cases, documented the weighted spread definition, and prepared the practice-seed tuning protocol. Full particle-filter integration and final tuning remain pending. |

## 14 November: localisation/search-to-battery checks

Added five offline checks using pinned teammate localisation, uncertainty and
A* implementations with synthetic inputs. All 26 battery and contract tests
passed. Coverage includes motion-generated particle spread, scan scoring,
obstacle detours, weighted search cost versus physical metres, and unavailable
versus zero-length routes. See [validation record](validation-2026-11-14.md).
No runtime modules or shared settings changed. The previous ParticleFilter
undefined-name issue has become a missing cross-branch localisation.py dependency
in Kangbo's latest branch. Complete SLAM/planner integration remains pending.

| Date | What I did |
|---|---|
| 2026-11-14 | Added five localisation/search-to-battery checks and passed all 26 tests. Documented route-length semantics and current integration dependencies. Full Webots integration and practice-world tuning remain pending. |

## 15 November: control and odometry battery checks

Added seven checks using Jidnyesh's control and odometry snapshot with ideal
synthetic encoder inputs. All 33 battery/contract tests passed. Verified forward
and reverse travel drain, time-only drain during turns, slow-approach overhead,
and the docking/stop boundary. Reproduced the unresolved missing-route hazard:
RETURN plus an empty path still commands forward motion with a clear scan.
A passing regression check records this behaviour; it does not resolve it.
See [validation and integration suggestions](validation-2026-11-15.md).

| Date | What I did |
|---|---|
| 2026-11-15 | Added seven control/odometry-to-battery checks and passed all 33 tests. Documented missing-route recovery and terminal-stop integration requirements. No runtime changes or new Webots experiment; full-loop validation and reserve tuning remain pending. |

## 15 November: SLAM-to-reserve function

Added a battery-side function that converts SLAM position uncertainty into a
return reserve. Preserved the existing formula for valid inputs and added
explicit handling of invalid uncertainty and configuration values. All 38 tests
passed. Full Webots integration and reserve tuning remain pending.

See [function contract and integration checklist](slam-reserve-integration.md).
The function returns charge units, not confidence percentages. Invalid adaptive
uncertainty requests RETURN using infinite reserve; the team must still agree
route recovery. Rakan's latest planner now supplies waypoint length but falls
back to a finite straight-line estimate when A* fails. This supersedes earlier
notes that his main planner was still entirely a placeholder.

## 15 November: scope confirmed and runtime check

Rakan confirmed that confidence means localisation uncertainty: use position_std
in metres to increase reserve as particle spread grows. No return-success
probability model, normalised score or new probability argument is needed.
The assumption is that greater localisation uncertainty motivates more spare
battery; it is not a guarantee of safe return.

All 38 offline tests passed. The current fixed-reserve/true-position Webots run
completed DOCKED at 1136.13 s, travelling 167.02 m with 5.13 charge remaining.
The controller exited successfully. Integrated real-SLAM adaptive validation
remains pending. Rakan's planner uses a finite straight-line fallback if A*
fails; document its potential to underestimate actual return travel.

Next: integrate on 16-17 November, then tune base reserve and gain with Kangbo
on practice seeds 100-104 on 18 November. Freeze settings before evaluation
seeds 0-9. See method-draft.md and slam-reserve-integration.md for details.
