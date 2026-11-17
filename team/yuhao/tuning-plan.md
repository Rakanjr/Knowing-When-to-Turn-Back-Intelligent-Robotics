# Reserve tuning plan

Prepared on 12 November 2026. This is an experimental plan, not tuned settings
or a claim of improved performance. No simulation results are prefilled.

## Schedule and prerequisites

- By 15 November: complete battery verification and particle-to-battery checks.
- 16-17 November: verify integration after the team's modules reach development.
- 18 November: Yuhao and Kangbo choose reserve settings on practice offices.
- 19-21 November: freeze settings and support the agreed reported evaluation.

Before tuning, require a working particle filter, measured position uncertainty,
traversable A* return paths, agreed missing-route behaviour, and reproducible
generated worlds. A complete run must distinguish estimated docking from actual
arrival using ground truth. Current starter-world success is not sufficient.

## Practice protocol

1. Use practice seeds 100-104; reserve seeds 0-9 for reported evaluation.
2. With Kangbo, inspect actual position_std traces in metres before selecting
   candidate base reserves and gains. Current values 2 units and 10 units/m
   are starting values only. Agree candidate values before collecting runs.
3. Compare candidates on the same presets and seeds with identical navigation,
   initial charge, time limit and map settings. Change only reserve settings.
4. Include the fixed-reserve reference. Record RESERVE_MODE and USE_TRUE_POSE
   explicitly: the current 'true_pose' version label alone hides reserve mode.
5. Agree the selection rule before runs. Proposed priority: fewer depleted or
   failed-return runs, then greater mapped coverage among equally reliable
   candidates. Report every candidate and all failures; do not cherry-pick.
6. Freeze the chosen parameters before testing seeds 0-9. Record the commit,
   settings and reason for selection. Changes to shared config.py follow the
   team's review process. Do not tune on the reported evaluation seeds.

## Per-run record (copy this block for each run)

| Field | Value |
|---|---|
| Date, operator, code commit | |
| World identifier/hash, preset, practice seed | |
| RESERVE_MODE, USE_TRUE_POSE | |
| Initial charge, fixed reserve, base reserve, gain | |
| Drain per metre, drain per second, assumed cruise speed | |
| Time limit, timestep, planner frequency | |
| First RETURN time, charge, route_home_m, position_std | |
| Reserve and predicted return cost at first RETURN | |
| Outcome (docked/dead/timeout/error), final charge | |
| True final distance to charger, estimated final distance | |
| Total distance and simulation time | |
| Actual return charge use and prediction error | |
| Coverage (fraction 0-1), mean pose error (m) | |
| Log path, warnings, missing-route events | |

Use N/A with a reason for unavailable metrics; never substitute zero. If RETURN
was never entered, return-phase metrics are N/A. Actual return charge use is
charge at first RETURN minus final charge; prediction error is that consumption
minus predicted return cost at first RETURN. Log uncertainty over time as well
as its value at the transition. Timeout/error runs remain in the record.

This record is a battery-side supplement; it does not change the shared
RunResult interface or Abdullah's batch-runner output schema.
