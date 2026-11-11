# Yuhao Huang: Battery model and the turn-back decision

## What I built

Added `robot/battery/test_battery.py` to verify the existing draft battery
implementation. The first run passed all 15 tests on 2026-11-10. The battery
algorithm was already present in the repository; this contribution establishes
repeatable checks before refinement and tuning.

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
- Integration remains to be verified: the current planner uses straight-line
  distance home and SLAM uses distance-based placeholder uncertainty. The
  startup run and unit tests do not establish full return success or improved
  exploration performance.
- Missing routes currently trigger RETURN. With an empty path, the draft
  controller wanders. Agree recovery behavior with planning/control owners.
- Confirm the particle-based definition of `position_std` with the SLAM owner.
  The interface specifies metres, but the current implementation is a stand-in.

## Log
| Date | What I did |
|---|---|
| 2026-11-10 | With AI assistance, restored and verified the startup scene, added and ran 15 battery unit tests (all passed), documented hand calculations and outstanding integration questions. Full-trip and method-comparison experiments remain pending. |
