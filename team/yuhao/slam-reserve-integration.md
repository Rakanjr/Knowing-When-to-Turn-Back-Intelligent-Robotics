# SLAM-to-reserve integration note

Date: 15 November 2026. Status: scope confirmed by Rakan; battery-side
implementation ready for review. Confidence means localisation uncertainty
expressed by position_std in metres. No probability model or extra argument is
required. Larger spread motivates larger reserve; the assumption requires
practice-world evaluation.

## Function and ownership

`robot.battery.confidence.reserve_from_slam(uncertainty) -> float` consumes the
existing Uncertainty dataclass and returns charge units. Battery.reserve()
delegates to it, so explorer.py and the shared interfaces need no changes.
SLAM retains ownership of particle statistics. This function is not a particle
filter, a confidence interval or a probability of successful return.

In uncertainty mode, reserve is `UNCERTAINTY_BASE_RESERVE + UNCERTAINTY_GAIN *
position_std`. Position spread is in metres; gain is charge units per metre.
The existing default values remain 2 and 10. Fixed mode returns FIXED_RESERVE
and does not use particle spread. No new tuning constants have been introduced.

## Input and failure policy

| Input | Behaviour |
|---|---|
| Finite non-negative position_std | Existing linear reserve formula |
| Negative, NaN or infinite position_std in adaptive mode | Infinite reserve requests RETURN for an active exploring battery with a valid return-cost input |
| Invalid spread in fixed mode | Ignored, preserving the fixed baseline |
| Unknown reserve mode or negative/non-finite selected parameters | ValueError with a configuration-specific message |
| DOCKED or DEAD with valid configuration | Terminal state and charge remain unchanged |

Infinite reserve is a failure sentinel, not a measurable energy requirement.
Downstream plotting/aggregation must flag and exclude it from finite reserve
statistics; strict JSON output would need an explicit failure representation.
The normal logs/status output may show `inf`. Do not silently replace it with
zero. Overflow from extreme finite inputs can also yield an infinite reserve.

The function assumes the declared numeric dataclass input. It does not validate
every possible caller error or repair invalid battery, pose or route values.
In particular, NaN route length still needs validation at the planning boundary.
Heading uncertainty and effective particle count are not used by this policy.
Low particle spread can still be confidently wrong; no accuracy guarantee is made.

## Planning boundary discovered in Rakan's latest code

Planner.update() in dev/rakan (f3c6f75, including fde7473) now computes the length
of its waypoint route in metres. It does not pass the weighted A* score as metres.
However, when A* fails it returns a direct path to the charger and a finite
straight-line distance. The current PlanOutput does not identify this fallback.
The battery therefore cannot distinguish a confirmed route from this estimate.

Rakan confirmed the finite straight-line fallback. Preserve this existing
planner behaviour and document the limitation; no interface change is part of
this battery task. Infinity handling remains a defensive boundary case. The earlier empty-path wandering test remains a
valid controller behaviour check, but does not describe the latest planner's
direct-path fallback. Neither fallback proves an obstacle-free route home.

## Verification

All 38 checks passed: 33 prior tests plus five new uncertainty-policy tests.
Tests cover normal formula preservation, invalid spread requesting RETURN,
fixed-baseline independence, invalid configuration errors and terminal states.
The actual teammate uncertainty function remains exercised by the existing
pinned-snapshot contract tests. A current-local-version Webots run completed
DOCKED at 1136.13 s, distance 167.02 m, final charge 5.13, with successful
controller exit. It used fixed reserve, true position and starter modules;
adaptive mode with the integrated teammate modules is still unverified.
The complete offline reproduction command is:

```powershell
git fetch origin
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m unittest robot.battery.test_battery robot.battery.test_particle_battery robot.battery.test_navigation_battery robot.battery.test_control_battery robot.battery.test_confidence -v
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m robot.battery.compare_reserves
```

## Integration acceptance checklist

- Completed: Rakan confirmed direct position spread, without a probability model.
- Review invalid-uncertainty handling; document the confirmed straight-line route fallback.
- Integrate the localisation/mapping dependencies and updated planner/control.
- Verify startup, exploration, return and physical docking in Webots.
- Log actual spread and predicted versus observed return consumption.
- Tune on practice seeds 100-104, then freeze before evaluation seeds 0-9.

For assistance attribution, see the dedicated section in method-draft.md.
