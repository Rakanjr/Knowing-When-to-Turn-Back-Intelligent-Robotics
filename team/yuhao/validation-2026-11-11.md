# Battery validation record

## Scope and reproduction

Date: 11 November 2026. Runtime code commit: `e26b98c15caf1f71c7bad39babbc9c0fa58e4dca`.
Webots R2025a, 32 ms simulation steps, 360 lidar beams. The committed starter
world `worlds/test_office.wbt` was opened from its initial state and allowed to
run to controller completion, using Fast mode after startup. Configuration was
`PRESET="small"`, `SEED=0`, `RESERVE_MODE="fixed"`, `USE_TRUE_POSE=True`, initial
charge 100, fixed reserve 5, and a simulation-time limit of 1800 s.

This is a starter-world integration check. The world is static, the planner
returns a straight line home and SLAM supplies placeholder uncertainty. Seed 0
is recorded from the existing configuration. No parameters were selected using
this run. Formal evaluation and practice-office tuning remain separate work.

The controller labels every true-position run `true_pose`, including this fixed
reserve run. The formal true-position comparison in the proposal additionally
requires uncertainty reserve. Use the explicit settings above when interpreting
this record.

Evidence is in `full-run-2026-11-11.log`, captured from the Webots console.
Accessibility extraction normalised whitespace, and message line breaks were
restored. The outcome was cross-checked against the new row in `results/runs.csv`.
The earlier 167.9 s timeout row in that local CSV belongs to an older run.

## Observed results

| Observation | Value |
|---|---|
| Initial logged charge | 100.0 units at 0.1 s |
| Last logged EXPLORE | 1105.3 s, charge 7.7, route home 4.8 m |
| First logged RETURN | 1110.4 s, charge 7.3, route home 4.2 m |
| Reserve at both observations | 5.0 units |
| Terminal outcome | docked |
| Controller completion time | 1136.13 s |
| Total odometry travel | 167.02 m |
| Final charge | 5.13 units |
| Reported mean pose error | 5.331 m |
| Mapped coverage | Unavailable (`None`) |

The pose-error field compares the placeholder odometry estimate with ground
truth. Planning, control and docking used true position in this run. This value
does not describe a completed particle-filter SLAM implementation.

## Return-consumption analysis

At the first logged RETURN sample, estimated remaining travel time is
`4.2 / 0.15 = 28.0 s`. Estimated remaining consumption is
`4.2 * 0.5 + 28.0 * 0.01 = 2.38 units`.

Consumption from that sample to completion is approximately
`7.3 - 5.13 = 2.17 units`, over approximately `1136.13 - 1110.4 = 25.73 s`.
Actual minus estimated consumption for this sampled remaining segment is
approximately `2.17 - 2.38 = -0.21 units`.

These values describe the remaining segment after the first RETURN log. The
state transition happened between the last EXPLORE and first RETURN samples,
approximately 1105.3-1110.4 s. Its exact charge and route length were not logged.
Charge and route values in status lines are rounded to one decimal place. This
limits precision and can make a rounded EXPLORE sample appear to meet a rounded
threshold. Docking also stops within 0.25 m of the charger rather than at its
exact centre. These factors prevent interpreting -0.21 as a precise model bias.

A whole-run consistency check using rounded final values gives
`100 - 0.5 * 167.02 - 0.01 * 1136.13 = 5.1287`, which agrees with the reported
5.13 units at displayed precision. The controller's initial sensor step and
rounding should be considered if checking beyond this precision.

This run supports successful return with fixed reserve and true position in the
starter world. More runs with traversable planned routes, estimated positions
and real uncertainty are required to evaluate safety and coverage tradeoffs.

## Controlled reserve comparison

Run `python -m robot.battery.compare_reserves` from the repository root.
The saved output is `reserve-comparison.md`. Ten decisions were evaluated using
five position spreads and two reserve modes with charge 8 units and route 3 m.
Fixed reserve continued exploration for all five spreads. Adaptive reserve
triggered RETURN at spreads 0.5 m and 1.0 m, and continued at 0, 0.1 and 0.3 m.
These results match the hand-calculated thresholds.

The comparison uses the current config, temporarily changes only RESERVE_MODE
in memory, and creates a new battery per decision. The existing 15 unit tests
were rerun and all passed. Those tests pin example coefficients, whereas this
comparison reports the current coefficients.

## Work before integration and tuning

- Review these calculations and the method draft for the viva.
- Confirm the definition and typical range of position_std with Kangbo.
- Confirm A* route length and unavailable-route recovery with Rakan/Jidnyesh.
- Recheck full return after the real planner, control and SLAM are integrated.
- On 18 November, select reserve settings with Kangbo on practice seeds 100-104.
- Request exact state-transition logging if needed for quantitative return-cost
  calibration, through a shared-file PR.
- Record the actual reserve mode alongside the true-position flag in formal
  experiment metadata to avoid ambiguity in the current version label.
