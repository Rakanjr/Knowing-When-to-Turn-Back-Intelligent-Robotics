# Battery model and return decision

Draft for the group method section, 11 November 2026. Parameters below describe
the current implementation. Reserve tuning is scheduled for 18 November.

## Charge model

The battery maintains a remaining charge B in abstract charge units. Normal
capacity is 100 units, and the low-battery preset starts with 60 units. At each
simulation step, charge is updated as

`B_next = max(0, B - a * delta_s - b * delta_t)`.

Here `delta_s` is the magnitude of the odometry forward increment in metres and
`delta_t` is elapsed simulation time in seconds. The draft coefficients are
`a = 0.5 units/m` and `b = 0.01 units/s`. The time term represents continuing
consumption while the robot is stationary or turning. The model does not include
a separate angular-motion, acceleration, voltage or temperature term.

## Estimated return cost

For a planned return length L, estimated time is `T_home = L / v`, and estimated
charge consumption is `E_home = a * L + b * T_home`. The draft speed assumption
is `v = 0.15 m/s`. Integration should supply the traversable path length from A*.
The current local planner supplies straight-line distance to the charger.
Turns, waiting and detours can make actual return consumption exceed the estimate.

## Reserve policies

The fixed policy uses `R_fixed = 5 units`. The uncertainty-aware policy uses
`R_uncertainty = R_base + k * sigma_position`, where `R_base = 2 units`,
`k = 10 units/m`, and `sigma_position` is the position-spread measure supplied
by SLAM in metres. Both policies reserve 5 units at a spread of 0.3 m.
The adaptive policy reserves less charge below that spread and more above it.

Kangbo's implementation in commit `452af3a` defines position spread as
`sigma_position = sqrt(trace(covariance_xy))`, using normalised particle weights
and population covariance around the weighted mean position. Equivalently,
it is `sqrt(var_x + var_y)` in metres. This measures particle spread, not a
calibrated localisation-error bound or return-success probability. A collapsed
but incorrect cloud can therefore report low uncertainty.

Six synthetic-particle contract tests verify this implementation's output with
the battery decision; see `validation-2026-11-12.md`. The teammate's full SLAM
branch is not integrated locally. The local placeholder still supplies
`0.02 * cumulative_distance`, and actual particle-filter ranges remain pending.

## State transitions

After this step's drain, an exploring robot enters RETURN when
`B_next <= E_home + R`. RETURN persists even if the reserve subsequently falls.
A returning robot enters DOCKED when its supplied pose is within 0.25 m of the
charger. Charge depletion is checked before docking and produces DEAD. DOCKED
and DEAD are terminal states with no further drain.

An unavailable return route is represented by positive infinity and currently
triggers RETURN. The draft controller wanders on an empty path, so navigation
recovery for this case requires agreement with the planning and control owners.
The battery uses the supplied pose for docking. With estimated poses, physical
arrival should also be checked against ground truth during evaluation.

## Verification and planned evaluation

Fifteen unit tests check hand-calculated drain, return cost, reserve values,
thresholds and state transitions. A controlled comparison fixes charge at 8
units and return length at 3 m while varying position spread. At 0.5 m spread,
fixed reserve yields a threshold of 6.7 units and continues exploration, whereas
uncertainty reserve yields 8.7 units and triggers RETURN.

The integrated starter-world run is documented in `validation-2026-11-11.md`.
This checks the existing modules working together. Comparative performance will
require the real map, frontier planner and SLAM uncertainty. Reserve settings
will be selected with Kangbo on practice seeds 100-104. The planned evaluation
uses seeds 0-9 across four presets for the three agreed versions, measuring
battery depletion, mapped coverage and localisation error. No performance
improvement is claimed from the unit tests or a single starter-world run.

## AI assistance

AI assistance was used to prepare verification code, operate the local simulator,
extract logs and draft this explanation. The student should review the scripts,
reproduce the calculations and confirm this account before incorporating it into
the submitted report. Test outcomes and simulator outcomes are recorded separately.
