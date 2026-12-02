# Kangbo – accumulated odometry uncertainty update

## Purpose

This change addresses the failure mode reported by the team: the particle cloud can become very concentrated after weighting/resampling while the global pose is still wrong. Particle-cloud spread alone can therefore report millimetre-level uncertainty even when the robot has drifted substantially.

The update adds a separate 3-DoF covariance tracker driven by wheel-odometry increments and the existing particle-filter motion-noise coefficients. The tracker is maintained independently of particle resampling. Its position component is combined with particle-cloud covariance to produce the `Uncertainty.position_std` consumed by the existing adaptive reserve policy.

**Important limitation:** this is an accumulated dead-reckoning risk estimate, not a direct measurement of true pose error and not a calibrated Bayesian posterior. It models the stochastic odometry noise represented by the existing `alpha` coefficients. It does not automatically capture systematic wheel-radius/wheelbase errors, persistent encoder bias, unmodelled wheel slip, or an incorrect global scan-registration match. `ODOM_UNCERTAINTY_SCALE = 1.0` is an initial value and must be calibrated using held-out true-pose runs. Do not claim that this change guarantees `position_std` follows true error until those experiments demonstrate it.

## Files changed

### `robot/slam/uncertainty.py` – Kangbo-owned implementation

Added `OdometryCovarianceTracker`, which propagates a 3×3 covariance for `(x, y, theta)` using the differential-drive motion Jacobians and the same four `alpha` noise coefficients used by the particle filter. It skips stationary increments, validates inputs, symmetrises the covariance, and returns a copy so callers cannot mutate its internal state. `summarise_particles()` now accepts optional `motion_covariance`, preserves the original particle-only spread in `particle_position_std`, reports the odometry component in `motion_position_std`, and computes the composite position spread from the sum of particle and motion position covariance. The returned covariance now matches that composite value. The combination is intentionally labelled experimental/conservative rather than exact probabilistic fusion.

### `robot/slam/slam.py` – Bhavan-owned runtime integration; coordinate before merging

Added one `OdometryCovarianceTracker` instance to `Slam`. On every `update()` call, before the particle-filter update, it propagates the covariance using the previous SLAM pose, the current `OdometryDelta`, and `self.localiser.alpha`. The resulting covariance is passed into `summarise_particles()`. The tracker is not reset by particle resampling or by a locally accepted registration, so local particle-cloud contraction cannot erase accumulated dead-reckoning risk. The SLAM trajectory CSV now separately logs `particle_pos_std_m` and `motion_pos_std_m` alongside the composite `pos_std_m`.

**This is a cross-owner change. Please ask Bhavan to review the added import, tracker initialisation, per-step propagation, and `summarise_particles(..., motion_covariance=...)` argument before merging.** It does not change Bhavan's particle-filter prediction, weighting, resampling, or registration algorithm.

### `controllers/explorer/explorer.py` – experiment logging

Added `particle_pos_std_m` and `motion_pos_std_m` to the SLAM quality CSV header and each logged sample. The existing `battery.update(..., estimate.uncertainty, ...)` call remains in place: the battery receives the updated `Uncertainty` object, whose `position_std` is now the composite value. No planner, navigation, true-pose mapping, or battery-state transition logic is changed here.

### `robot/battery/confidence.py` – reserve consumption

Updated the policy documentation and added a conservative floor: when `motion_position_std` is available, the spread used by the adaptive reserve is `max(position_std, motion_position_std)`. This makes the odometry-risk component effective even if a caller constructs an `Uncertainty` object without pre-combining it. Invalid or negative motion spread returns an infinite adaptive reserve, consistent with the existing fail-safe treatment of invalid position spread. Fixed-reserve mode remains unchanged.

### `robot/interfaces.py` – shared data contract

Extended `Uncertainty` with optional `particle_position_std` and `motion_position_std` fields, preserving compatibility with existing three-argument and keyword-based constructors because both new fields default to `None`. Updated the class documentation to explain that `position_std`/`heading_std` can include accumulated odometry risk. Also aligned the abstract `SlamModule.update()` signature with the existing concrete implementation by adding optional `mapping_pose`, used by the true-pose mapping path. This is a shared contract change and should be communicated to the team and merged through review.

### `robot/config.py` – initial tuning parameter

Added `ODOM_UNCERTAINTY_SCALE = 1.0`, which scales the process-noise covariance. This is a starting parameter, not a validated optimum. Tune it using the designated development seeds and keep final evaluation seeds out of parameter fitting.

### `robot/slam/test_uncertainty_motion.py` – new unit tests

Added tests for covariance growth during repeated motion, persistence of the motion component when the particle cloud is tightly concentrated, stationary-step behaviour, invalid covariance shape, and invalid noise scale.

## Notes specifically for Bhavan – `slam.py` integration

Hi Bhavan,

I added a small integration change in `robot/slam/slam.py` so the new uncertainty tracker can receive every wheel-odometry increment without changing your particle-filter implementation. `Slam.__init__()` creates an independent `OdometryCovarianceTracker`. At the start of each `Slam.update()`, it propagates the 3×3 covariance using the previous `self.pose`, the current `odom`, and your existing `self.localiser.alpha`. After your normal localisation and registration flow, the covariance is passed to Kangbo's `summarise_particles()` as `motion_covariance`. This is kept separate from your particle cloud and is not reset by resampling or an accepted local registration, because the reported failure mode is a globally wrong but tightly clustered cloud despite apparently good local matching.

No changes are made to `localisation.py`, `ParticleFilter.predict()`, `update_weights()`, `observe_alignment()`, or `resample()`. Please review whether reusing `self.localiser.alpha` is appropriate for your current motion model and whether the process-noise coefficients are calibrated for the Burger/Webots setup. The new estimate is deliberately documented as a conservative dead-reckoning risk proxy, not ground-truth error or a statistically exact fused covariance. If you prefer a different motion model, the interface boundary is the `OdometryCovarianceTracker.predict(pose, odom, alpha)` call and the `motion_covariance` argument to `summarise_particles()`.

## Validation performed

- `python -m compileall -q robot controllers tests`: passed.
- `python -m pytest -q robot/slam/test_uncertainty_motion.py robot/battery/test_confidence.py --disable-warnings`: passed (the exact count is recorded in the delivery note).
- Full pytest invocation still has 18 setup errors in three legacy battery test modules because those tests call `git show` for pinned commits and this ZIP does not contain `.git`. Those errors are a repository-history limitation, not assertion failures in the changed code.
- No Webots simulation or batch-seed run was executed in this environment. A Webots regression run and calibration on held-out true-pose data are still required before using this for final results.

## Files changed summary

- Modified: `robot/slam/uncertainty.py`
- Modified: `robot/slam/slam.py`
- Modified: `robot/interfaces.py`
- Modified: `robot/battery/confidence.py`
- Modified: `controllers/explorer/explorer.py`
- Modified: `robot/config.py`
- Added: `robot/slam/test_uncertainty_motion.py`
- Added: `README_KANGBO_ODOMETRY_UNCERTAINTY.md`
