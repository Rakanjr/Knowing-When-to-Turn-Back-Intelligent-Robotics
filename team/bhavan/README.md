# Bhavan Thota: SLAM localisation: moving and scoring the particles

## What I built
- **`robot/slam/localisation.py`**: A vectorized Monte Carlo Localization (MCL) `ParticleFilter` module for differential-drive robots.
- **`robot/slam/test_localisation.py`**: An isolated unit test suite covering motion prediction, likelihood field beam endpoint scoring, low-variance resampling, circular statistics, and runtime benchmarking.
- **`robot/slam/slam.py`**: Connected the `ParticleFilter` to replace the initial dead-reckoning placeholder with real probabilistic localization, maintaining strict compatibility with `robot/interfaces.py`. Added real-time terminal progress logging and automated per-step trajectory export.
- **`robot/slam/plot_trajectory.py`**: Post-processing visualization utility that parses `results/slam_trajectory.csv` and renders a 3-panel figure showing estimated 2D trajectory ($X$ vs $Y$), position dispersion ($\sigma_{pos}$), and effective particle counts ($N_{eff}$) over time.

## How it works
1. **State representation**: A particle cloud of $N=100$ particles (`cfg.NUM_PARTICLES`), each holding pose $[x, y, \theta]$ and importance weight $w_i$.
2. **Motion prediction**: Given `OdometryDelta(forward, rotation)`, samples differential-drive motion noise proportional to translation and rotation ($\alpha_1, \alpha_2, \alpha_3, \alpha_4$), updating particles using midpoint heading kinematics.
3. **Likelihood field sensor model**: Subsamples laser beams by `cfg.SCAN_BEAM_STEP = 4` (evaluating 90 beams per scan). Vectorized projection translates range and bearing into 2D world endpoints, scoring them against `OccupancyMap` cells using a hit probability model with 1-cell adjacent tolerance. If the map has no mapped obstacles yet, weighting is bypassed to prevent premature particle collapse.
4. **Adaptive low-variance resampling**: Evaluates effective particle count $N_{eff} = 1/\sum w_i^2$. When $N_{eff} < N/2$, triggers systematic $O(N)$ low-variance resampling to prevent particle deprivation.
5. **Pose and uncertainty estimation**:
   - Position estimate: Weighted spatial mean $(\bar{x}, \bar{y})$.
   - Heading estimate: Weighted circular mean $\bar{\theta} = \text{atan2}(\sum w_i \sin\theta_i, \sum w_i \cos\theta_i)$.
   - Position uncertainty: Sample standard deviation $\sigma_{pos} = \sqrt{\sum w_i ((x_i - \bar{x})^2 + (y_i - \bar{y})^2)}$.
   - Heading uncertainty: Circular dispersion $\sigma_{\theta} = \sqrt{2(1 - R)}$.
6. **Logging & Diagnostics**:
   - Emits live status to the Webots console every 5 seconds (`[SLAM] t=... pose=... pos_std=... N_eff=...`).
   - Writes step-by-step telemetry to `results/slam_trajectory.csv` every 10 steps (~0.32 s).

## Inputs and outputs
* **Inputs**:
  - `OdometryDelta`: Forward translation (m) and rotation (rad) from wheel encoders.
  - `LidarScan`: 360° range array and relative beam angles from LDS-01 sensor.
  - `OccupancyMap`: 2D probability grid map (co-owned with Kangbo).
* **Outputs**:
  - `Pose`: Estimated $(x, y, \theta)$ in the world frame.
  - `Uncertainty`: `position_std`, `heading_std`, and `effective_particles` ($N_{eff}$).

## Decisions and why
* **Particle Filter (MCL) over EKF**: A standard Kalman filter is invalid due to non-linear kinematics and lidar geometry. An Extended Kalman Filter (EKF) requires explicit landmark extraction or scan-matching, cannot represent multi-modal hypotheses in symmetric corridors, and cannot provide $N_{eff}$. Particle filter natively handles non-linear differential kinematics, directly matches laser scans to occupancy grids, and supplies the exact particle dispersion metrics needed by Yuhao's battery reserve logic.
* **Likelihood field vs Raycasting**: Raycasting 90 beams across 100 particles requires 9,000 raymarch traversals per step. The likelihood field projects beam endpoints directly, achieving an execution time of **~1.68 ms per step** (well within the 32 ms Webots control budget).
* **Blank map protection**: When the robot begins exploring and the occupancy map is unpopulated ($<5$ occupied cells), particles rely on odometry prediction without spurious measurement penalties.

## Problems and how I solved them
* **Execution latency**: Pure Python loops over particles and beams are too slow for 32 ms timesteps. Solved by vectorizing all coordinate transformations and grid lookups into $(N, K)$ matrix operations with NumPy.
* **Angle wrapping**: Heading wrapping across $(-\pi, \pi]$ was resolved using circular vector sums rather than arithmetic averages, avoiding wrap-around singularities.

## Testing and Verification
- **Isolated Unit Testing**: Run `docker compose exec webots-sim python3 robot/slam/test_localisation.py` (validates initialization, motion propagation, weighting, resampling, and execution speed in < 3 ms).
- **Simulation Verification**: Launch Webots batch simulation or noVNC GUI at `http://localhost:6080` to observe autonomous tracking.
- **Plotting Results**: Run `docker compose exec webots-sim python3 robot/slam/plot_trajectory.py` to generate `results/slam_trajectory.png`.

## Log
| Date | What I did |
|---|---|
| 2026-11-13 | Pulled latest `development` branch cleanly into `dev/bhavan`. |
| 2026-11-13 | Implemented vectorized `ParticleFilter` class in `robot/slam/localisation.py`. |
| 2026-11-13 | Built `robot/slam/test_localisation.py` unit test suite and verified inside Docker container (all tests passed, 1.68 ms step latency). |
| 2026-11-13 | Integrated `ParticleFilter` into `robot/slam/slam.py` replacing the starter dead reckoning. |
| 2026-11-13 | Added real-time console status logging and automated CSV trajectory recording (`results/slam_trajectory.csv`). |
| 2026-11-13 | Created `robot/slam/plot_trajectory.py` for trajectory and particle uncertainty visualization. |
| 2026-11-13 | Fully updated `team/bhavan/README.md` with complete documentation, mathematical formulations, and testing workflow. |
| 2026-11-18 | Merged `dev/jidnyesh` (control) and `dev/kangbo` (mapping) into `dev/bhavan`. Resolved merge conflicts in `robot/slam/slam.py` to seamlessly unify ParticleFilter localization with OccupancyGridMapper and uncertainty estimation. Verified all tests passed. |
| 2026-11-23 | Merged latest `dev/kangbo` updates into `dev/bhavan`. Resolved `localisation.py` conflict by incorporating obstacle caching, removed duplicate calls in `explorer.py` and `slam.py`, and verified compilation. |
