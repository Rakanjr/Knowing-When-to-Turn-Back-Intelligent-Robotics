# Installation into the team repository

1. Back up the current `robot/slam/` directory.
2. Copy the `robot/slam/` directory in this package into the project, replacing the matching files:
   - `__init__.py`
   - `mapping.py`
   - `slam.py`
   - `uncertainty.py`
   - `visualization.py`
3. Copy `robot/slam/test_mapping.py` into the project `robot/slam/` directory.
4. Keep the team's existing `robot/interfaces.py`, `robot/config.py`, controller, world and other modules. This package does not replace them.
5. From the project root, run `python -m pytest robot/slam/test_mapping.py -q`.

When Bhavan's particle filter is ready, the combined SLAM loop should pass its current `(N,3)` particle array and `(N,)` weight array to `Slam.update_with_particles(particles, weights, scan)`. Until then, `Slam.update(odom, scan)` continues to provide the odometry fallback.
