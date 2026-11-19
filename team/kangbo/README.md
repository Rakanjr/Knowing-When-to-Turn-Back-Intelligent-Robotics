# Kangbo — Particle-weighted Occupancy Grid Mapping

This package contains drop-in SLAM module files for the Group 1 Webots project.
Copy the `robot/slam/` files into the matching project directory. The mapper uses the existing `robot.interfaces` and `robot.config` definitions; it does not replace those shared interfaces.


## Expected interface

- `Slam.update_with_particles(...)` uses the same particle cloud to calculate weighted pose, position covariance, heading uncertainty and effective sample size, while the occupancy grid is updated from all particle poses.
- `OccupancyGridMapper.update_with_particles(scan, particles, weights)` casts each LiDAR beam from every particle pose.
- Each particle's free-space and obstacle evidence is multiplied by its normalised particle weight before being accumulated in log-odds space.
- The map is converted back to occupancy probabilities once after the whole particle set has been processed.

Map colour convention:
- White: free space (occupancy probability near 0.0).
- Black: occupied space (occupancy probability near 1.0).
- Grey: unknown space (probability 0.5).
- Red marker: estimated robot position.
The map is refreshed every five Webots simulation steps to reduce GUI update overhead. Change if step % 5 == 0 in explorer.py if a different refresh frequency is required.

- `Slam.update(odom, scan)` remains available as a temporary fallback until Bhavan's Particle Filter is connected. The integration hook calculated a weighted mean pose and then cast one LiDAR scan from that single pose. 

```python
particles: np.ndarray  # shape (N, 3), columns [x, y, theta]
weights: np.ndarray    # shape (N,), finite and non-negative
```

`theta` is in radians, anticlockwise positive, with zero facing +X. Weights do not have to sum to one; the mapper and pose summariser normalise them. They must have a positive sum.

## Project conventions retained

- Ground plane: world X-Y; Z is vertical.
- Pose: `(x, y, theta)`; radians; positive anticlockwise; zero faces +X.
- `LidarScan.angles` is used as supplied by the project; no replacement angle generation is performed in the mapper.
- Occupancy grid: `0.0` free, `1.0` occupied, `0.5` unknown.
- Default map: 64 m × 44 m at 0.05 m/cell, i.e. 1280 columns × 880 rows.
- LDS-01 planar mounting offset defaults to x = -0.03 m, y = 0.0 m. Check this against the robot PROTO and the final team's mounting configuration.

## Integration after Bhavan finishes the filter

In the combined SLAM update loop, call:
```python output = slam.update_with_particles(particles, weights, scan)```

Replace the temporary call to `slam.update(odom, scan)` only after the team agrees on where Bhavan's filter produces the particle cloud. Do not fabricate particle weights from a single odometry pose. For interim tests, use a synthetic particle cloud with explicitly documented test weights.

##Recommended integration boundary
To preserve the shared controller contract, the preferred design is to keep the controller call unchanged:

```estimate = slam.update(odom, scan)```

Once Bhavan's particle-filter class and method signature are available, connect it inside 

robot/slam/slam.py:
```particles, weights = self.particle_filter.update(odom, scan)
   return self.update_with_particles(particles, weights, scan)```

This is an integration sketch, not a drop-in implementation until the exact class name, constructor and return type from Bhavan are confirmed. If his filter uses a different method signature, adapt this one boundary rather than changing mapping.py or the shared SlamOutput contract.

## Tests

The tests in `tests/test_kangbo_mapping.py` are intended to run from the root of the full team repository, where `robot.interfaces` and `robot.config` are available. 
Run:```bashpython -m pytest tests/test_kangbo_mapping.py -q```

This generated package does not include the team's complete Webots project, so Webots end-to-end behaviour and the exact runtime interface still need to be checked in the full repository.


##Files changed
controllers/explorer/explorer.py
- Imports MatplotlibMapViewer.
- Creates one viewer after constructing Slam.
- Sends estimate.map and estimate.pose to the viewer every five steps.
- Closes the Matplotlib window when the simulation loop exits normally.
robot/slam/visualization.py
- MatplotlibMapViewer handles the separate Matplotlib window.
- Its update(occ_map, pose) method redraws the occupancy grid and robot marker.
- Its close() method closes the Matplotlib figure.
- WebotsDisplayMapViewer is a separate, optional implementation for a Webots Display device. It is not enabled by the current controller.