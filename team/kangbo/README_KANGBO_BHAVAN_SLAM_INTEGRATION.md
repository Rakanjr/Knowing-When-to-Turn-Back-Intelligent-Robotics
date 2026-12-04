##### Kangbo + Bhavan SLAM integration patch

This patch merges the two same-named slam.py files into one runtime file:

\- robot/slam/slam.py — merged integration file (modified from Kangbo's file)

No other project files are changed. 

Why there is only one slam.py

Python imports Slam from robot.slam.slam. Two different files both named slam.py should not be placed in the same package. The integrated version replaces the existing robot/slam/slam.py; Bhavan's original slam.py is not

installed as a second module. Its useful constructor, localisation call, trajectory logging and CSV field names are merged into the one integration file.

Runtime call sequence

1\. explorer.py continues calling slam.update(odom, scan).

2\. Slam.update() calls Bhavan's API:

&#x20;  self.localiser.update(odom, scan, self.map).

3\. Bhavan's ParticleFilter.update() returns (Pose, Uncertainty); it does not return (particles, weights).

4\. Its current posterior arrays are available as

&#x20;  self.localiser.particles with shape (N, 3) and

&#x20;  self.localiser.weights with shape (N,).

5\. Kangbo's summarise\_particles() calculates the project output pose,

&#x20;  pose uncertainty and covariance from those arrays.

6\. Kangbo's OccupancyGridMapper.update\_with\_particles() maps the current

&#x20;  scan using the same particle cloud and weights.

7\. Slam.update() returns the unchanged shared SlamOutput interface.

The order is intentional: the particle filter scores the current scan against

the map accumulated up to the previous timestep; the mapper then integrates

that scan into the map for the next timestep.

##### 

##### Validation performed

The integration was checked with the existing Kangbo mapping tests and a

small direct ParticleFilter-to-Slam update test. This does not replace a full

Webots run on the team's target machine.

Important notes / limitations

\- ParticleFilter.update() returns a pose and uncertainty, while its arrays

&#x20; remain on the filter object. The integrated file uses the arrays for

&#x20; Kangbo's own uncertainty summary and weighted mapping. The PF-returned pose

&#x20; and uncertainty are retained as last\_localiser\_pose and

&#x20; last\_localiser\_uncertainty for comparison/debugging.

\- Bhavan's localisation.py currently resamples the cloud before returning

&#x20; when its ESS threshold is crossed. In that case the exposed weights become

&#x20; uniform, as implemented in his file; the mapper uses this post-resampling

&#x20; cloud consistently.

\- dt in Bhavan's trajectory logger is 0.032 s because this repository's

&#x20; Webots world uses basicTimeStep 32. If the world timestep changes, update

&#x20; self.dt in robot/slam/slam.py accordingly (or agree on a shared config

&#x20; setting through the team).

\- The supplied plot\_trajectory.py was copied unchanged. It expects the CSV

&#x20; column names written by the merged slam.py and is run with:

&#x20; python -m robot.slam.plot\_trajectory.

\- plot\_trajectory.py's current one-row CSV check can treat a file containing

&#x20; exactly one data row as empty. This is a limitation in Bhavan's supplied

&#x20; plotting file and was not changed in this Kangbo-only patch.

\- Slam.close() is provided to close the CSV log when a caller can do so;

&#x20; the existing shared controller was intentionally not modified. Each CSV row is flushed immediately, and Python also closes the file at process exit.



###### I added a 0.03 m offset in the negative X direction to account for the actual mounting position of the LDS-01 LiDAR on the TurtleBot3 Burger. According to the Webots robot model, the LiDAR is mounted slightly behind the robot's reference point. The mapping module already considers this offset when projecting laser measurements onto the occupancy grid. It would be helpful if we could also consider the same offset in the localisation module, so that both localisation and mapping use a consistent sensor position. This should help reduce small systematic errors in scan matching and map construction.

