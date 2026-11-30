# Wall Discontinuity Fix — Occupancy-Grid Mapping

## 1. Problem description

During the Webots True-pose test, the generated occupancy-grid map showed broken wall segments and gaps where obstacles appeared to be missing.

Using ground-truth pose removes localisation pose error from the mapping input, but it does not guarantee a complete map. The map still depends on LiDAR beam coverage, the inverse sensor model, ray tracing, coordinate transforms, and the occupancy threshold used by the planner or visualiser.

This change set focuses on the mapping update density and the balance between free-space and occupied-cell evidence.

## 2. Changes included in the current project snapshot

The latest uploaded project archive contains the following changes.

### 2.1 Use every LiDAR beam for map construction

**File:** `robot/config.py`  
**Map configuration:** around line 74

The current configuration is:

```python
MAP_RESOLUTION_M = 0.05
MAP_BEAM_STEP = 1
```

`MAP_BEAM_STEP = 1` means that the mapper uses every available scan beam. Previously, the mapper's fallback value was `2`, which selected every second beam.

The mapper reads this setting in `robot/slam/mapping.py`:

```python
beam_step = max(1, int(getattr(cfg, "MAP_BEAM_STEP", 2)))
ranges = ranges[::beam_step]
angles = angles[::beam_step]
```

Using every beam increases the density of obstacle endpoints and free-space rays. This can help reduce gaps caused by sparse scan sampling, particularly around corners and narrow wall sections.

The map resolution remains **0.05 m per cell (5 cm)**. This change does not alter the map dimensions or cell size.

### 2.2 Reduce the strength of free-space evidence

**File:** `robot/slam/mapping.py`  
**Inverse sensor model constants:** around lines 28–34

The current values in the uploaded project are:

```python
_DEFAULT_L_FREE = -0.25
_DEFAULT_L_OCCUPIED = 1.20
_DEFAULT_LOG_ODDS_MIN = -5.0
_DEFAULT_LOG_ODDS_MAX = 5.0
```

The previous values were:

```python
_DEFAULT_L_FREE = -0.40
_DEFAULT_L_OCCUPIED = 0.85
```

The free-space increment has therefore changed from `-0.40` to `-0.25`.

When a LiDAR ray passes through a cell, the mapper adds the free-space increment to that cell's log-odds value. A less negative increment reduces how quickly repeated free-space observations lower the occupancy evidence of a cell.

### 2.3 Increase the strength of occupied-endpoint evidence

**File:** `robot/slam/mapping.py`  
**Inverse sensor model constants:** around lines 28–34

The occupied-cell increment has changed from `0.85` to `1.20`.

When a valid LiDAR return identifies an obstacle endpoint, the mapper adds this positive increment to the endpoint cell. This makes repeated obstacle hits build occupied evidence more strongly.

The mapper continues to use the log-odds update:

\[
L_t = \operatorname{clip}(L_{t-1} + \Delta L,\ L_{\min},\ L_{\max})
\]

The probability grid is obtained from log-odds using the logistic function:

\[
P(\text{occupied}) = \frac{1}{1+\exp(-L_t)}
\]

The clipping limits remain `-5.0` and `5.0`.

### 2.4 Keep the one-cell free-ray endpoint buffer

**File:** `robot/slam/mapping.py`  
**Function:** `_integrate_scan()`  
**Around lines:** 262–266

The current code retains the existing one-cell buffer before a valid obstacle endpoint:

```python
free_limits = np.where(
    is_hit,
    np.maximum(0.0, distances - self._resolution),
    distances,
)[:, None]
```

This means that the free-space ray update stops one map cell before a measured obstacle endpoint. The endpoint is then updated separately as occupied.

This buffer has **not** been changed in this change set. It helps prevent free-space updates from directly clearing the obstacle endpoint. A half-cell buffer was considered as a possible later experiment, but it should only be tested separately if wall gaps remain after the current changes.

## 3. Summary of parameter changes

| Setting | Previous value | Current value | Purpose |
|---|---:|---:|---|
| `MAP_BEAM_STEP` | 2 (mapper fallback) | 1 (`robot/config.py`) | Use every LiDAR beam |
| `_DEFAULT_L_FREE` | -0.40 | -0.25 | Weaken free-space evidence per ray |
| `_DEFAULT_L_OCCUPIED` | 0.85 | 1.20 | Strengthen obstacle endpoint evidence |
| `_DEFAULT_LOG_ODDS_MIN` | -5.0 | -5.0 | Unchanged |
| `_DEFAULT_LOG_ODDS_MAX` | 5.0 | 5.0 | Unchanged |
| `MAP_RESOLUTION_M` | 0.05 m | 0.05 m | Unchanged |
| Free-ray endpoint buffer | 1 cell | 1 cell | Unchanged |

## 4. Expected effect and limitations

The changes are intended to:

- increase scan coverage during map construction;
- make obstacle endpoints accumulate stronger occupied evidence;
- reduce the rate at which free-space observations weaken previously observed wall cells;
- improve continuity of walls when the robot observes the same surfaces from multiple poses.

These changes are not a guaranteed cure for every wall gap. Remaining discontinuities may be caused by:

- incorrect ground-truth pose coordinates or heading convention;
- incorrect LiDAR mounting offset or sensor yaw;
- invalid, missing, or incorrectly interpreted range measurements;
- map-cell discretisation and the 5 cm grid resolution;
- the occupied/free thresholds used by the map viewer or planner;
- moving objects or inconsistent observations from different robot poses.

The parameters `-0.25` and `1.20` are experimental values. Stronger occupied evidence can make walls thicker or make stale obstacles harder to clear. The resulting map must be checked for both wall continuity and false occupied cells.

## 5. Test procedure

Run controlled tests before starting a full batch.

### Test A — Static robot and fixed wall

1. Enable True-pose mode.
2. Place the robot facing a fixed wall.
3. Keep the robot stationary and collect repeated LiDAR scans.
4. Check whether the wall becomes a continuous occupied boundary.
5. Check whether nearby free-space cells remain correctly classified.

Purpose: isolate scan integration and occupancy evidence from odometry and motion errors.

### Test B — In-place rotation

1. Keep the robot near the same position.
2. Rotate it slowly through a full turn.
3. Continue mapping with ground-truth pose.
4. Check whether the same wall remains aligned or becomes duplicated, curved, or fragmented.

Purpose: identify coordinate-frame, heading-sign, sensor-yaw, and LiDAR mounting-offset problems.

### Test C — Repeatable route comparison

Compare the old and updated mapping parameters using the same world, initial pose, seed, True-pose setting, and route where possible.

Record:

- percentage or count of occupied cells along known walls;
- number and length of visible wall gaps;
- false occupied cells in known free areas;
- map completion time and mapping update cost.

Change only the mapping parameters between runs so that the effect can be attributed to this change set.

### Test D — Regression check

Confirm that:

- Ours mode still uses weighted particle mapping;
- True-pose mode uses the ground-truth pose for map construction;
- the mapper processes scan ranges and angles with matching array lengths;
- the map viewer and planner still interpret occupancy thresholds consistently.

## 6. GitHub upload instructions (Windows PowerShell)

Run these commands from the repository root.

### Step 1 — Check the branch and working tree

```powershell
git status
git branch
```

Switch to your feature branch if required:

```powershell
git switch YOUR_BRANCH
```

Replace `YOUR_BRANCH` with your actual branch name.

### Step 2 — Review the mapping changes

```powershell
git diff -- robot/config.py robot/slam/mapping.py
```

Confirm that the diff contains only the intended changes. If the files already contain these values, Git may show no new changes for them.

### Step 3 — Stage the files

```powershell
git add robot/config.py
git add robot/slam/mapping.py
```

If this README is stored in the repository root under this filename, also run:

```powershell
git add README_wall_mapping_fix.md
```

### Step 4 — Review staged changes

```powershell
git diff --cached
git status
```

### Step 5 — Commit

```powershell
git commit -m "Improve occupancy grid wall continuity"
```

### Step 6 — Push the feature branch

```powershell
git push -u origin YOUR_BRANCH
```

If the branch already tracks the remote branch, `git push` is sufficient.

### Step 7 — Create a Pull Request

1. Open the repository on GitHub.
2. Select your feature branch.
3. Choose **Compare & pull request**.
4. Set the base branch to the team's integration branch.
5. Describe the LiDAR beam-density and inverse-sensor-model changes.
6. Include the test results and screenshots of the resulting occupancy map.
7. Request review before merging.

## 7. Implementation and test status

The latest uploaded project archive already contains these three mapping settings:

- `MAP_BEAM_STEP = 1` in `robot/config.py`;
- `_DEFAULT_L_FREE = -0.25` in `robot/slam/mapping.py`;
- `_DEFAULT_L_OCCUPIED = 1.20` in `robot/slam/mapping.py`.

The one-cell free-ray endpoint buffer remains unchanged.

The archive confirms that the settings are present in the source code. It does **not**, by itself, prove that the wall-discontinuity problem has been resolved. Update this section after running the controlled tests and recording their results.
