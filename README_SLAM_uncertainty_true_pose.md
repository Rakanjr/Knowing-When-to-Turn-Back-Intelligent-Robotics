# SLAM Uncertainty and True-Pose Mapping Changes

## 1. Purpose

This change set addresses two issues identified during the `small seed 100` test:

1. **SLAM may become incorrectly localised while the particle cloud remains tightly clustered.** The existing `position_std` measures particle dispersion, not the distance between the estimated pose and ground-truth pose. It can therefore remain small even when the estimated pose is wrong.
2. **True-pose mode was not using the ground-truth pose for map construction.** The map was still updated from the SLAM particle cloud, while true pose was used for navigation. This means the mode was not a fully ground-truth localisation baseline.

This README describes the proposed change set and Git workflow. It does not assert that the code has already been changed or tested.

## 2. Files and changes

### 2.1 `robot/slam/localisation.py` — scan-match quality (coordinate with Bhavan)

- Add `last_scan_match_quality` to the particle-filter object.
- Reset it to `None` when scan/map matching cannot be evaluated (e.g. no valid scan or insufficient map obstacles).
- After calculating per-particle log scores, calculate quality based on the best particle:

  \\(Q_{\\mathrm{scan}}=\\max_i \\exp(L_i/K)\\)

  where `L_i` is the particle's log score and `K` is the number of evaluated beams.
- This is an experimental scan-to-map consistency indicator, not a calibrated probability of localisation correctness.
- Coordinate this change with Bhavan, as it modifies the particle-filter module.

### 2.2 `robot/interfaces.py` — shared uncertainty structure (coordinate via PR)

Add an optional field to `Uncertainty`:

```python
scan_match_quality: Optional[float] = None
```

This field allows scan-match quality to be passed through the shared SLAM output structure. Coordinate and submit this change through the team's agreed PR workflow.

### 2.3 `robot/slam/uncertainty.py` — propagate scan-match quality

- Add an optional `scan_match_quality` argument to `summarise_particles()`.
- Pass the value into the returned `Uncertainty` instance.
- Retain the existing `position_std`, `heading_std`, and `effective_particles` calculations.

`position_std` remains the weighted spread of particle positions; it should not be interpreted as ground-truth localisation error.

### 2.4 `robot/slam/slam.py` — pass scan-match quality and support ground-truth mapping

- Extend `Slam.update()` with an optional `mapping_pose` argument.
- Extend `update_with_particles()` with optional `scan_match_quality` and `mapping_pose` arguments.
- Pass scan-match quality from the localiser into `summarise_particles()`.
- If `mapping_pose` is `None`, retain weighted particle mapping.
- If `mapping_pose` is provided, use the mapper's deterministic `update(scan, mapping_pose)` path instead.

This is intended to prevent the same scan from being integrated twice in one update.

### 2.5 `controllers/explorer/explorer.py` — True-pose mapping and logging

- Read `true_pose` before calling `slam.update()`.
- When `USE_TRUE_POSE` is enabled, pass `true_pose` as `mapping_pose`.
- Continue using true pose for navigation in True-pose mode and the SLAM pose in Ours mode.
- Add `scan_match_quality` to the SLAM quality CSV fields and row output, if this logging change is included.

Expected behaviour:

| Function | Ours | True-pose |
|---|---|---|
| Particle-filter localisation | Runs | Runs (for evaluation/logging) |
| Map construction | Weighted particle poses | Ground-truth pose |
| Navigation pose | SLAM estimate | Ground-truth pose |
| Localisation evaluation | Compare estimate to true pose | Compare estimate to true pose |

### 2.6 `robot/battery/confidence.py` — reserve response (coordinate with Yuhao)

- Retain the existing position-spread contribution.
- Optionally add a reserve adjustment when scan-match quality is below a configured threshold.
- Ensure `None` scan-match quality falls back to the existing behaviour.

Example configuration values proposed for initial testing (not validated):

```python
SCAN_MATCH_BAD_THRESHOLD = 0.35
SCAN_MATCH_RESERVE_GAIN = 5.0
```

These values require calibration against test runs. Coordinate this change with Yuhao before merging.

### 2.7 `robot/config.py` — configuration (if reserve adjustment is added)

Add the scan-match threshold and reserve gain configuration values, if used by the battery logic. These are initial test values and are not final.

### 2.8 Additional clean-up identified

- **`controllers/explorer/explorer.py`:** remove the duplicate distance accumulation and duplicate `battery.update()` call identified in the reviewed version, after confirming the exact lines in the current checkout.
- **`robot/slam/mapping.py`:** there are two methods named `update_with_particles()` in the reviewed archive. In Python, the later definition overrides the earlier one. Review and remove or reconcile the duplicate only after confirming intended behaviour and tests.

These clean-ups are separate from the scan-match quality and True-pose mapping changes.

## 3. Testing checklist

- [ ] Normal localisation: scan-match quality is recorded and behaves sensibly when scans align with the map.
- [ ] Bad-pose test: offset the particle cloud from ground truth and verify scan-match quality can expose a mismatch even when `position_std` is small.
- [ ] Turning test: compare odometry heading changes against Webots ground-truth heading changes during turns.
- [ ] True-pose mapping test: deliberately make the SLAM pose differ from ground truth and verify map integration uses ground truth when `USE_TRUE_POSE` is enabled.
- [ ] CSV logging: confirm scan-match quality is present and missing values are handled.
- [ ] Reserve test (if integrated): confirm poor scan-match quality increases reserve and missing quality preserves fallback behaviour.
- [ ] Regression test: confirm Ours mode still uses particle-weighted mapping and existing navigation behaviour.

A low scan-match score is not guaranteed to identify every localisation failure. Long corridors, symmetric layouts, incomplete maps, or an incorrect but internally consistent map can still cause false positives or false negatives.

## 4. Git workflow (Windows / VS Code / PowerShell)

### Step 1 — check the current branch and changes

Open a terminal at the repository root:

```powershell
git status
git branch
```

Switch to your feature branch if necessary:

```powershell
git switch YOUR_BRANCH
```

Replace `YOUR_BRANCH` with your branch name.

### Step 2 — update your branch from the remote

```powershell
git fetch origin
git pull origin YOUR_BRANCH
```

### Step 3 — review the changes

```powershell
git status
git diff
```

Confirm that only intended files are modified. Avoid committing unrelated generated files, simulator logs, or results unless they are required.

### Step 4 — stage the relevant files

Stage individual files rather than blindly staging everything:

```powershell
git add robot/slam/localisation.py
git add robot/interfaces.py
git add robot/slam/uncertainty.py
git add robot/slam/slam.py
git add controllers/explorer/explorer.py
git add robot/battery/confidence.py
git add robot/config.py
```

Only stage files actually changed and belonging to your work. Shared changes in `localisation.py`, `interfaces.py`, or `confidence.py` should be coordinated with the relevant teammate.

### Step 5 — review staged changes

```powershell
git diff --cached
git status
```

### Step 6 — commit

```powershell
git commit -m "Add scan-match uncertainty and true-pose mapping"
```

### Step 7 — push your feature branch

```powershell
git push -u origin YOUR_BRANCH
```

Replace `YOUR_BRANCH` with the actual branch name. If it already tracks the remote, a regular `git push` is sufficient.

### Step 8 — open a Pull Request

1. Open the repository on GitHub.
2. Select your pushed feature branch.
3. Click **Compare & pull request** or create a PR from the branch menu.
4. Set the base branch to the team's integration branch (confirm its name with the team).
5. Summarise scan-match quality propagation and True-pose map integration.
6. Mention dependencies on Bhavan's localisation change and Yuhao's reserve change, if applicable.
7. Request review and wait for approval before merging.

## 5. Suggested PR description

> This PR adds an optional scan-match quality indicator to the SLAM uncertainty output and enables True-pose mode to construct the occupancy map using ground-truth pose. Ours mode retains weighted particle mapping. The change also adds scan-match quality logging where applicable. Reserve integration and particle-filter recovery changes are coordinated separately. Testing should cover normal mapping, mismatched pose/scan tests, turn-related odometry behaviour, and True-pose map integration.

## 6. Important

This README describes the change plan and Git workflow. It does **not** confirm that code changes have been applied, tests passed, or changes pushed to GitHub. Update it after implementation and test results are confirmed.
