# Troubleshooting branch: how the robot improved

This branch starts from `development` (after PR #15) and fixes the problems that made the
robot fail in the medium and large offices. **Compared with `development`, the robot on this
branch is much more reliable:** it docks far more often, SLAM rarely loses track of where it
is, and the robot no longer gets stuck in the places it used to.

All testing used the practice seeds 100-104 only. Seeds 0-9 are kept for the final comparison.

## Results

### Full test: all 20 practice offices (4 office types x seeds 100-104, baseline version)

The last full test on this branch was run part-way through the work ("mid-way" below): it
had most of the fixes, but not the last SLAM changes or the last controller fix, which are
covered by the replays and the large-office runs further down.

| | `development` | This branch, mid-way |
|---|---|---|
| Really docked (true distance under 0.25 m) | **8 of 20** | **14 of 20** |
| Docked in the wrong place | 4 | 3 |
| Ran out of battery | 8 | 3 |
| SLAM tracking lost (average share of each run) | 12.9% | 1.8% |
| Area mapped (average) | 44% | 52% |

### SLAM accuracy since the mid-way test (replays of 12 recorded runs)

The SLAM fixes made after the mid-way test were checked by feeding the same recorded wheel
and lidar data through the new SLAM and comparing it with the robot's true position:

| | Mid-way | Final code |
|---|---|---|
| Largest position error (average over the 12 runs) | 1.63 m | **0.59 m** |
| SLAM tracking lost | up to 6% of a run | **0.1%** |
| True error within 2x the reported uncertainty | - | **83%** of the time |

So the uncertainty now grows when SLAM is wrong, and the adaptive reserve has something
real to react to.

### Large office, seed 104

| Code | Outcome |
|---|---|
| `development` (baseline) | Docked, but sat in one spot for about 1000 s first and mapped only 13% |
| Mid-way (baseline) | Ran out of battery |
| Final code, before the last controller fix (ours) | Time limit: stuck turning on the spot next to walls |
| **Final code (ours)** | **Docked 0.196 m from the charger, 33% mapped, never stuck** |

### Docking fix and freeze for tuning (3 Dec)

Two more SLAM fixes, then the same 8 runs (seed 101: small, medium, large and large with
60% battery, for the baseline with a fixed reserve of 4.5 and ours with 3.5 + 5 x uncertainty):

| | Before these fixes | After |
|---|---|---|
| Really docked | 7 of 8 | **8 of 8** |
| Docked in the wrong place | 1 (0.31 m away) | **0** |
| Distance from the charger | 0.200-0.307 m | 0.201-0.204 m |
| Tracking lost, stuck or recovery needed | once (briefly) | never |
| Area mapped (average) | 51.6-52.0% | 50.2% |

This version is frozen as the tag `tuning-freeze-1` for reserve tuning. Runs vary a little
between repeats (tiny differences in Webots' lidar grow into different paths), so each
setting should be repeated 2-3 times; the small office never tests the reserve.

## What changed

**SLAM** (`robot/slam/registration.py`, `robot/slam/slam.py`)
- Scan matching trusts the wheels for distance (they are accurate to about 1%) and, in
  corridors, only corrects the directions the scan can actually measure. This stopped the
  corridor drift that drew false walls across the way home.
- A match is judged only on the part of the scan that overlaps the map, so seeing a new
  room no longer counts as being lost.
- After a collision, nearby headings are searched (never more than 45 degrees). A large
  correction (returning to a mapped area) is only accepted if 3 matches in a row agree and it
  fits within the uncertainty.
- No new keyframe is saved where one already exists, so older, more accurate scans are reused.
- Near the charger, the scan is also matched against the very first scan (taken on the charger
  before any drift), so the robot doesn't dock in the wrong place. It only corrects when the
  match is good, clear and repeated three times.
- Every match starts from the particle filter's estimate, so a separate wheel-only track can't
  drift away and drag the estimate with it. Loop-closure corrections are capped at 1 m.
- The reported uncertainty grows with driving and only shrinks when the robot recognises a
  place it mapped with more certainty.
- About 2.5x faster.

**Planner** (`robot/planning/planner.py`)
- A frontier that looks unreachable (often a doorway seen from far away) gets a closer look
  from a reachable spot before exploration is called finished.
- A target the robot makes no progress towards for 30 s is skipped, and given up on after two tries.
- Fixed a loop where the same viewpoint was chosen forever.

**Controller and main loop** (`robot/control/controller.py`, `robot/control/route_guard.py`,
`controllers/explorer/explorer.py`)
- Only obstacles actually in the robot's path (within 11 cm of its centre line) slow or stop
  it, so walls and door frames beside it no longer trap it.
- Turning on the spot without moving makes the robot back away.
- Rotating to rescan is limited to 5-10 s; with no route home, the robot heads for the charger.

**Settings** (`robot/config.py`): all new values are there with a comment each.
`RESERVE_MODE` now defaults to `"uncertainty"` (ours).

## Still to know

- The frozen code has been run on seed 101 only (8 runs). True-pose mode has not been run
  since these changes.
- Medium seed 102 still drifts up to about 1 m in a narrow corridor.
- In the hardest runs the uncertainty is still lower than the real error.
- The same seed can give different results, so repeat runs where possible.
- The reserve values (`FIXED_RESERVE`, `UNCERTAINTY_BASE_RESERVE`, `UNCERTAINTY_GAIN`) are
  unchanged starting values. Both reserves still need tuning on seeds 100-104.
