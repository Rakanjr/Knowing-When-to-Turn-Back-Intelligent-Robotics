# Troubleshooting branch

Fixes the problems that made the robot fail on `development` (after PR #15).
**Tune on the tag `tuning-freeze-2`.** Results from `tuning-freeze-1` no longer apply.

## Results (practice seeds only)

| | `development` | This branch |
|---|---|---|
| Really docked, 20 offices (baseline) | 8 of 20 | 14 of 20 (mid-way version) |
| Really docked, 8 runs on seed 101 (both robots) | - | 8 of 8 |
| SLAM tracking lost | 12.9% of a run | under 0.1% |
| Largest SLAM error (replays, average) | 1.63 m | 0.46 m |

Large offices on the final version (Webots, baseline reserve 4.5, ours 3.5 + 5):

| Run | Result |
|---|---|
| Large 103, baseline | Really docked (failed for every setting before) |
| Large 103, ours | Really docked |
| Large 102, baseline | Really docked |
| Large 104, baseline | Really docked |
| Large 100, baseline | Docked 1.09 m away; the wider docking check fixes it in the replay (0.01 m) |

## What changed

- **SLAM:** trusts the wheels for distance and doesn't slide along corridors; keeps tracking
  in new rooms and open areas; recovers safely after collisions and loop closures; checks the
  start scan near the charger so it docks in the right place; uncertainty now grows when SLAM
  drifts. About 2.5x faster.
- **Planner:** takes a closer look at doorways before deciding it has finished; gives up on
  targets it can't reach.
- **Controller:** only obstacles in the robot's path stop it; backs away if stuck turning.
- **Settings:** all in `config.py`, each with a comment. `RESERVE_MODE` defaults to `"uncertainty"`.

## Known limits

- Runs vary between repeats (tiny Webots lidar differences), so repeat each setting 2-3 times.
- The small office never tests the reserve: the robot finishes exploring first.
- Large seed 100 can still drift about 0.9 m and go home early.
- True-pose mode hasn't been run since these changes.
- Reserves are still the starting values (5; 2 and 10) and need tuning.
