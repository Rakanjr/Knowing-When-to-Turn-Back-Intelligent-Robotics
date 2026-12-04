# Final runs: 120 runs on final-candidate-2 (17a2ee8), seeds 0-9

Cov. and Err. are mean ± sample std over the 10 seeds. Acd = really docked (within 0.25 m of the real charger).

| Version | Office | Dead | Acd | False dock | Cov. (%) | Err. (cm) | Battery left | Turned back (s) |
|---|---|---|---|---|---|---|---|---|
| Baseline (fixed) | small | 0 | 8/10 | 2 | 91.7 ± 11.3 | 40.8 ± 104.1 | 30.3 ± 11.0 | 352.3 ± 76.1 |
| Baseline (fixed) | medium | 1 | 9/10 | 0 | 68.1 ± 4.8 | 17.9 ± 14.4 | 3.3 ± 1.2 | 414.0 ± 26.1 |
| Baseline (fixed) | large | 0 | 10/10 | 0 | 32.3 ± 2.7 | 16.5 ± 8.1 | 5.9 ± 6.1 | 424.6 ± 29.5 |
| Baseline (fixed) | large_low | 0 | 10/10 | 0 | 20.2 ± 3.1 | 11.3 ± 4.9 | 3.7 ± 0.8 | 253.8 ± 22.9 |
| Ours (uncertainty) | small | 0 | 9/10 | 1 | 95.4 ± 1.7 | 7.4 ± 6.3 | 31.9 ± 5.4 | 340.7 ± 34.9 |
| Ours (uncertainty) | medium | 1 | 9/10 | 0 | 66.7 ± 4.8 | 17.8 ± 14.5 | 4.2 ± 1.6 | 414.6 ± 29.6 |
| Ours (uncertainty) | large | 0 | 10/10 | 0 | 32.8 ± 3.4 | 15.8 ± 8.9 | 5.3 ± 0.7 | 428.6 ± 13.6 |
| Ours (uncertainty) | large_low | 0 | 10/10 | 0 | 20.0 ± 2.4 | 10.7 ± 4.9 | 4.9 ± 1.1 | 252.8 ± 24.9 |
| Baseline (fixed), true pose | small | 0 | 10/10 | 0 | 96.6 ± 0.4 | n/a | 31.7 ± 12.3 | 345.2 ± 74.5 |
| Baseline (fixed), true pose | medium | 1 | 9/10 | 0 | 68.4 ± 6.7 | n/a | 3.6 ± 1.4 | 408.0 ± 27.0 |
| Baseline (fixed), true pose | large | 0 | 10/10 | 0 | 34.2 ± 4.4 | n/a | 4.2 ± 1.0 | 430.1 ± 30.1 |
| Baseline (fixed), true pose | large_low | 0 | 10/10 | 0 | 21.5 ± 4.0 | n/a | 3.5 ± 1.8 | 243.7 ± 31.7 |

## Runs that did not really dock

| Job | Verdict | Battery left | True dist. home (m) | Mean err (m) | Max err (m) | Sim time (s) |
|---|---|---|---|---|---|---|
| small-0-baseline | false_docking | 39.0 | 2.661 | 0.08 | 2.699 | 317.31 |
| small-3-baseline | false_docking | 3.55 | 2.973 | 3.366 | 10.425 | 566.24 |
| medium-7-baseline | dead | 0.0 | 13.182 | 0.386 | 0.613 | 658.27 |
| small-0-ours | false_docking | 39.0 | 2.661 | 0.08 | 2.699 | 317.31 |
| medium-7-ours | dead | 0.0 | 13.156 | 0.378 | 0.568 | 668.38 |
| medium-7-true | dead | 0.0 | 15.639 | None | None | 637.25 |

## Notes on the failures

- **medium-7 dies in all three versions, true pose included.** It turns back at about 380 s with about 22% battery,
  then stays in one spot for about 250 s (baseline and ours near SLAM pose (12.6, 1.1), true near (16.1, -1.2)). The
  route home is about 19-20 m and the target keeps jumping between waypoints, until the battery runs out. The
  true-pose run dies too, so neither the reserve nor SLAM causes it. It's a planner/controller stuck-on-the-way-home case.
- **small-0, baseline and ours: the same false docking.** Both are identical runs (reserves never decided anything
  here). SLAM jumped by up to 2.7 m and the robot stopped 2.66 m from the real charger.
- **small-3, baseline: false docking.** SLAM got lost (mean error 3.4 m, max 10.4 m) and it stopped 2.97 m away.
  Ours on the same office really docked. This one run causes the 40.8 ± 104.1 cm error for baseline small.

## Files

- `final_runs_120.csv`: all 120 runs, one row each, 35 columns. The column meanings are on the Settings tab of the
  Google Sheet "Knowing When to Turn Back: final runs (120)":
  https://docs.google.com/spreadsheets/d/1430USjntOIChZubA-DoklEzbFBkfMG6ROHYTu-hZZPE/edit
- In the CSV the true-pose version is `true`, as in `results/final/`. In the Google Sheet it is `true_pose`,
  because Sheets turns the text "true" into a TRUE value.
- Each run's full logs and maps stay on Rakan's Mac in `results/final/<version>/<office>-<seed>-<version>/` (git-ignored).
