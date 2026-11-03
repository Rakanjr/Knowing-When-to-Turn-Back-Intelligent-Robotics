# Knowing When to Turn Back
Uncertainty-aware battery-limited exploration in Webots. Intelligent Robotics, Group 1.

## Branches
| Branch | Purpose |
|---|---|
| `main` | Stable, working code only. Updated from `development` when everything is ready. |
| `development` | Where everyone's work is combined and tested together. |
| `dev/<name>` | Each member's own branch. Work here freely without affecting others. |

Never push directly to `main` or `development`. Use pull requests.

## Folders
| Folder | Contents |
|---|---|
| `src/` | The project code. |
| `team/<name>/` | Each member's own README: what they built, how it works, decisions made, and problems solved. Use it to prepare for your part of the presentation (VIVA). |

## Team
| Member | Branch | Part |
|---|---|---|
| Rakan AlJubair | `dev/rakan` | Cost map, frontiers and the A* route home |
| Jidnyesh Pawar | `dev/jidnyesh` | Robot control: odometry, pure pursuit, obstacle avoidance |
| Bhavan Thota | `dev/bhavan` | SLAM localisation: moving and scoring the particles |
| Kangbo Han | `dev/kangbo` | SLAM mapping and the uncertainty measure |
| Abdullah Alhuntushi | `dev/abdullah` | World generator, test runs and results graphs |
| Yuhao Huang | `dev/yuhao` | Battery model and the turn-back decision (Main Idea)|

## How to work
1. `git checkout dev/yourname`
2. Commit and push your work to your own branch.
3. Open a pull request into `development`. One other member reviews it.
4. Run `git pull origin development` regularly to stay up to date.
5. When everything works together, `development` is merged into `main`.

## Final version
The finished, working code is published separately in `intelligent-robotics-final`.
