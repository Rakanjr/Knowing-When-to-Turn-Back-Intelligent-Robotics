# Knowing When to Turn Back
Uncertainty-aware battery-limited exploration in Webots. Intelligent Robotics, Group 1.

A wheeled robot explores an office it has never seen, builds a map with particle filter SLAM, and returns to its charger before the battery runs out. It keeps more battery in reserve when it is less sure of its position.

> **New to the repo? Read [MustRead.md](MustRead.md) first.** It explains how the repo is set up and why, and section 10 walks you through getting it running.
>
> **Using an AI assistant?** Give it [AGENTS.md](AGENTS.md). Cursor, Copilot, Codex and Claude Code read it automatically. For ChatGPT or Claude in the browser, attach it at the start of the chat and say which member you are.

> **looking for the Project Timeline?** Just go read the docs/ReadMe.md file which explains how to open the project timeline and to see when are the deadlines , the timeline is constantly updated.
 
## Getting started
1. Install **Webots R2025a** and **Python 3 (64-bit)**. Everyone uses the same versions.
2. Clone the repo and switch to your branch: `git checkout dev/yourname`
3. Install the Python packages: `pip install -r requirements.txt`
4. In Webots, open `worlds/test_office.wbt` and press play. The robot should drive around, and the console should print a status line every 5 seconds.

## Branches
| Branch | Purpose |
|---|---|
| `main` | Stable, working code only. Updated from `development` when everything is ready. |
| `development` | Where everyone's work is combined and tested together. |
| `dev/<name>` | Each member's own branch. Work here without affecting others. |

Never push directly to `main` or `development`. Use pull requests.

## Folders
| Path | Contents | Owner |
|---|---|---|
| `controllers/explorer/explorer.py` | Main loop: calls each module every timestep | Whole team (pull request only) |
| `robot/interfaces.py` | Data passed between modules, and each module's interface | Whole team (pull request only) |
| `robot/config.py` | Every setting and number in one place | Whole team (pull request only) |
| `robot/control/` | Odometry, pure pursuit, obstacle avoidance | Jidnyesh |
| `robot/slam/` | Particle filter localisation, mapping, uncertainty | Bhavan, Kangbo |
| `robot/planning/` | Cost map, frontiers, A* route home | Rakan |
| `robot/battery/` | Battery model and turn-back decision | Yuhao |
| `robot/worldgen/` | Office generator, test runs, results graphs | Abdullah |
| `worlds/` | Webots world files | Abdullah |
| `team/<name>/` | Each member's README: what they built and why, for the presentation | Each member |

Work only inside your own folder. Changes to the three shared files go through a pull request that the whole team sees.

## How the parts connect
Each timestep, `explorer.py` runs:

1. **Odometry** turns the wheel encoder readings into how far the robot moved.
2. **SLAM** uses that and the lidar to give a map, a position estimate and how unsure it is.
3. **Planner** (every 10 steps) gives a path to the next unexplored area and the route length home.
4. **Battery** uses the route length and the uncertainty to decide: EXPLORE, RETURN, DOCKED or DEAD.
5. **Control** follows the chosen path and gives wheel speeds.

Every module starts as a working dummy, so the loop runs from day one. Replace the inside of your own module; keep its inputs and outputs as defined in `interfaces.py`.

Until SLAM is ready, `USE_TRUE_POSE = True` in `config.py` gives everyone the true position from Webots.

## Running the three versions
Set these in `robot/config.py`:

| Version | `RESERVE_MODE` | `USE_TRUE_POSE` |
|---|---|---|
| Baseline (fixed reserve) | `"fixed"` | `False` |
| Ours (uncertainty-aware reserve) | `"uncertainty"` | `False` |
| Ours with true position | `"uncertainty"` | `True` |

Each run adds one row to `results/runs.csv`.

## Team
| Member | Branch | Part |
|---|---|---|
| Rakan AlJubair | `dev/rakan` | Cost map, frontiers and the A* route home |
| Jidnyesh Pawar | `dev/jidnyesh` | Robot control: odometry, pure pursuit, obstacle avoidance |
| Bhavan Thota | `dev/bhavan` | SLAM localisation: moving and scoring the particles |
| Kangbo Han | `dev/kangbo` | SLAM mapping and the uncertainty measure |
| Abdullah Alhuntushi | `dev/abdullah` | World generator, test runs and results graphs |
| Yuhao Huang | `dev/yuhao` | Battery model and the turn-back decision |

## How to work
1. `git checkout dev/yourname`
2. Commit and push your work to your own branch.
3. Open a pull request into `development`. One other member reviews it.
4. Run `git pull origin development` regularly to stay up to date.
5. When everything works together, `development` is merged into `main`.

## Final version
The finished, working code is published separately in `Knowing-When-to-Turn-Back-Intelligent-Robotics-Final`.
