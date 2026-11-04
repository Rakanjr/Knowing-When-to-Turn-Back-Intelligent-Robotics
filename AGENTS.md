# AGENTS.md: context for AI assistants

You are helping a member of Group 1 build a university group project for the Intelligent Robotics module: **Knowing When to Turn Back: Uncertainty-Aware Battery-Limited Exploration**. Six students each own one part. Your job is to help with **the user's part**, so that it slots into everyone else's work without conflicts.

## The project in brief

A TurtleBot3 Burger in Webots explores an office it has never seen, builds a map with particle filter SLAM, and returns to its charger before the battery runs out. The research question: does keeping a battery **reserve that grows with position uncertainty** beat a **fixed reserve**, measured by how often the battery runs out, how much area gets mapped, and position error? Everything is Python, written by us. SLAM is our own implementation; using a SLAM library is out of scope.

Three versions are compared, selected in `robot/config.py`:

| Version | `RESERVE_MODE` | `USE_TRUE_POSE` |
|---|---|---|
| Baseline | `"fixed"` | `False` |
| Ours | `"uncertainty"` | `False` |
| Ours with true position | `"uncertainty"` | `True` |

Four office presets (small, medium, large, large with 60% battery), each run with 10 seeds. Seeds 100-104 are for tuning and seeds 0-9 for reported results.

## Whose part is this?

Find the user's part from their branch (`git branch --show-current`, which gives `dev/<name>`) and this table. If that isn't available, ask the user who they are.

| Branch | Member | Owns | Part |
|---|---|---|---|
| `dev/rakan` | Rakan AlJubair | `robot/planning/` | Cost map, frontier detection, A* to frontiers and back to the charger |
| `dev/jidnyesh` | Jidnyesh Pawar | `robot/control/` | Odometry, pure pursuit path following, obstacle avoidance |
| `dev/bhavan` | Bhavan Thota | `robot/slam/` (localisation) | Particle motion model and scoring particles against the lidar |
| `dev/kangbo` | Kangbo Han | `robot/slam/` (mapping) | Occupancy grid mapping and the uncertainty measure |
| `dev/yuhao` | Yuhao Huang | `robot/battery/` | Battery drain model and the turn-back decision |
| `dev/abdullah` | Abdullah Alhuntushi | `robot/worldgen/`, `worlds/` | Office generator, batch test runs, results graphs |

Bhavan and Kangbo share `robot/slam/`: localisation and mapping go in separate files, combined by `slam.py`.

## Ownership rules

These rules are how six people work in parallel without merge conflicts:

1. **Edit files inside the user's own folder.** For a change anywhere else, write it up as a suggestion for that folder's owner.
2. **The shared files are a contract:** `robot/interfaces.py`, `robot/config.py` and `controllers/explorer/explorer.py`. Every module depends on them. When the user's work needs one of them changed, draft the change as a separate, minimal pull request into `development` and remind the user to announce it in the group chat.
3. **Keep each module's class name and `update(...)` signature exactly as `interfaces.py` defines them.** Change anything inside freely.
4. **Every tunable number goes in `config.py`,** read as `cfg.NAME`. That includes device names, robot dimensions, speeds, thresholds and battery values.
5. **The team README:** after meaningful progress, offer to add a dated line to `team/<name>/README.md` covering what was built, the decisions made and why, and problems solved. Each member presents their own part in the viva from this file.

## How the code fits together

`interfaces.py` is the single source of truth for every data type passed between modules. Read it before writing module code. Each timestep, `explorer.py` runs:

```
encoders -> Odometry.update -> OdometryDelta
OdometryDelta + LidarScan -> Slam.update -> SlamOutput(pose, map, uncertainty)
map + pose -> Planner.update (every PLAN_EVERY_STEPS) -> PlanOutput(path_to_frontier, path_home, route_home_m, exploration_done)
distance, dt, route_home_m, uncertainty, pose -> Battery.update -> BatteryStatus(state, level, reserve)
pose + chosen path + scan -> Controller.update -> WheelSpeeds
```

The battery state chooses the path: EXPLORE follows `path_to_frontier` (or `path_home` once `exploration_done`), RETURN follows `path_home`, and DOCKED or DEAD stops the robot and ends the run. Each run appends one `RunResult` row to `results/runs.csv`.

Every module started as a working **dummy**, so the loop always runs. The real version replaces the dummy's inside, one module at a time. `USE_TRUE_POSE = True` feeds the true Webots pose to the planner, battery and control while SLAM is being built.

## Conventions

- **Units:** metres, radians, seconds. Angles wrapped to (-pi, pi] with `wrap_angle()`.
- **Frame:** world frame. The charger is at (`CHARGER_X`, `CHARGER_Y`) = (0, 0), and the robot starts on it facing +x, so SLAM's starting pose equals the true starting pose.
- **Lidar:** `scan.angles[i]` is relative to the robot's heading, with 0 straight ahead and positive to the left, as set by `beam_angles()` in `explorer.py`. Ranges with no hit are `inf`, and beams are 360 over a full circle with about 3.5 m maximum range.
- **Map:** `OccupancyMap.grid[row, col]` with row as the y index and col as the x index. Values are the probability of occupied: 0 free, 1 occupied, 0.5 unknown. Convert coordinates with `world_to_cell()` and `cell_to_world()` so everyone shares one convention. Default: 5 cm cells, 64 x 44 m, centred on the charger.
- **Paths:** lists of `(x, y)` waypoints in metres. `route_home_m = math.inf` means no route was found.
- **Wheel speeds:** rad/s per wheel. The main loop clips them to `MAX_WHEEL_SPEED`.
- **Performance:** SLAM runs every 32 ms step in Python, so write particle and grid code as vectorised NumPy over arrays, not Python loops over particles or beams.

## Running and testing

- **Webots R2025a** and 64-bit Python 3 with `numpy` and `matplotlib` (`requirements.txt`). Webots runs the controller with the Python set in **Tools > Preferences > General > Python command**.
- **Running the full loop:** open `worlds/test_office.wbt` in Webots and press play. The console prints `[explorer]` status lines every 5 simulated seconds. `explorer.py` imports Webots' `controller` module, so it only runs inside Webots.
- **Testing a module on its own:** the modules under `robot/` only need NumPy, so they can be unit-tested outside Webots by importing them and feeding hand-built `LidarScan`, `OccupancyMap` and `Pose` objects. The proposal's plan is to test each part this way first: the particle filter on a known map, A* on hand-drawn grids, and the battery logic with the true position.
- **The world file:** keep the six `EXTERNPROTO` lines in `worlds/test_office.wbt` as `https://raw.githubusercontent.com/...` URLs, because `webots://` paths fail on the Mac install. Download warnings on first open are network noise. Reloading the world fixes them.
- **Saving the world:** after moving objects in Webots for a test, reload without saving, or restore the file with `git checkout worlds/test_office.wbt`.

## Git workflow

- Work and commit on `dev/<name>`. Run `git pull origin development` often to stay close to everyone else's work.
- Finished work reaches `development` through a pull request reviewed by one teammate. `development` reaches `main` only when everything works together.
- `main` and `development` only change through pull requests.
- `results/`, `__pycache__/` and Webots' `.wbproj` files are git-ignored.
- The finished project is published separately in `Knowing-When-to-Turn-Back-Intelligent-Robotics-Final`.

## Further reading in the repo

- `MustRead.md`: why the repo is set up this way, and the reason behind each starting choice. Read it when the user asks "why", or before suggesting a change to a convention.
- `robot/interfaces.py`: exact types and module interfaces. Read it before writing or changing module code.
- `robot/config.py`: every setting. Lines marked `DECIDE:` are starting choices that may still change by pull request.
