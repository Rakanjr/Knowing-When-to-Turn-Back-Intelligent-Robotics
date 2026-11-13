Abdullah Alhuntushi: world generator, test runs and results

Branch: dev/abdullah. Folders: robot/worldgen/, worlds/.

What I built

A world generator (robot/worldgen/generator.py) that builds an office floor in Webots from a preset (small, medium, large, large_low) and a random seed. For each one it saves:

worlds/gen_<preset>_seed<seed>.wbt: the Webots world.
worlds/truth/gen_<preset>_seed<seed>.npz: the true free floor, used to measure coverage (how much of the office the robot mapped).

All 60 worlds are generated and committed: 4 presets × 15 seeds (test seeds 0-9 and tuning seeds 100-104).

Still to do: the batch runner for the test runs, and the results graphs.

How it works

Corridor. A corridor 1.6-2.0 m wide runs the full width of the office along +x.
Rooms. The rooms are split between the two sides of the corridor (for 3 rooms: 2 on one side, 1 on the other). Room widths are random but at least 2.5 m. Each room has one 0.9 m door onto the corridor, so the robot moves between rooms through the corridor.
Charger. The charger is at (0, 0), in the corridor 1 m from the west wall. The robot starts on it facing +x, down the corridor.
Furniture. Each room gets the preset's number of wooden boxes (0.4-0.8 m tall, so the lidar always sees them). Each box is either flush against a wall or at least 0.8 m from every wall and every other box, and no box is placed in the 1.2 m in front of a door.
Check. The walls and boxes are padded by the robot's radius plus 5 cm, and a flood fill from the charger checks that the robot can reach every spot it fits in. If a layout fails, a new one is drawn from the same random stream.
Ground truth. The office is drawn onto the same grid as the SLAM map, and the free floor connected to the charger is saved: 0 = free, 1 = wall, furniture or outside.

Run from the repo root:

python -m robot.worldgen.generator --preset small --seed 0 --preview
python -m robot.worldgen.generator --all

--preview saves a picture of the layout in results/previews/.

Inputs and outputs

Input: preset name and seed. Room count, office size and furniture per room come from cfg.PRESETS.
Output: Generator.generate(preset, seed) returns a GeneratedWorld (world file path, preset, seed, true free space as an OccupancyMap), as defined in interfaces.py.
load_free_space(preset, seed) loads the saved ground truth for measuring coverage.
Each world passes --preset and --seed to the robot through controllerArgs.

Decisions and why

One random generator, seeded once. The same seed always gives the same office, on every computer, so every version of the robot is tested on identical offices and the tests can be repeated.
The seed alone decides the layout. large and large_low have the same size settings, so the same seed gives the same office in both. The only difference is the battery, which makes that comparison clean.
Corridor layout with the charger at one end. It looks like a real office floor, and the far rooms are a long way from home, which is exactly where the turn-back decision matters.
Flush or at least 0.8 m. Gaps narrower than the robot would make spots it can never reach. 0.8 m is wider than the robot plus the planner's safety distance.
Furniture as tall boxes. Tables with legs would let the lidar see through them, making the true map harder to define. Boxes keep the ground truth exact.
Ground truth on the SLAM grid. Same cell size (5 cm), size (64 x 44 m) and origin as the SLAM map, so coverage is a cell-by-cell comparison with no conversion.
Generated worlds committed to Git. They're small, and teammates can open them without running the generator.

Problems solved

Making sure every layout is drivable: added the padded flood-fill check, and redraw the layout if it fails.
Keeping the layout identical across machines: checked that the preview on my laptop matches the one generated elsewhere for the same seed.

## Log
| Date | What I did |
|---|---|
