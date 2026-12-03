# Jidnyesh Pawar: Robot control: odometry, pure pursuit, obstacle avoidance

## What I built

## How it works

## Inputs and outputs
(What my module takes in and gives out, as defined in `robot/interfaces.py`.)

## Decisions and why

## Problems and how I solved them

## Log

| Date | What I did |
|---|---|
| 2026-12-02 | Pulled development 4401d49; added scan-rejection diagnostics, observable-direction registration, onboard gyro heading and bounded tracking/route recovery with a checked retreat to a well-observed view. |
| 2026-12-03 | Re-ran medium seed 100 visibly in Webots before pushing: docked at 498.94 s with 5.96% battery, 8.1 cm mean / 15.5 cm maximum position error, and 24.0 cm physical charger distance. All 5,197 post-bootstrap scan matches were accepted; no tracking recovery was needed. |

## 2026-12-02: tracking recovery and drift

- `robot/slam/registration.py` records why matches fail, including position/angle
  corrections, overlap, residuals, geometry conditioning and recovery confirmation
  counts. Normal correction gates remain 0.25 m and 0.25 rad.
- Corridor directions unsupported by surface normals retain encoder prediction.
  Sharp corners cannot supply invented diagonal normals. Spatially redundant
  360-degree keyframes no longer accumulate solely because the robot spins.
- Relocalisation uses a bounded local hypothesis search, held-out accepted scan
  validation, ambiguity checks and three motion-consistent scan confirmations.
  A brief uninformative view cannot erase a candidate immediately, but pending
  evidence expires. Failed matches never insert scans into the map.
- `robot/control/inertial.py` integrates the TurtleBot3's existing gyro. It does
  not read Supervisor orientation, compass, position or an environment map.
  Wheel travel still supplies energy accounting. Invalid gyro data disables
  its heading constraint until a trusted scan can reanchor it.
- `robot/control/tracking_recovery.py` replaces unlimited spinning: stop/settle,
  bounded sweeps or a LiDAR-checked local retreat toward the last well-observed
  position, then verify fresh matches. An active retreat requests RETURN so
  exploration cannot repeatedly enter the same featureless region.
- Recovery lasts at most 18 seconds per episode. An additional 40-second
  cumulative budget cannot be reset by brief tracking blips or pose jitter;
  it needs sustained normal operation and real net progress. If recovery cannot
  establish a safe location, motors stop and the run records `tracking_lost`
  or `route_lost`, rather than waiting for battery death.
- `controllers/explorer/explorer.py` freezes planner updates while tracking is
  invalid, resets stale controller history after recovery, and cannot declare
  docking from an unverified pose. NaN LiDAR data remains unreadable; it is not
  converted into a clear-space return. Forward/reverse clearance must have
  sufficient valid beams.

Normal run (sensor-based SLAM):

```powershell
python -B -m team.jidnyesh.run_mapping_comparison --preset large --seed 100 --pose-source slam --no-map-view
```

Explicit simulation-only checks (fault injection is off in normal runs):

```powershell
python -B -m team.jidnyesh.run_mapping_comparison --preset small --seed 100 --pose-source slam --tracking-fault pose_jump --fault-at 3 --seconds 80 --no-map-view
python -B -m team.jidnyesh.run_mapping_comparison --preset small --seed 100 --pose-source slam --tracking-fault blackout --fault-at 20 --fault-seconds 30 --seconds 70 --no-map-view
```

Each run writes `results/registration_matches_<run_id>.csv`. The quality CSV
includes recovery state and inertial heading diagnostics. `--record-scans`
records the onboard SLAM input, wheel odometry and used inertial headings for
`team/jidnyesh/replay_registration.py`. Replay truth fields score results only;
they never enter registration. Ground-truth logging/evaluation in explorer
remains separate from normal navigation, as in the pulled development branch.

The gyro results use the simulator's sensor model; real bias/noise still needs
calibration. Optional reference evaluation is for checking drift, not a source
of navigation data. Medium/large seed 100 are practice cases, not reported
held-out experiment seeds. Changes to shared/SLAM files need teammate review
before merging into development.

### Validated practice runs

Both runs used seed 100, 1.75x cruise, onboard gyro-aided SLAM and the current
battery model. True positions only evaluated errors and physical docking.

| Map | Outcome | Mean / p95 / maximum error | Remaining battery | Physical charger distance |
|---|---|---|---|---|
| Medium | Docked at 498.94 s | 8.1 / 14.6 / 15.5 cm | 5.96% | 24.0 cm |
| Large | Recovered twice, docked at 395.01 s | 3.0 / 5.5 / 6.5 cm | 21.41% | 19.7 cm |

The large run returned early after the featureless-area recovery. Coverage was
66.1% medium and 28.4% large; complete-map coverage is not claimed. A deliberate
38 cm / 0.34 rad prior error required three confirmed scans before recovery;
a sustained LiDAR outage stopped at 34.56 s with 96.2% battery remaining.
86 pytest checks and 30 battery/confidence/return-energy unittest checks passed,
along with the four planning script checks. Normal gate values are unchanged.
The Webots R2025a [TurtleBot3 model](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/robotis/turtlebot/protos/TurtleBot3Burger.proto)
already contains the gyro used by this implementation.
