"""
Shared settings. Every number the modules use lives here, not inside the
modules, so changing the robot or tuning a value means editing one file.

Changes go through a pull request, like interfaces.py. Values marked
"DECIDE:" are starting choices that may still change (see MustRead.md).
"""

# --------------------------------------------------------------------------
# Run settings: these three choose what kind of run this is
# --------------------------------------------------------------------------

PRESET = "small"        # one of the keys in PRESETS below
SEED = 0

# The three versions from the proposal:
#   baseline:  RESERVE_MODE = "fixed",       USE_TRUE_POSE = False
#   ours:      RESERVE_MODE = "uncertainty", USE_TRUE_POSE = False
#   true_pose: RESERVE_MODE = "uncertainty", USE_TRUE_POSE = True
RESERVE_MODE = "fixed"

# Use the true position from Webots instead of SLAM's estimate.
# Normal exploration uses only SLAM. True pose is an explicit experiment
# ablation for testing planner, battery and control independently of SLAM.
# Needs `supervisor TRUE` on the robot in the world file.
USE_TRUE_POSE = False

MAX_SIM_TIME_S = 1800.0  # DECIDE: give up and record a timeout after this
QUIT_WHEN_DONE = False   # True for batch runs: close Webots at the end
RESULTS_FILE = "results/runs.csv"
LOG_EVERY_S = 5.0        # print a status line this often

# --------------------------------------------------------------------------
# Timing
# --------------------------------------------------------------------------

# The control step is the world's basicTimeStep (32 ms in test_office.wbt).
PLAN_EVERY_STEPS = 10    # DECIDE: replan every 10 steps (0.32 s at 32 ms)

# --------------------------------------------------------------------------
# Robot: TurtleBot3 Burger with its LDS-01 lidar (placeholder choice)
# DECIDE: robot model. If it changes, update this block and the world file.
# --------------------------------------------------------------------------

ROBOT_MODEL = "TurtleBot3Burger"
LEFT_MOTOR = "left wheel motor"
RIGHT_MOTOR = "right wheel motor"
LEFT_ENCODER = "left wheel sensor"
RIGHT_ENCODER = "right wheel sensor"
LIDAR = "LDS-01"

WHEEL_RADIUS_M = 0.033
AXLE_LENGTH_M = 0.160     # distance between the two wheels
SPEED_MULTIPLIER = 1.75
MAX_WHEEL_SPEED = 6.67 * SPEED_MULTIPLIER  # simulated motor capability, rad/s
CRUISE_SPEED_MPS = 0.15 * SPEED_MULTIPLIER
MAX_TURN_RATE = 1.5       # rad/s

# Lidar beam count, field of view and range are read from the device at
# runtime, so they don't need copying here.

# --------------------------------------------------------------------------
# Charger and docking
# --------------------------------------------------------------------------

CHARGER_X = 0.0
CHARGER_Y = 0.0
DOCK_RADIUS_M = 0.25      # Physical success radius, checked using true position.
DOCK_DECISION_RADIUS_M = 0.20  # Navigation-pose stopping threshold; allows a 5 cm margin.

# --------------------------------------------------------------------------
# Map (Kangbo, Rakan)
# --------------------------------------------------------------------------

MAP_RESOLUTION_M = 0.05   # DECIDE: 5 cm cells
# Twice the Large office (30 x 20 m) plus a margin, centred on the charger,
# so the map fits whichever corner of the office the charger is in.
# DECIDE (Abdullah): if the charger is always in a known place, this can shrink.
MAP_WIDTH_M = 64.0
MAP_HEIGHT_M = 44.0

# --------------------------------------------------------------------------
# SLAM (Bhavan, Kangbo)
# --------------------------------------------------------------------------

NUM_PARTICLES = 100       # DECIDE: start small, raise if it runs fast enough
SCAN_BEAM_STEP = 4        # use every 4th lidar beam when scoring particles

# --------------------------------------------------------------------------
# Planning and control (Rakan, Jidnyesh)
# --------------------------------------------------------------------------

SAFE_DISTANCE_M = 0.25    # DECIDE: cost map keeps the path this far from walls
WAYPOINT_REACHED_M = 0.15
LOOKAHEAD_M = 0.35        # pure pursuit look-ahead distance
OBSTACLE_STOP_M = 0.25    # stop and turn if something is closer than this ahead
WANDER_TURN_M = 0.55      # draft controller turns away below this

# Planner (Rakan)
ROBOT_RADIUS_M = 0.11       # half the Burger's diagonal (~14 x 18 cm); paths never get closer than this to an obstacle
OCC_FREE_MAX = 0.35         # DECIDE: map cell is free below this probability
OCC_OCCUPIED_MIN = 0.65     # DECIDE: map cell is occupied above this; in between = unknown
PLAN_RESOLUTION_M = 0.10    # DECIDE: planner grid cell size, a whole multiple of MAP_RESOLUTION_M
MIN_FRONTIER_SIZE_M = 0.30  # DECIDE: ignore frontiers shorter than this (wider than the robot)
FRONTIER_SWITCH_M = 1.0     # DECIDE: only change target if the new one is this much closer

# --------------------------------------------------------------------------
# Battery (Yuhao)
# DECIDE: units and drain values. Placeholders give roughly 15-20 minutes of
# simulated driving on a full charge.
# --------------------------------------------------------------------------

BATTERY_CAPACITY = 100.0
# Conservative abstract assumption; requires speed-specific calibration.
DRAIN_PER_METRE = 0.875  # plain number: the battery test tool can't read a formula
DRAIN_PER_SECOND = 0.01

FIXED_RESERVE = 5.0             # baseline: always keep this much spare
UNCERTAINTY_BASE_RESERVE = 2.0  # ours: reserve = base + gain * position_std
UNCERTAINTY_GAIN = 10.0         # extra reserve per metre of position spread

# --------------------------------------------------------------------------
# Office presets (Abdullah), from the proposal
# --------------------------------------------------------------------------

PRESETS = {
    "small":      dict(rooms=3, width_m=10, height_m=10, furniture_per_room=3, battery_fraction=1.0),
    "medium":     dict(rooms=5, width_m=20, height_m=15, furniture_per_room=5, battery_fraction=1.0),
    "large":      dict(rooms=8, width_m=30, height_m=20, furniture_per_room=7, battery_fraction=1.0),
    "large_low":  dict(rooms=8, width_m=30, height_m=20, furniture_per_room=7, battery_fraction=0.6),
}

# DECIDE (Abdullah, Yuhao): tune the reserve on TUNING_SEEDS only, report on
# TEST_SEEDS only, so the results aren't tuned on the test set.
TUNING_SEEDS = list(range(100, 105))
TEST_SEEDS = list(range(10))

# Shared LiDAR extrinsics used by both scan scoring and occupancy mapping.
LIDAR_OFFSET_X_M = -0.03
LIDAR_OFFSET_Y_M = 0.0
LIDAR_YAW_RAD = 0.0

PATH_ALIGN_ANGLE_DEG = 60.0

# Confident walls resist isolated misses; repeated contradictions allow changes.
MAP_OCCLUSION_PROBABILITY = 0.9

MAP_VIEW_INTERVAL_S = 0.5
MAP_VIEW_MARGIN_M = 0.5

# Simulation speed and conservative abstract energy model require practice-seed validation.
WHEEL_ACCELERATION_RAD_S2 = 8.0
MAP_CHANGE_CONFIRMATIONS = 8.0
MAP_CHANGE_RETENTION = 0.95
FRONTIER_REVISIT_PENALTY = 0.5

STUCK_WINDOW_STEPS = 64
STUCK_DISTANCE_M = 0.03
STUCK_COMMAND_MPS = 0.05
RECOVERY_TURN_STEPS = 40

FRONTIER_RETRY_UPDATES = 100

HOME_ROUTE_RESCAN_S = 10.0

# Registration against retained observations, never a generated environment map.
REG_BEAM_STEP = 2
REG_MIN_POINTS = 18
REG_ITERATIONS = 7
REG_NEIGHBOUR_GAP_M = 0.35
REG_MAX_PAIR_M = 0.35
REG_TRIM_QUANTILE = 0.8
REG_HUBER_M = 0.04
REG_MIN_INLIER_RATIO = 0.55
REG_MAX_RMSE_M = 0.055
REG_MAX_SHIFT_M = 0.25
REG_MAX_TURN_RAD = 0.25
REG_PRIOR_POSITION_STD_M = 0.15
REG_PRIOR_HEADING_STD_RAD = 0.1
REG_POINT_STD_M = 0.025
REG_KEYFRAME_DISTANCE_M = 0.45
REG_KEYFRAME_ANGLE_RAD = 0.35
REG_REFERENCE_FRAMES = 6
REG_REFERENCE_RADIUS_M = 7.0
REG_POSITION_STD_FLOOR_M = 0.015
REG_HEADING_STD_FLOOR_RAD = 0.008
REG_PROPOSAL_FRACTION = 0.35

# Recovery keeps the normal correction limits; relocation needs separate evidence.
REG_MAX_NORMAL_BEND_RAD = 0.35
REG_WEAK_GEOMETRY_RATIO = 0.01
REG_RECOVERY_AFTER_FAILURES = 2
REG_RECOVERY_SEARCH_EVERY = 5
REG_RECOVERY_RADIUS_M = 0.8
REG_RECOVERY_YAW_SEEDS_RAD = (-0.2, 0.2)
REG_RECOVERY_SEED_FRAMES = 3
REG_RECOVERY_MIN_OVERLAP = 0.65
REG_RECOVERY_MAX_RMSE_M = 0.035
REG_RECOVERY_MAX_POINT_RMSE_M = 0.10
REG_RECOVERY_MIN_GEOMETRY = 0.05
REG_RECOVERY_AMBIGUITY_M = 0.18
REG_RECOVERY_AMBIGUITY_RAD = 0.08
REG_RECOVERY_SCORE_MARGIN_M = 0.008
REG_RECOVERY_CONFIRMATIONS = 3
REG_RECOVERY_CONSISTENCY_M = 0.06
REG_RECOVERY_CONSISTENCY_RAD = 0.04
REG_RECOVERY_POSITION_STD_M = 0.04
REG_RECOVERY_HEADING_STD_RAD = 0.02
RECOVERY_SETTLE_S = 0.5
RECOVERY_SWEEP_RAD = 0.6
RECOVERY_TURN_RAD_S = 0.45
RECOVERY_BACKTRACK_M = 0.25
RECOVERY_BACKTRACK_MPS = 0.06
RECOVERY_REAR_CLEARANCE_M = 0.28
RECOVERY_MAX_SECONDS = 18.0
RECOVERY_STABLE_MATCHES = 3
RECOVERY_RETURN_AFTER_S = 5.0
RECOVERY_MIN_BATTERY = 2.0
RECOVERY_TOTAL_SECONDS = 40.0
RECOVERY_RESET_TRAVEL_M = 1.0
RECOVERY_RESET_NORMAL_S = 10.0
REG_WEAK_NORMAL_RATIO = 0.15
REG_UNOBSERVED_POSITION_STD_M = 0.08
REG_RECOVERY_PENDING_MAX_SCANS = 10
RECOVERY_VERIFY_SECONDS = 3.0
RECOVERY_MIN_REAR_VALID_FRACTION = 0.8

# Existing TurtleBot3 onboard angular-rate sensor, not a Supervisor pose read.
USE_GYRO = True
GYRO_NAME = "gyro"
GYRO_HEADING_STD_RAD = 0.005
RECOVERY_RETRACE_MAX_M = 0.6
RECOVERY_RETRACE_MPS = 0.08
RECOVERY_RETRACE_REACHED_M = 0.08
RECOVERY_RETRACE_ALIGN_RAD = 0.15
RECOVERY_RETRACE_TURN_GAIN = 2.0
REG_OBSERVABLE_MIN_POINTS = 36
REG_OBSERVABLE_MIN_OVERLAP = 0.8
RECOVERY_SECTOR_HALF_ANGLE_RAD = 0.5235987755982988
