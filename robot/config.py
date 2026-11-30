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
# Stays True while SLAM is being built (the proposal's fallback), so the
# planner, battery and control can be tested without waiting for SLAM.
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
MAX_WHEEL_SPEED = 6.67    # rad/s (about 0.22 m/s)
CRUISE_SPEED_MPS = 0.15   # DECIDE: normal driving speed
MAX_TURN_RATE = 1.5       # rad/s

# Lidar beam count, field of view and range are read from the device at
# runtime, so they don't need copying here.

# --------------------------------------------------------------------------
# Charger and docking
# --------------------------------------------------------------------------

CHARGER_X = 0.0
CHARGER_Y = 0.0
DOCK_RADIUS_M = 0.25      # DECIDE: "docked" = this close to the charger

# --------------------------------------------------------------------------
# Map (Kangbo, Rakan)
# --------------------------------------------------------------------------

MAP_RESOLUTION_M = 0.05   # DECIDE: 5 cm cells
MAP_BEAM_STEP = 1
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
LOOKAHEAD_M = 0.30        # pure pursuit look-ahead distance
OBSTACLE_STOP_M = 0.20    # stop and turn if something is closer than this ahead
WANDER_TURN_M = 0.40      # draft controller turns away below this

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
DRAIN_PER_METRE = 0.5
DRAIN_PER_SECOND = 0.01

FIXED_RESERVE = 5.0             # baseline: always keep this much spare
UNCERTAINTY_BASE_RESERVE = 2.0  # ours: reserve = base + gain * position_std
UNCERTAINTY_GAIN = 10.0         # extra reserve per metre of position spread
# Reserve adjustment when scan matching becomes unreliable.
SCAN_MATCH_BAD_THRESHOLD = 0.35
SCAN_MATCH_RESERVE_GAIN = 5.0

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
