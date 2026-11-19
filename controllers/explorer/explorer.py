"""
Main controller: the loop that runs every module in turn, once per timestep.

Owner: the whole team. Changes go through a pull request.

Each step:
    1. read the wheel encoders and lidar
    2. odometry   -> how far the robot moved            (Jidnyesh)
    3. SLAM       -> map, pose, uncertainty             (Bhavan, Kangbo)
    4. planner    -> path to frontier, route home       (Rakan)      every PLAN_EVERY_STEPS
    5. battery    -> EXPLORE / RETURN / DOCKED / DEAD   (Yuhao)
    6. control    -> wheel speeds                       (Jidnyesh)
    7. send the wheel speeds to the motors
The run ends when the robot docks, the battery dies, or MAX_SIM_TIME_S passes.

Webots runs this file from controllers/explorer/, so the repo root is added
to the import path to reach the `robot` package.
"""

import csv
import math
import sys
from pathlib import Path as FilePath

ROOT = FilePath(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
from controller import Supervisor  # noqa: E402  (provided by Webots)

from robot import config as cfg  # noqa: E402
from robot.interfaces import (  # noqa: E402
    BatteryState, LidarScan, Pose, RunResult, WheelSpeeds,
)
from robot.battery.battery import Battery  # noqa: E402
from robot.control.controller import Controller  # noqa: E402
from robot.control.odometry import Odometry  # noqa: E402
from robot.planning.planner import Planner  # noqa: E402
from robot.slam.slam import Slam  # noqa: E402
from robot.slam.visualization import MatplotlibMapViewer


# --------------------------------------------------------------------------
# Webots helpers
# --------------------------------------------------------------------------

def get_device(robot, name):
    """Get a device by name, and list what the robot has if the name is wrong."""
    device = robot.getDevice(name)
    if device is None:
        names = [robot.getDeviceByIndex(i).getName()
                 for i in range(robot.getNumberOfDevices())]
        raise RuntimeError(
            f"No device called '{name}'. This robot has: {names}. "
            f"Fix the name in robot/config.py.")
    return device


def beam_angles(n: int, fov: float) -> np.ndarray:
    """Angle of each lidar beam relative to the robot's heading.

    Assumes Webots orders beams from left to right: beam 0 at +fov/2,
    angles decreasing. CHECK in Webots with a box straight ahead of the robot:
    the beams near angle 0 should read short. If not, flip the sign here only.
    """
    full_circle = fov >= 2 * math.pi - 1e-6
    step = fov / n if full_circle else fov / max(n - 1, 1)
    return fov / 2.0 - step * np.arange(n)


def read_scan(lidar, angles: np.ndarray) -> LidarScan:
    ranges = np.asarray(lidar.getRangeImage(), dtype=float)
    ranges[~np.isfinite(ranges)] = math.inf
    return LidarScan(ranges=ranges, angles=angles,
                     min_range=lidar.getMinRange(), max_range=lidar.getMaxRange())


def read_true_pose(node) -> Pose:
    """True pose from Webots (needs `supervisor TRUE` in the world file)."""
    x, y, _ = node.getPosition()
    r = node.getOrientation()  # 3x3 rotation matrix, row by row
    return Pose(x, y, math.atan2(r[3], r[0]))


def clip_speeds(speeds: WheelSpeeds) -> WheelSpeeds:
    m = cfg.MAX_WHEEL_SPEED
    return WheelSpeeds(max(-m, min(m, speeds.left)), max(-m, min(m, speeds.right)))


def version_name() -> str:
    if cfg.USE_TRUE_POSE:
        return "true_pose"
    return "baseline" if cfg.RESERVE_MODE == "fixed" else "ours"


def save_result(result: RunResult) -> None:
    path = ROOT / cfg.RESULTS_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    new_file = not path.exists()
    with open(path, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(result.__dict__))
        if new_file:
            writer.writeheader()
        writer.writerow(result.__dict__)


# --------------------------------------------------------------------------
# Main loop
# --------------------------------------------------------------------------

def main() -> None:
    robot = Supervisor()
    timestep_ms = int(robot.getBasicTimeStep())
    dt = timestep_ms / 1000.0

    left_motor = get_device(robot, cfg.LEFT_MOTOR)
    right_motor = get_device(robot, cfg.RIGHT_MOTOR)
    for motor in (left_motor, right_motor):
        motor.setPosition(float("inf"))  # velocity control
        motor.setVelocity(0.0)

    left_encoder = get_device(robot, cfg.LEFT_ENCODER)
    right_encoder = get_device(robot, cfg.RIGHT_ENCODER)
    left_encoder.enable(timestep_ms)
    right_encoder.enable(timestep_ms)

    lidar = get_device(robot, cfg.LIDAR)
    lidar.enable(timestep_ms)
    angles = beam_angles(lidar.getHorizontalResolution(), lidar.getFov())

    self_node = robot.getSelf()
    if cfg.USE_TRUE_POSE and self_node is None:
        raise RuntimeError("USE_TRUE_POSE needs `supervisor TRUE` on the robot in the world file.")

    odometry = Odometry()
    slam = Slam()

    # Initialise the SLAM map viewer
    map_viewer = MatplotlibMapViewer(
        title="Kangbo - SLAM Occupancy Grid",
        pause_s=0.001
    )

    planner = Planner()
    battery = Battery()
    control = Controller()

    # One step so the encoders and lidar have their first readings.
    robot.step(timestep_ms)
    odometry.reset(left_encoder.getValue(), right_encoder.getValue())

    print(f"[explorer] preset={cfg.PRESET} seed={cfg.SEED} version={version_name()} "
          f"timestep={timestep_ms} ms, lidar beams={len(angles)}")

    step = 0
    plan = None
    status = None
    distance_m = 0.0
    error_sum, error_count = 0.0, 0
    next_log = 0.0
    outcome = "timeout"

    while robot.step(timestep_ms) != -1:
        step += 1
        t = robot.getTime()

        # 1-2. Sensors and odometry
        odom = odometry.update(left_encoder.getValue(), right_encoder.getValue())
        scan = read_scan(lidar, angles)
        

        # 3. SLAM
        estimate = slam.update(odom, scan)

        # Update map visualization every 5 simulation steps
        if step % 5 == 0:
            map_viewer.update(estimate.map, estimate.pose)

        true_pose = read_true_pose(self_node) if self_node is not None else None
        pose = true_pose if cfg.USE_TRUE_POSE else estimate.pose
        if true_pose is not None:
            error_sum += estimate.pose.distance_to(true_pose.x, true_pose.y)
            error_count += 1

        # 4. Planner
        if plan is None or step % cfg.PLAN_EVERY_STEPS == 0:
            plan = planner.update(estimate.map, pose)

        # 5. Battery
        moved = abs(odom.forward)
        distance_m += moved
        status = battery.update(moved, dt, plan.route_home_m, estimate.uncertainty, pose)

        # 6. Choose a path and drive it
        if status.state == BatteryState.EXPLORE:
            # DECIDE: when nothing is left to explore, go home early.
            path = plan.path_home if plan.exploration_done else plan.path_to_frontier
        elif status.state == BatteryState.RETURN:
            path = plan.path_home
        else:
            path = []

        if status.state in (BatteryState.DOCKED, BatteryState.DEAD):
            speeds = WheelSpeeds(0.0, 0.0)
        else:
            speeds = clip_speeds(control.update(pose, path, scan))

        # 7. Motors
        left_motor.setVelocity(speeds.left)
        right_motor.setVelocity(speeds.right)

        if t >= next_log:
            print(f"[explorer] t={t:7.1f}s  state={status.state.value:7s}  "
                  f"battery={status.level:6.1f}  reserve={status.reserve:5.1f}  "
                  f"pose=({pose.x:+.2f}, {pose.y:+.2f}, {math.degrees(pose.theta):+.0f} deg)  "
                  f"home={plan.route_home_m:.1f} m")
            next_log = t + cfg.LOG_EVERY_S

        if status.state == BatteryState.DOCKED:
            outcome = "docked"
            break
        if status.state == BatteryState.DEAD:
            outcome = "dead"
            break
        if t >= cfg.MAX_SIM_TIME_S:
            break

    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    slam.close()
    map_viewer.close()

    result = RunResult(
        preset=cfg.PRESET,
        seed=cfg.SEED,
        version=version_name(),
        outcome=outcome,
        sim_time_s=round(robot.getTime(), 2),
        distance_m=round(distance_m, 2),
        final_level=round(status.level, 2) if status else cfg.BATTERY_CAPACITY,
        coverage=None,  # needs the generator's true free space (Abdullah)
        mean_pose_error_m=round(error_sum / error_count, 3) if error_count else None,
    )
    save_result(result)
    print(f"[explorer] finished: {result}")

    if cfg.QUIT_WHEN_DONE:
        robot.simulationQuit(0)


if __name__ == "__main__":
    main()
