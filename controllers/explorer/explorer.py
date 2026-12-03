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

import argparse
import csv
import math
import os
import sys
from pathlib import Path as FilePath
from datetime import datetime

ROOT = FilePath(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
from controller import Supervisor  # noqa: E402  (provided by Webots)

from robot import config as cfg  # noqa: E402
from robot.interfaces import (  # noqa: E402
    BatteryState, LidarScan, Pose, RunResult, WheelSpeeds, OdometryDelta, wrap_angle,
)
from robot.battery.battery import Battery  # noqa: E402
from robot.control.controller import Controller  # noqa: E402
from robot.control.route_guard import ReturnRouteGuard
from robot.control.tracking_recovery import TrackingRecovery
from robot.control.inertial import InertialHeading
from robot.control.energy import equivalent_wheel_travel
from robot.control.odometry import Odometry  # noqa: E402
from robot.planning.planner import Planner  # noqa: E402
from robot.slam.slam import Slam  # noqa: E402
from robot.slam.visualization import MatplotlibMapViewer
import json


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
    # Positive infinity is a valid no-return measurement. NaN/-inf are
    # unreadable data and must not authorise free-space clearing or reversing.
    ranges[np.isneginf(ranges)] = math.nan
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

def make_run_id(preset, seed, pose_source):
    """Concurrent simulator instances must never share diagnostic files."""
    return f"{preset}_seed{seed}_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + f"_{os.getpid()}_{pose_source}"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--preset", choices=cfg.PRESETS, default=cfg.PRESET)
    parser.add_argument("--seed", type=int, default=cfg.SEED)
    parser.add_argument("--pose-source", choices=("slam", "true"),
                        default="true" if cfg.USE_TRUE_POSE else "slam")
    parser.add_argument("--compare-maps", action="store_true")
    parser.add_argument("--record-scans", action="store_true")
    parser.add_argument("--no-map-view", action="store_true")
    parser.add_argument("--seconds", type=float, default=cfg.MAX_SIM_TIME_S)
    parser.add_argument("--quit-when-done", action="store_true")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    cfg.PRESET, cfg.SEED = args.preset, args.seed
    cfg.USE_TRUE_POSE = args.pose_source == "true"
    np.random.seed(cfg.SEED)
    robot = Supervisor()
    timestep_ms = int(robot.getBasicTimeStep())
    dt = timestep_ms / 1000.0

    left_motor = get_device(robot, cfg.LEFT_MOTOR)
    right_motor = get_device(robot, cfg.RIGHT_MOTOR)
    for motor in (left_motor, right_motor):
        if cfg.MAX_WHEEL_SPEED > motor.getMaxVelocity():
            node = robot.getFromDevice(motor._tag)
            field = node.getField("maxVelocity") if node is not None else None
            if field is None:
                raise RuntimeError("The requested speed needs an editable simulated motor limit")
            field.setSFFloat(cfg.MAX_WHEEL_SPEED)
        motor.setAcceleration(cfg.WHEEL_ACCELERATION_RAD_S2)
        motor.setPosition(float("inf"))  # velocity control
        motor.setVelocity(0.0)

    left_encoder = get_device(robot, cfg.LEFT_ENCODER)
    right_encoder = get_device(robot, cfg.RIGHT_ENCODER)
    left_encoder.enable(timestep_ms)
    right_encoder.enable(timestep_ms)

    lidar = get_device(robot, cfg.LIDAR)
    lidar.enable(timestep_ms)
    angles = beam_angles(lidar.getHorizontalResolution(), lidar.getFov())

    gyro = robot.getDevice(cfg.GYRO_NAME) if cfg.USE_GYRO else None
    inertial = InertialHeading() if gyro is not None else None
    if gyro is not None:
        gyro.enable(timestep_ms)
    print(f"[explorer] onboard_gyro={gyro is not None}")

    self_node = robot.getSelf()
    if cfg.USE_TRUE_POSE and self_node is None:
        raise RuntimeError("USE_TRUE_POSE needs `supervisor TRUE` on the robot in the world file.")

    run_id = make_run_id(cfg.PRESET, cfg.SEED, args.pose_source)
    cfg.SLAM_RUN_ID = run_id
    odometry = Odometry()
    slam = Slam()

    # --------------------------------------------------
    # Ground-truth and uncertainty experiment logger
    # --------------------------------------------------

    if args.compare_maps and self_node is None:
        raise RuntimeError(
            "Ground-truth experiment requires Supervisor TRUE "
            "in the Webots robot model."
        )


    quality_log_path = (
        ROOT / "results" /
        f"slam_quality_{cfg.PRESET}_seed{cfg.SEED}_{run_id}.csv"
    )

    quality_log_path.parent.mkdir(parents=True, exist_ok=True)

    quality_log_file = quality_log_path.open(
        "w", newline="", encoding="utf-8"
    )

    quality_fields = [
        "sim_time_s",
        "distance_m",
        "est_x",
        "est_y",
        "true_x",
        "true_y",
        "error_m",
        "est_theta",
        "true_theta",
        "heading_error_rad",
        "pos_std_m",
        "heading_std_rad",
        "n_eff",
        "wheel_forward_m", "wheel_rotation_rad",
        "registered_x", "registered_y", "registered_theta", "battery_wheel_travel_m",
        "tracking_ok", "match_rmse_m", "match_inlier_ratio",
        "match_reason", "recovery_phase", "recovery_elapsed_s",
        "gyro_heading_rad", "gyro_valid", "gyro_heading_used", "slam_rotation_rad",
    ]

    quality_writer = csv.DictWriter(
        quality_log_file,
        fieldnames=quality_fields
    )

    quality_writer.writeheader()
    quality_log_file.flush()

    print(f"[experiment] Quality log: {quality_log_path}")

    # Initialise the SLAM map viewer
    if args.compare_maps:
        from team.jidnyesh.map_comparison import MapComparison, PairedMapViewer
    comparison = MapComparison(ROOT / "results" / f"comparison_{run_id}",
                               cfg.PRESET, cfg.SEED) if args.compare_maps else None
    map_viewer = None
    map_trail = None
    if not args.no_map_view:
        map_viewer = (PairedMapViewer(comparison) if comparison is not None
                      else MatplotlibMapViewer(title="SLAM Occupancy Grid", pause_s=0.001))
        if comparison is None and hasattr(map_viewer, "ax"):
            map_trail, = map_viewer.ax.plot([], [], color="#d69c00", lw=1,
                                             label="Visited trail")
            map_viewer.ax.legend(loc="upper right")
    reference_mapper = comparison.reference if comparison else None


    planner = Planner()
    battery = Battery()
    control = Controller()
    route_guard = ReturnRouteGuard()
    tracking_recovery = TrackingRecovery()

    # One step so the encoders and lidar have their first readings.
    robot.step(timestep_ms)
    odometry.reset(left_encoder.getValue(), right_encoder.getValue())

    print(f"[explorer] pose_source={args.pose_source} reference_evaluator={args.compare_maps} "
          f"cruise={cfg.CRUISE_SPEED_MPS:.4f}m/s motor_limit={left_motor.getMaxVelocity():.4f}rad/s")
    print(f"[explorer] preset={cfg.PRESET} seed={cfg.SEED} version={version_name()} "
          f"timestep={timestep_ms} ms, lidar beams={len(angles)}")

    step = 0
    plan = None
    status = None
    distance_m = 0.0
    error_sum, error_count = 0.0, 0
    next_log = 0.0
    next_view = 0.0
    recorded_ranges, recorded_odometry, recorded_gyro, recorded_wheels = [], [], [], []
    outcome = "timeout"

    while robot.step(timestep_ms) != -1:
        step += 1
        t = robot.getTime()

        # 1-2. Sensors and odometry
        odom = odometry.update(left_encoder.getValue(), right_encoder.getValue())
        scan = read_scan(lidar, angles)
        slam_odom = odom
        if inertial is not None:
            inertial.update(gyro.getValues(), dt, odom.rotation)
            if inertial.valid and inertial.requires_reanchor and slam.tracking_ok:
                inertial.reanchor(wrap_angle(slam.registration.pose.theta + inertial.rotation))
            slam.observe_inertial_heading(inertial.heading if inertial.valid and not inertial.requires_reanchor else math.nan)
            slam_odom = OdometryDelta(odom.forward, inertial.rotation)
        if args.record_scans:
            recorded_ranges.append(scan.ranges.astype(np.float32))
            recorded_odometry.append((slam_odom.forward, slam_odom.rotation))
            recorded_wheels.append((odom.forward, odom.rotation))
            recorded_gyro.append(inertial.heading if inertial is not None and inertial.valid and not inertial.requires_reanchor else math.nan)
        

        # 3. SLAM
        # The true pose is only logged, unless this is a true-pose run.
        true_pose = read_true_pose(self_node) if self_node is not None else None
        estimate = slam.update(slam_odom, scan,
                               mapping_pose=true_pose if cfg.USE_TRUE_POSE else None)

        if map_viewer is not None and t >= next_view:
            if map_trail is not None:
                if planner.trail:
                    map_trail.set_data(*zip(*planner.trail))
                rows, cols = np.nonzero(estimate.map.grid != .5)
                if rows.size:
                    margin = cfg.MAP_VIEW_MARGIN_M
                    grid = estimate.map
                    map_viewer.ax.set_xlim(grid.origin_x + cols.min() * grid.resolution - margin,
                                           grid.origin_x + (cols.max() + 1) * grid.resolution + margin)
                    map_viewer.ax.set_ylim(grid.origin_y + rows.min() * grid.resolution - margin,
                                           grid.origin_y + (rows.max() + 1) * grid.resolution + margin)
            map_viewer.update(estimate.map, estimate.pose)
            next_view = t + cfg.MAP_VIEW_INTERVAL_S

        
    

        if step == 1 and true_pose is not None:
            np.savez(ROOT / "results" / f"first_scan_{run_id}.npz",
                     ranges=scan.ranges, angles=scan.angles,
                     pose=[true_pose.x, true_pose.y, true_pose.theta],
                     min_range=scan.min_range, max_range=scan.max_range)
        map_interval = max(1, int(getattr(cfg, "MAP_UPDATE_INTERVAL", 3)))
        if reference_mapper is not None and (step == 1 or step % map_interval == 0):
            reference_mapper.update(scan, true_pose)

        # Use a map and navigation pose expressed in the same frame.
        pose = true_pose if cfg.USE_TRUE_POSE else estimate.pose

        # Calculate the actual position and heading errors.
        position_error = (estimate.pose.distance_to(true_pose.x, true_pose.y)
                          if true_pose is not None else math.nan)

        heading_error = abs(
            (estimate.pose.theta - true_pose.theta + math.pi)
            % (2.0 * math.pi) - math.pi
        ) if true_pose is not None else math.nan

        if true_pose is not None:
            error_sum += position_error
            error_count += 1


        # 4. Planner
        if plan is None or (step % cfg.PLAN_EVERY_STEPS == 0 and (slam.tracking_ok or cfg.USE_TRUE_POSE)):
            plan = planner.update(estimate.map, pose)

        # 5. Battery
        moved = abs(odom.forward)
        distance_m += moved

        # Record ground-truth error and uncertainty at the same timestep.
        quality_writer.writerow({
            "sim_time_s": round(t, 3),
            "distance_m": round(distance_m, 4),
            "wheel_forward_m": odom.forward,
            "wheel_rotation_rad": odom.rotation,
            "registered_x": slam.registration.pose.x,
            "registered_y": slam.registration.pose.y,
            "registered_theta": slam.registration.pose.theta,
            "battery_wheel_travel_m": equivalent_wheel_travel(odom),
            "tracking_ok": slam.tracking_ok,
            "match_rmse_m": slam.match_rmse,
            "match_inlier_ratio": slam.match_inliers,
            "match_reason": slam.last_alignment.reason if slam.last_alignment else "initialising",
            "recovery_phase": tracking_recovery.phase,
            "recovery_elapsed_s": tracking_recovery.elapsed,
            "gyro_heading_rad": inertial.heading if inertial is not None else "",
            "gyro_valid": inertial.valid if inertial is not None else False,
            "gyro_heading_used": inertial is not None and inertial.valid and not inertial.requires_reanchor,
            "slam_rotation_rad": slam_odom.rotation,

            "est_x": round(estimate.pose.x, 5),
            "est_y": round(estimate.pose.y, 5),

            "true_x": (round(true_pose.x, 5) if true_pose is not None else ""),
            "true_y": (round(true_pose.y, 5) if true_pose is not None else ""),

            "error_m": round(position_error, 5),

            "est_theta": round(estimate.pose.theta, 5),
            "true_theta": (round(true_pose.theta, 5) if true_pose is not None else ""),

            "heading_error_rad": round(heading_error, 5),

            "pos_std_m": round(
                estimate.uncertainty.position_std, 6
            ),

            "heading_std_rad": round(
                estimate.uncertainty.heading_std, 6
            ),

            "n_eff": round(
                estimate.uncertainty.effective_particles, 2
            ),
        })

        # Flush each row so data is preserved if Webots stops unexpectedly.
        if step % 100 == 0:
            quality_log_file.flush()

        # Early exploration completion follows the normal RETURN/DOCKED
        # transition, instead of sitting on the charger in EXPLORE.
        if plan.exploration_done and battery.state == BatteryState.EXPLORE:
            battery.state = BatteryState.RETURN
        energy_route_m = route_guard.update(plan.route_home_m, moved, dt)
        navigation_ready = (slam.tracking_ok or cfg.USE_TRUE_POSE) and not route_guard.waiting
        recovery_command = tracking_recovery.update(
            navigation_ready, slam_odom, scan, dt, slam.registration.calls,
            battery.level, battery.reserve(estimate.uncertainty), slam.registration.trusted_pose,
            slam.registration.pose, slam.registration.last_observable_pose,
            inertial is not None and inertial.valid and not inertial.requires_reanchor)
        if tracking_recovery.just_recovered:
            control.reset_after_tracking_recovery()
            planner.defer_target()
            plan = planner.update(estimate.map, pose)
        if tracking_recovery.request_return and battery.state == BatteryState.EXPLORE:
            battery.state = BatteryState.RETURN
        battery.set_return_path(pose, plan.path_home)
        status = battery.update(
            equivalent_wheel_travel(odom),
            dt,
            energy_route_m,
            estimate.uncertainty,
            pose
        )

        # An untrusted location cannot confirm physical docking.
        if (not navigation_ready or tracking_recovery.phase != "tracking") and status.state == BatteryState.DOCKED:
            battery.state = BatteryState.RETURN
            status.state = BatteryState.RETURN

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
        elif recovery_command is not None:
            speeds = clip_speeds(recovery_command)
        else:
            speeds = clip_speeds(control.update(pose, path, scan))

        if control.recovery_started:
            planner.defer_target()

        # 7. Motors
        left_motor.setVelocity(speeds.left)
        right_motor.setVelocity(speeds.right)

        if tracking_recovery.exhausted:
            outcome = "tracking_lost" if not slam.tracking_ok else "route_lost"
            print(f"[recovery] stopped: {tracking_recovery.reason}; battery={status.level:.2f}")
            break

        if t >= next_log:
            print(f"[explorer] t={t:7.1f}s  state={status.state.value:7s}  "
                  f"battery={status.level:6.1f}  reserve={status.reserve:5.1f}  "
                  f"pose=({pose.x:+.2f}, {pose.y:+.2f}, {math.degrees(pose.theta):+.0f} deg)  "
                  f"home={plan.route_home_m:.1f} m "
                  f"target={planner.target} recovery={control.recovery_started} rescan={route_guard.waiting} "
                  f"tracking={slam.tracking_ok} match_rmse={slam.match_rmse:.3f}m "
                  f"match_reason={slam.last_alignment.reason if slam.last_alignment else 'initialising'} "
                  f"recovery_phase={tracking_recovery.phase}")
            if comparison is not None:
                np.savez(comparison.directory / "latest_scan.npz",
                         ranges=scan.ranges, angles=scan.angles,
                         pose=[true_pose.x, true_pose.y, true_pose.theta],
                         rotation=self_node.getOrientation(), position=self_node.getPosition(),
                         min_range=scan.min_range, max_range=scan.max_range)
                metrics = comparison.record(t, slam, true_pose, speeds, status.state,
                                            path[-1] if path else None)
                print(f"[maps] SLAM coverage={metrics['slam_coverage']:.3f} "
                      f"reference coverage={metrics['reference_coverage']:.3f}")
            slam.mapper.save(str(ROOT / "results" / f"learned_map_{run_id}.npz"))
            (ROOT / "results" / f"exploration_memory_{run_id}.json").write_text(
                json.dumps({"trail": planner.trail, "completed_targets": planner.visited}),
                encoding="utf-8")
            next_log = t + cfg.LOG_EVERY_S

        if status.state == BatteryState.DOCKED:
            outcome = "docked"
            break
        if status.state == BatteryState.DEAD:
            outcome = "dead"
            break
        if t >= args.seconds:
            break

    
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    if args.record_scans and recorded_ranges:
        np.savez_compressed(ROOT / "results" / f"sensor_recording_{run_id}.npz",
                            ranges=np.asarray(recorded_ranges), angles=angles,
                            odometry=np.asarray(recorded_odometry),
                            wheel_odometry=np.asarray(recorded_wheels), gyro_heading=np.asarray(recorded_gyro),
                            min_range=scan.min_range, max_range=scan.max_range, dt=dt)

    # Close the ground-truth experiment CSV.
    quality_log_file.flush()
    quality_log_file.close()

    # Close the original SLAM trajectory logger.
    slam.close()

    # Save the final occupancy grid as an NPZ file.
    map_npz_path = (
        ROOT / "results" /
        f"occupancy_map_{cfg.PRESET}_seed{cfg.SEED}_{run_id}.npz"
    )

    slam.mapper.save(str(map_npz_path))

    if comparison is not None:
        comparison.record(robot.getTime(), slam, true_pose, speeds, status.state,
                          path[-1] if path else None)
        comparison.close()
    if map_viewer is not None:
        map_viewer.update(slam.map, slam.pose)
        map_viewer.fig.savefig(
            ROOT / "results" / f"occupancy_map_{cfg.PRESET}_seed{cfg.SEED}_{run_id}.png",
            dpi=160, bbox_inches="tight")
        map_viewer.close()
    print(f"[experiment] Map data saved: {map_npz_path}")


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

    if cfg.QUIT_WHEN_DONE or args.quit_when_done:
        robot.simulationQuit(0)


if __name__ == "__main__":
    main()
