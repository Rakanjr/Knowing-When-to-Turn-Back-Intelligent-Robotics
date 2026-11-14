"""PyBullet differential-drive robot with 360-beam ray-cast LiDAR.

Run from the repository root (or any directory):
    python team/jidnyesh/pybullet_dev/run_pybullet.py
    python team/jidnyesh/pybullet_dev/run_pybullet.py --headless

This imports the EXACT modules used by the team's Webots explorer.py, without
adding any PyBullet dependencies to robot/control/. PyBullet is a local test
harness, not a replacement for the group's final Webots experiments.
"""

import argparse
import csv
import math
from pathlib import Path
import sys
import tempfile
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from robot import config as cfg
from robot.control.controller import Controller
from robot.control.odometry import Odometry
from robot.interfaces import LidarScan, Pose, wrap_angle
from team.jidnyesh.pybullet_dev.run_2d import BOXES, WAYPOINTS


# Physics-only geometry. All shared mobile-robot kinematic values come from
# robot/config.py; this file is a standalone test fixture.
BASE_HEIGHT = 0.105
BODY_RADIUS = 0.095
BODY_LENGTH = 0.07
PHYSICS_HZ = 240
CONTROL_STEPS = 8  # 240/8 = 30 control Hz, close to Webots' default 31.25 Hz
LIDAR_HEIGHT = 0.17
LIDAR_BEAMS = 360
LIDAR_MAX_RANGE = 3.5


def create_robot_urdf(destination: Path):
    """Generate a small differential-drive URDF using TEAM wheel dimensions."""
    wheel_radius = cfg.WHEEL_RADIUS_M
    half_axle = cfg.AXLE_LENGTH_M / 2.0
    wheel_offset_z = wheel_radius - BASE_HEIGHT
    caster_offset_z = 0.020 - BASE_HEIGHT
    xml = f'''<?xml version="1.0"?>
<robot name="turtlebot_style_test">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0"/>
      <mass value="1.2"/>
      <inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.006"/>
    </inertial>
    <visual>
      <geometry><cylinder radius="{BODY_RADIUS}" length="{BODY_LENGTH}"/></geometry>
      <material name="blue"><color rgba="0.15 0.35 0.85 1"/></material>
    </visual>
    <collision><geometry><cylinder radius="{BODY_RADIUS}" length="{BODY_LENGTH}"/></geometry></collision>
  </link>
  <link name="left_wheel">
    <inertial>
      <origin xyz="0 0 0"/><mass value="0.08"/>
      <inertia ixx="0.00006" ixy="0" ixz="0" iyy="0.00006" iyz="0" izz="0.00006"/>
    </inertial>
    <visual>
      <origin rpy="1.57079632679 0 0"/>
      <geometry><cylinder radius="{wheel_radius}" length="0.018"/></geometry>
      <material name="black"><color rgba="0.05 0.05 0.05 1"/></material>
    </visual>
    <collision>
      <origin rpy="1.57079632679 0 0"/>
      <geometry><cylinder radius="{wheel_radius}" length="0.018"/></geometry>
    </collision>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel"/>
    <origin xyz="0 {half_axle} {wheel_offset_z}"/><axis xyz="0 1 0"/>
  </joint>
  <link name="right_wheel">
    <inertial>
      <origin xyz="0 0 0"/><mass value="0.08"/>
      <inertia ixx="0.00006" ixy="0" ixz="0" iyy="0.00006" iyz="0" izz="0.00006"/>
    </inertial>
    <visual>
      <origin rpy="1.57079632679 0 0"/>
      <geometry><cylinder radius="{wheel_radius}" length="0.018"/></geometry>
      <material name="black"><color rgba="0.05 0.05 0.05 1"/></material>
    </visual>
    <collision>
      <origin rpy="1.57079632679 0 0"/>
      <geometry><cylinder radius="{wheel_radius}" length="0.018"/></geometry>
    </collision>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel"/>
    <origin xyz="0 {-half_axle} {wheel_offset_z}"/><axis xyz="0 1 0"/>
  </joint>
  <link name="caster">
    <inertial>
      <origin xyz="0 0 0"/><mass value="0.02"/>
      <inertia ixx="0.000008" ixy="0" ixz="0" iyy="0.000008" iyz="0" izz="0.000008"/>
    </inertial>
    <visual><geometry><sphere radius="0.020"/></geometry>
      <material name="silver"><color rgba="0.5 0.5 0.5 1"/></material>
    </visual>
    <collision><geometry><sphere radius="0.020"/></geometry></collision>
  </link>
  <joint name="caster_fixed" type="fixed">
    <parent link="base_link"/><child link="caster"/>
    <origin xyz="-0.065 0 {caster_offset_z}"/>
  </joint>
</robot>'''
    destination.write_text(xml, encoding="utf-8")


def add_box(p, xmin, ymin, xmax, ymax):
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    hx, hy = (xmax - xmin) / 2, (ymax - ymin) / 2
    height = 0.6
    collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=[hx, hy, height / 2])
    visual = p.createVisualShape(
        p.GEOM_BOX, halfExtents=[hx, hy, height / 2],
        rgbaColor=[0.65, 0.68, 0.72, 1],
    )
    return p.createMultiBody(
        baseMass=0, baseCollisionShapeIndex=collision,
        baseVisualShapeIndex=visual, basePosition=[cx, cy, height / 2],
    )


def lidar_scan(p, base_position, heading) -> LidarScan:
    """Generate ranges, with 'no hit' represented by +inf exactly as Webots."""
    relative_angles = np.linspace(-math.pi, math.pi, LIDAR_BEAMS, endpoint=False)
    world_angles = heading + relative_angles
    origin = np.array([base_position[0], base_position[1], LIDAR_HEIGHT])
    starts = np.tile(origin, (LIDAR_BEAMS, 1))
    ends = starts.copy()
    ends[:, 0] += LIDAR_MAX_RANGE * np.cos(world_angles)
    ends[:, 1] += LIDAR_MAX_RANGE * np.sin(world_angles)
    rays = p.rayTestBatch(starts.tolist(), ends.tolist())
    ranges = np.array([
        LIDAR_MAX_RANGE * ray[2] if ray[0] >= 0 else math.inf
        for ray in rays
    ], dtype=float)
    return LidarScan(
        ranges=ranges, angles=relative_angles,
        min_range=0.05, max_range=LIDAR_MAX_RANGE,
    )


def save_results(rows, arrived, directory):
    directory.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    data = np.asarray(rows, dtype=float)
    csv_path = directory / "pybullet_run.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow((
            "time_s", "true_x_m", "true_y_m", "true_heading_rad",
            "odom_x_m", "odom_y_m", "odom_heading_rad",
            "left_wheel_rad_s", "right_wheel_rad_s",
        ))
        writer.writerows(data)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    fig, ax = plt.subplots(figsize=(9, 6))
    for index, (xmin, ymin, xmax, ymax) in enumerate(BOXES):
        ax.add_patch(Rectangle(
            (xmin, ymin), xmax - xmin, ymax - ymin,
            color="gray", alpha=0.35,
            label="Obstacles" if index == 0 else None,
        ))
    path_x, path_y = zip(*WAYPOINTS)
    ax.plot(path_x, path_y, ":", label="Planned route")
    ax.plot(data[:, 1], data[:, 2], label="PyBullet true pose")
    ax.plot(data[:, 4], data[:, 5], "--", label="Wheel odometry")
    ax.scatter(path_x[0], path_y[0], marker="o", label="Start / charger")
    ax.scatter(path_x[-1], path_y[-1], marker="*", s=160, label="Goal")
    ax.set_title(f"PyBullet development test — {'goal reached' if arrived else 'not reached'}")
    ax.set_xlabel("X position (m)")
    ax.set_ylabel("Y position (m)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    png_path = directory / "pybullet_trajectory.png"
    fig.savefig(png_path, dpi=160)
    plt.close(fig)
    print(f"Saved {csv_path}\nSaved {png_path}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true", help="Use PyBullet DIRECT, without 3D window")
    parser.add_argument("--seconds", type=float, default=120)
    parser.add_argument("--no-realtime", action="store_true", help="Don't slow the GUI to real time")
    parser.add_argument("--use-true-pose", action="store_true", help="Use exact pose for control, as the team's current Webots setting does")
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "outputs")
    args = parser.parse_args()

    try:
        import pybullet as p
        import pybullet_data
    except ImportError as exc:
        print("PyBullet is not installed. Run: python -m pip install pybullet")
        print("Or run the working 2D fallback: python team/jidnyesh/pybullet_dev/run_2d.py")
        return 2

    client = p.connect(p.DIRECT if args.headless else p.GUI)
    if client < 0:
        print("PyBullet could not open a window. Try --headless or run_2d.py")
        return 2

    rows = []
    reached_goal = False

    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(1.0 / PHYSICS_HZ)
        p.setRealTimeSimulation(0)
        p.setPhysicsEngineParameter(numSolverIterations=80)
        p.loadURDF("plane.urdf")

        for box in BOXES:
            add_box(p, *box)
        for i in range(len(WAYPOINTS) - 1):
            sx, sy = WAYPOINTS[i]
            ex, ey = WAYPOINTS[i + 1]
            p.addUserDebugLine([sx, sy, 0.05], [ex, ey, 0.05], [0.0, 0.6, 0.2], 2)

        # Make the URDF at runtime so the wheels match the shared config.
        with tempfile.TemporaryDirectory() as tmp:
            robot_urdf = Path(tmp) / "jidnyesh_robot.urdf"
            create_robot_urdf(robot_urdf)
            robot_id = p.loadURDF(
                str(robot_urdf), basePosition=[0.0, 0.0, BASE_HEIGHT],
                baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
                useFixedBase=False,
            )

        joints = {
            p.getJointInfo(robot_id, idx)[1].decode(): idx
            for idx in range(p.getNumJoints(robot_id))
        }
        left_joint = joints["left_wheel_joint"]
        right_joint = joints["right_wheel_joint"]
        for j in (left_joint, right_joint):
            p.changeDynamics(robot_id, j, lateralFriction=1.6)
            p.setJointMotorControl2(robot_id, j, p.VELOCITY_CONTROL,
                                    targetVelocity=0, force=2.0)
        p.changeDynamics(robot_id, joints["caster_fixed"], lateralFriction=0.03)

        if not args.headless:
            p.resetDebugVisualizerCamera(
                cameraDistance=7, cameraYaw=0, cameraPitch=-65,
                cameraTargetPosition=[2.1, 1.0, 0],
            )

        odom = Odometry()
        odom.reset(
            p.getJointState(robot_id, left_joint)[0],
            p.getJointState(robot_id, right_joint)[0],
        )
        control = Controller()
        estimated = Pose(0, 0, 0)
        left_command = right_command = 0.0
        physics_steps = int(args.seconds * PHYSICS_HZ)

        for tick in range(physics_steps):
            if not p.isConnected(client):
                break
            if tick % CONTROL_STEPS == 0:
                position, quaternion = p.getBasePositionAndOrientation(robot_id)
                theta = p.getEulerFromQuaternion(quaternion)[2]
                true_pose = Pose(position[0], position[1], theta)
                scan = lidar_scan(p, position, theta)

                left_angle = p.getJointState(robot_id, left_joint)[0]
                right_angle = p.getJointState(robot_id, right_joint)[0]
                change = odom.update(left_angle, right_angle)
                heading_mid = estimated.theta + 0.5 * change.rotation
                estimated.x += change.forward * math.cos(heading_mid)
                estimated.y += change.forward * math.sin(heading_mid)
                estimated.theta = wrap_angle(estimated.theta + change.rotation)

                use_true = args.use_true_pose or cfg.USE_TRUE_POSE
                command_pose = true_pose if use_true else estimated
                speeds = control.update(command_pose, WAYPOINTS, scan)
                left_command = speeds.left
                right_command = speeds.right
                p.setJointMotorControl2(
                    robot_id, left_joint, p.VELOCITY_CONTROL,
                    targetVelocity=left_command, force=2.0,
                )
                p.setJointMotorControl2(
                    robot_id, right_joint, p.VELOCITY_CONTROL,
                    targetVelocity=right_command, force=2.0,
                )

                rows.append((
                    tick / PHYSICS_HZ,
                    true_pose.x, true_pose.y, true_pose.theta,
                    estimated.x, estimated.y, estimated.theta,
                    left_command, right_command,
                ))
                remaining = math.hypot(
                    true_pose.x - WAYPOINTS[-1][0],
                    true_pose.y - WAYPOINTS[-1][1],
                )
                if remaining <= cfg.WAYPOINT_REACHED_M:
                    reached_goal = True
                    print(f"Goal reached at t={tick / PHYSICS_HZ:.2f}s")
                    break
                if tick % (PHYSICS_HZ * 5) == 0:
                    print(
                        f"t={tick / PHYSICS_HZ:5.1f}s "
                        f"truth=({true_pose.x:5.2f},{true_pose.y:5.2f}) "
                        f"odom=({estimated.x:5.2f},{estimated.y:5.2f}) "
                        f"wheels=({left_command:+.2f},{right_command:+.2f})"
                    )

            p.stepSimulation()
            if not args.headless and not args.no_realtime:
                time.sleep(1.0 / PHYSICS_HZ)

    except KeyboardInterrupt:
        print("Stopped with Ctrl+C.")
    finally:
        if p.isConnected(client):
            p.disconnect(client)

    save_results(rows, reached_goal, args.out)
    if not reached_goal:
        print("Simulation ended before reaching goal. Inspect the trajectory and tune the test fixture/physics.")
    return 0 if reached_goal else 1


if __name__ == "__main__":
    raise SystemExit(main())
