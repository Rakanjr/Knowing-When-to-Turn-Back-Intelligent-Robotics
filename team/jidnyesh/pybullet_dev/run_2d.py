"""No-Webots, no-PyBullet fallback for testing the real control modules.

Run from anywhere:
    python team/jidnyesh/pybullet_dev/run_2d.py

This is idealised differential-drive kinematics, NOT a physics engine. It is
useful for checking control flow and path following even on machines where
both Webots and PyBullet fail to start.
"""

import argparse
import csv
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from robot import config as cfg
from robot.control.odometry import Odometry
from robot.control.controller import Controller
from robot.interfaces import LidarScan, Pose, wrap_angle

# Obstacles are rectangles: xmin, ymin, xmax, ymax, in world metres.
BOXES = [
    (1.20, -0.55, 1.53, 0.75),
    (2.55, 0.70, 2.90, 1.70),
    (3.20, 0.05, 3.60, 0.80),
]

# The planner's job is to choose a collision-free route; these waypoints
# emulate its output. Our controller's job is to follow that route safely.
WAYPOINTS = [
    (0.0, 0.0),
    (0.70, 0.0),
    (0.70, 1.08),
    (2.05, 1.08),
    (2.05, 2.05),
    (4.25, 2.05),
]


def make_scan(x: float, y: float, theta: float, beams: int = 360) -> LidarScan:
    """Cast horizontal rays against the static rectangular test obstacles."""
    angles = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    world_angles = theta + angles
    dx = np.cos(world_angles)
    dy = np.sin(world_angles)
    best = np.full(beams, math.inf, dtype=float)

    for xmin, ymin, xmax, ymax in BOXES:
        # Slab method for ray/axis-aligned rectangle intersection.
        with np.errstate(divide="ignore", invalid="ignore"):
            tx1 = (xmin - x) / dx
            tx2 = (xmax - x) / dx
            ty1 = (ymin - y) / dy
            ty2 = (ymax - y) / dy
        near = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
        far = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
        hit = (far >= np.maximum(near, 0.0)) & (near >= 0.0)
        best = np.where(hit, np.minimum(best, near), best)

    max_range = 3.5
    best[best >= max_range] = math.inf
    return LidarScan(
        ranges=best,
        angles=angles,
        min_range=0.05,
        max_range=max_range,
    )


def simulate(max_time: float = 90.0, slip: float = 0.0):
    """Return (data, success), where columns are time, true pose, odom pose."""
    dt = 0.032  # The team's Webots default timestep in seconds.
    ground = Pose(0.0, 0.0, 0.0)
    estimate = Pose(0.0, 0.0, 0.0)
    left_rad = right_rad = 0.0
    odom = Odometry()
    odom.reset(left_rad, right_rad)
    control = Controller()
    rows = []
    arrived = False

    for step in range(int(max_time / dt)):
        scan = make_scan(ground.x, ground.y, ground.theta)
        command = control.update(estimate, WAYPOINTS, scan)

        # Wheel angles are cumulatively integrated, matching Webots sensors.
        left_rad += command.left * dt
        right_rad += command.right * dt
        delta = odom.update(left_rad, right_rad)

        # Estimate pose using the standard midpoint integration of the delta.
        midpoint = estimate.theta + delta.rotation / 2.0
        estimate.x += delta.forward * math.cos(midpoint)
        estimate.y += delta.forward * math.sin(midpoint)
        estimate.theta = wrap_angle(estimate.theta + delta.rotation)

        # Idealised robot; optional slip makes true motion differ from wheels.
        actual_forward = delta.forward * (1.0 - slip)
        actual_rotation = delta.rotation * (1.0 - 0.5 * slip)
        actual_midpoint = ground.theta + actual_rotation / 2.0
        ground.x += actual_forward * math.cos(actual_midpoint)
        ground.y += actual_forward * math.sin(actual_midpoint)
        ground.theta = wrap_angle(ground.theta + actual_rotation)

        rows.append((
            (step + 1) * dt,
            ground.x, ground.y, ground.theta,
            estimate.x, estimate.y, estimate.theta,
            command.left, command.right,
        ))
        if math.hypot(ground.x - WAYPOINTS[-1][0], ground.y - WAYPOINTS[-1][1]) <= cfg.WAYPOINT_REACHED_M:
            arrived = True
            break

    return np.asarray(rows), arrived


def save_outputs(data: np.ndarray, arrived: bool, outdir: Path) -> None:
    outdir.mkdir(parents=True, exist_ok=True)
    csv_path = outdir / "2d_run.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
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
    for j, (xmin, ymin, xmax, ymax) in enumerate(BOXES):
        ax.add_patch(Rectangle(
            (xmin, ymin), xmax - xmin, ymax - ymin,
            facecolor="gray", alpha=0.35,
            label="Obstacles" if j == 0 else None,
        ))
    wx, wy = zip(*WAYPOINTS)
    ax.plot(wx, wy, ":", label="Planned path")
    ax.plot(data[:, 1], data[:, 2], label="Robot position")
    ax.plot(data[:, 4], data[:, 5], "--", label="Wheel odometry")
    ax.scatter(wx[0], wy[0], marker="o", s=75, label="Start / charger")
    ax.scatter(wx[-1], wy[-1], marker="*", s=160, label="Goal")
    ax.set(xlabel="X position (m)", ylabel="Y position (m)",
           title=f"Control/odometry validation — {'goal reached' if arrived else 'timed out'}")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    image_path = outdir / "2d_trajectory.png"
    fig.savefig(image_path, dpi=160)
    plt.close(fig)
    print(f"Saved {csv_path}")
    print(f"Saved {image_path}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=90.0)
    parser.add_argument("--slip", type=float, default=0.0,
                        help="Simulated wheel slip fraction, 0.0 to 0.2")
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "outputs")
    args = parser.parse_args()
    if not 0.0 <= args.slip <= 0.2:
        parser.error("--slip must be between 0 and 0.2")
    data, arrived = simulate(max_time=args.seconds, slip=args.slip)
    final = data[-1]
    print(
        f"{'GOAL REACHED' if arrived else 'TIMEOUT'} after {final[0]:.2f}s | "
        f"truth=({final[1]:.2f}, {final[2]:.2f}) | "
        f"odometry=({final[4]:.2f}, {final[5]:.2f})"
    )
    save_outputs(data, arrived, args.out)
    return 0 if arrived else 1


if __name__ == "__main__":
    raise SystemExit(main())
