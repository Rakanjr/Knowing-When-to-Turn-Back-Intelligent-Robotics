"""
Isolated Unit Tests for Particle Filter Localisation.

Owner: Bhavan Thota (robot/slam/test_localisation.py).
Tests the ParticleFilter class without requiring Webots to run.
"""

import math
import sys
import time
from pathlib import Path

# Add project root to sys.path
ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np

from robot import config as cfg
from robot.interfaces import (
    LidarScan, OccupancyMap, OdometryDelta, Pose, Uncertainty,
)
from robot.slam.localisation import ParticleFilter


def test_initialization():
    print("[TEST] Initialization...")
    init_pose = Pose(x=1.0, y=2.0, theta=0.5)
    pf = ParticleFilter(num_particles=100, init_pose=init_pose)

    assert pf.particles.shape == (100, 3), f"Wrong shape: {pf.particles.shape}"
    assert len(pf.weights) == 100
    assert np.isclose(np.sum(pf.weights), 1.0)

    est_pose, unc = pf.get_estimate()
    assert abs(est_pose.x - 1.0) < 0.05, f"Expected x ~ 1.0, got {est_pose.x}"
    assert abs(est_pose.y - 2.0) < 0.05, f"Expected y ~ 2.0, got {est_pose.y}"
    assert abs(est_pose.theta - 0.5) < 0.05, f"Expected theta ~ 0.5, got {est_pose.theta}"
    assert unc.position_std < 0.05
    assert unc.effective_particles >= 99.0
    print("  -> Passed!")


def test_motion_prediction():
    print("[TEST] Motion Prediction...")
    pf = ParticleFilter(num_particles=200, init_pose=Pose(0.0, 0.0, 0.0))

    # Drive forward 1.0 metre
    odom = OdometryDelta(forward=1.0, rotation=0.0)
    pf.predict(odom)

    est_pose, unc = pf.get_estimate()
    assert abs(est_pose.x - 1.0) < 0.1, f"Expected x ~ 1.0, got {est_pose.x}"
    assert abs(est_pose.y - 0.0) < 0.1, f"Expected y ~ 0.0, got {est_pose.y}"
    assert abs(est_pose.theta - 0.0) < 0.1, f"Expected theta ~ 0.0, got {est_pose.theta}"
    # Uncertainty should grow with distance
    assert unc.position_std > 0.01

    # Turn 90 degrees left (pi/2)
    odom_turn = OdometryDelta(forward=0.0, rotation=math.pi / 2.0)
    pf.predict(odom_turn)

    est_pose2, _ = pf.get_estimate()
    assert abs(est_pose2.theta - (math.pi / 2.0)) < 0.1, f"Expected theta ~ 1.57, got {est_pose2.theta}"
    print("  -> Passed!")


def test_measurement_weighting():
    print("[TEST] Measurement Weighting (Likelihood Field)...")
    pf = ParticleFilter(num_particles=50, init_pose=Pose(0.0, 0.0, 0.0))

    # Create a simple occupancy grid with a wall at x = 2.0 m
    # Map from -5 to +5 in x and y, resolution 0.05 m (200x200 cells)
    res = 0.05
    grid = np.full((200, 200), 0.5, dtype=np.float32)
    occ_map = OccupancyMap(grid=grid, resolution=res, origin_x=-5.0, origin_y=-5.0)

    # Place a vertical wall at x = 2.0 m (between y = -2.0 and y = +2.0)
    wall_col = int((2.0 - occ_map.origin_x) / res)
    row_start = int((-2.0 - occ_map.origin_y) / res)
    row_end = int((2.0 - occ_map.origin_y) / res)
    grid[row_start:row_end, wall_col] = 1.0

    # Lidar reading facing forward: wall at 2.0 metres
    n_beams = 360
    angles = np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
    ranges = np.full(n_beams, 5.0)  # default 5m
    # Forward beam (index near angle 0) reads 2.0 metres
    forward_idx = np.argmin(np.abs(angles))
    ranges[forward_idx] = 2.0

    scan = LidarScan(ranges=ranges, angles=angles, min_range=0.12, max_range=3.5)

    # Force particle 0 to be exactly at (0, 0, 0), and particle 1 to be far off at (-2, 0, 0)
    pf.particles[0] = [0.0, 0.0, 0.0]
    pf.particles[1] = [-2.0, 0.0, 0.0]
    pf.weights.fill(1.0 / len(pf.particles))

    pf.update_weights(scan, occ_map)

    # Particle 0 should receive significantly higher weight than particle 1
    assert pf.weights[0] > pf.weights[1], f"Weight 0 ({pf.weights[0]}) should be > Weight 1 ({pf.weights[1]})"
    print("  -> Passed!")


def test_resampling():
    print("[TEST] Low-Variance Resampling...")
    pf = ParticleFilter(num_particles=100)

    # Create degenerate weights (one particle has 99% weight)
    pf.weights.fill(0.0001)
    pf.weights[42] = 0.99
    pf.weights /= np.sum(pf.weights)

    initial_neff = pf.effective_particles()
    assert initial_neff < 5.0, f"Expected low N_eff, got {initial_neff}"

    pf.resample()

    final_neff = pf.effective_particles()
    # After resampling, weights are reset to uniform, so N_eff should equal num_particles
    assert abs(final_neff - 100.0) < 1.0, f"Expected N_eff ~ 100, got {final_neff}"
    print("  -> Passed!")


def test_performance():
    print("[TEST] Execution Performance / Latency...")
    pf = ParticleFilter(num_particles=100)

    # Dummy map and scan
    grid = np.full((100, 100), 0.5, dtype=np.float32)
    grid[50, 60:80] = 1.0
    occ_map = OccupancyMap(grid=grid, resolution=0.05, origin_x=-2.5, origin_y=-2.5)

    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    ranges = np.random.uniform(0.5, 3.5, 360)
    scan = LidarScan(ranges=ranges, angles=angles, min_range=0.12, max_range=3.5)
    odom = OdometryDelta(forward=0.02, rotation=0.01)

    # Benchmark 50 update steps
    t0 = time.perf_counter()
    n_iters = 50
    for _ in range(n_iters):
        pf.update(odom, scan, occ_map)
    elapsed = time.perf_counter() - t0
    avg_ms = (elapsed / n_iters) * 1000.0

    print(f"  -> Average step latency: {avg_ms:.2f} ms (Webots budget: 32.00 ms)")
    assert avg_ms < 15.0, f"Step time {avg_ms:.2f} ms exceeds 15 ms target!"
    print("  -> Passed!")


if __name__ == "__main__":
    print("=== Running Localisation Unit Tests ===")
    test_initialization()
    test_motion_prediction()
    test_measurement_weighting()
    test_resampling()
    test_performance()
    print("=== ALL TESTS PASSED SUCCESSFULLY! ===")

