"""
Plot SLAM Trajectory and Particle Filter Uncertainty.

Owner: Bhavan Thota (robot/slam/plot_trajectory.py).
Reads results/slam_trajectory.csv and generates results/slam_trajectory.png.
"""

from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CSV_PATH = ROOT / "results" / "slam_trajectory.csv"
OUTPUT_PNG = ROOT / "results" / "slam_trajectory.png"


def plot_trajectory():
    if not CSV_PATH.exists():
        print(f"[ERROR] Trajectory log not found: {CSV_PATH}")
        print("Run a simulation in Webots first to generate trajectory data.")
        return

    # Load CSV data
    data = np.genfromtxt(CSV_PATH, delimiter=",", names=True)
    if data.size == 0 or len(data.shape) == 0:
        print("[WARNING] Trajectory log is empty.")
        return

    t = data["sim_time_s"]
    x = data["est_x"]
    y = data["est_y"]
    pos_std = data["pos_std_m"]
    n_eff = data["n_eff"]

    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(16, 5))

    # Subplot 1: 2D Robot Trajectory
    ax1.plot(x, y, "b-", linewidth=1.5, label="Estimated Path")
    ax1.plot(x[0], y[0], "go", markersize=8, label="Start (Charger)")
    ax1.plot(x[-1], y[-1], "rs", markersize=8, label="Current / End")
    ax1.set_title("Robot 2D Trajectory (Particle Filter)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("X (m)")
    ax1.set_ylabel("Y (m)")
    ax1.grid(True, linestyle="--", alpha=0.6)
    ax1.legend(loc="best")
    ax1.axis("equal")

    # Subplot 2: Position Uncertainty Spread
    ax2.plot(t, pos_std, "r-", linewidth=1.5)
    ax2.set_title("Position Uncertainty Spread (σ_pos)", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Simulation Time (s)")
    ax2.set_ylabel("Standard Deviation (m)")
    ax2.grid(True, linestyle="--", alpha=0.6)

    # Subplot 3: Effective Particle Count (N_eff)
    ax3.plot(t, n_eff, "g-", linewidth=1.5)
    ax3.axhline(50.0, color="orange", linestyle="--", label="Resample Threshold (N/2)")
    ax3.set_title("Effective Particles (N_eff)", fontsize=11, fontweight="bold")
    ax3.set_xlabel("Simulation Time (s)")
    ax3.set_ylabel("N_eff")
    ax3.grid(True, linestyle="--", alpha=0.6)
    ax3.legend(loc="best")

    plt.tight_layout()
    OUTPUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(OUTPUT_PNG, dpi=200)
    print(f"[SUCCESS] Trajectory plot saved to: {OUTPUT_PNG}")


if __name__ == "__main__":
    plot_trajectory()

