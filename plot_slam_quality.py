
import argparse
from pathlib import Path

import pandas as pd
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", help="Path to slam_quality CSV")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    output_dir = csv_path.parent

    df = pd.read_csv(csv_path)

    required = [
        "sim_time_s",
        "distance_m",
        "error_m",
        "pos_std_m",
    ]

    missing = [c for c in required if c not in df.columns]
    if missing:
        raise ValueError(f"Missing columns: {missing}")

    df = df.dropna(subset=required)
    df = df.sort_values("sim_time_s")

    if len(df) < 3:
        raise ValueError("At least 3 samples are required.")

    error = df["error_m"]
    uncertainty = df["pos_std_m"]

    pearson = error.corr(uncertainty, method="pearson")
    spearman = error.corr(uncertainty, method="spearman")

    print(f"Number of samples: {len(df)}")
    print(f"Pearson correlation: {pearson:.4f}")
    print(f"Spearman correlation: {spearman:.4f}")
    print(f"Mean position error: {error.mean():.4f} m")
    print(f"Mean position uncertainty: {uncertainty.mean():.6f} m")

    # Figure 4a: Error and uncertainty over time.
    fig, ax1 = plt.subplots(figsize=(10, 5))

    ax1.plot(
        df["sim_time_s"],
        error,
        label="True position error"
    )
    ax1.set_xlabel("Simulation time (s)")
    ax1.set_ylabel("True position error (m)")

    ax2 = ax1.twinx()
    ax2.plot(
        df["sim_time_s"],
        uncertainty,
        linestyle="--",
        label="Position uncertainty"
    )
    ax2.set_ylabel("Position uncertainty (m)")

    ax1.set_title("True Pose Error and Position Uncertainty")

    fig.tight_layout()
    fig.savefig(
        output_dir / "fig4a_error_uncertainty_time.png",
        dpi=250
    )
    plt.close(fig)

    # Figure 4b: Pose error versus distance travelled.
    fig, ax = plt.subplots(figsize=(8, 5))

    ax.plot(df["distance_m"], error)
    ax.set_xlabel("Cumulative distance travelled (m)")
    ax.set_ylabel("True position error (m)")
    ax.set_title("Pose Error versus Distance Travelled")
    ax.grid(True)

    fig.tight_layout()
    fig.savefig(
        output_dir / "fig4b_error_distance.png",
        dpi=250
    )
    plt.close(fig)

    # Figure 4c: Does uncertainty track true error?
    fig, ax = plt.subplots(figsize=(7, 6))

    ax.scatter(error, uncertainty, alpha=0.65)
    ax.set_xlabel("True position error (m)")
    ax.set_ylabel("Position uncertainty (m)")
    ax.set_title(
        f"Uncertainty versus True Error\n"
        f"Pearson r={pearson:.3f}, "
        f"Spearman r={spearman:.3f}"
    )
    ax.grid(True)

    fig.tight_layout()
    fig.savefig(
        output_dir / "fig4c_uncertainty_vs_error.png",
        dpi=250
    )
    plt.close(fig)


if __name__ == "__main__":
    main()
