"""Compare registration on recorded onboard sensors; truth scores results only."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from robot.interfaces import LidarScan, OdometryDelta
from robot.slam.registration import ScanRegistration


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("recording", type=Path)
    parser.add_argument("quality", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    data = np.load(args.recording)
    with args.quality.open() as file: rows = list(csv.DictReader(file))
    if len(rows) != len(data["ranges"]):
        raise ValueError("Recording and evaluation rows must have identical lengths")
    matcher = ScanRegistration()
    error = []
    baseline = []
    reasons = {}
    for i, (ranges, odom) in enumerate(zip(data["ranges"], data["odometry"])):
        if "gyro_heading" in data and np.isfinite(data["gyro_heading"][i]):
            matcher.inertial_heading = float(data["gyro_heading"][i])
        matcher.predict(OdometryDelta(*odom))
        if i == 0 or (i + 1) % 3 == 0:
            result = matcher.align(LidarScan(ranges, data["angles"], float(data["min_range"]), float(data["max_range"])))
            reasons[result.reason] = reasons.get(result.reason, 0) + 1
        # Evaluation fields never enter ScanRegistration or its predictions.
        truth = np.array([float(rows[i]["true_x"]), float(rows[i]["true_y"])])
        baseline.append(float(np.linalg.norm(np.array([float(rows[i]["registered_x"]), float(rows[i]["registered_y"])]) - truth)))
        error.append(float(np.linalg.norm(np.array([matcher.pose.x, matcher.pose.y]) - truth)))
    summary = {"samples": len(error), "baseline": {"mean_m": float(np.mean(baseline)), "p95_m": float(np.quantile(baseline, .95)), "max_m": max(baseline)},
               "updated": {"mean_m": float(np.mean(error)), "p95_m": float(np.quantile(error, .95)), "max_m": max(error)}, "match_reasons": reasons}
    args.output.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
