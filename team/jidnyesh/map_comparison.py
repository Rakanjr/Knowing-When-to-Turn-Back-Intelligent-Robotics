"""Paired map validation from the same LiDAR scans and robot trajectory."""
import csv
import json
from pathlib import Path

import numpy as np

from robot import config as cfg
from robot.slam.mapping import OccupancyGridMapper
from robot.worldgen.generator import load_free_space


def map_metrics(grid, truth):
    free = grid < cfg.OCC_FREE_MAX
    occupied = grid > cfg.OCC_OCCUPIED_MIN
    true_free = truth.grid == 0
    known = free | occupied
    return {
        "coverage": float(np.count_nonzero(free & true_free) / max(1, np.count_nonzero(true_free))),
        "free_precision": float(np.count_nonzero(free & true_free) / max(1, np.count_nonzero(free))),
        "occupied_precision": float(np.count_nonzero(occupied & ~true_free) / max(1, np.count_nonzero(occupied))),
        "known_accuracy": float(np.count_nonzero((free & true_free) | (occupied & ~true_free))
                                / max(1, np.count_nonzero(known))),
        "known_cells": int(np.count_nonzero(known)),
    }


class MapComparison:
    def __init__(self, directory, preset, seed):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.reference = OccupancyGridMapper()
        self.truth = load_free_space(preset, seed)
        self.stream = (self.directory / "progress.csv").open("w", newline="", encoding="utf-8")
        self.writer = None

    def record(self, sim_time, slam, true_pose, speeds, state, target):
        row = {
            "time_s": sim_time, "true_x": true_pose.x, "true_y": true_pose.y,
            "est_x": slam.pose.x, "est_y": slam.pose.y,
            "pose_error_m": slam.pose.distance_to(true_pose.x, true_pose.y),
            "left": speeds.left, "right": speeds.right,
            "state": state.value, "target": target,
        }
        for prefix, grid in (("slam", slam.map.grid), ("reference", self.reference.map.grid)):
            row.update({prefix + "_" + k: v for k, v in map_metrics(grid, self.truth).items()})
        if self.writer is None:
            self.writer = csv.DictWriter(self.stream, fieldnames=list(row))
            self.writer.writeheader()
        self.writer.writerow(row)
        self.stream.flush()
        for name, mapper in (("slam_map", slam.mapper), ("reference_map", self.reference)):
            temporary = self.directory / f".{name}.tmp.npz"
            mapper.save(str(temporary))
            temporary.replace(self.directory / f"{name}.npz")
        temporary = self.directory / ".latest.tmp.json"
        temporary.write_text(json.dumps(row, indent=2), encoding="utf-8")
        temporary.replace(self.directory / "latest.json")
        return row

    def close(self):
        self.stream.close()

class PairedMapViewer:
    """Show the two observed maps in the same world coordinates."""
    def __init__(self, comparison):
        import matplotlib.pyplot as plt
        import time
        self.plt = plt
        self.clock = time.perf_counter
        self.comparison = comparison
        self.next_draw = 0.
        self.plt.ion()
        self.fig, axes = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
        truth = comparison.truth
        rows, cols = np.where(truth.grid == 0)
        margin = int(np.ceil(cfg.SAFE_DISTANCE_M / truth.resolution))
        r0, r1 = max(0, rows.min() - margin), min(truth.grid.shape[0], rows.max() + margin + 1)
        c0, c1 = max(0, cols.min() - margin), min(truth.grid.shape[1], cols.max() + margin + 1)
        self.crop = np.s_[r0:r1, c0:c1]
        extent = [truth.origin_x + c0 * truth.resolution, truth.origin_x + c1 * truth.resolution,
                  truth.origin_y + r0 * truth.resolution, truth.origin_y + r1 * truth.resolution]
        blank = np.full(truth.grid[self.crop].shape, .5)
        self.images = []
        for ax, title in zip(axes, ("SLAM", "LiDAR with ground truth pose")):
            self.images.append(ax.imshow(blank, origin="lower", extent=extent,
                                          cmap="gray_r", vmin=0, vmax=1,
                                          interpolation="nearest"))
            ax.set_title(title)
            ax.set_xlabel("X (m)")
            ax.set_ylabel("Y (m)")
        self.fig.suptitle("White is free   Grey is unknown   Black is occupied")
        self.fig.show()

    def update(self, occ_map, pose=None):
        now = self.clock()
        if now < self.next_draw:
            return
        self.images[0].set_data(occ_map.grid[self.crop])
        self.images[1].set_data(self.comparison.reference.map.grid[self.crop])
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        self.plt.pause(.001)
        self.next_draw = now + cfg.MAP_VIEW_INTERVAL_S

    def close(self):
        self.plt.close(self.fig)
