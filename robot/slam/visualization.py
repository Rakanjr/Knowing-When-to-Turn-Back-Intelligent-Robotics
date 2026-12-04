"""Map visualisation helpers for Kangbo's occupancy grid.

MatplotlibMapViewer: separate Python desktop window.
WebotsDisplayMapViewer: overlay in Webots' 3-D view; requires a Display device
named 'map_display' to be added to the robot in the world file.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from robot import config as cfg
from robot.interfaces import OccupancyMap, Pose


def occupancy_display(grid):
    """Display the planner's free/unknown/occupied classes without editing data."""
    grid = np.asarray(grid)
    uncertain = (grid >= cfg.OCC_FREE_MAX) & (grid <= cfg.OCC_OCCUPIED_MIN)
    return np.ma.masked_where(uncertain, np.where(grid < cfg.OCC_FREE_MAX, 0., 1.))


class MatplotlibMapViewer:
    def __init__(self, title="SLAM Occupancy Grid", pause_s=0.001):
        import matplotlib.pyplot as plt

        self.plt = plt
        self.pause_s = float(pause_s)
        self.plt.ion()
        self.fig, self.ax = self.plt.subplots(figsize=(9, 6))
        self.ax.set_title(title + "\nWhite: observed free | Black: occupied | Grey: uncertain")
        self.ax.set_xlabel("World X (m)")
        self.ax.set_ylabel("World Y (m)")
        self.ax.set_aspect("equal", adjustable="box")
        self.image = None
        self.robot_dot, = self.ax.plot([], [], "ro", markersize=4, label="robot")
        self.ax.legend(loc="upper right")
        self.fig.show()

    def update(self, occ_map: OccupancyMap, pose: Optional[Pose] = None) -> None:
        grid = np.asarray(occ_map.grid, dtype=np.float32)
        masked = occupancy_display(grid)
        cmap = self.plt.get_cmap("gray_r").copy()
        cmap.set_bad("#808080")  # unknown = grey; free = white; occupied = black
        extent = [
            occ_map.origin_x,
            occ_map.origin_x + grid.shape[1] * occ_map.resolution,
            occ_map.origin_y,
            occ_map.origin_y + grid.shape[0] * occ_map.resolution,
        ]
        if self.image is None:
            self.image = self.ax.imshow(
                masked, cmap=cmap, vmin=0.0, vmax=1.0,
                origin="lower", extent=extent, interpolation="nearest",
            )
        else:
            self.image.set_data(masked)
        if pose is not None:
            self.robot_dot.set_data([pose.x], [pose.y])
        self.fig.canvas.draw_idle()
        self.plt.pause(self.pause_s)

    def close(self):
        self.plt.close(self.fig)


class WebotsDisplayMapViewer:
    """Render an OccupancyMap into a Webots Display overlay efficiently.

    Create a Display device in the robot's extensionSlot, e.g.:
        Display { name "map_display" width 640 height 440 }

    It will be visible as a cyan-bordered Display overlay in Webots. The
    Python controller must obtain it with robot.getDevice("map_display").
    """

    def __init__(self, display_device):
        if display_device is None:
            raise ValueError("A valid Webots Display device is required")
        self.display = display_device
        self.width = int(display_device.getWidth())
        self.height = int(display_device.getHeight())
        if self.width <= 0 or self.height <= 0:
            raise ValueError("Webots Display width and height must be positive")

    def update(self, occ_map: OccupancyMap, pose: Optional[Pose] = None) -> None:
        # Resize using nearest-neighbour sampling. The full-resolution map is
        # still passed to Rakan; only the visual display is downsampled.
        row_idx = np.linspace(0, occ_map.grid.shape[0] - 1, self.height).astype(int)
        col_idx = np.linspace(0, occ_map.grid.shape[1] - 1, self.width).astype(int)
        # Display pixel (0,0) is top-left, but OccupancyMap row 0 is the
        # lowest world-y row. Reverse rows so the Webots overlay is not flipped.
        sample = occ_map.grid[np.ix_(row_idx[::-1], col_idx)]

        # Webots Display imageNew supports RGB/RGBA byte buffers.
        # 0.5 unknown -> grey; lower occupancy -> white; higher -> black.
        grey = np.clip((1.0 - sample) * 255.0, 0, 255).astype(np.uint8)
        unknown = np.isclose(sample, OccupancyMap.UNKNOWN, atol=1e-6)
        grey[unknown] = 128
        rgb = np.repeat(grey[:, :, None], 3, axis=2)

        if pose is not None:
            cell = occ_map.world_to_cell(pose.x, pose.y)
            if occ_map.in_bounds(*cell):
                display_x = int(cell[1] / max(1, occ_map.grid.shape[1] - 1) * (self.width - 1))
                display_y = self.height - 1 - int(
                    cell[0] / max(1, occ_map.grid.shape[0] - 1) * (self.height - 1)
                )
                # Red robot marker, 5x5 pixels.
                y0, y1 = max(0, display_y - 2), min(self.height, display_y + 3)
                x0, x1 = max(0, display_x - 2), min(self.width, display_x + 3)
                rgb[y0:y1, x0:x1] = (255, 0, 0)

        image = self.display.imageNew(rgb.tobytes(), self.display.RGB, self.width, self.height)
        self.display.imagePaste(image, 0, 0, False)
        self.display.imageDelete(image)
    