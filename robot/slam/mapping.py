"""Occupancy-grid mapping for the Group 1 Webots project.

This file is owned by Kangbo Han.

Project conventions are taken from robot/interfaces.py:
- The map is a 2-D world x-y plane; Webots z is vertical in this world.
- Pose is (x, y, theta), theta=0 faces +x, positive theta is anticlockwise.
- LidarScan.angles are already relative to the robot heading, in radians,
  positive to the left. Do not re-create beam angles here.
- OccupancyMap.grid[row, col] stores occupancy probability:
  0.0 = free, 1.0 = occupied, 0.5 = unknown.

The mapper keeps log-odds internally and converts to probabilities at the
interface. It does not depend on Bhavan's unfinished particle-filter code.
"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from robot import config as cfg
from robot.interfaces import LidarScan, OccupancyMap, Pose


# Inverse sensor model parameters. These are intentionally isolated here so
# the team can move them into shared config.py through a small PR if desired.
# A single hit gives p(occupied) ~= 0.70; a single miss gives p(occupied) ~= 0.40.
_DEFAULT_L_FREE = -0.40
_DEFAULT_L_OCCUPIED = 0.85
_DEFAULT_LOG_ODDS_MIN = -5.0
_DEFAULT_LOG_ODDS_MAX = 5.0


def _logit(probability: float) -> float:
    p = min(max(float(probability), 1e-6), 1.0 - 1e-6)
    return math.log(p / (1.0 - p))


class OccupancyGridMapper:
    """Build and update the project's ``OccupancyMap`` using a 2-D LiDAR.

    The map dimensions, resolution and origin are taken from ``robot/config.py``.
    The default project map is 64 x 44 m at 0.05 m/cell (1280 x 880 cells),
    centred on the charger.

    Args:
        l_free: log-odds increment for cells traversed by a laser ray.
        l_occupied: log-odds increment for a measured obstacle endpoint.
        log_min/log_max: clipping limits preventing probabilities reaching 0/1.
    """

    def __init__(
        self,
        l_free: Optional[float] = None,
        l_occupied: Optional[float] = None,
        log_min: Optional[float] = None,
        log_max: Optional[float] = None,
        sensor_offset_x: Optional[float] = None,
        sensor_offset_y: Optional[float] = None,
        sensor_yaw: Optional[float] = None,
    ) -> None:
        if cfg.MAP_RESOLUTION_M <= 0:
            raise ValueError("cfg.MAP_RESOLUTION_M must be positive")
        if cfg.MAP_WIDTH_M <= 0 or cfg.MAP_HEIGHT_M <= 0:
            raise ValueError("Map dimensions in robot/config.py must be positive")

        self.map = OccupancyMap.blank(
            width_m=cfg.MAP_WIDTH_M,
            height_m=cfg.MAP_HEIGHT_M,
            resolution=cfg.MAP_RESOLUTION_M,
            centre_x=cfg.CHARGER_X,
            centre_y=cfg.CHARGER_Y,
        )
        self.log_odds = np.zeros(self.map.shape, dtype=np.float32)
        # The config.py constants are added through the shared-file PR patch.
        # getattr fallbacks keep this module runnable against the uploaded
        # repository snapshot before that PR is merged.
        self.l_free = float(
            getattr(cfg, "MAP_LOG_ODDS_FREE", _DEFAULT_L_FREE)
            if l_free is None else l_free
        )
        self.l_occupied = float(
            getattr(cfg, "MAP_LOG_ODDS_OCCUPIED", _DEFAULT_L_OCCUPIED)
            if l_occupied is None else l_occupied
        )
        self.log_min = float(
            getattr(cfg, "MAP_LOG_ODDS_MIN", _DEFAULT_LOG_ODDS_MIN)
            if log_min is None else log_min
        )
        self.log_max = float(
            getattr(cfg, "MAP_LOG_ODDS_MAX", _DEFAULT_LOG_ODDS_MAX)
            if log_max is None else log_max
        )
        # TurtleBot3Burger's extensionSlot is at local x=-0.03 m. The LDS-01
        # PROTO adds only a vertical z=0.02 m offset, so its planar origin is
        # 3 cm behind the robot origin by default.
        self.sensor_offset_x = float(
            getattr(cfg, "LIDAR_OFFSET_X_M", -0.03)
            if sensor_offset_x is None else sensor_offset_x
        )
        self.sensor_offset_y = float(
            getattr(cfg, "LIDAR_OFFSET_Y_M", 0.0)
            if sensor_offset_y is None else sensor_offset_y
        )
        self.sensor_yaw = float(
            getattr(cfg, "LIDAR_YAW_RAD", 0.0)
            if sensor_yaw is None else sensor_yaw
        )
        if self.log_min >= self.log_max:
            raise ValueError("log_min must be smaller than log_max")

        self._rows, self._cols = self.map.shape
        self._resolution = float(self.map.resolution)
        self._x_min = float(self.map.origin_x)
        self._y_min = float(self.map.origin_y)
        self._x_max = self._x_min + self._cols * self._resolution
        self._y_max = self._y_min + self._rows * self._resolution

    def world_to_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """Convert world (x,y) to (row,col), returning None outside map."""
        col = int(math.floor((float(x) - self._x_min) / self._resolution))
        row = int(math.floor((float(y) - self._y_min) / self._resolution))
        if 0 <= row < self._rows and 0 <= col < self._cols:
            return row, col
        return None

    @staticmethod
    def _bresenham(col0: int, row0: int, col1: int, row1: int):
        """Yield every grid cell along a line, including both endpoints."""
        dx = abs(col1 - col0)
        dy = abs(row1 - row0)
        sx = 1 if col0 < col1 else -1
        sy = 1 if row0 < row1 else -1
        err = dx - dy
        col, row = col0, row0
        while True:
            yield row, col
            if col == col1 and row == row1:
                break
            twice_err = 2 * err
            if twice_err > -dy:
                err -= dy
                col += sx
            if twice_err < dx:
                err += dx
                row += sy

    def _clip_ray_endpoint(
        self, x0: float, y0: float, x1: float, y1: float
    ) -> Optional[Tuple[float, float]]:
        """Clip a ray to map bounds (the ray origin is expected inside)."""
        # Use nextafter so the upper boundary maps to the final valid cell.
        xmax = math.nextafter(self._x_max, self._x_min)
        ymax = math.nextafter(self._y_max, self._y_min)
        dx = x1 - x0
        dy = y1 - y0
        p = (-dx, dx, -dy, dy)
        q = (x0 - self._x_min, xmax - x0, y0 - self._y_min, ymax - y0)
        u0, u1 = 0.0, 1.0

        for pi, qi in zip(p, q):
            if abs(pi) < 1e-12:
                if qi < 0.0:
                    return None
                continue
            t = qi / pi
            if pi < 0.0:
                u0 = max(u0, t)
            else:
                u1 = min(u1, t)
            if u0 > u1:
                return None

        return x0 + u1 * dx, y0 + u1 * dy

    def _add_evidence(self, rows: Sequence[int], cols: Sequence[int], delta: float) -> None:
        if len(rows) == 0:
            return
        self.log_odds[rows, cols] = np.clip(
            self.log_odds[rows, cols] + delta,
            self.log_min,
            self.log_max,
        )

    def _integrate_scan(
        self, scan: LidarScan, pose: Pose, evidence_weight: float
    ) -> None:
        """Integrate one scan from one pose, scaling evidence by its weight.

        A finite return strictly shorter than max_range is an obstacle hit.
        ``inf`` means no return: all cells along the ray to max_range are free.
        NaN, non-positive and below-minimum returns are ignored.
        """
        if not math.isfinite(evidence_weight) or not 0.0 <= evidence_weight <= 1.0:
            raise ValueError("evidence_weight must be finite and in [0, 1]")
        if evidence_weight == 0.0:
            return
        ranges = np.asarray(scan.ranges, dtype=float).reshape(-1)
        angles = np.asarray(scan.angles, dtype=float).reshape(-1)
        if ranges.shape != angles.shape:
            raise ValueError(
                f"scan.ranges and scan.angles must have the same shape; "
                f"got {ranges.shape} and {angles.shape}"
            )
        if ranges.size == 0:
            return
        if not math.isfinite(float(scan.max_range)) or scan.max_range <= 0:
            raise ValueError("scan.max_range must be a positive finite value")

        # Transform the lidar's local XY mounting offset into the world frame.
        lidar_x = (
            pose.x
            + self.sensor_offset_x * math.cos(pose.theta)
            - self.sensor_offset_y * math.sin(pose.theta)
        )
        lidar_y = (
            pose.y
            + self.sensor_offset_x * math.sin(pose.theta)
            + self.sensor_offset_y * math.cos(pose.theta)
        )
        start = self.world_to_cell(lidar_x, lidar_y)
        if start is None:
            # A sensor origin outside the configured map cannot be integrated.
            return
        start_row, start_col = start

        for measured_range, relative_angle in zip(ranges, angles):
            if math.isnan(float(measured_range)) or not math.isfinite(float(relative_angle)):
                continue
            if measured_range <= 0.0:
                continue
            if measured_range < scan.min_range:
                continue

            hit = (
                math.isfinite(float(measured_range))
                and measured_range < scan.max_range - 1e-3
            )
            distance = min(float(measured_range), float(scan.max_range))
            world_angle = pose.theta + self.sensor_yaw + float(relative_angle)
            end_x = lidar_x + distance * math.cos(world_angle)
            end_y = lidar_y + distance * math.sin(world_angle)

            clipped = self._clip_ray_endpoint(lidar_x, lidar_y, end_x, end_y)
            if clipped is None:
                continue
            clipped_x, clipped_y = clipped
            end_cell = self.world_to_cell(clipped_x, clipped_y)
            if end_cell is None:
                continue
            end_row, end_col = end_cell

            cells = list(self._bresenham(
                start_col, start_row, end_col, end_row
            ))
            endpoint_inside = self.world_to_cell(end_x, end_y) is not None
            mark_obstacle = hit and endpoint_inside

            # A measured hit endpoint is occupied; cells before it are free.
            # A no-return/max-range ray clears every cell up to its endpoint.
            free_cells = cells[:-1] if mark_obstacle else cells
            if free_cells:
                free_rows = np.fromiter((cell[0] for cell in free_cells), dtype=np.intp)
                free_cols = np.fromiter((cell[1] for cell in free_cells), dtype=np.intp)
                self._add_evidence(
                    free_rows, free_cols, self.l_free * evidence_weight
                )

            if mark_obstacle:
                self._add_evidence(
                    [end_row], [end_col], self.l_occupied * evidence_weight
                )

    def update(self, scan: LidarScan, pose: Pose) -> OccupancyMap:
        """Update the map using one deterministic pose (weight 1.0)."""
        self._integrate_scan(scan, pose, evidence_weight=1.0)
        self._refresh_probability_grid()
        return self.map

    def update_with_particles(
        self,
        scan: LidarScan,
        particles: np.ndarray,
        weights: np.ndarray,
    ) -> OccupancyMap:
        """Update the map using every particle, weighted by its probability.

        ``particles`` has shape (N, 3) with [x, y, theta]. ``weights`` has
        shape (N,), is finite/non-negative and is normalised internally.
        Each particle casts the same LiDAR scan from its own pose. Free-space
        and occupied-cell log-odds increments are multiplied by that
        particle's normalised weight. The map is refreshed only once per scan.
        """
        p = np.asarray(particles, dtype=float)
        w = np.asarray(weights, dtype=float)
        if p.ndim != 2 or p.shape[1] != 3 or p.shape[0] == 0:
            raise ValueError("particles must have shape (N, 3), with N > 0")
        if w.shape != (p.shape[0],):
            raise ValueError(f"weights must have shape ({p.shape[0]},)")
        if not np.all(np.isfinite(p)):
            raise ValueError("particles must contain only finite values")
        if not np.all(np.isfinite(w)) or np.any(w < 0.0):
            raise ValueError("weights must be finite and non-negative")
        total = float(np.sum(w))
        if total <= 0.0:
            raise ValueError("weights must have a positive sum")
        w = w / total

        for particle, weight in zip(p, w):
            if weight > 0.0:
                pose = Pose(float(particle[0]), float(particle[1]), float(particle[2]))
                self._integrate_scan(scan, pose, float(weight))

        self._refresh_probability_grid()
        return self.map

    def _refresh_probability_grid(self) -> None:
        # Sigmoid(log-odds). Untouched cells remain exactly 0.5 (unknown).
        self.map.grid[:, :] = 1.0 / (1.0 + np.exp(-self.log_odds))

    def get_map(self) -> OccupancyMap:
        self._refresh_probability_grid()
        return self.map

    def reset(self) -> None:
        """Reset all cells to unknown without changing map geometry."""
        self.log_odds.fill(0.0)
        self.map.grid.fill(OccupancyMap.UNKNOWN)

    def save(self, filename: str = "occupancy_map.npz") -> None:
        """Save the grid and its metadata for offline analysis."""
        np.savez_compressed(
            filename,
            grid=self.get_map().grid,
            log_odds=self.log_odds,
            resolution=self.map.resolution,
            origin_x=self.map.origin_x,
            origin_y=self.map.origin_y,
        )
