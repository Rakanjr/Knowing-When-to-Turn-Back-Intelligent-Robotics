"""
World generator: builds an office from a preset and a random seed.

Owner: Abdullah.

What it makes, for one (preset, seed):
    worlds/gen_<preset>_seed<seed>.wbt       the Webots world to open
    worlds/truth/gen_<preset>_seed<seed>.npz the true free space, for coverage

Layout (the same idea for every preset, only the numbers change):
    - One straight corridor runs the full width of the office along +x.
    - Rooms sit on both sides of the corridor, each with one door onto it.
    - The charger is at (0, 0), in the corridor, CHARGER_FROM_WALL_M from the
      west wall, and the robot starts on it facing +x (down the corridor).
    - Furniture boxes are placed in each room. Each box is either flush
      against a wall or at least FURNITURE_GAP_M from everything, so there
      are no gaps too narrow for the robot, and no box blocks a doorway.

Every layout is checked before it is accepted: the robot (inflated by its
radius) must be able to reach every place it fits in, starting from the
charger. If a layout fails, the generator draws a new one from the same
random stream, so the result is still the same for the same seed.

Same seed -> same office. "large" and "large_low" have the same size
settings, so the same seed gives the same office in both; only the battery
differs.

Run from the repo root:
    python -m robot.worldgen.generator --preset small --seed 0 --preview
    python -m robot.worldgen.generator --all
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from robot import config as cfg
from robot.interfaces import GeneratedWorld, OccupancyMap, WorldGenerator

ROOT = Path(__file__).resolve().parents[2]
WORLDS_DIR = ROOT / "worlds"
TRUTH_DIR = WORLDS_DIR / "truth"
PREVIEW_DIR = ROOT / "results" / "previews"

# --------------------------------------------------------------------------
# Generator settings.
# TODO (Abdullah): move these into config.py in a pull request, so every
# tunable number lives in one place (AGENTS.md rule 4).
# --------------------------------------------------------------------------

WALL_THICKNESS_M = 0.10
WALL_HEIGHT_M = 0.50            # well above the lidar (about 0.17 m up)
DOOR_WIDTH_M = 0.90
CORRIDOR_WIDTH_RANGE_M = (1.6, 2.0)
ROOM_DEPTH_SHARE_RANGE = (0.4, 0.6)  # share of the non-corridor height on the +y side
CHARGER_FROM_WALL_M = 1.0       # charger distance from the office's west wall
MIN_ROOM_WIDTH_M = 2.5
DOOR_FROM_CORNER_M = 0.3        # door keeps this far from the room's side walls
DOOR_CLEAR_DEPTH_M = 1.2        # no furniture this far into the room in front of a door
DOOR_CLEAR_SIDE_M = 0.3         # ... or this far either side of the door
FURNITURE_LONG_RANGE_M = (0.6, 1.4)
FURNITURE_SHORT_RANGE_M = (0.4, 0.9)
FURNITURE_HEIGHT_RANGE_M = (0.4, 0.8)
FURNITURE_GAP_M = 0.8           # gap between boxes, or box and wall, if not touching
CSPACE_MARGIN_M = 0.05          # extra clearance on top of ROBOT_RADIUS_M for the check
MAX_UNREACHABLE_M2 = 0.25       # tolerated area the robot fits in but can't reach
MAX_LAYOUT_ATTEMPTS = 100
MAX_PLACEMENT_TRIES = 300


# --------------------------------------------------------------------------
# Layout description (pure geometry, no Webots)
# --------------------------------------------------------------------------

@dataclass
class Rect:
    """Axis-aligned rectangle in world metres."""
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def cx(self) -> float:
        return (self.x0 + self.x1) / 2

    @property
    def cy(self) -> float:
        return (self.y0 + self.y1) / 2

    @property
    def w(self) -> float:
        return self.x1 - self.x0

    @property
    def h(self) -> float:
        return self.y1 - self.y0

    def overlaps(self, other: "Rect", gap: float = 0.0) -> bool:
        """True if the rectangles overlap, or are closer than `gap`."""
        return not (self.x1 + gap <= other.x0 or other.x1 + gap <= self.x0 or
                    self.y1 + gap <= other.y0 or other.y1 + gap <= self.y0)


@dataclass
class Box:
    rect: Rect
    height: float


@dataclass
class Room:
    interior: Rect      # free floor inside the walls
    door: Rect          # the opening in the corridor wall
    door_zone: Rect     # kept clear of furniture
    furniture: List[Box] = field(default_factory=list)


@dataclass
class Layout:
    preset: str
    seed: int
    office: Rect        # the floor, inside the outer walls
    corridor: Rect
    walls: List[Box]    # inner walls only; the outer walls come from RectangleArena
    rooms: List[Room]

    def obstacles(self) -> List[Rect]:
        return [w.rect for w in self.walls] + [b.rect for r in self.rooms for b in r.furniture]


# --------------------------------------------------------------------------
# Building a layout
# --------------------------------------------------------------------------

def _u(rng: np.random.Generator, lo: float, hi: float) -> float:
    """Uniform number, rounded to 1 cm so the world file stays readable."""
    return round(float(rng.uniform(lo, hi)), 2)


def _split_widths(rng, total: float, n: int) -> List[float]:
    """Split `total` into n widths, each at least MIN_ROOM_WIDTH_M."""
    spare = total - n * MIN_ROOM_WIDTH_M
    if spare < 0:
        raise ValueError(f"{n} rooms of at least {MIN_ROOM_WIDTH_M} m don't fit in {total} m")
    shares = rng.dirichlet(np.full(n, 3.0))
    widths = [round(MIN_ROOM_WIDTH_M + spare * s, 2) for s in shares]
    widths[-1] = round(total - sum(widths[:-1]), 2)  # make them add up exactly
    return widths


def _corridor_wall(y: float, x0: float, x1: float, doors: List[Rect]) -> List[Rect]:
    """A wall along y from x0 to x1, with gaps cut out for the doors."""
    t = WALL_THICKNESS_M / 2
    segments, cursor = [], x0
    for d in sorted(doors, key=lambda r: r.x0):
        if d.x0 > cursor:
            segments.append(Rect(cursor, y - t, d.x0, y + t))
        cursor = d.x1
    if x1 > cursor:
        segments.append(Rect(cursor, y - t, x1, y + t))
    return segments


def _pick_axis(rng, lo: float, hi: float, size: float) -> Optional[float]:
    """Start coordinate for a box of `size` between lo and hi: flush with one
    side, or at least FURNITURE_GAP_M from both."""
    middle_ok = hi - lo - size - 2 * FURNITURE_GAP_M > 0
    choice = rng.choice(3, p=[0.3, 0.3, 0.4])
    if choice == 2 and middle_ok:
        return _u(rng, lo + FURNITURE_GAP_M, hi - FURNITURE_GAP_M - size)
    if size > hi - lo:
        return None
    return lo if choice == 0 else round(hi - size, 2)


def _place_furniture(rng, room: Room, count: int) -> bool:
    """Add `count` boxes to the room. False if they can't all fit."""
    r = room.interior
    for _ in range(count):
        for _try in range(MAX_PLACEMENT_TRIES):
            long_side = _u(rng, *FURNITURE_LONG_RANGE_M)
            short_side = _u(rng, *FURNITURE_SHORT_RANGE_M)
            w, h = (long_side, short_side) if rng.random() < 0.5 else (short_side, long_side)
            x = _pick_axis(rng, r.x0, r.x1, w)
            y = _pick_axis(rng, r.y0, r.y1, h)
            if x is None or y is None:
                continue
            cand = Rect(x, y, round(x + w, 2), round(y + h, 2))
            if cand.overlaps(room.door_zone):
                continue
            if any(cand.overlaps(b.rect, FURNITURE_GAP_M) for b in room.furniture):
                continue
            room.furniture.append(Box(cand, _u(rng, *FURNITURE_HEIGHT_RANGE_M)))
            break
        else:
            return False
    return True


def _draw_layout(rng, preset: str, seed: int) -> Optional[Layout]:
    """One attempt at an office. None if the furniture didn't fit."""
    p = cfg.PRESETS[preset]
    width, height = float(p["width_m"]), float(p["height_m"])
    t = WALL_THICKNESS_M / 2

    corridor_w = _u(rng, *CORRIDOR_WIDTH_RANGE_M)
    rest = height - corridor_w
    top_depth = round(rest * _u(rng, *ROOM_DEPTH_SHARE_RANGE), 2)

    # The charger is at (0, 0): in the corridor, near the west wall.
    office = Rect(-CHARGER_FROM_WALL_M, -corridor_w / 2 - (rest - top_depth),
                  -CHARGER_FROM_WALL_M + width, corridor_w / 2 + top_depth)
    corridor = Rect(office.x0, -corridor_w / 2, office.x1, corridor_w / 2)

    n_rooms = int(p["rooms"])
    n_top = n_rooms // 2 + (n_rooms % 2 if rng.random() < 0.5 else 0)
    sides = [("top", n_top), ("bottom", n_rooms - n_top)]

    walls: List[Box] = []
    rooms: List[Room] = []
    for side, n in sides:
        if n == 0:
            continue
        wall_y = corridor.y1 if side == "top" else corridor.y0
        far_y = office.y1 if side == "top" else office.y0
        widths = _split_widths(rng, width, n)
        doors, x = [], office.x0
        for i, w in enumerate(widths):
            left = x + (t if i > 0 else 0.0)
            right = x + w - (t if i < n - 1 else 0.0)
            # Door somewhere along this room's corridor wall
            dx0 = _u(rng, left + DOOR_FROM_CORNER_M, right - DOOR_FROM_CORNER_M - DOOR_WIDTH_M)
            door = Rect(dx0, wall_y - t, round(dx0 + DOOR_WIDTH_M, 2), wall_y + t)
            doors.append(door)
            if side == "top":
                interior = Rect(left, wall_y + t, right, far_y)
                zone = Rect(door.x0 - DOOR_CLEAR_SIDE_M, interior.y0,
                            door.x1 + DOOR_CLEAR_SIDE_M, interior.y0 + DOOR_CLEAR_DEPTH_M)
            else:
                interior = Rect(left, far_y, right, wall_y - t)
                zone = Rect(door.x0 - DOOR_CLEAR_SIDE_M, interior.y1 - DOOR_CLEAR_DEPTH_M,
                            door.x1 + DOOR_CLEAR_SIDE_M, interior.y1)
            rooms.append(Room(interior, door, zone))
            # Wall between this room and the next one on the same side
            if i < n - 1:
                xw = x + w
                y0, y1 = sorted((wall_y, far_y))
                walls.append(Box(Rect(xw - t, y0, xw + t, y1), WALL_HEIGHT_M))
            x += w
        for seg in _corridor_wall(wall_y, office.x0, office.x1, doors):
            walls.append(Box(seg, WALL_HEIGHT_M))

    for room in rooms:
        if not _place_furniture(rng, room, int(p["furniture_per_room"])):
            return None
    return Layout(preset, seed, office, corridor, walls, rooms)


# --------------------------------------------------------------------------
# Grids: ground truth and the reachability check
# --------------------------------------------------------------------------

def _blank_map() -> OccupancyMap:
    """The same grid SLAM uses, so the two can be compared cell by cell."""
    return OccupancyMap.blank(cfg.MAP_WIDTH_M, cfg.MAP_HEIGHT_M, cfg.MAP_RESOLUTION_M,
                              cfg.CHARGER_X, cfg.CHARGER_Y)


def _cell_range(m: OccupancyMap, r: Rect) -> Tuple[slice, slice]:
    """Rows and columns whose cell centres lie inside the rectangle."""
    res = m.resolution
    c0 = math.ceil((r.x0 - m.origin_x) / res - 0.5)
    c1 = math.floor((r.x1 - m.origin_x) / res - 0.5)
    r0 = math.ceil((r.y0 - m.origin_y) / res - 0.5)
    r1 = math.floor((r.y1 - m.origin_y) / res - 0.5)
    rows, cols = m.grid.shape
    return slice(max(r0, 0), min(r1 + 1, rows)), slice(max(c0, 0), min(c1 + 1, cols))


def _flood_fill(free: np.ndarray, start: Tuple[int, int]) -> np.ndarray:
    """Cells of `free` connected to `start` (4-neighbour)."""
    reached = np.zeros_like(free, dtype=bool)
    if not free[start]:
        return reached
    reached[start] = True
    count = 1
    while True:
        grown = reached.copy()
        grown[1:, :] |= reached[:-1, :]
        grown[:-1, :] |= reached[1:, :]
        grown[:, 1:] |= reached[:, :-1]
        grown[:, :-1] |= reached[:, 1:]
        grown &= free
        new_count = int(grown.sum())
        if new_count == count:
            return grown
        reached, count = grown, new_count


def _inflate(occupied: np.ndarray, radius_cells: int) -> np.ndarray:
    """Grow obstacles by a disc of the given radius."""
    out = occupied.copy()
    rows, cols = occupied.shape
    k = radius_cells
    padded = np.pad(occupied, k, constant_values=True)
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if dr * dr + dc * dc <= k * k:
                out |= padded[k + dr:k + dr + rows, k + dc:k + dc + cols]
    return out


def _rasterise(layout: Layout) -> Tuple[OccupancyMap, np.ndarray, Tuple[slice, slice]]:
    """Occupied cells (True) on the shared map grid, plus the office crop."""
    m = _blank_map()
    occupied = np.ones(m.grid.shape, dtype=bool)
    occupied[_cell_range(m, layout.office)] = False
    for r in layout.obstacles():
        occupied[_cell_range(m, r)] = True
    rs, cs = _cell_range(m, layout.office)
    crop = (slice(rs.start - 1, rs.stop + 1), slice(cs.start - 1, cs.stop + 1))
    return m, occupied, crop


def check_layout(layout: Layout) -> Tuple[bool, float]:
    """Can the robot reach every place it fits in, from the charger?
    Returns (ok, unreachable area in m^2)."""
    m, occupied, crop = _rasterise(layout)
    occ = occupied[crop]
    radius = math.ceil((cfg.ROBOT_RADIUS_M + CSPACE_MARGIN_M) / m.resolution)
    cfree = ~_inflate(occ, radius)
    row, col = m.world_to_cell(cfg.CHARGER_X, cfg.CHARGER_Y)
    start = (row - crop[0].start, col - crop[1].start)
    reach = _flood_fill(cfree, start)
    if not reach.any():
        return False, math.inf
    lost_m2 = float((cfree & ~reach).sum()) * m.resolution ** 2
    return lost_m2 <= MAX_UNREACHABLE_M2, lost_m2


def free_space(layout: Layout) -> OccupancyMap:
    """Ground truth: 0 = free floor connected to the charger, 1 = everything else
    (walls, furniture, outside the office). Same grid as SLAM's map."""
    m, occupied, crop = _rasterise(layout)
    row, col = m.world_to_cell(cfg.CHARGER_X, cfg.CHARGER_Y)
    start = (row - crop[0].start, col - crop[1].start)
    connected = _flood_fill(~occupied[crop], start)
    grid = np.ones(m.grid.shape, dtype=np.float32)
    grid[crop][connected] = 0.0
    m.grid = grid
    return m


def make_layout(preset: str, seed: int) -> Layout:
    """The office for this preset and seed. Always the same for the same pair."""
    if preset not in cfg.PRESETS:
        raise ValueError(f"Unknown preset '{preset}'. Choose from {list(cfg.PRESETS)}.")
    rng = np.random.default_rng(seed)  # the only source of randomness
    for _ in range(MAX_LAYOUT_ATTEMPTS):
        layout = _draw_layout(rng, preset, seed)
        if layout is not None and check_layout(layout)[0]:
            return layout
    raise RuntimeError(f"No valid office for {preset} seed {seed} after "
                       f"{MAX_LAYOUT_ATTEMPTS} attempts. Loosen the generator settings.")


# --------------------------------------------------------------------------
# Writing the Webots world
# --------------------------------------------------------------------------

PROTO_BASE = "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects"
EXTERNPROTOS = [
    "objects/backgrounds/protos/TexturedBackground.proto",
    "objects/backgrounds/protos/TexturedBackgroundLight.proto",
    "objects/floors/protos/RectangleArena.proto",
    "objects/factory/containers/protos/WoodenBox.proto",
    "robots/robotis/turtlebot/protos/TurtleBot3Burger.proto",
    "devices/robotis/protos/RobotisLds01.proto",
]


def _wall_node(i: int, b: Box) -> str:
    size = f"{b.rect.w:.3f} {b.rect.h:.3f} {b.height:.3f}"
    return f"""Solid {{
  translation {b.rect.cx:.3f} {b.rect.cy:.3f} {b.height / 2:.3f}
  name "wall {i}"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.85 0.85 0.8
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size {size}
      }}
    }}
  ]
  boundingObject Box {{
    size {size}
  }}
}}
"""


def _furniture_node(i: int, b: Box) -> str:
    return f"""WoodenBox {{
  translation {b.rect.cx:.3f} {b.rect.cy:.3f} {b.height / 2:.3f}
  name "furniture {i}"
  size {b.rect.w:.3f} {b.rect.h:.3f} {b.height:.3f}
}}
"""


def world_text(layout: Layout) -> str:
    o = layout.office
    p = cfg.PRESETS[layout.preset]
    view_height = max(o.w, o.h) * 1.3
    lines = ["#VRML_SIM R2025a utf8", ""]
    lines += [f'EXTERNPROTO "{PROTO_BASE}/{p_}"' for p_ in EXTERNPROTOS]
    lines.append("")
    text = "\n".join(lines) + "\n"
    text += f"""WorldInfo {{
  info [
    "Intelligent Robotics Group 1: generated office (do not edit by hand)"
    "preset={layout.preset} seed={layout.seed} rooms={p['rooms']} size={p['width_m']}x{p['height_m']} m"
    "Made by robot/worldgen/generator.py. Regenerate instead of editing."
  ]
  basicTimeStep 32
}}
Viewpoint {{
  orientation 0 1 0 1.5708
  position {o.cx:.2f} {o.cy:.2f} {view_height:.1f}
}}
TexturedBackground {{
}}
TexturedBackgroundLight {{
}}
RectangleArena {{
  translation {o.cx:.3f} {o.cy:.3f} 0
  floorSize {o.w:.3f} {o.h:.3f}
  wallHeight {WALL_HEIGHT_M}
}}
Solid {{
  translation {cfg.CHARGER_X} {cfg.CHARGER_Y} 0.001
  name "charger pad"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.1 0.7 0.2
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size 0.3 0.3 0.002
      }}
    }}
  ]
}}
"""
    for i, w in enumerate(layout.walls, start=1):
        text += _wall_node(i, w)
    boxes = [b for r in layout.rooms for b in r.furniture]
    for i, b in enumerate(boxes, start=1):
        text += _furniture_node(i, b)
    text += f"""TurtleBot3Burger {{
  translation {cfg.CHARGER_X} {cfg.CHARGER_Y} 0
  rotation 0 0 1 0
  controller "explorer"
  controllerArgs [
    "--preset={layout.preset}"
    "--seed={layout.seed}"
  ]
  supervisor TRUE
  extensionSlot [
    RobotisLds01 {{
    }}
  ]
}}
"""
    return text


# --------------------------------------------------------------------------
# Saving and loading the ground truth
# --------------------------------------------------------------------------

def world_name(preset: str, seed: int) -> str:
    return f"gen_{preset}_seed{seed}"


def save_free_space(m: OccupancyMap, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, grid=(m.grid > 0.5).astype(np.uint8),
                        resolution=m.resolution, origin_x=m.origin_x, origin_y=m.origin_y)


def load_free_space(preset: str, seed: int) -> OccupancyMap:
    """Ground truth for a generated world: 0.0 = free, 1.0 = not free."""
    path = TRUTH_DIR / f"{world_name(preset, seed)}.npz"
    data = np.load(path)
    return OccupancyMap(data["grid"].astype(np.float32), float(data["resolution"]),
                        float(data["origin_x"]), float(data["origin_y"]))


# --------------------------------------------------------------------------
# The module interface
# --------------------------------------------------------------------------

class Generator(WorldGenerator):
    def generate(self, preset: str, seed: int) -> GeneratedWorld:
        layout = make_layout(preset, seed)
        name = world_name(preset, seed)
        wbt = WORLDS_DIR / f"{name}.wbt"
        wbt.parent.mkdir(parents=True, exist_ok=True)
        wbt.write_text(world_text(layout), encoding="utf-8")
        truth = free_space(layout)
        save_free_space(truth, TRUTH_DIR / f"{name}.npz")
        return GeneratedWorld(
            wbt_path=str(wbt.relative_to(ROOT).as_posix()),
            preset=preset,
            seed=seed,
            free_space=truth,
        )


# --------------------------------------------------------------------------
# Preview picture, for checking layouts by eye
# --------------------------------------------------------------------------

def save_preview(layout: Layout, truth: OccupancyMap, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    o = layout.office
    fig, ax = plt.subplots(figsize=(max(4.0, o.w / 2.5), max(4.0, o.h / 2.5)))
    rows, cols = truth.grid.shape
    extent = (truth.origin_x, truth.origin_x + cols * truth.resolution,
              truth.origin_y, truth.origin_y + rows * truth.resolution)
    ax.imshow(truth.grid, origin="lower", extent=extent, cmap="gray_r", vmin=0, vmax=1.6)
    for r in layout.rooms:
        for b in r.furniture:
            ax.add_patch(plt.Rectangle((b.rect.x0, b.rect.y0), b.rect.w, b.rect.h,
                                       color="saddlebrown"))
    ax.plot(cfg.CHARGER_X, cfg.CHARGER_Y, "s", color="limegreen", markersize=8, label="charger")
    ax.arrow(cfg.CHARGER_X, cfg.CHARGER_Y, 0.6, 0, width=0.05, color="limegreen")
    free_m2 = float((truth.grid < 0.5).sum()) * truth.resolution ** 2
    ax.set_title(f"{layout.preset}, seed {layout.seed}: {free_m2:.0f} m² free floor")
    ax.set_xlim(o.x0 - 0.5, o.x1 + 0.5)
    ax.set_ylim(o.y0 - 0.5, o.y1 + 0.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=100, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate office worlds.")
    parser.add_argument("--preset", default=cfg.PRESET, choices=list(cfg.PRESETS))
    parser.add_argument("--seed", type=int, default=cfg.SEED)
    parser.add_argument("--all", action="store_true",
                        help="every preset with every tuning and test seed")
    parser.add_argument("--preview", action="store_true",
                        help="also save a picture in results/previews/")
    args = parser.parse_args()

    jobs = ([(p, s) for p in cfg.PRESETS for s in cfg.TUNING_SEEDS + cfg.TEST_SEEDS]
            if args.all else [(args.preset, args.seed)])
    gen = Generator()
    for preset, seed in jobs:
        world = gen.generate(preset, seed)
        print(f"[worldgen] {world.wbt_path}")
        if args.preview:
            png = PREVIEW_DIR / f"{world_name(preset, seed)}.png"
            save_preview(make_layout(preset, seed), world.free_space, png)
            print(f"[worldgen]   preview: {png.relative_to(ROOT).as_posix()}")


if __name__ == "__main__":
    main()