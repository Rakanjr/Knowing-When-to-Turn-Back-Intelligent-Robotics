import math
import numpy as np

from robot.interfaces import LidarScan, OccupancyMap, Pose, OdometryDelta, SlamOutput
from robot.slam.slam import Slam
from robot.slam.mapping import OccupancyGridMapper
from robot.slam.uncertainty import summarise_particles, effective_sample_size


def small_mapper():
    # Exercise a local map independent of the project's 64 x 44 m default.
    # The production constructor reads geometry from robot/config.py, so we
    # resize only the mapper instance's map for concise deterministic tests.
    mapper = OccupancyGridMapper(sensor_offset_x=0.0, sensor_offset_y=0.0)
    mapper.map = OccupancyMap.blank(4.0, 4.0, 0.05, 0.0, 0.0)
    mapper.log_odds = np.zeros(mapper.map.shape, dtype=np.float32)
    mapper._rows, mapper._cols = mapper.map.shape
    mapper._resolution = mapper.map.resolution
    mapper._x_min = mapper.map.origin_x
    mapper._y_min = mapper.map.origin_y
    mapper._x_max = mapper._x_min + mapper._cols * mapper._resolution
    mapper._y_max = mapper._y_min + mapper._rows * mapper._resolution
    return mapper


def test_map_uses_project_occupancy_probability_convention():
    mapper = OccupancyGridMapper()
    grid = mapper.get_map().grid
    assert grid.dtype == np.float32
    assert np.allclose(grid, OccupancyMap.UNKNOWN)
    assert grid.shape == (880, 1280)


def test_single_beam_marks_free_cells_and_hit_cell():
    mapper = small_mapper()
    scan = LidarScan(
        ranges=np.array([1.0]),
        angles=np.array([0.0]),
        min_range=0.05,
        max_range=3.5,
    )
    occ_map = mapper.update(scan, Pose(0.0, 0.0, 0.0))
    free_cell = occ_map.world_to_cell(0.5, 0.0)
    hit_cell = occ_map.world_to_cell(1.0, 0.0)
    assert occ_map.grid[free_cell] < 0.5
    assert occ_map.grid[hit_cell] > 0.5


def test_inf_scan_clears_free_space_without_fake_obstacle():
    mapper = small_mapper()
    scan = LidarScan(
        ranges=np.array([math.inf]),
        angles=np.array([0.0]),
        min_range=0.05,
        max_range=1.5,
    )
    occ_map = mapper.update(scan, Pose(0.0, 0.0, 0.0))
    free_cell = occ_map.world_to_cell(0.8, 0.0)
    assert occ_map.grid[free_cell] < 0.5
    assert np.max(occ_map.grid) == OccupancyMap.UNKNOWN


def test_weighted_particle_summary_and_angle_wrap():
    particles = np.array([
        [1.00, 2.00, math.radians(179)],
        [1.02, 2.00, math.radians(-179)],
        [0.98, 1.99, math.radians(178)],
    ])
    pose, uncertainty, covariance = summarise_particles(
        particles, np.array([0.5, 0.3, 0.2])
    )
    assert abs(abs(pose.theta) - math.pi) < math.radians(5)
    assert uncertainty.position_std > 0.0
    assert uncertainty.effective_particles >= 1.0
    assert covariance.shape == (2, 2)


def test_uniform_weights_effective_particle_count():
    assert abs(effective_sample_size(np.ones(100)) - 100.0) < 1e-8


def test_slam_update_keeps_shared_interface_and_updates_map():
    slam = Slam()
    scan = LidarScan(
        ranges=np.array([0.8]),
        angles=np.array([0.0]),
        min_range=0.05,
        max_range=3.5,
    )
    output = slam.update(OdometryDelta(forward=0.0, rotation=0.0), scan)
    assert isinstance(output, SlamOutput)
    assert isinstance(output.map, OccupancyMap)
    # LDS-01 sits 0.03 m behind the robot reference point in the Burger PROTO.
    hit = output.map.world_to_cell(0.77, 0.0)
    assert output.map.grid[hit] > 0.5


def test_webots_display_adapter_renders_rgb_buffer():
    from robot.slam.visualization import WebotsDisplayMapViewer

    class FakeImage:
        def __init__(self, data, fmt, width, height):
            self.data = data
            self.fmt = fmt
            self.width = width
            self.height = height

    class FakeDisplay:
        RGB = 0
        def getWidth(self): return 32
        def getHeight(self): return 24
        def imageNew(self, data, fmt, width, height):
            self.image = FakeImage(data, fmt, width, height)
            return self.image
        def imagePaste(self, image, x, y, blend):
            self.pasted = (image, x, y, blend)
        def imageDelete(self, image):
            self.deleted = image

    mapper = small_mapper()
    display = FakeDisplay()
    viewer = WebotsDisplayMapViewer(display)
    viewer.update(mapper.get_map(), Pose(0.0, 0.0, 0.0))
    assert display.image.width == 32
    assert display.image.height == 24
    assert len(display.image.data) == 32 * 24 * 3
    assert display.pasted[0] is display.image
    assert display.deleted is display.image


def test_slam_particle_hook_uses_pf_pose_and_uncertainty():
    slam = Slam()
    particles = np.array([
        [0.20, 0.10, 0.0],
        [0.22, 0.10, 0.02],
        [0.18, 0.11, -0.02],
    ])
    weights = np.array([0.5, 0.3, 0.2])
    scan = LidarScan(
        ranges=np.array([0.6]),
        angles=np.array([0.0]),
        min_range=0.12,
        max_range=3.5,
    )
    output = slam.update_with_particles(particles, weights, scan)
    assert isinstance(output, SlamOutput)
    assert abs(output.pose.x - 0.20) < 0.03
    assert abs(output.pose.y - 0.10) < 0.02
    assert output.uncertainty.position_std > 0.0
    assert output.uncertainty.effective_particles > 1.0


def test_weighted_particle_mapping_uses_particle_poses_and_weights():
    mapper = small_mapper()
    scan = LidarScan(
        ranges=np.array([1.0]),
        angles=np.array([0.0]),
        min_range=0.05,
        max_range=3.5,
    )
    particles = np.array([
        [0.0, -0.5, 0.0],
        [0.0,  0.5, 0.0],
    ])
    weights = np.array([0.8, 0.2])
    occ_map = mapper.update_with_particles(scan, particles, weights)

    # Both hypotheses contribute evidence along their own rays.
    high_weight_hit = occ_map.world_to_cell(1.0, -0.5)
    low_weight_hit = occ_map.world_to_cell(1.0, 0.5)
    assert occ_map.grid[high_weight_hit] > 0.5
    assert occ_map.grid[low_weight_hit] > 0.5
    assert occ_map.grid[high_weight_hit] > occ_map.grid[low_weight_hit]


def test_particle_mapping_normalises_unnormalised_weights():
    mapper_a = small_mapper()
    mapper_b = small_mapper()
    scan = LidarScan(
        ranges=np.array([0.8]), angles=np.array([0.0]),
        min_range=0.05, max_range=3.5,
    )
    particles = np.array([[0.0, 0.0, 0.0], [0.0, 0.1, 0.0]])
    map_a = mapper_a.update_with_particles(scan, particles, np.array([0.75, 0.25]))
    map_b = mapper_b.update_with_particles(scan, particles, np.array([3.0, 1.0]))
    assert np.allclose(map_a.grid, map_b.grid)


def test_particle_mapping_rejects_invalid_weights():
    mapper = small_mapper()
    scan = LidarScan(
        ranges=np.array([0.8]), angles=np.array([0.0]),
        min_range=0.05, max_range=3.5,
    )
    particles = np.array([[0.0, 0.0, 0.0]])
    try:
        mapper.update_with_particles(scan, particles, np.array([0.0]))
    except ValueError:
        pass
    else:
        raise AssertionError("zero-sum particle weights should be rejected")
