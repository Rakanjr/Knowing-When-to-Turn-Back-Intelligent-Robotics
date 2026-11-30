import numpy as np
from robot import config as cfg
from robot.interfaces import LidarScan, OccupancyMap, Pose
from robot.slam.localisation import ParticleFilter
from team.jidnyesh.map_comparison import map_metrics


def test_correlated_duplicate_beams_do_not_sharpen_weights(monkeypatch):
    monkeypatch.setattr(cfg, "SCAN_BEAM_STEP", 1)
    grid = OccupancyMap.blank(4., 4., .05)
    row, col = grid.world_to_cell(.97, 0.)
    grid.grid[row-2:row+3, col] = 1.
    particles = np.array([[0., 0., 0.], [-.4, 0., 0.]])
    results = []
    for count in (1, 30):
        pf = ParticleFilter(2, Pose(0., 0., 0.))
        pf.particles[:] = particles
        scan = LidarScan(np.ones(count), np.zeros(count), .05, 3.5)
        pf.update_weights(scan, grid)
        results.append(pf.weights.copy())
    np.testing.assert_allclose(results[0], results[1])
    assert results[0][0] > results[0][1]


def test_metrics_count_unknown_as_uncovered():
    truth = OccupancyMap(np.array([[0., 0.], [1., 1.]]), .05, 0., 0.)
    measured = np.array([[0., .5], [1., .5]])
    result = map_metrics(measured, truth)
    assert result["coverage"] == .5
    assert result["known_accuracy"] == 1.

def test_sideways_target_turns_without_asymptotic_stall():
    from robot.control.controller import Controller
    from robot.interfaces import Pose, LidarScan
    scan = LidarScan(np.full(360, np.inf),
                     np.linspace(-np.pi, np.pi, 360, endpoint=False), .05, 3.5)
    wheels = Controller().update(Pose(0., 0., 0.), [(0.01, 2.)], scan)
    assert wheels.left < 0 < wheels.right
    assert abs(wheels.left) > 1.

def test_confident_wall_occludes_no_return_beam():
    from robot.slam.mapping import OccupancyGridMapper
    from robot.interfaces import Pose, LidarScan
    mapper = OccupancyGridMapper(sensor_offset_x=0.)
    row, col = mapper.map.world_to_cell(.8, 0.)
    mapper.log_odds[row, col] = 5.
    mapper.get_map()
    scan = LidarScan(np.array([np.inf]), np.array([0.]), .05, 3.5)
    result = mapper.update(scan, Pose(0., 0., 0.))
    assert result.grid[row, col] > .9
    assert result.grid[mapper.map.world_to_cell(1.5, 0.)] == .5
    assert result.grid[mapper.map.world_to_cell(.4, 0.)] < .5
