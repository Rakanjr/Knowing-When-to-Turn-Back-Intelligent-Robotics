"""Geometry regressions for repeated room visits; fixtures are test-only."""
import math
import numpy as np
from robot import config as cfg
from robot.interfaces import LidarScan, OdometryDelta, wrap_angle
from robot.slam.registration import ScanRegistration


def room_scan(x, y, heading):
    angles = np.linspace(math.pi, -math.pi, 360, endpoint=False)
    sx = x + cfg.LIDAR_OFFSET_X_M * math.cos(heading)
    sy = y + cfg.LIDAR_OFFSET_X_M * math.sin(heading)
    dx, dy = np.cos(angles + heading), np.sin(angles + heading)
    tx = np.divide(np.where(dx > 0, 3.1 - sx, -2.1 - sx), dx,
                   out=np.full_like(dx, np.inf), where=np.abs(dx) > 1e-12)
    ty = np.divide(np.where(dy > 0, 2.6 - sy, -1.7 - sy), dy,
                   out=np.full_like(dy, np.inf), where=np.abs(dy) > 1e-12)
    ranges = np.minimum(tx, ty)
    ranges[ranges >= 3.5] = np.inf
    return LidarScan(ranges, angles, .05, 3.5)


def test_repeated_turns_do_not_rotate_or_duplicate_the_room():
    registration = ScanRegistration()
    assert registration.align(room_scan(0., 0., 0.)).accepted
    for index in range(1, 151):
        actual_angle = index * .045
        registration.predict(OdometryDelta(.001, .045 * 1.12))
        result = registration.align(room_scan(0., 0., actual_angle))
        assert result.accepted
        assert result.pose.distance_to(0., 0.) < .04
        assert abs(wrap_angle(result.pose.theta - actual_angle)) < .025


def test_revisiting_start_after_biased_square_odometry_aligns_to_old_scans():
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    x = y = heading = 0.
    for side in range(4):
        for _ in range(25):
            x += .04 * math.cos(heading)
            y += .04 * math.sin(heading)
            registration.predict(OdometryDelta(.044, .0005))
            result = registration.align(room_scan(x, y, heading))
            assert result.accepted
            assert result.pose.distance_to(x, y) < .07
        for _ in range(25):
            heading += math.pi / 50
            registration.predict(OdometryDelta(0., math.pi / 50 * 1.08))
            result = registration.align(room_scan(x, y, heading))
            assert result.accepted
    assert result.pose.distance_to(0., 0.) < .07
    assert abs(wrap_angle(result.pose.theta)) < .03


def test_bad_alignment_does_not_add_a_keyframe():
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    count = len(registration.keyframes)
    unrelated = LidarScan(np.full(360, .3), np.linspace(math.pi, -math.pi, 360, endpoint=False), .05, 3.5)
    result = registration.align(unrelated)
    assert not result.accepted
    assert len(registration.keyframes) == count


def test_integrated_slam_preserves_single_wall_after_a_full_revisit(monkeypatch, tmp_path):
    from robot.slam.slam import Slam
    from robot.interfaces import OdometryDelta
    monkeypatch.setattr("robot.slam.slam.ROOT", tmp_path)
    np.random.seed(7)
    slam = Slam()
    slam.update(OdometryDelta(0., 0.), room_scan(0., 0., 0.))
    x = y = heading = 0.
    for side in range(4):
        for _ in range(25):
            x += .04 * math.cos(heading)
            y += .04 * math.sin(heading)
            slam.update(OdometryDelta(.044, .0005), room_scan(x, y, heading))
        for _ in range(25):
            heading += math.pi / 50
            slam.update(OdometryDelta(0., math.pi / 50 * 1.08), room_scan(x, y, heading))
    assert slam.tracking_ok
    assert slam.pose.distance_to(0., 0.) < .09
    rr, cc = np.nonzero(slam.map.grid > cfg.OCC_OCCUPIED_MIN)
    px = slam.map.origin_x + (cc + .5) * slam.map.resolution
    py = slam.map.origin_y + (rr + .5) * slam.map.resolution
    distances = np.minimum.reduce([abs(px + 2.1), abs(px - 3.1),
                                   abs(py + 1.7), abs(py - 2.6)])
    assert len(distances) > 100
    assert np.mean(distances > .12) < .01
    slam.close()


def test_failed_tracking_does_not_paint_unrelated_room(monkeypatch, tmp_path):
    from robot.slam.slam import Slam
    from robot.interfaces import OdometryDelta
    monkeypatch.setattr("robot.slam.slam.ROOT", tmp_path)
    slam = Slam()
    slam.update(OdometryDelta(0., 0.), room_scan(0., 0., 0.))
    saved = slam.map.grid.copy()
    unrelated = LidarScan(np.full(360, .3), np.linspace(math.pi, -math.pi, 360, endpoint=False), .05, 3.5)
    slam.update(OdometryDelta(0., 0.), unrelated)
    slam.update(OdometryDelta(0., 0.), unrelated)
    assert not slam.tracking_ok
    assert np.array_equal(saved, slam.map.grid)
    slam.close()


def test_uncertain_cells_are_not_displayed_as_observed_free():
    from robot.slam.visualization import occupancy_display
    probabilities = np.array([[.1, .4, .5, .6, .9]])
    saved = probabilities.copy()
    display = occupancy_display(probabilities)
    assert display.mask.tolist() == [[False, True, True, True, False]]
    assert display[0, 0] == 0.
    assert display[0, 4] == 1.
    np.testing.assert_array_equal(probabilities, saved)


def test_first_valid_scan_can_seed_after_sensor_warmup():
    registration = ScanRegistration()
    warmup = LidarScan(np.full(360, np.inf), np.linspace(math.pi, -math.pi, 360, endpoint=False), .05, 3.5)
    registration.align(warmup)
    assert not registration.keyframes
    result = registration.align(room_scan(0., 0., 0.))
    assert result.accepted
    assert registration.keyframes
    assert registration.align(room_scan(0., 0., .02)).accepted
