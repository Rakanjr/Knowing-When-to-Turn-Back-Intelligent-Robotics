"""Recovery must terminate, preserve safety gates and require fresh evidence."""
import math
import numpy as np
from robot import config as cfg
from robot.interfaces import LidarScan, OdometryDelta, Pose
from robot.control.tracking_recovery import TrackingRecovery
from robot.slam.registration import ScanRegistration
from team.jidnyesh.tests.test_scan_registration import room_scan


def scan(clearance=math.inf):
    return LidarScan(np.full(360, clearance), np.linspace(math.pi, -math.pi, 360, endpoint=False), .05, 3.5)


def test_permanent_loss_backtracks_then_stops_without_draining_battery():
    recovery = TrackingRecovery()
    odom = OdometryDelta(0., 0.)
    phases = set()
    for step in range(300):
        command = recovery.update(False, odom, scan(), .1, step, 70., 5.)
        phases.add(recovery.phase)
        odom = OdometryDelta((command.left + command.right) * cfg.WHEEL_RADIUS_M / 2 * .1,
                             (command.right - command.left) * cfg.WHEEL_RADIUS_M / cfg.AXLE_LENGTH_M * .1)
        if recovery.exhausted:
            assert command.left == command.right == 0.
            break
    assert recovery.exhausted
    assert {"settle", "sweep_left", "sweep_right", "sweep_center", "backtrack", "verify", "stopped"} <= phases
    assert recovery.elapsed <= cfg.RECOVERY_MAX_SECONDS + .1
    assert recovery.request_return


def test_reverse_is_refused_if_rear_is_blocked_or_unknown():
    for data in (scan(.15), scan(float("nan"))):
        recovery = TrackingRecovery()
        recovery.phase = "backtrack"
        command = recovery.update(False, OdometryDelta(0., 0.), data, .1, 1, 70.)
        assert recovery.exhausted
        assert recovery.reason == "recovery_rear_blocked"
        assert command.left == command.right == 0.


def test_duplicate_matches_or_one_good_blip_do_not_resume_navigation():
    recovery = TrackingRecovery()
    recovery.update(False, OdometryDelta(0., 0.), scan(), .1, 0, 70.)
    for _ in range(8):
        command = recovery.update(True, OdometryDelta(0., 0.), scan(), .1, 1, 70.)
        assert command.left == command.right == 0.
    assert recovery.phase != "tracking"
    recovery.update(False, OdometryDelta(0., 0.), scan(), .1, 2, 70.)
    for sequence in range(3, 3 + cfg.RECOVERY_STABLE_MATCHES):
        recovery.update(True, OdometryDelta(0., 0.), scan(), .1, sequence, 70.)
    assert recovery.just_recovered
    assert recovery.phase == "tracking"


def test_motionless_sweep_has_a_deadline_and_low_battery_stops_immediately():
    recovery = TrackingRecovery()
    for step in range(300):
        command = recovery.update(False, OdometryDelta(0., 0.), scan(), .1, step, 70.)
        if recovery.exhausted: break
    assert recovery.reason == "recovery_timeout"
    assert command.left == command.right == 0.
    recovery = TrackingRecovery()
    command = recovery.update(False, OdometryDelta(0., 0.), scan(), .1, 0, 4., 5.)
    assert recovery.reason == "recovery_battery_limit"
    assert command.left == command.right == 0.


def test_good_large_correction_needs_independent_scan_consensus(monkeypatch):
    monkeypatch.setattr(cfg, "REG_RECOVERY_SEARCH_EVERY", 1)
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    registration.pose = Pose(.38, 0., .34)
    results = []
    for _ in range(12):
        result = registration.align(room_scan(0., 0., 0.))
        results.append(result)
        if result.accepted: break
    assert any("limit" in r.reason or r.reason == "recovery_pending" for r in results)
    assert sum(r.reason == "recovery_pending" for r in results) >= cfg.REG_RECOVERY_CONFIRMATIONS - 1
    assert result.accepted and result.reason == "relocalized"
    assert result.pose.distance_to(0., 0.) < .04
    assert abs(result.pose.theta) < .025
    assert cfg.REG_MAX_SHIFT_M == .25 and cfg.REG_MAX_TURN_RAD == .25


def test_unrelated_scan_cannot_be_relocalized_to_a_good_room(monkeypatch):
    monkeypatch.setattr(cfg, "REG_RECOVERY_SEARCH_EVERY", 1)
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    unrelated = scan(.3)
    count = len(registration.keyframes)
    for _ in range(6):
        result = registration.align(unrelated)
        assert not result.accepted
        assert result.reason
    assert len(registration.keyframes) == count


def test_featureless_corridor_does_not_authorise_a_relocalisation(monkeypatch):
    monkeypatch.setattr(cfg, "REG_RECOVERY_SEARCH_EVERY", 1)
    angles = np.linspace(math.pi, -math.pi, 360, endpoint=False)
    sine = np.abs(np.sin(angles))
    ranges = np.divide(1., sine, out=np.full_like(sine, np.inf), where=sine > 1e-9)
    ranges[ranges >= 3.5] = np.inf
    corridor = LidarScan(ranges, angles, .05, 3.5)
    registration = ScanRegistration()
    registration.align(corridor)
    registration.pose = Pose(.4, 0., 0.)
    registration.failures = cfg.REG_RECOVERY_AFTER_FAILURES
    result = registration.align(corridor)
    assert not result.accepted
    assert result.geometry_ratio < cfg.REG_RECOVERY_MIN_GEOMETRY
    assert "unverified" in result.reason
    assert len(registration.keyframes) == 1


def test_brief_recoveries_cannot_reset_the_spin_budget_forever():
    recovery = TrackingRecovery()
    for step in range(1000):
        ready = step % (cfg.RECOVERY_STABLE_MATCHES + 1) != 0
        command = recovery.update(ready, OdometryDelta(0., 0.), scan(), .1, step, 70.)
        if recovery.exhausted: break
    assert recovery.reason == "recovery_total_budget"
    assert command.left == command.right == 0.


def test_validation_launcher_keeps_faults_out_of_normal_runs(monkeypatch, tmp_path):
    import sys
    from team.jidnyesh import run_mapping_comparison as launcher
    monkeypatch.setattr(launcher, "ROOT", tmp_path)
    (tmp_path / "worlds").mkdir()
    source = 'controllerArgs [ "--seed=100" ]'
    (tmp_path / "worlds/gen_small_seed100.wbt").write_text(source)
    calls = []
    monkeypatch.setattr(launcher.subprocess, "call", lambda command, cwd: calls.append(command) or 0)
    monkeypatch.setattr(sys, "argv", ["launcher", "--no-map-view"])
    assert launcher.main() == 0
    normal = tmp_path / "results/mapping_runs/gen_small_seed100_slam/controllers/explorer/explorer.py"
    assert "tracking_faults" not in normal.read_text()
    monkeypatch.setattr(sys, "argv", ["launcher", "--tracking-fault", "pose_jump"])
    assert launcher.main() == 0
    fault = tmp_path / "results/mapping_runs/gen_small_seed100_slam_pose_jump/controllers/explorer/explorer.py"
    assert "tracking_faults" in fault.read_text()
    assert (tmp_path / "worlds/gen_small_seed100.wbt").read_text() == source
    assert len(calls) == 2


def test_sparse_corner_normals_cannot_drag_pose_along_a_corridor():
    registration = ScanRegistration()
    x = np.linspace(-2.8, 2.8, 80)
    walls = np.vstack((np.column_stack((x, np.ones_like(x))),
                       np.column_stack((x, -np.ones_like(x)))))
    normals = np.vstack((np.tile([0., 1.], (len(x), 1)), np.tile([0., -1.], (len(x), 1))))
    corner = np.column_stack((np.full(4, .4), np.linspace(.7, .9, 4)))
    reference = np.vstack((walls, corner))
    normals = np.vstack((normals, np.tile([1., 0.], (4, 1))))
    points = reference - [.03, 0.]
    points[-4:, 0] += .08
    result = registration._fit(points, reference, normals, Pose(.03, 0., 0.),
                               Pose(.03, 0., 0.), np.eye(3) * 1e-4, 1)
    assert result.candidate_pose is not None
    assert abs(result.candidate_pose.x - .03) < .005
    assert result.geometry_ratio < cfg.REG_WEAK_NORMAL_RATIO


def test_rejection_keeps_candidate_and_both_limit_reasons(monkeypatch):
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    registration.pose = Pose(.05, .03, .04)
    monkeypatch.setattr(cfg, "REG_MAX_SHIFT_M", 1e-5)
    monkeypatch.setattr(cfg, "REG_MAX_TURN_RAD", 1e-5)
    result = registration.align(room_scan(0., 0., 0.))
    assert not result.accepted
    assert "position_limit" in result.reason and "angle_limit" in result.reason
    assert result.shift_m > .02 and result.turn_rad > .02
    assert result.candidate_pose.distance_to(0., 0.) < .02


def test_every_failed_match_has_a_diagnostic_csv_row(monkeypatch, tmp_path):
    import csv
    import robot.slam.slam as slam_module
    monkeypatch.setattr(slam_module, "ROOT", tmp_path)
    slam = slam_module.Slam()
    slam.update(OdometryDelta(0., 0.), room_scan(0., 0., 0.))
    slam.update(OdometryDelta(0., 0.), scan(.3))
    slam.update(OdometryDelta(0., 0.), scan(.3))
    slam.close()
    paths = list((tmp_path / "results").glob("registration_matches*.csv"))
    rows = list(csv.DictReader(paths[0].open()))
    rejected = [row for row in rows if row["accepted"] == "False"]
    assert len(rejected) == 1
    assert rejected[0]["reason"] and rejected[0]["points"]
    assert "candidate_x" in rejected[0] and "geometry_ratio" in rejected[0]


def test_one_valid_rear_beam_is_not_enough_to_reverse():
    data = scan(float("nan"))
    data.ranges[0] = 3.
    recovery = TrackingRecovery()
    recovery.phase = "backtrack"
    command = recovery.update(False, OdometryDelta(0., 0.), data, .1, 1, 70.)
    assert recovery.reason == "recovery_rear_blocked"
    assert command.left == command.right == 0.


def test_gyro_integrates_local_rates_and_handles_heading_wrap():
    from robot.control.inertial import InertialHeading
    gyro = InertialHeading()
    for step in range(401):
        rate = 0. if step in (0, 400) else 1.
        gyro.update([0., 0., rate], .02)
    expected = 399 * .02
    assert abs(np.arctan2(np.sin(gyro.heading - expected), np.cos(gyro.heading - expected))) < 1e-9
    assert gyro.valid
    assert np.allclose(gyro.orientation.T @ gyro.orientation, np.eye(3), atol=1e-10)


def test_invalid_gyro_uses_encoder_increment_instead_of_nan():
    from robot.control.inertial import InertialHeading
    gyro = InertialHeading()
    gyro.update([np.nan, 0., 0.], .032, .01)
    assert not gyro.valid
    assert abs(gyro.heading - .01) < 1e-9


def test_onboard_heading_prevents_scan_yaw_from_redefining_the_frame():
    registration = ScanRegistration()
    registration.inertial_heading = 0.
    registration.align(room_scan(0., 0., 0.))
    for index in range(1, 21):
        actual = index * .02
        registration.predict(OdometryDelta(0., .023))
        registration.inertial_heading = actual
        result = registration.align(room_scan(0., 0., actual))
        assert result.accepted
        assert abs(result.pose.theta - actual) < 1e-9


def test_gyro_step_change_is_not_delayed_by_half_a_physics_step():
    from robot.control.inertial import InertialHeading
    gyro = InertialHeading()
    gyro.update([0., 0., 0.], .032)
    gyro.update([0., 0., 1.], .032)
    assert abs(gyro.heading - .032) < 1e-9


def test_returning_gyro_is_reanchored_only_to_a_trusted_scan_heading():
    from robot.control.inertial import InertialHeading
    gyro = InertialHeading()
    gyro.update([np.nan, 0., 0.], .032, .1)
    assert gyro.requires_reanchor
    gyro.update([0., 0., .5], .032)
    assert gyro.requires_reanchor
    increment = gyro.rotation
    gyro.reanchor(.03)
    assert not gyro.requires_reanchor
    assert abs(gyro.heading - .03) < 1e-9
    assert gyro.rotation == increment
    assert np.allclose(gyro.orientation.T @ gyro.orientation, np.eye(3))


def test_featureless_view_retraces_toward_a_recorded_observable_pose():
    recovery = TrackingRecovery()
    odom = OdometryDelta(0., 0.)
    origin = Pose(0., 0., 0.)
    previous_view = Pose(-.45, 0., 0.)
    reversed_distance = 0.
    for step in range(250):
        command = recovery.update(False, odom, scan(), .1, step, 70., 5.,
                                  origin, origin, previous_view, True)
        forward = (command.left + command.right) * cfg.WHEEL_RADIUS_M / 2 * .1
        odom = OdometryDelta(forward, (command.right - command.left) * cfg.WHEEL_RADIUS_M / cfg.AXLE_LENGTH_M * .1)
        if forward < 0: reversed_distance -= forward
        if recovery.exhausted: break
    assert reversed_distance > .3
    assert reversed_distance <= cfg.RECOVERY_RETRACE_MAX_M + .01
    assert recovery.elapsed < cfg.RECOVERY_MAX_SECONDS + .1


def test_retrace_refuses_new_obstacles_on_the_previously_driven_route():
    recovery = TrackingRecovery()
    for step in range(30):
        command = recovery.update(False, OdometryDelta(0., 0.), scan(.1), .1, step, 70., 5.,
                                  Pose(0., 0., 0.), Pose(0., 0., 0.), Pose(-.5, 0., 0.), True)
        if recovery.exhausted: break
    assert recovery.reason == "recovery_retrace_blocked"
    assert command.left == command.right == 0.


def test_retrace_does_not_apply_the_failure_step_odometry_twice():
    recovery = TrackingRecovery()
    recovery.update(False, OdometryDelta(.05, .02), scan(), .032, 1, 70., 5.,
                    Pose(.5, 0., 0.), Pose(.5, 0., 0.), Pose(0., 0., 0.), True)
    assert recovery.retrace_pose.x == .5
    assert recovery.retrace_pose.theta == 0.


def test_pose_jitter_does_not_reset_the_cumulative_recovery_budget():
    recovery = TrackingRecovery()
    recovery.total_elapsed = 10.
    for step in range(300):
        recovery.update(True, OdometryDelta(0., 0.), scan(), .1, step, 70., 5.,
                        Pose(.01 if step % 2 else -.01, 0., 0.))
    assert recovery.total_elapsed == 10.


def test_active_retrace_requests_return_even_when_tracking_recovers_quickly():
    recovery = TrackingRecovery()
    for step in range(10):
        recovery.update(False, OdometryDelta(0., 0.), scan(), .1, step, 70., 5.,
                        Pose(0., 0., 0.), Pose(0., 0., 0.), Pose(-.5, 0., 0.), True)
        if recovery.phase == "retrace_view": break
    assert recovery.phase == "retrace_view"
    assert recovery.request_return
    assert recovery.elapsed < cfg.RECOVERY_RETURN_AFTER_S


def test_sparse_accepted_scan_does_not_replace_the_well_observed_retreat_target():
    registration = ScanRegistration()
    registration.align(room_scan(0., 0., 0.))
    old = registration.last_observable_pose
    assert old is not None
    data = room_scan(.1, 0., 0.)
    angles = data.angles
    selected = (np.abs(np.arctan2(np.sin(angles - math.pi), np.cos(angles - math.pi))) < .25) | (np.abs(angles - math.pi / 2) < .25)
    data.ranges[~selected] = np.nan
    registration.predict(OdometryDelta(.1, 0.))
    result = registration.align(data)
    assert result.accepted
    assert cfg.REG_MIN_POINTS <= result.points < cfg.REG_OBSERVABLE_MIN_POINTS
    assert registration.last_observable_pose is old
