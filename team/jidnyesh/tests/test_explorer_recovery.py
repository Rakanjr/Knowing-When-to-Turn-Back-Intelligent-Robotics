"""Exercise the real explorer loop's handoff after a recovered match."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from robot import config as cfg
from robot.interfaces import OccupancyMap, Pose, SlamOutput, Uncertainty, PlanOutput, WheelSpeeds


@pytest.mark.parametrize("use_gyro", [False, True])
def test_explorer_hands_recovered_slam_map_to_planner(monkeypatch, tmp_path, use_gyro):
    state = {"resets": 0, "maps": []}
    map_data = OccupancyMap.blank(4., 4., .1)
    pose = Pose(.3, 0., 0.)
    device = SimpleNamespace(
        getMaxVelocity=lambda: cfg.MAX_WHEEL_SPEED,
        setAcceleration=lambda *a: None, setPosition=lambda *a: None,
        setVelocity=lambda *a: None, enable=lambda *a: None, getValue=lambda: 0.,
        getHorizontalResolution=lambda: 360, getFov=lambda: 2 * np.pi,
        getValues=lambda: [0., 0., 0.],
        getRangeImage=lambda: np.full(360, 2.), getMinRange=lambda: .05, getMaxRange=lambda: 3.5)

    class Robot:
        def __init__(self): self.steps = 0
        def getBasicTimeStep(self): return 32
        def getDevice(self, name): return device
        def getSelf(self): return SimpleNamespace(getPosition=lambda: [0., 0., 0.], getOrientation=lambda: np.eye(3).ravel())
        def getTime(self): return self.steps * .032
        def step(self, timestep):
            self.steps += 1
            return 0 if self.steps <= 4 else -1

    class Slam:
        def __init__(self):
            self.registration = SimpleNamespace(pose=pose, trusted_pose=pose, last_observable_pose=pose, calls=0)
            self.mapper = SimpleNamespace(save=lambda *a: None)
            self.map = map_data
            self.pose = pose
            self.tracking_ok = False
            self.match_rmse = .01
            self.match_inliers = .9
            self.last_alignment = SimpleNamespace(reason="accepted")
        def update(self, *args, **kwargs):
            assert kwargs.get("mapping_pose") is None
            self.registration.calls += 1
            self.tracking_ok = self.registration.calls > 1
            return SlamOutput(pose, map_data, Uncertainty(.01, .01, 100.))
        def observe_inertial_heading(self, heading): state["gyro_heading"] = heading
        def close(self): pass

    class Planner:
        def __init__(self): self.target = None; self.trail = []; self.visited = []
        def update(self, grid, pose):
            state["maps"].append(grid)
            return PlanOutput([(1., 0.)], [(0., 0.)], .3, False)
        def defer_target(self): pass

    class Control:
        recovery_started = False
        def reset_after_tracking_recovery(self): state["resets"] += 1
        def update(self, *a): return WheelSpeeds(0., 0.)

    class Recovery:
        phase = "settle"
        elapsed = 0.
        request_return = False
        exhausted = False
        just_recovered = False
        was_ready = False
        def update(self, ready, *a):
            self.just_recovered = ready and not self.was_ready
            self.was_ready = ready
            self.phase = "tracking" if ready else "settle"
            return None if ready else WheelSpeeds(0., 0.)

    monkeypatch.setitem(sys.modules, "controller", SimpleNamespace(Supervisor=Robot))
    source = Path(__file__).resolve().parents[3] / "controllers/explorer/explorer.py"
    spec = importlib.util.spec_from_file_location("explorer_recovery_test", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for name, value in (("ROOT", tmp_path), ("Slam", Slam), ("Planner", Planner), ("Controller", Control), ("TrackingRecovery", Recovery)):
        monkeypatch.setattr(module, name, value)
    monkeypatch.setattr(module, "save_result", lambda result: state.update(result=result))
    monkeypatch.setattr(sys, "argv", ["explorer", "--no-map-view"])
    monkeypatch.setattr(cfg, "QUIT_WHEN_DONE", False)
    monkeypatch.setattr(cfg, "USE_GYRO", use_gyro)
    module.main()
    assert ("gyro_heading" in state) == use_gyro
    assert state["resets"] == 1
    assert len(state["maps"]) >= 2
    assert all(grid is map_data for grid in state["maps"])
    assert state["result"].outcome == "timeout"


def test_unreadable_lidar_is_not_converted_into_clear_space(monkeypatch):
    monkeypatch.setitem(sys.modules, "controller", SimpleNamespace(Supervisor=object))
    source = Path(__file__).resolve().parents[3] / "controllers/explorer/explorer.py"
    spec = importlib.util.spec_from_file_location("explorer_scan_test", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    device = SimpleNamespace(getRangeImage=lambda: [np.nan, np.inf, -np.inf, 1.],
                             getMinRange=lambda: .05, getMaxRange=lambda: 3.5)
    data = module.read_scan(device, np.zeros(4))
    assert np.isnan(data.ranges[0]) and np.isnan(data.ranges[2])
    assert np.isposinf(data.ranges[1])
    assert data.ranges[3] == 1.


def test_concurrent_simulators_have_distinct_log_names_even_at_the_same_time(monkeypatch):
    from datetime import datetime
    monkeypatch.setitem(sys.modules, "controller", SimpleNamespace(Supervisor=object))
    source = Path(__file__).resolve().parents[3] / "controllers/explorer/explorer.py"
    spec = importlib.util.spec_from_file_location("explorer_log_test", source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    fixed = datetime(2026, 12, 2, 12, 0, 0)
    monkeypatch.setattr(module, "datetime", SimpleNamespace(now=lambda: fixed))
    ids = iter([1001, 1002])
    monkeypatch.setattr(module.os, "getpid", lambda: next(ids))
    first = module.make_run_id("large", 100, "slam")
    second = module.make_run_id("large", 100, "slam")
    assert first != second
    assert first.startswith("large_seed100_") and second.endswith("_slam")
