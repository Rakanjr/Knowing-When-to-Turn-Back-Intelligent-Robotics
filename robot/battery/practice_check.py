"""Offline interface smoke check for an isolated source snapshot (not Webots)."""
import ast
import inspect
import json
import math
from pathlib import Path
import sys
import tempfile


def main():
    root = Path(sys.argv[1]).resolve()
    sys.path.insert(0, str(root))
    from robot import config as cfg
    from robot.interfaces import Uncertainty, OdometryDelta, LidarScan, Pose, SlamOutput
    from robot.battery.confidence import reserve_from_slam
    from robot.slam import slam as slam_module
    import numpy as np
    checks = []
    failures = []
    def check(name, fn):
        try:
            fn()
            checks.append(name)
        except Exception as exc:
            failures.append(f'{name}: {type(exc).__name__}: {exc}')
    def reserve_checks():
        cfg.RESERVE_MODE = 'fixed'
        assert reserve_from_slam(Uncertainty(math.nan, 0., 100.)) == cfg.FIXED_RESERVE
        cfg.RESERVE_MODE = 'uncertainty'
        low = reserve_from_slam(Uncertainty(0., 0., 100.))
        high = reserve_from_slam(Uncertainty(.5, 0., 100.))
        assert math.isfinite(low) and high >= low
        assert math.isclose(low, cfg.UNCERTAINTY_BASE_RESERVE)
        assert math.isclose(high, cfg.UNCERTAINTY_BASE_RESERVE + .5 * cfg.UNCERTAINTY_GAIN)
        if 'scan_match_quality' in Uncertainty.__dataclass_fields__:
            good = reserve_from_slam(Uncertainty(.1, 0., 100., scan_match_quality=1.))
            bad = reserve_from_slam(Uncertainty(.1, 0., 100., scan_match_quality=0.))
            assert math.isfinite(good) and math.isfinite(bad) and bad >= good
            if getattr(cfg, 'SCAN_MATCH_RESERVE_GAIN', 0) > 0:
                assert bad > good, 'enabled scan-quality term did not increase reserve'
            cfg.RESERVE_MODE = 'fixed'
            assert reserve_from_slam(Uncertainty(.1, 0., 100., scan_match_quality=0.)) == cfg.FIXED_RESERVE
        cfg.RESERVE_MODE = 'uncertainty'
    check('reserve monotonicity, missing-quality fallback and fixed independence', reserve_checks)
    np.random.seed(100)
    with tempfile.TemporaryDirectory() as temporary:
        slam_module.ROOT = Path(temporary)
        slam = slam_module.Slam()
        scan = LidarScan(np.array([1., 1., 1.]), np.array([-.3, 0., .3]), .1, 3.5)
        def normal_update():
            for _ in range(3):
                result = slam.update(OdometryDelta(0., 0.), scan)
                assert isinstance(result, SlamOutput), 'SLAM must return SlamOutput'
                assert math.isfinite(result.uncertainty.position_std)
        def true_mapping():
            if 'mapping_pose' not in inspect.signature(slam.update).parameters:
                # New controller maintains a separate true-pose map. Execute its
                # actual mapping/selection statements with an observing mapper.
                source = (root / 'controllers/explorer/explorer.py').read_text()
                tree = ast.parse(source)
                nodes = list(ast.walk(tree))
                update = next(n for n in nodes if isinstance(n, ast.If)
                              and any(isinstance(c, ast.Call) and ast.unparse(c.func) == 'reference_mapper.update' for c in ast.walk(n))
                              and 'reference_mapper is not None' in ast.unparse(n.test))
                selection = next(n for n in nodes if isinstance(n, ast.Assign) and any(ast.unparse(t) == 'navigation_map' for t in n.targets))
                from robot.slam.mapping import OccupancyGridMapper
                mapper = OccupancyGridMapper()
                captured = []
                original = mapper.update
                def observe(scan, pose):
                    captured.append(pose)
                    return original(scan, pose)
                mapper.update = observe
                from types import SimpleNamespace
                target = Pose(1., 1., .2)
                estimated_map = object()
                namespace = dict(reference_mapper=mapper, step=1, map_interval=3, scan=scan,
                                 true_pose=target, cfg=cfg, estimate=SimpleNamespace(map=estimated_map))
                cfg.USE_TRUE_POSE = True
                exec(compile(ast.Module(body=[update, selection], type_ignores=[]), '<mapping-route>', 'exec'), namespace)
                assert captured == [target] and namespace['navigation_map'] is mapper.map
                cfg.USE_TRUE_POSE = False
                exec(compile(ast.Module(body=[selection], type_ignores=[]), '<mapping-route>', 'exec'), namespace)
                assert namespace['navigation_map'] is estimated_map
                return
            captured = []
            original = slam.mapper.update
            def capture(scan, pose, *args, **kwargs):
                captured.append(pose)
                return original(scan, pose, *args, **kwargs)
            slam.mapper.update = capture
            target = Pose(1., 1., .2)
            for _ in range(max(3, int(getattr(cfg, 'MAP_UPDATE_INTERVAL', 3)))):
                result = slam.update(OdometryDelta(0., 0.), scan, mapping_pose=target)
                assert isinstance(result, SlamOutput)
            assert captured and all(p == target for p in captured), 'true pose did not reach mapper'
        try:
            check('three ordinary SLAM updates', normal_update)
            check('true-pose argument reaches map construction', true_mapping)
        finally:
            slam.close()
    print('PRACTICE_CHECK_JSON=' + json.dumps(dict(passed=checks, failures=failures,
        scan_quality_field='scan_match_quality' in Uncertainty.__dataclass_fields__)))
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
