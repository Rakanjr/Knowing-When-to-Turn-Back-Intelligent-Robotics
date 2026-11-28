"""Tests of practice-data isolation and outcome reporting, without Webots."""
import ast
import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from robot.battery.practice_batch import instrument, structural_issues, summarize, validate, run_batch
from robot.battery.practice_probe import Trace, classify


CONTROLLER = '''
def main():
    battery = Battery()
    while True:
        status = battery.update(moved, dt, plan.route_home_m, estimate.uncertainty, pose)
        if done:
            break
    save_result(result)
'''


class PracticeChecks(unittest.TestCase):
    def test_failed_preflight_never_launches_webots(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'manifest.json').write_text('{"jobs": []}')
            args = SimpleNamespace(batch=root, execute=True, webots=Path(sys.executable), wall_timeout=60., port=1240)
            with patch('robot.battery.practice_batch.check_batch', return_value={'ready': False}), patch('robot.battery.practice_batch.subprocess.Popen') as launch:
                with self.assertRaises(ValueError):
                    run_batch(args)
                launch.assert_not_called()

    def test_rejects_evaluation_and_duplicate_seeds(self):
        for seeds in ([0], [9, 100], [100, 100], [], [105]):
            with self.subTest(seeds=seeds), self.assertRaises(ValueError):
                validate(seeds, ['small'], 1.5, 2, 10)
        validate(list(range(100, 105)), ['small', 'large_low'], 1.5, 2, 10)

    def test_rejects_invalid_numeric_settings(self):
        for scale, base, gain in ((0, 2, 10), (math.inf, 2, 10), (1.5, math.nan, 10), (1.5, 2, -1)):
            with self.subTest(scale=scale, base=base, gain=gain), self.assertRaises(ValueError):
                validate([100], ['small'], scale, base, gain)

    def test_instrumentation_keeps_one_battery_update(self):
        result = instrument(CONTROLLER)
        calls = [ast.unparse(n.func) for n in ast.walk(ast.parse(result)) if isinstance(n, ast.Call)]
        self.assertEqual(calls.count('battery.update'), 1)
        self.assertEqual(calls.count('_practice_trace.record'), 1)
        self.assertEqual(calls.count('_practice_trace.finish'), 1)

    def test_duplicate_updates_stop_preparation(self):
        duplicate = CONTROLLER.replace('        if done:', '        status = battery.update(moved, dt, plan.route_home_m, estimate.uncertainty, pose)\n        if done:')
        with self.assertRaises(ValueError):
            instrument(duplicate)

    def test_flags_three_known_slam_integration_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'robot/slam').mkdir(parents=True)
            (root / 'robot/slam/slam.py').write_text('class Slam:\n def update(self): pass\n def update(self): pass\n def update_with_particles(self): pass\n')
            (root / 'robot/slam/localisation.py').write_text('class PF:\n def update_weights(self):\n  if False: pass\n  return\n  score = 1\n')
            issues = structural_issues(root)
            self.assertEqual(len(issues), 3)

    def test_physical_docking_boundary_and_false_docking(self):
        self.assertEqual(classify('docked', True, .25, .25), 'verified_docked')
        self.assertEqual(classify('docked', True, .251, .25), 'false_docking')
        self.assertEqual(classify('docked', True, None, .25), 'docking_unverified')
        self.assertEqual(classify('docked', True, math.nan, .25), 'docking_unverified')

    def test_failure_categories_keep_phase_distinction(self):
        self.assertEqual(classify('dead', True, 3., .25), 'depleted_during_return')
        self.assertEqual(classify('dead', False, 3., .25), 'depleted_before_return')
        self.assertEqual(classify('timeout', True, 3., .25), 'timeout_during_return')
        self.assertEqual(classify('timeout', False, 3., .25), 'timeout_before_return')

    def test_trace_preserves_first_return_and_missing_coverage(self):
        from robot.interfaces import BatteryState, Pose
        with tempfile.TemporaryDirectory() as tmp:
            cfg = SimpleNamespace(CHARGER_X=0., CHARGER_Y=0., DOCK_RADIUS_M=.25)
            trace = Trace(tmp, cfg)
            plan = SimpleNamespace(route_home_m=3., exploration_done=False)
            uncertainty = SimpleNamespace(position_std=.1)
            battery = SimpleNamespace(needed_to_get_home=lambda length: 2.55)
            for t, state, level in ((1., BatteryState.RETURN, 7.), (2., BatteryState.RETURN, 6.), (3., BatteryState.DOCKED, 5.)):
                trace.record(t, SimpleNamespace(state=state, level=level, reserve=5.), plan, uncertainty, Pose(2., 0., 0.), Pose(0., 0., 0.), .1, battery)
            trace.finish(SimpleNamespace(outcome='docked', coverage=None))
            data = json.loads((Path(tmp) / 'results/battery_summary.json').read_text())
            self.assertEqual(data['first_return']['time_s'], 1.)
            self.assertEqual(data['return_phase_consumption'], 2.)
            self.assertEqual(data['classification'], 'false_docking')
            self.assertIsNone(data['result']['coverage'])

    def test_summary_keeps_errors_and_unrun_jobs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'manifest.json').write_text(json.dumps({'jobs': [{'id': 'failed'}, {'id': 'pending'}]}))
            (root / 'failed').mkdir()
            (root / 'failed/execution.json').write_text('{"exit_code": 1}')
            with contextlib.redirect_stdout(io.StringIO()):
                summarize(root)
            rows = json.loads((root / 'summary.json').read_text())
            self.assertEqual([r['status'] for r in rows], ['error_or_incomplete', 'not_run'])
            self.assertTrue(all(r['coverage'] is None for r in rows))


if __name__ == '__main__':
    unittest.main()
