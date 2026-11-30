"""Observational practice telemetry; this module does not decide robot actions."""
import csv
import json
import math
from pathlib import Path


def classify(outcome, state, true_distance, radius):
    if outcome == 'docked':
        if true_distance is None or not math.isfinite(true_distance):
            return 'docking_unverified'
        return 'verified_docked' if true_distance <= radius else 'false_docking'
    if outcome == 'dead':
        return 'depleted_during_return' if state else 'depleted_before_return'
    if outcome == 'timeout':
        return 'timeout_during_return' if state else 'timeout_before_return'
    return 'error_or_incomplete'


class Trace:
    def __init__(self, root, cfg):
        self.cfg = cfg
        self.root = Path(root) / 'results'
        self.root.mkdir(exist_ok=True)
        self.file = (self.root / 'battery_trace.csv').open('w', newline='', encoding='utf-8')
        self.fields = ['time_s', 'state', 'level', 'reserve', 'route_home_m', 'predicted_cost',
                       'position_std', 'scan_match_quality', 'true_home_m', 'estimated_home_m',
                       'exploration_done', 'distance_m', 'energy_route_m']
        self.writer = csv.DictWriter(self.file, fieldnames=self.fields)
        self.writer.writeheader()
        self.first_return = None
        self.last = None
        self.distance = 0.0
        self.invalid_reserve_samples = 0

    def record(self, t, status, plan, uncertainty, true_pose, estimated_pose, moved, battery, energy_route_m=None):
        self.distance += moved
        if energy_route_m is None:
            energy_route_m = plan.route_home_m
        row = dict(time_s=t, state=status.state.value, level=status.level, reserve=status.reserve,
                   route_home_m=plan.route_home_m,
                   energy_route_m=energy_route_m,
                   predicted_cost=battery.needed_to_get_home(energy_route_m),
                   position_std=uncertainty.position_std,
                   scan_match_quality=getattr(uncertainty, 'scan_match_quality', None),
                   true_home_m=true_pose.distance_to(self.cfg.CHARGER_X, self.cfg.CHARGER_Y) if true_pose else None,
                   estimated_home_m=estimated_pose.distance_to(self.cfg.CHARGER_X, self.cfg.CHARGER_Y),
                   exploration_done=plan.exploration_done, distance_m=self.distance)
        self.writer.writerow(row)
        if not math.isfinite(status.reserve):
            self.invalid_reserve_samples += 1
        self.file.flush()
        if row['state'] == 'return' and self.first_return is None:
            self.first_return = row.copy()
        self.last = row

    def finish(self, result):
        self.file.close()
        row = self.last or {}
        summary = dict(result=result.__dict__, first_return=self.first_return, last_trace=row,
                       classification=classify(result.outcome, self.first_return is not None,
                                               row.get('true_home_m'), self.cfg.DOCK_RADIUS_M),
                       dock_radius_m=self.cfg.DOCK_RADIUS_M,
                       invalid_reserve_samples=self.invalid_reserve_samples,
                       return_phase_consumption=(self.first_return['level'] - row['level']) if self.first_return and row else None,
                       note='Return-phase consumption on a failed run is not successful-return energy. Coverage is supplied by the team controller; missing remains null.')
        def safe(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, dict):
                return {key: safe(item) for key, item in value.items()}
            return value
        (self.root / 'battery_summary.json').write_text(json.dumps(safe(summary), indent=2, allow_nan=False), encoding='utf-8')
