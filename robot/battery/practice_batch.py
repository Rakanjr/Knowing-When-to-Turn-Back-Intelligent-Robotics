"""Prepare/check/run isolated practice batches. Never runs evaluation seeds.

Default `run` only displays the plan. Pass --execute to launch Webots.
No production settings, README files, Git branches or remote refs are edited.
"""
import argparse
import ast
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import zipfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
MODES = {'fixed': ('fixed', False), 'adaptive': ('uncertainty', False), 'truepose': ('uncertainty', True)}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate(seeds, presets, scale, base, gain, fixed_reserve=None):
    if not seeds or len(set(seeds)) != len(seeds) or any(s not in range(100, 105) for s in seeds):
        raise ValueError('Only unique practice seeds 100-104 are allowed; never seeds 0-9.')
    if not presets or any(p not in ('small', 'medium', 'large', 'large_low') for p in presets):
        raise ValueError('Unknown practice preset')
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('Drain multiplier must be finite and positive')
    if any(x is not None and (not math.isfinite(x) or x < 0) for x in (base, gain, fixed_reserve)):
        raise ValueError('Reserve candidates must be finite and non-negative')


def instrument(source):
    """Insert observation calls using AST, refusing ambiguous controller shapes."""
    tree = ast.parse(source)
    main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    counts = {'init': 0, 'update': 0, 'finish': 0}
    class Observer(ast.NodeTransformer):
        def visit_Assign(self, node):
            if not isinstance(node.value, ast.Call):
                return node
            call = ast.unparse(node.value.func)
            names = [ast.unparse(n) for n in node.targets]
            if call == 'Battery' and names == ['battery']:
                counts['init'] += 1
                return [node, *ast.parse('_practice_trace = Trace(ROOT, cfg)').body]
            if call == 'battery.update' and names == ['status']:
                counts['update'] += 1
                if len(node.value.args) != 5 or node.value.keywords:
                    raise ValueError('Review changed battery.update arguments')
                travel = ast.unparse(node.value.args[0])
                route = ast.unparse(node.value.args[2])
                truth = 'read_true_pose(self_node)' if 'def read_true_pose(' in source else 'true_pose'
                code = f'_practice_trace.record(t, status, plan, estimate.uncertainty, {truth}, estimate.pose, {travel}, battery, energy_route_m={route})'
                return [node, *ast.parse(code).body]
            return node
        def visit_Expr(self, node):
            if isinstance(node.value, ast.Call) and ast.unparse(node.value.func) == 'save_result':
                counts['finish'] += 1
                return [*ast.parse('_practice_trace.finish(result)').body, node]
            return node
    Observer().visit(main)
    if counts != {'init': 1, 'update': 1, 'finish': 1}:
        raise ValueError(f'Controller changed or duplicates found; review instrumentation: {counts}')
    tree.body.insert(tree.body.index(main), ast.parse('from robot.battery.practice_probe import Trace').body[0])
    ast.fix_missing_locations(tree)
    return ast.unparse(tree) + '\n'


def structural_issues(root):
    problems = []
    for filename in ('robot/slam/slam.py', 'robot/slam/localisation.py'):
        tree = ast.parse((root / filename).read_text(encoding='utf-8'))
        for cls in (n for n in tree.body if isinstance(n, ast.ClassDef)):
            seen = set()
            for fn in (n for n in cls.body if isinstance(n, ast.FunctionDef)):
                if fn.name in seen:
                    problems.append(f'{filename}:{fn.lineno}: duplicate method {fn.name}')
                seen.add(fn.name)
                if fn.name == 'update_with_particles' and not any(isinstance(n, ast.Return) for n in ast.walk(fn)):
                    problems.append(f'{filename}:{fn.lineno}: missing SLAM output return')
                if fn.name == 'update_weights':
                    for i, stmt in enumerate(fn.body[:-1]):
                        if isinstance(stmt, ast.Return):
                            problems.append(f'{filename}:{stmt.lineno}: unconditional return before remaining scan scoring code')
    return problems


def constants(root):
    code = "import runpy,json; c=runpy.run_path('robot/config.py'); print(json.dumps({k:v for k,v in c.items() if k.isupper()}))"
    result = subprocess.check_output([sys.executable, '-B', '-c', code], cwd=root, text=True)
    return json.loads(result)



def prepare(args):
    validate(args.seeds, args.presets, args.drain_scale, args.base, args.gain, args.fixed_reserve)
    output = args.batch.resolve()
    if output.exists():
        raise ValueError('Batch directory already exists; refusing to overwrite evidence')
    revision = subprocess.check_output(['git', '-C', str(REPO), 'rev-parse', '--verify', args.ref + '^{commit}'], text=True).strip()
    archive = subprocess.check_output(['git', '-C', str(REPO), 'archive', '--format=zip', revision])
    output.mkdir(parents=True)
    source = output / 'source'
    source.mkdir()
    with zipfile.ZipFile(io.BytesIO(archive)) as zipped:
        for member in zipped.infolist():
            if not (source / member.filename).resolve().is_relative_to(source):
                raise ValueError('Unsafe archive path')
        zipped.extractall(source)
    cfg = constants(source)
    missing = [f'gen_{preset}_seed{seed}.wbt' for preset in args.presets for seed in args.seeds
               if not (source / 'worlds' / f'gen_{preset}_seed{seed}.wbt').is_file()]
    if missing:
        raise ValueError(f'Source snapshot lacks generated practice worlds: {missing}. Source retained for inspection; no jobs prepared.')
    jobs = []
    for preset in args.presets:
        for seed in args.seeds:
            for mode in args.modes:
                folder = output / f'{preset}-{seed}-{mode}'
                folder.mkdir()
                for name in ('robot', 'controllers'):
                    shutil.copytree(source / name, folder / name, ignore=shutil.ignore_patterns('__pycache__'))
                world_name = f'gen_{preset}_seed{seed}.wbt'
                original_world = source / 'worlds' / world_name
                world_text = original_world.read_text(encoding='utf-8')
                if world_text.count('WorldInfo {') != 1:
                    raise ValueError('WorldInfo shape changed; review physics seed injection')
                if re.search(r'\brandomSeed\s+', world_text):
                    world_text = re.sub(r'\brandomSeed\s+-?\d+', f'randomSeed {seed}', world_text)
                else:
                    world_text = world_text.replace('WorldInfo {', f'WorldInfo {{\n  randomSeed {seed}', 1)
                (folder / 'worlds').mkdir()
                world = folder / 'worlds' / world_name
                world.write_text(world_text, encoding='utf-8')
                overrides = dict(PRESET=preset, SEED=seed, RESERVE_MODE=MODES[mode][0], USE_TRUE_POSE=MODES[mode][1],
                    QUIT_WHEN_DONE=True, RESULTS_FILE='results/runs.csv',
                    DRAIN_PER_METRE=cfg['DRAIN_PER_METRE'] * args.drain_scale,
                    DRAIN_PER_SECOND=cfg['DRAIN_PER_SECOND'] * args.drain_scale)
                if args.fixed_reserve is not None:
                    overrides['FIXED_RESERVE'] = args.fixed_reserve
                if args.base is not None:
                    overrides['UNCERTAINTY_BASE_RESERVE'] = args.base
                if args.gain is not None:
                    overrides['UNCERTAINTY_GAIN'] = args.gain
                controller = folder / 'controllers/explorer/explorer.py'
                body = instrument(controller.read_text(encoding='utf-8'))
                controller.with_name('explorer_body.py').write_text(body, encoding='utf-8')
                shutil.copy2(HERE / 'practice_runtime.py', controller)
                shutil.copy2(HERE / 'practice_probe.py', folder / 'robot/battery/practice_probe.py')
                write_json(folder / 'practice-settings.json', dict(seed=seed, overrides=overrides, controller_args=['--no-map-view'] if '--no-map-view' in body else []))
                jobs.append(dict(id=folder.name, mode=mode, seed=seed, preset=preset,
                    world=world.relative_to(output).as_posix(), original_world_sha256=sha(original_world), world_sha256=sha(world), overrides=overrides,
                    files_sha256={p.relative_to(folder).as_posix(): sha(p) for p in
                        [*folder.rglob('*.py'), folder / 'practice-settings.json', world]}))
    write_json(output / 'manifest.json', dict(source_commit=revision, source_ref=args.ref, jobs=jobs,
        drain_multiplier=args.drain_scale, purpose='Practice only; no final evaluation claims',
        source_sha256={p.relative_to(source).as_posix(): sha(p) for directory in ('robot', 'controllers')
                       for p in (source / directory).rglob('*.py')},
        tools_sha256={p.name: sha(p) for p in HERE.glob('practice_*.py')},
        modifications=['observation-only AST instrumentation', 'runtime configuration overrides',
                       'NumPy and Webots physics seeds set to practice seed', 'deferred GUI map rendering']))
    print(f'Prepared {len(jobs)} isolated practice jobs at {output}; no simulations started.')


def check_batch(batch):
    manifest = json.loads((batch / 'manifest.json').read_text())
    source = batch / 'source'
    issues = structural_issues(source)
    for name, digest in manifest.get('source_sha256', {}).items():
        path = (source / name).resolve()
        if not path.is_relative_to(source.resolve()) or not path.is_file() or sha(path) != digest:
            issues.append(f'Source snapshot changed: {name}')
    for job in manifest.get('jobs', []):
        validate([job['seed']], [job['preset']], manifest['drain_multiplier'], None, None)
        if job['mode'] not in MODES or job['id'] != f"{job['preset']}-{job['seed']}-{job['mode']}":
            raise ValueError('Invalid job identifier in manifest')
        folder = (batch / job['id']).resolve()
        for name, digest in job.get('files_sha256', {}).items():
            path = (folder / name).resolve()
            if not path.is_relative_to(folder) or not path.is_file() or sha(path) != digest:
                issues.append(f"Prepared input changed: {job['id']}/{name}")
    result = dict(source_commit=manifest['source_commit'], structural_failures=issues)
    if not issues:
        completed = subprocess.run([sys.executable, '-B', str(HERE / 'practice_check.py'), str(source)], capture_output=True, text=True, timeout=120, encoding='utf-8')
        prefix = 'PRACTICE_CHECK_JSON='
        lines = [s[len(prefix):] for s in completed.stdout.splitlines() if s.startswith(prefix)]
        result['runtime'] = json.loads(lines[-1]) if lines else dict(passed=[], failures=[completed.stderr or 'Smoke check did not report results'])
    result['ready'] = not issues and not result.get('runtime', {}).get('failures', [])
    write_json(batch / 'preflight.json', result)
    return result


def run_batch(args):
    batch = args.batch.resolve()
    manifest = json.loads((batch / 'manifest.json').read_text())
    if not args.execute:
        print(f"Dry run: {len(manifest['jobs'])} jobs, source {manifest['source_commit']}. Pass --execute after team fixes and review.")
        return
    if not args.webots or not args.webots.is_file():
        raise ValueError('Provide an existing --webots executable')
    if not math.isfinite(args.wall_timeout) or args.wall_timeout <= 0 or not 1024 <= args.port <= 65535:
        raise ValueError('Require positive finite wall timeout and port 1024-65535')
    preflight = check_batch(batch)
    if not preflight['ready']:
        raise ValueError('Preflight failed; see preflight.json. No simulations started.')
    for index, job in enumerate(manifest['jobs']):
        folder = batch / job['id']
        if (folder / 'execution.json').exists():
            continue  # Preserve completed/error results; create a new batch to retry.
        if (folder / 'console.log').exists() or (folder / 'results').exists():
            raise ValueError(f"Partial evidence found for {job['id']}; create a new batch, do not overwrite")
        env = dict(os.environ, PYTHONIOENCODING='utf-8', PYTHONUNBUFFERED='1')
        command = [str(args.webots.resolve()), '--batch', '--mode=fast', '--no-rendering', '--minimize', '--stdout', '--stderr', f'--port={args.port}', str(batch / job['world'])]
        started = time.time()
        timed_out = False
        with (folder / 'console.log').open('w', encoding='utf-8') as log:
            process = subprocess.Popen(command, cwd=folder, env=env, stdout=log, stderr=subprocess.STDOUT)
            try:
                code = process.wait(timeout=args.wall_timeout)
            except (subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
                if os.name == 'nt':
                    subprocess.run(['taskkill', '/PID', str(process.pid), '/T', '/F'], capture_output=True)
                else:
                    process.terminate()
                code = process.wait()
                timed_out = isinstance(exc, subprocess.TimeoutExpired)
                write_json(folder / 'execution.json', dict(exit_code=code, wall_seconds=time.time()-started,
                    wall_timeout=timed_out, interrupted=not timed_out))
                if not timed_out:
                    raise
        write_json(folder / 'execution.json', dict(exit_code=code, wall_seconds=time.time()-started, wall_timeout=timed_out))
        print(f"Finished {index+1}/{len(manifest['jobs'])}: {job['id']}, exit={code}", flush=True)


def summarize(batch):
    manifest = json.loads((batch / 'manifest.json').read_text())
    rows = []
    for job in manifest['jobs']:
        folder = batch / job['id']
        path = folder / 'results/battery_summary.json'
        row = dict(job=job['id'], status='not_run', outcome=None, classification=None, first_return_s=None,
                   final_charge=None, true_home_m=None, coverage=None, return_phase_consumption=None, return_trigger=None, predicted_return_cost=None, reserve_at_return=None)
        execution = folder / 'execution.json'
        if execution.exists():
            row['status'] = 'error_or_incomplete'
        if path.exists():
            data = json.loads(path.read_text())
            row.update(status='completed', outcome=data['result']['outcome'], classification=data['classification'],
                       first_return_s=data['first_return']['time_s'] if data['first_return'] else None,
                       final_charge=data['result']['final_level'], true_home_m=data['last_trace'].get('true_home_m'),
                       coverage=data['result'].get('coverage'), return_phase_consumption=data.get('return_phase_consumption'))
            first = data.get('first_return')
            if first:
                row['return_trigger'] = 'exploration_done' if first['exploration_done'] else 'energy_or_missing_route'
                row['predicted_return_cost'] = first['predicted_cost']
                row['reserve_at_return'] = first['reserve']
            execution_data = json.loads(execution.read_text()) if execution.exists() else {}
            if not execution.exists() or execution_data['exit_code'] != 0 or execution_data.get('wall_timeout') or execution_data.get('interrupted'):
                row['status'] = 'error_or_incomplete'
        elif (folder / 'console.log').exists() and not execution.exists():
            row['status'] = 'running_or_interrupted'
        rows.append(row)
    write_json(batch / 'summary.json', rows)
    with (batch / 'summary.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(rows, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('--batch', type=Path, required=True)
    p.add_argument('--ref', default='origin/development')
    p.add_argument('--seeds', nargs='+', type=int, default=list(range(100, 105)))
    p.add_argument('--presets', nargs='+', default=['small'])
    p.add_argument('--modes', nargs='+', choices=MODES, default=list(MODES))
    p.add_argument('--drain-scale', type=float, default=1.0)
    p.add_argument('--fixed-reserve', type=float, help='Baseline reserve override; independent of adaptive base/gain.')
    p.add_argument('--base', type=float)
    p.add_argument('--gain', type=float)
    for action in ('check', 'summarize', 'run'):
        p = sub.add_parser(action)
        p.add_argument('--batch', type=Path, required=True)
        if action == 'run':
            p.add_argument('--execute', action='store_true')
            p.add_argument('--webots', type=Path)
            p.add_argument('--port', type=int, default=1240)
            p.add_argument('--wall-timeout', type=float, default=3600., help='Real seconds allowed per job; stopped jobs remain recorded as incomplete.')
    args = parser.parse_args()
    if args.action == 'prepare':
        prepare(args)
    elif args.action == 'check':
        result = check_batch(args.batch.resolve())
        print(json.dumps(result, indent=2))
        return 0 if result['ready'] else 2
    elif args.action == 'run':
        run_batch(args)
    else:
        summarize(args.batch.resolve())
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        print(f'Practice batch stopped: {exc}', file=sys.stderr)
        raise SystemExit(2)
