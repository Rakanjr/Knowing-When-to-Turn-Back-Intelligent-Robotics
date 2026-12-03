"""Run the final comparison in Webots: every office x seeds 0-9 for the versions given.

usage (from the repo root):
  python team/rakan/final_runs/run_final.py ours --ref final-candidate-2            # 40 runs
  python team/rakan/final_runs/run_final.py baseline true --ref final-candidate-2   # 80 runs

  version: baseline (fixed reserve) | ours (uncertainty reserve) | true (baseline with the true pose)

The code comes from `git archive REF`, never from the working copy, and is run exactly as tagged:
only RESERVE_MODE is set per version (the robot reads the true pose from --pose-source). At most 2
Webots run at once. Results go to results/final/<version>/ (git-ignored), one line per run in
summary.jsonl. Run it again after a crash and it carries on: finished runs are skipped whatever the
robot did (a failed run is a result, never rerun it); only runs where Webots gave no result run again.
Webots path: set WEBOTS if it isn't /Applications/Webots.app/Contents/MacOS/webots.
"""
import argparse, csv, glob, io, json, math, os, re, shutil, subprocess, tarfile, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
WEBOTS = os.environ.get("WEBOTS", "/Applications/Webots.app/Contents/MacOS/webots")
OFFICES = ("small", "medium", "large", "large_low")
SEEDS = range(10)            # final seeds only; 100-104 were for tuning
MAX_PARALLEL = 2
WALL_LIMIT_S = 40 * 60
SIM_SECONDS = 1800


def export(ref, dest):
    data = subprocess.check_output(["git", "-C", str(ROOT), "archive", ref, "robot", "controllers", "team", "worlds"])
    tarfile.open(fileobj=io.BytesIO(data)).extractall(dest)


def prepare(batch, code, office, seed, version):
    name = f"{office}-{seed}-{version}"
    job = batch / name
    shutil.rmtree(job, ignore_errors=True)
    for part in ("robot", "controllers", "team"):
        shutil.copytree(code / part, job / part, ignore=shutil.ignore_patterns("__pycache__"))
    (job / "worlds" / "truth").mkdir(parents=True)
    shutil.copy2(code / "worlds" / "truth" / f"gen_{office}_seed{seed}.npz", job / "worlds" / "truth")
    cfg = (job / "robot/config.py").read_text()
    mode = '"uncertainty"' if version == "ours" else '"fixed"'   # true = the baseline with the true pose
    cfg, n = re.subn(r"^RESERVE_MODE = .*$", f"RESERVE_MODE = {mode}", cfg, count=1, flags=re.M)
    assert n == 1, "no RESERVE_MODE in config.py"
    (job / "robot/config.py").write_text(cfg)
    world = (code / "worlds" / f"gen_{office}_seed{seed}.wbt").read_text()
    marker = f'"--seed={seed}"'
    assert marker in world, f"gen_{office}_seed{seed}.wbt has no {marker}"
    options = [f"--pose-source={'true' if version == 'true' else 'slam'}", f"--seconds={SIM_SECONDS}",
               "--quit-when-done", "--compare-maps", "--no-map-view"]
    world = world.replace(marker, marker + "".join(f'\n    "{o}"' for o in options), 1)
    (job / "worlds" / f"gen_{office}_seed{seed}.wbt").write_text(world)
    return dict(job=name, office=office, seed=seed, version=version, path=job)


def summarise(item):
    job, row = item["path"], {k: item[k] for k in ("job", "office", "seed", "version")}
    try:
        r = list(csv.DictReader(open(job / "results/runs.csv")))[-1]
        q = list(csv.DictReader(open(sorted(job.glob("results/slam_quality_*.csv"))[-1])))
    except (FileNotFoundError, IndexError):
        return dict(row, verdict="no_result")
    f = lambda k: np.array([float(x[k]) for x in q])
    err, std = f("error_m"), f("pos_std_m")
    true_home = math.hypot(float(q[-1]["true_x"]), float(q[-1]["true_y"]))
    latest = sorted(glob.glob(str(job / "results/comparison_*/latest.json")))
    coverage = json.load(open(latest[-1]))["reference_coverage" if item["version"] == "true" else "slam_coverage"] if latest else None
    first_return = next((l for l in open(job / "console.log", errors="ignore") if "state=return" in l), "")
    m = re.search(r"t=\s*([\d.]+)s.*battery=\s*([\d.]+)", first_return)
    row.update(outcome=r["outcome"], sim_time=float(r["sim_time_s"]), battery_left=float(r["final_level"]),
               coverage=coverage and round(coverage, 4), true_home_m=round(true_home, 3),
               turned_back_s=m and float(m.group(1)), battery_at_turn_back=m and float(m.group(2)),
               distance_m=float(r["distance_m"]),
               # A true-pose robot drives on the true pose: SLAM's side estimate is not its error.
               mean_pose_error_m=None if item["version"] == "true" else round(float(err.mean()), 3),
               max_pose_error_m=None if item["version"] == "true" else round(float(err.max()), 3),
               uncertainty_max_m=round(float(std.max()), 3),
               tracking_lost=round(float(np.mean([x["tracking_ok"] != "True" for x in q])), 4))
    # Docked means within 0.25 m of the real charger; reporting docking further away is a SLAM failure.
    row["verdict"] = ("verified_docked" if r["outcome"] == "docked" and true_home <= 0.25 else
                      "false_docking" if r["outcome"] == "docked" else r["outcome"])
    row["actual_docking"] = row["verdict"] == "verified_docked"
    return row


def run(batch, item):
    world = item["path"] / "worlds" / f"gen_{item['office']}_seed{item['seed']}.wbt"
    start = time.time()
    with open(item["path"] / "console.log", "w") as log:
        p = subprocess.Popen([WEBOTS, "--batch", "--mode=fast", "--no-rendering", "--minimize",
                              "--stdout", "--stderr", str(world)], cwd=item["path"], stdout=log,
                             stderr=subprocess.STDOUT)
        try:
            p.wait(timeout=WALL_LIMIT_S)
        except subprocess.TimeoutExpired:
            p.terminate(); p.wait()
    row = dict(summarise(item), wall_s=round(time.time() - start))
    with open(batch / "summary.jsonl", "a") as f:
        f.write(json.dumps(row) + "\n")
    print(json.dumps(row), flush=True)


def main():
    a = argparse.ArgumentParser()
    a.add_argument("versions", nargs="+", choices=("baseline", "ours", "true"))
    a.add_argument("--ref", required=True, help="git tag to test, e.g. final-candidate-2")
    args = a.parse_args()
    ref = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", args.ref + "^{commit}"], text=True).strip()
    for version in args.versions:
        batch = ROOT / "results" / "final" / version
        batch.mkdir(parents=True, exist_ok=True)
        code = batch / "code"
        if (batch / "ref.txt").exists():
            assert (batch / "ref.txt").read_text().strip() == ref, \
                f"{batch} was started with another version of the code: use a fresh results folder"
        else:
            shutil.rmtree(code, ignore_errors=True)
            export(ref, code)
            (batch / "ref.txt").write_text(ref + "\n")
        # A run with no result means Webots itself crashed, not the robot: drop it so it runs again.
        rows = []
        if (batch / "summary.jsonl").exists():
            rows = [l for l in open(batch / "summary.jsonl") if l.strip() and json.loads(l)["verdict"] != "no_result"]
            (batch / "summary.jsonl").write_text("".join(rows))
        done = {json.loads(l)["job"] for l in rows}
        items = [prepare(batch, code, o, s, version) for o in OFFICES for s in SEEDS
                 if f"{o}-{s}-{version}" not in done]
        print(f"{version}: {len(done)} runs already done, {len(items)} to run", flush=True)
        with ThreadPoolExecutor(MAX_PARALLEL) as ex:
            list(ex.map(lambda it: run(batch, it), items))
        print("DONE", version, flush=True)


if __name__ == "__main__":
    main()
