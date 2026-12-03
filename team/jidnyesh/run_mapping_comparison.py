"""Run paired SLAM/reference mapping in an isolated Webots project."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--preset", default="small",
                        choices=("small", "medium", "large", "large_low"))
    parser.add_argument("--seed", type=int, default=100)
    parser.add_argument("--pose-source", choices=("slam", "true"), default="slam")
    parser.add_argument("--seconds", type=float, default=1800.)
    parser.add_argument("--no-map-view", action="store_true")
    parser.add_argument("--record-scans", action="store_true")
    parser.add_argument("--tracking-fault", choices=("blackout", "pose_jump"),
                        help="Opt-in simulation-only tracking recovery validation")
    parser.add_argument("--fault-at", type=float, default=20.)
    parser.add_argument("--fault-seconds", type=float, default=30.)
    parser.add_argument("--compare-maps", action="store_true",
                        help="Enable a separate ground-truth evaluator")
    parser.add_argument("--webots", type=Path, default=Path(
        os.environ.get("WEBOTS_HOME", r"C:\Program Files\Webots"))
        / "msys64/mingw64/bin/webots.exe")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    if args.tracking_fault and (args.pose_source != "slam" or args.fault_at < 0 or args.fault_seconds <= 0):
        parser.error("Fault validation needs SLAM navigation, nonnegative --fault-at and positive --fault-seconds")
    name = f"gen_{args.preset}_seed{args.seed}.wbt"
    source = ROOT / "worlds" / name
    if not source.is_file():
        parser.error(f"World is missing: {source}")
    project_name = f"{source.stem}_{args.pose_source}" + (f"_{args.tracking_fault}" if args.tracking_fault else "")
    project = ROOT / "results" / "mapping_runs" / project_name
    worlds = project / "worlds"
    controller = project / "controllers" / "explorer"
    worlds.mkdir(parents=True, exist_ok=True)
    controller.mkdir(parents=True, exist_ok=True)
    entry = ROOT / "controllers" / "explorer" / "explorer.py"
    bootstrap = "import runpy, sys\nsys.path.insert(0, " + repr(str(ROOT)) + ")\n"
    if args.tracking_fault:
        bootstrap += ("from team.jidnyesh.tracking_faults import install\ninstall("
                      + repr(args.tracking_fault) + ", " + repr(args.fault_at) + ", "
                      + repr(args.fault_seconds) + ")\n")
    bootstrap += "runpy.run_path(" + repr(str(entry)) + ", run_name='__main__')\n"
    (controller / "explorer.py").write_text(bootstrap, encoding="utf-8")
    options = [f"--pose-source={args.pose_source}",
               f"--seconds={args.seconds}", "--quit-when-done"]
    if args.record_scans:
        options.append("--record-scans")
    if args.compare_maps:
        options.append("--compare-maps")
    if args.no_map_view:
        options.append("--no-map-view")
    marker = f'"--seed={args.seed}"'
    text = source.read_text(encoding="utf-8")
    if marker not in text:
        parser.error("World does not declare the expected seed argument")
    text = text.replace(marker, marker + "".join(f'\n    "{option}"' for option in options), 1)
    target = worlds / name
    target.write_text(text, encoding="utf-8")
    command = [str(args.webots), "--batch", "--mode=fast", "--stdout", "--stderr"]
    if args.no_map_view:
        command.append("--no-rendering")
    return subprocess.call(command + [str(target)], cwd=ROOT)


if __name__ == "__main__":
    sys.exit(main())
