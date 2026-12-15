"""Plan one warehouse experiment with PIVOT and a chosen subset of six baselines.

Run from the configured FIF checkout. --dry-run prints the selection without
loading a planner, starting ROS, staging assets, or creating an output folder.
"""
import argparse
from contextlib import closing
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from time import perf_counter

import numpy as np

from compare_baselines import BASELINES, JOINT

REPO = Path(__file__).resolve().parents[1]
WAREHOUSE = REPO / "warehouse_rebuild"
sys.path[:0] = [str(WAREHOUSE), str(WAREHOUSE / "pointing"), str(WAREHOUSE / "actloc/matrix")]
from jobs import FEATURES, MAPS, ROUTES, check_plan
from prepare_run import joint_selection

CATALOGUE = REPO / "act_map_exp/params/quad_traj_opt/warehouse"
PC = ("pc_trace", "pc_logdet")
ACTLOC = ("actloc", "actloc_single")
FIF_PINS = {
    "fif_gp_det": "3cb32d75bb7091a5e1effa165573a04fe39c2a26",
    "fif_gp_det_pitch": "1c77fe36b8088e0e370e65ac11e0341d4b0b8543",
    "fif_pointing": "0c317cf1f286bc1481fead36bc9e73df27e3e986",
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Fresh experiment directory")
    parser.add_argument("--baselines", nargs="+", choices=(*BASELINES, "actloc_single", "all"),
                        required=True, help="all selects the six primary baselines, including ActLoc Multi")
    parser.add_argument("--pivot", choices=("native", "yaw-pitch", "multistart"), required=True)
    parser.add_argument("--visibility", choices=("depthmap", "none"), default="depthmap")
    parser.add_argument("--features", nargs="+", choices=FEATURES, default=["sift"])
    parser.add_argument("--datasets", nargs="+", choices=MAPS, default=["r1_a30"])
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=["mid"])
    parser.add_argument("--matrix", type=Path, default=REPO / "act_map_exp/trace_actloc/matrix")
    parser.add_argument("--xyz", type=Path, help="Alternate xyz-only trajectory tree")
    parser.add_argument("--starts", type=int, choices=range(1, 7), default=3)
    parser.add_argument("--sigma", type=float, default=1.)
    parser.add_argument("--epsilon", type=float, default=1e-6)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    if args.baselines == ["all"]:
        args.baselines = list(BASELINES)
    elif "all" in args.baselines:
        parser.error("Use all by itself or list individual policies.")
    for items in (args.baselines, args.routes, args.datasets, args.features):
        if len(set(items)) != len(items):
            parser.error("Duplicate selection in " + str(items))
    if args.pivot == "multistart" and args.visibility != "depthmap":
        parser.error("The multistart implementation requires depthmap.")
    if not all(np.isfinite(x) and x > 0 for x in (args.sigma, args.epsilon)):
        parser.error("Expected positive finite sigma and epsilon.")
    args.matrix = args.matrix.resolve()
    args.xyz = (args.xyz or args.matrix / "sift_r1_a30/traj_opt").resolve()
    args.output = args.output.resolve()
    return args


def provenance(repo):
    revision = subprocess.check_output(["git", "-C", repo, "rev-parse", "HEAD"], text=True).strip()
    diff = subprocess.check_output(["git", "-C", repo, "diff", "HEAD", "--", "*.py", "*.sh",
                                    "*.cpp", "*.h", "*.inc", "*.yaml", "*.patch"])
    return dict(commit=revision, tracked_source_diff_sha256=hashlib.sha256(diff).hexdigest() if diff else None)


def plan_joint(root, dataset, method, routes):
    directory = root / "joint" / dataset / method
    directory.mkdir(parents=True)
    names = ["warehouse_" + route for route in routes]
    joint_selection(directory, CATALOGUE, names, ["gp_det"], method == "fif_gp_det_pitch", force_joint=True)
    command = [REPO.parent / "tools/warehouse-bionic", "bash", WAREHOUSE / "pointing/plan_joint.sh",
               dataset, directory]
    with (directory / "planner.log").open("w") as log:
        subprocess.run(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
    return directory / "planned"


def plan(args, config):
    import run as pointing
    from pc import plan as pc

    root = args.output
    paths = pointing.stage(root, args.matrix, args.xyz, args.routes, args.datasets, args.features)
    (root / "experiment.json").write_text(json.dumps(config, indent=2) + "\n")
    settings = root / "pointing.json"
    metadata = json.loads(settings.read_text())
    metadata["pivot_mode"] = args.pivot
    settings.write_text(json.dumps(metadata, indent=2) + "\n")
    env = {k: v for k, v in os.environ.items() if not k.startswith(("FOV_OPT_", "PC_"))}
    lib = REPO.parent / "tools/bionic-root/usr/lib"
    env["LD_LIBRARY_PATH"] = f"{lib}/x86_64-linux-gnu:{lib}"
    selected = args.baselines
    learned = [name for name in selected if name in ACTLOC]
    if learned:
        model, backend = pointing.load_actloc()
    jobs = []
    for dataset in args.datasets:
        runs = [root / (feature + "_" + dataset) for feature in args.features]
        # The GP field is SIFT-derived. Plan once per map and reuse the exact
        # trajectory across localizers, even when SuperPoint is requested alone.
        for method in JOINT:
            if method in selected:
                plans = plan_joint(root, dataset, method, args.routes)
                for path in paths:
                    route = path.parent.name
                    for run in runs:
                        shutil.copytree(plans / route / (route + "_gp_det"),
                                        run / "traj_opt_xyz" / path / method)
        if "fif_pointing" in selected:
            with closing(pointing.fif.Field(dataset, env)) as field:
                for path in paths:
                    source = runs[0] / "traj_opt_xyz" / path
                    pointing.fif.plan(field, np.loadtxt(source / "stamped_Twc.txt"), source / "fif_pointing")
                    for run in runs[1:]:
                        shutil.copytree(source / "fif_pointing", run / "traj_opt_xyz" / path / "fif_pointing")
        for run in runs:
            sources = [run / "traj_opt_xyz" / path for path in paths]
            if args.pivot != "multistart":
                pointing.pivot(run, sources, args.visibility, env, yaw_pitch_only=args.pivot == "yaw-pitch")
            if learned:
                pointing.learned(run, sources, model, backend, learned)
            for source in sources:
                methods = [config["pivot"], *selected]
                masks = [pc.plan(source, method, args) for method in methods if method in (*PC, "pivot")]
                if masks and (not masks[0] or len(set(masks)) != 1):
                    raise ValueError("Inconsistent retained landmarks at " + str(source))
                for method in methods:
                    check_plan(source / method)
                    jobs.append(str((source / method).relative_to(root)))
    return jobs


def main():
    args = parse_args()
    pivot = "pivot" if args.pivot == "multistart" else "optimized_" + args.visibility
    config = dict(pivot=pivot, pivot_mode=args.pivot, baselines=args.baselines,
                  datasets=args.datasets, routes=args.routes, features=args.features,
                  matrix=str(args.matrix), xyz=str(args.xyz), starts=args.starts,
                  sigma=args.sigma, epsilon=args.epsilon,
                  fif_history={name: FIF_PINS[name] for name in args.baselines if name in FIF_PINS},
                  command=sys.argv)
    if args.pivot != "multistart" and set(PC).intersection(args.baselines):
        print(f"PC uses depth, {args.starts} starts and zero continuity. "
              "Choose --pivot multistart for the matched objective comparison.", file=sys.stderr)
    if args.dry_run:
        print(json.dumps(config, indent=2))
        return
    if args.output.exists():
        raise FileExistsError("Choose a new run directory: " + str(args.output))
    if Path(os.environ.get("FIF_REPO", "/")).resolve() != REPO:
        raise RuntimeError("Source ~/fov_ws/warehouse.env for this checkout first.")
    config["source"] = {"fif": provenance(REPO), "pivot": provenance(os.environ["PIVOT_REPO"])}
    start = perf_counter()
    jobs = plan(args, config)
    config["planning_with_staging_s"] = perf_counter() - start
    (args.output / "experiment.json").write_text(json.dumps(config, indent=2) + "\n")
    # Publish the evaluation queue only once every selected plan is complete.
    queue = args.output / "jobs.json"
    tmp = queue.with_suffix(".tmp")
    tmp.write_text(json.dumps(jobs, indent=2) + "\n")
    tmp.replace(queue)
    print(f"Prepared {len(jobs)} batches in {queue}")


if __name__ == "__main__":
    main()
