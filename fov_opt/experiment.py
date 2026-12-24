"""Plan one warehouse experiment with PIVOT and selected warehouse baselines.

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

REPO = Path(__file__).resolve().parents[1]
WAREHOUSE = REPO / "warehouse_rebuild"
sys.path[:0] = [str(WAREHOUSE), str(WAREHOUSE / "pointing"), str(WAREHOUSE / "actloc/matrix")]
from fif_variants import BASELINES, GROUPS, MODE, MODES, NODES, OBJECTIVE, PATEL, PINS, expand, layer_path
from jobs import FEATURES, MAPS, ROUTES as ARCHIVE_ROUTES, check_plan
from prepare_run import joint_selection, plan_selection, read_yaml

ROUTES = (*ARCHIVE_ROUTES, "smallU", "bigU")

CATALOGUE = REPO / "act_map_exp/params/quad_traj_opt/warehouse"
PC = ("pc_trace", "pc_logdet")
ACTLOC = ("actloc", "actloc_single")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="Fresh experiment directory")
    parser.add_argument("--baselines", nargs="+", choices=(*BASELINES, "actloc_single", *PATEL, "no_info", *GROUPS),
                        required=True, help="fif selects all 18 FIF variants. all also includes "
                        "ActLoc Multi and both matched PC methods. all-supported adds ActLoc Single, "
                        "both Patel variants and No Info. fif_decoupled_yaw_pitch "
                        "selects the six fixed-center yaw/pitch variants.")
    parser.add_argument("--pivot", choices=("native", "multistart"), required=True)
    parser.add_argument("--visibility", choices=("depthmap", "none"), default="depthmap")
    parser.add_argument("--features", nargs="+", choices=FEATURES, default=["sift"],
                        help="Localization frontends to prepare (one or both).")
    parser.add_argument("--planning-feature", choices=("matched", *FEATURES), default="matched",
                        help="Landmark source for PIVOT and map-dependent baselines. "
                        "Matched uses each localizer's map; a fixed feature shares its plans across localizers.")
    parser.add_argument("--datasets", nargs="+", choices=MAPS, default=list(MAPS))
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=list(ROUTES))
    parser.add_argument("--matrix", type=Path, default=REPO / "act_map_exp/trace_actloc/matrix")
    parser.add_argument("--xyz", type=Path, help="Complete alternate xyz-only tree for selected routes")
    parser.add_argument("--starts", type=int, choices=range(1, 7), default=3)
    parser.add_argument("--sigma", type=float, default=1.)
    parser.add_argument("--epsilon", type=float, default=1e-6)
    parser.add_argument("--patel-keyframes", type=int, default=5,
                        help="Number of nearest mapping cameras, including the closest (default 5)")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    try:
        args.baselines = expand(args.baselines)
    except ValueError as error:
        parser.error(str(error))
    for items in (args.routes, args.datasets, args.features):
        if len(set(items)) != len(items):
            parser.error("Duplicate selection in " + str(items))
    if args.pivot == "multistart" and args.visibility != "depthmap":
        parser.error("The multistart implementation requires depthmap.")
    if args.patel_keyframes < 1:
        parser.error("--patel-keyframes must be positive.")
    if "patel_centroid_occ" in args.baselines and args.visibility != "depthmap":
        parser.error("Patel-Centroid-OCC requires the shared PIVOT depthmap mask.")
    if not all(np.isfinite(x) and x > 0 for x in (args.sigma, args.epsilon)):
        parser.error("Expected positive finite sigma and epsilon.")
    args.matrix = args.matrix.resolve()
    args.allow_catalogue_xyz = args.xyz is None
    args.xyz = (args.xyz or args.matrix / "sift_r1_a30/traj_opt").resolve()
    args.output = args.output.resolve()
    return args


def provenance(repo):
    revision = subprocess.check_output(["git", "-C", repo, "rev-parse", "HEAD"], text=True).strip()
    diff = subprocess.check_output(["git", "-C", repo, "diff", "HEAD", "--", "*.py", "*.sh",
                                    "*.cpp", "*.h", "*.inc", "*.yaml", "*.patch"])
    return dict(commit=revision, tracked_source_diff_sha256=hashlib.sha256(diff).hexdigest() if diff else None)


def route_path(route):
    name = "warehouse_" + route
    return Path(name) / (name + "_none")


def describe(args):
    """Resolve the cross product without loading fields or invoking any planner."""
    pivot = "pivot" if args.pivot == "multistart" else "optimized_" + args.visibility
    fif = {name: dict(mode=MODE[name], objective=OBJECTIVE[name], history=PINS[MODE[name]])
           for name in args.baselines if name in MODE}
    for item in fif.values():
        obj = item["objective"]
        if item["mode"] == "fif_decoupled":
            item.update(translation="shared_xyz", optimized_angles=["yaw", "pitch"],
                        roll="zero", endpoints="fixed_forward",
                        visibility="depth_view_camera" if obj.startswith("pc_") else "prebuilt_field")
        item["layers"] = {ds: str(layer_path(REPO / "act_map_exp/exp_data", ds, obj))
                          for ds in args.datasets}
    generate = []
    inputs = {}
    for route in args.routes:
        path = route_path(route) / "stamped_Twc.txt"
        source = args.xyz / path
        # The archived seven paths stay immutable. Never silently replace a
        # missing path in an explicit --xyz tree with a different planner.
        if args.allow_catalogue_xyz and route not in ARCHIVE_ROUTES and not source.exists():
            generate.append(route)
            source = args.output / "translation/planned" / path
        inputs[route] = str(source)
    nodes = {NODES[item["objective"]] for item in fif.values() if item["mode"] != "fif_decoupled"}
    if generate or "no_info" in args.baselines:
        nodes.add("gp_info")
    groups = len(args.routes) * len(args.datasets) * len(args.features)
    batches = groups * (1 + len(args.baselines))
    config = dict(pivot=pivot, pivot_mode=args.pivot, pivot_export="world_z_zero_roll",
                  baselines=args.baselines,
                  datasets=args.datasets, routes=args.routes, features=args.features,
                  planning_feature=args.planning_feature,
                  matrix=str(args.matrix), xyz=str(args.xyz), xyz_inputs=inputs, generate_xyz=generate,
                  ros_nodes=sorted(nodes), starts=args.starts, sigma=args.sigma, epsilon=args.epsilon,
                  fif_history={name: item["history"] for name, item in fif.items()}, fif=fif,
                  coverage=dict(fif_batches=groups * len(fif), pivot_batches=groups,
                                total_batches=batches, total_queries=100 * batches), command=sys.argv)
    patel = [m for m in args.baselines if m in PATEL]
    if patel:
        policy = WAREHOUSE / "pointing/patel.py"
        config["patel"] = dict(keyframes=args.patel_keyframes, neighborhood="nearest_xyz",
                               policy_sha256=hashlib.sha256(policy.read_bytes()).hexdigest(),
                               mask_source=pivot if "patel_centroid_occ" in patel else None)
        config["coverage"]["patel_batches"] = groups * len(patel)
    return config


def run_ros(directory, dataset, nodes):
    command = [REPO.parent / "tools/warehouse-bionic", "bash", WAREHOUSE / "pointing/plan_joint.sh",
               dataset, directory, *sorted(set(nodes))]
    with (directory / "planner.log").open("w") as log:
        subprocess.run(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, check=True)
    return directory / "planned"


def prepare_xyz(root, config):
    inputs = {route: Path(path) for route, path in config["xyz_inputs"].items()}
    for route, path in inputs.items():
        if route not in config["generate_xyz"] and not path.is_file():
            raise FileNotFoundError(path)
    if config["generate_xyz"]:
        directory = root / "translation"
        directory.mkdir()
        names = ["warehouse_" + route for route in config["generate_xyz"]]
        plan_selection(directory / "plan_variants.yaml", CATALOGUE, names, ["none"], "_xyz_only")
        # Position-only uses the common ESDF. Load one requested map just once.
        run_ros(directory, config["datasets"][0], ["gp_info"])
    return inputs


def plan_joint(root, dataset, mode, objectives, routes):
    directory = root / "joint" / dataset / mode
    directory.mkdir(parents=True)
    names = ["warehouse_" + route for route in routes]
    joint_selection(directory, CATALOGUE, names, objectives, mode == "fif_pitch", force_joint=True)
    nodes = []
    for obj in objectives:
        variation = read_yaml(CATALOGUE / "variations" / (obj + ".yaml"))
        node = NODES[obj] if obj != "none" else "gp_info"
        if variation["type"] != obj or variation["node"] != "quad_traj_opt_" + node:
            raise ValueError("Unexpected FIF variation or ROS node for " + obj)
        nodes.append(node)
    return run_ros(directory, dataset, nodes)


def expected_jobs(config):
    return [str(Path(feature + "_" + dataset) / "traj_opt_xyz" / route_path(route) / method)
            for dataset in config["datasets"] for feature in config["features"]
            for route in config["routes"] for method in [config["pivot"], *config["baselines"]]]


def plan(args, config):
    import run as pointing
    from pc import plan as pc

    root = args.output
    root.mkdir(parents=True)
    (root / "experiment.json").write_text(json.dumps(config, indent=2) + "\n")
    inputs = prepare_xyz(root, config)
    planning_features = args.features if args.planning_feature == "matched" else [args.planning_feature]
    staged_features = list(dict.fromkeys([*args.features, *planning_features]))
    paths = pointing.stage(root, args.matrix, args.xyz, args.routes, args.datasets, staged_features,
                           xyz_inputs=inputs, fields=config["fif"])
    settings = root / "pointing.json"
    metadata = json.loads(settings.read_text())
    metadata.update(pivot_mode=args.pivot, xyz_inputs=config["xyz_inputs"],
                    planning_feature=args.planning_feature)
    settings.write_text(json.dumps(metadata, indent=2) + "\n")
    env = {k: v for k, v in os.environ.items() if not k.startswith(("FOV_OPT_", "PC_"))}
    lib = REPO.parent / "tools/bionic-root/usr/lib"
    env["LD_LIBRARY_PATH"] = f"{lib}/x86_64-linux-gnu:{lib}"
    selected = args.baselines
    learned = [name for name in selected if name in ACTLOC]
    centroid = [name for name in selected if name in PATEL]
    if centroid:
        import patel
    if learned:
        model, backend = pointing.load_actloc()
    jobs = []
    for dataset in args.datasets:
        runs = [root / (feature + "_" + dataset) for feature in args.features]
        # Native FIF uses the released SIFT layers for both localization frontends.
        for mode in ("fif_joint", "fif_pitch"):
            methods = {m: obj for m, obj in MODES[mode].items() if m in selected}
            if mode == "fif_joint" and "no_info" in selected:
                methods["no_info"] = "none"
            if not methods:
                continue
            plans = plan_joint(root, dataset, mode, list(methods.values()), args.routes)
            for path in paths:
                route = path.parent.name
                for method, obj in methods.items():
                    for run in runs:
                        shutil.copytree(plans / route / (route + "_" + obj),
                                        run / "traj_opt_xyz" / path / method)
        for method, obj in MODES["fif_decoupled"].items():
            if method not in selected:
                continue
            with closing(pointing.fif.Field(dataset, env, obj)) as field:
                for path in paths:
                    source = runs[0] / "traj_opt_xyz" / path
                    pointing.fif.plan(field, np.loadtxt(source / "stamped_Twc.txt"), source / method)
                    for run in runs[1:]:
                        shutil.copytree(source / method, run / "traj_opt_xyz" / path / method)
        for feature in planning_features:
            run = root / (feature + "_" + dataset)
            sources = [run / "traj_opt_xyz" / path for path in paths]
            if centroid:
                scene = patel.load_scene(run)
            if args.pivot != "multistart":
                pointing.pivot(run, sources, args.visibility, env)
            if learned:
                pointing.learned(run, sources, model, backend, learned)
            for source in sources:
                methods = [config["pivot"], *selected]
                masks = [pc.plan(source, method, args) for method in methods if method in (*PC, "pivot")]
                if masks and (not masks[0] or len(set(masks)) != 1):
                    raise ValueError("Inconsistent retained landmarks at " + str(source))
                for method in centroid:
                    patel.plan(scene, source, method, config["pivot"], args.patel_keyframes)
                if args.planning_feature != "matched":
                    for destination in runs:
                        if destination == run:
                            continue
                        target = destination / "traj_opt_xyz" / source.relative_to(run / "traj_opt_xyz")
                        for method in methods:
                            if method not in MODE and method != "no_info":
                                shutil.copytree(source / method, target / method)
        for run in runs:
            for path in paths:
                for method in [config["pivot"], *selected]:
                    folder = run / "traj_opt_xyz" / path / method
                    check_plan(folder)
                    jobs.append(str(folder.relative_to(root)))
    return jobs


def main():
    args = parse_args()
    config = describe(args)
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
    if args.pivot == "native":
        binary = REPO / ".actloc/bin/pivot_pointing"
        config["source"]["pivot"].update(binary=str(binary),
                                          binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
    start = perf_counter()
    jobs = plan(args, config)
    if jobs != expected_jobs(config) or len(set(jobs)) != config["coverage"]["total_batches"]:
        raise ValueError("Planned jobs do not match the requested comparison matrix")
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
