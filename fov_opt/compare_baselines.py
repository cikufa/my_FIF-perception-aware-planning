#!/usr/bin/env python3
"""Compare warehouse results at matching timestamps and measure joint path offsets.

Pass one or more matrix roots. By default compare PIVOT with all available
methods in each group. --baselines selects method folder names, for example
fif_joint, fif_pitch, fif_decoupled, fif or individual names. Use --pivot optimized_depthmap
for older matrices. Use --plans-only before running localization.
"""
import argparse
from collections import defaultdict
import csv
import json
import os
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "warehouse_rebuild"))
from fif_variants import JOINT, MODE, OBJECTIVE, expand


def write(path, records):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def timings(folder):
    # A recaptured batch can link to its original planning directory.
    folder = (folder / "stamped_Twc.txt").resolve().parent
    result = dict(solver_ms="", gradient_ms="", logger_ms="", preprocess_inference_ms="",
                  prefilter_ms="", cache_ms="", preprocess_ms="", optimization_ms="",
                  retrieval_ms="", submap_filter_ms="", total_ms="", process_ms="")
    path = folder / "optimization_timing.csv"
    if path.exists():
        with path.open() as stream:
            row = next(csv.DictReader(stream))
        result["prefilter_ms"] = float(row["occlusion_prefilter_ms"])
        result["cache_ms"] = float(row["cache_ms"]) if "cache_ms" in row else ""
        result["preprocess_ms"] = result["prefilter_ms"] + (result["cache_ms"] or 0)
        result["optimization_ms"] = float(row["optimization_core_ms"])
        for key in ("retrieval_ms", "submap_filter_ms"):
            if key in row:
                result[key] = float(row[key])
        result["total_ms"] = float(row["total_measured_ms"])
        if (folder / "settings.json").exists():
            result["process_ms"] = 1000 * json.loads((folder / "settings.json").read_text())["process_s"]
    for name in ("actloc.json", "fif.json"):
        if (folder / name).exists():
            info = json.loads((folder / name).read_text())
            result["total_ms"] = 1000 * info["pointing_s"]
            if "preprocess_inference_s" in info:
                result["preprocess_inference_ms"] = 1000 * info["preprocess_inference_s"]
    solver = folder / "ceres_summary.yaml"
    if solver.exists() and folder.name in JOINT:
        import yaml
        timing = yaml.safe_load(solver.read_text())
        for name, key in (("solver_ms", "total_time"), ("gradient_ms", "time_grad_eval"),
                          ("logger_ms", "custom_logger_time")):
            if key in timing:
                result[name] = 1000 * timing[key]
    return result


def inliers(folder, names, valid):
    # COLMAP adds each query keypoint at most once from the absolute pose
    # inlier mask. Count the accepted 2D-3D observations in the final model.
    if (folder / "estimates").exists():
        return [json.loads((folder / "estimates" / (Path(n).stem + ".json")).read_text())["inliers"]
                if ok else 0 for n, ok in zip(names, valid)]
    reference = folder.parents[3] / "reference"
    model = reference / (folder.parents[1].name + "_" + folder.name + "_path_yaw_sparse/images.bin")
    if not model.exists():
        return [""] * len(names)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "act_map_exp/colmap_scripts"))
    from utils.colmap_read_model import read_images_binary
    images = read_images_binary(str(model))
    counts = {im.name: int((im.point3D_ids >= 0).sum()) for im in images.values()}
    relative = os.path.relpath(folder / "rendering/images", reference / "images")
    keys = [os.path.join(relative, name) for name in names]
    if [k in counts for k in keys] != valid.tolist():
        raise ValueError("Registration ledger disagrees with model in " + str(folder))
    return [counts.get(k, 0) for k in keys]


def mean(values):
    return float(np.mean(values)) if len(values) and values[0] != "" else ""


def summarize(folder, group, reference, plans_only):
    raw = np.loadtxt(folder / "stamped_Twc.txt", ndmin=2)
    if raw.shape != (len(reference), 17) or not np.isfinite(raw).all():
        raise ValueError("Invalid trajectory in " + str(folder))
    np.testing.assert_allclose(raw[:, 0], reference[:, 0], rtol=0, atol=1e-9)
    cols = [4, 8, 12]
    joint = folder.name in JOINT
    if not joint:
        np.testing.assert_allclose(raw[:, cols], reference[:, cols], rtol=0, atol=1e-5)
    separation = np.linalg.norm(raw[:, cols] - reference[:, cols], axis=1)
    axes = raw[:, [3, 7, 11]]
    norm = np.linalg.norm(axes, axis=1)
    np.testing.assert_allclose(norm, 1, atol=1e-5, rtol=0)
    axes /= norm[:, None]
    step = np.degrees(np.arccos(np.clip((axes[1:]*axes[:-1]).sum(axis=1), -1, 1)))
    config_path = folder.parents[4] / "experiment.json"
    experiment = json.loads(config_path.read_text()) if config_path.is_file() else {}
    planning_feature = experiment.get("planning_feature", "")
    if folder.name in MODE:
        planning_feature = "sift"
    elif folder.name == "no_info":
        planning_feature = "none"
    elif planning_feature == "matched":
        planning_feature = group[0]
    info = dict(features=group[0], planning_feature=planning_feature,
                dataset=group[1], route=group[2], method=folder.name,
                fif_mode=MODE.get(folder.name, ""), fif_objective=OBJECTIVE.get(folder.name, ""),
                comparison="whole_trajectory" if joint else "fixed_center",
                source=str(folder.absolute()))
    visible = [""] * len(raw)
    path = folder / "waypoints.csv"
    if path.exists():
        with path.open() as f:
            rows = list(csv.DictReader(f))
        if [int(r["sample"]) for r in rows] != list(range(len(raw))):
            raise ValueError("Waypoint ledger mismatch in " + str(folder))
        visible = [int(r["visible"]) for r in rows]
    summary = dict(**info, total=len(raw), mean_separation_m=float(separation.mean()),
                   max_separation_m=float(separation.max()), mean_visible=mean(visible), mean_step_deg=mean(step),
                   max_step_deg=float(step.max()), total_step_deg=float(step.sum()), **timings(folder))
    if plans_only:
        return summary, []
    names = [f"{i:05d}.png" for i in range(len(raw))]
    path = folder / "pose_errors.txt"
    if not path.exists():
        raise ValueError(f"Missing {path}. Select evaluated methods or use --plans-only.")
    with path.open() as stream:
        errors = np.array([line.split()[:3] for line in stream
                           if line.strip() and not line.lstrip().startswith("#")])
    if list(errors[:, 0]) != names:
        raise ValueError("Missing, reordered or subsampled queries in " + str(folder))
    te, re = errors[:, 1:].astype(float).T
    valid = np.isfinite(te) & np.isfinite(re)
    if not np.array_equal(~valid, np.isnan(te) & np.isnan(re)):
        raise ValueError("Invalid failure markers")
    matches = inliers(folder, names, valid)
    summary.update(registered=int(valid.sum()), failed=int((~valid).sum()),
                   failure_rate=float((~valid).mean()), recall=float(valid.mean()),
                   success_0_1m_1deg=float(((te < .1) & (re < 1)).mean()),
                   success_0_25m_2deg=float(((te < .25) & (re < 2)).mean()),
                   success_0_5m_5deg=float(((te < .5) & (re < 5)).mean()),
                   success_5m_10deg=float(((te < 5) & (re < 10)).mean()),
                   mean_translation_m=mean(te[valid].tolist()), mean_rotation_deg=mean(re[valid].tolist()),
                   mean_inliers=mean(matches),
                   registered_mean_inliers=mean([m for m, ok in zip(matches, valid) if ok]))
    for metric, values in (("translation_m", te[valid]), ("rotation_deg", re[valid])):
        summary["median_" + metric] = float(np.median(values)) if len(values) else ""
        summary["p95_" + metric] = float(np.percentile(values, 95)) if len(values) else ""
        summary["rmse_" + metric] = float(np.sqrt(np.mean(values**2))) if len(values) else ""
    queries = [dict(**info, sample=i, time_s=t, separation_m=separation[i],
                    registered=int(valid[i]), translation_m=te[i],
                    rotation_deg=re[i], inliers=matches[i], visible=visible[i],
                    step_deg=step[i-1] if i else "") for i, t in enumerate(raw[:, 0])]
    return summary, queries


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("roots", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pivot")
    parser.add_argument("--baselines", nargs="+", help="Folder names or all (default)")
    parser.add_argument("--datasets", nargs="+")
    parser.add_argument("--features", nargs="+")
    parser.add_argument("--routes", nargs="+", help="Route suffixes, e.g. mid top")
    parser.add_argument("--plans-only", action="store_true")
    args = parser.parse_args()
    if len(args.roots) == 1 and (args.roots[0] / "experiment.json").exists():
        config = json.loads((args.roots[0] / "experiment.json").read_text())
        if args.pivot is None:
            args.pivot = config["pivot"]
        if args.baselines is None or args.baselines == ["all"]:
            args.baselines = config["baselines"]
        if not args.features:
            args.features = config["features"]
        if not args.datasets:
            args.datasets = config["datasets"]
        if not args.routes:
            args.routes = config["routes"]
    args.pivot = args.pivot or "pivot"
    args.features = args.features or ["sift"]
    if args.baselines == ["all"]:
        args.baselines = None
    elif args.baselines:
        try:
            args.baselines = expand(args.baselines)
        except ValueError as error:
            parser.error(str(error))
    groups = defaultdict(dict)
    for root in args.roots:
        if not root.is_dir():
            parser.error("Missing run root " + str(root))
        for file in sorted(root.glob("*/traj_opt_xyz/warehouse_*/*_none/*/stamped_Twc.txt")):
            folder = file.parent
            feature, _, ds = folder.parents[3].name.partition("_")
            route = folder.parents[1].name[len("warehouse_"):]
            if (feature not in args.features or (args.datasets and ds not in args.datasets)
                    or (args.routes and route not in args.routes)):
                continue
            if args.baselines and folder.name not in [args.pivot, *args.baselines]:
                continue
            methods = groups[feature, ds, route]
            if folder.name in methods:
                parser.error(f"Duplicate {folder.name} in {methods[folder.name]} and {folder}")
            methods[folder.name] = folder
    if args.datasets and args.routes:
        for feature in args.features:
            for ds in args.datasets:
                for route in args.routes:
                    if args.pivot not in groups.get((feature, ds, route), {}):
                        parser.error(f"Missing {args.pivot} for {feature} {ds} {route}")
    summaries, queries = [], []
    for group, methods in sorted(groups.items()):
        if args.pivot not in methods:
            if args.baselines:
                parser.error(f"Missing {args.pivot} for {group}")
            continue
        selected = args.baselines or sorted(set(methods) - {args.pivot})
        if not selected or args.pivot in selected or len(selected) != len(set(selected)):
            parser.error(f"Select distinct baselines for {group} alongside {args.pivot}")
        missing = set(selected) - methods.keys()
        if missing:
            parser.error(f"Missing {sorted(missing)} for {group}")
        reference = np.loadtxt(methods[args.pivot] / "stamped_Twc.txt", ndmin=2)
        if len(reference) < 2 or not np.isfinite(reference).all() or np.any(np.diff(reference[:, 0]) <= 0):
            raise ValueError(f"Invalid reference times for {group}")
        for name in [args.pivot, *selected]:
            summary, rows = summarize(methods[name], group, reference, args.plans_only)
            if not args.plans_only:
                if name == args.pivot:
                    pivot = summary
                summary["recall_delta_pp"] = (summary["recall"] - pivot["recall"]) * 100
            summaries.append(summary)
            queries.extend(rows)
    if not summaries:
        parser.error("No matching PIVOT groups found. Check --pivot, --features and run roots.")
    args.output.mkdir(parents=True, exist_ok=True)
    write(args.output / ("planning.csv" if args.plans_only else "metrics.csv"), summaries)
    if queries:
        write(args.output / "queries.csv", queries)
    print(f"Wrote {len(summaries)} summaries and {len(queries)} queries to {args.output}")


if __name__ == "__main__":
    main()
