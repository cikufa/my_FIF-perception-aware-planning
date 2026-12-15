#!/usr/bin/env python3
"""Compare warehouse results at matching camera centers and timestamps.

Pass one or more matrix roots. By default compare PIVOT with all available
methods in each group. --baselines selects method folder names, for example
pc_trace pc_logdet actloc actloc_single fif_pointing. Use --pivot optimized_depthmap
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


def write(path, records):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def timings(folder):
    result = dict(prefilter_ms="", cache_ms="", preprocess_ms="", optimization_ms="",
                  total_ms="", process_ms="")
    path = folder / "optimization_timing.csv"
    if path.exists():
        with path.open() as stream:
            row = next(csv.DictReader(stream))
        result["prefilter_ms"] = float(row["occlusion_prefilter_ms"])
        result["cache_ms"] = float(row["cache_ms"]) if "cache_ms" in row else ""
        result["preprocess_ms"] = result["prefilter_ms"] + (result["cache_ms"] or 0)
        result["optimization_ms"] = float(row["optimization_core_ms"])
        result["total_ms"] = float(row["total_measured_ms"])
        if (folder / "settings.json").exists():
            result["process_ms"] = 1000 * json.loads((folder / "settings.json").read_text())["process_s"]
    for name in ("actloc.json", "fif.json"):
        if (folder / name).exists():
            result["total_ms"] = 1000 * json.loads((folder / name).read_text())["pointing_s"]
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
    np.testing.assert_allclose(raw[:, cols], reference[:, cols], rtol=0, atol=1e-5)
    axes = raw[:, [3, 7, 11]]
    norm = np.linalg.norm(axes, axis=1)
    np.testing.assert_allclose(norm, 1, atol=1e-5, rtol=0)
    axes /= norm[:, None]
    step = np.degrees(np.arccos(np.clip((axes[1:]*axes[:-1]).sum(axis=1), -1, 1)))
    info = dict(features=group[0], dataset=group[1], route=group[2], method=folder.name)
    visible = [""] * len(raw)
    path = folder / "waypoints.csv"
    if path.exists():
        with path.open() as f:
            rows = list(csv.DictReader(f))
        if [int(r["sample"]) for r in rows] != list(range(len(raw))):
            raise ValueError("Waypoint ledger mismatch in " + str(folder))
        visible = [int(r["visible"]) for r in rows]
    summary = dict(**info, total=len(raw), mean_visible=mean(visible), mean_step_deg=mean(step),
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
    summary.update(registered=int(valid.sum()), recall=float(valid.mean()),
                   success_0_1m_1deg=float(((te < .1) & (re < 1)).mean()),
                   success_5m_10deg=float(((te < 5) & (re < 10)).mean()),
                   mean_translation_m=mean(te[valid].tolist()), mean_rotation_deg=mean(re[valid].tolist()),
                   mean_inliers=mean(matches),
                   registered_mean_inliers=mean([m for m, ok in zip(matches, valid) if ok]))
    queries = [dict(**info, sample=i, time_s=t, registered=int(valid[i]), translation_m=te[i],
                    rotation_deg=re[i], inliers=matches[i], visible=visible[i],
                    step_deg=step[i-1] if i else "") for i, t in enumerate(raw[:, 0])]
    return summary, queries


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("roots", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pivot", default="pivot")
    parser.add_argument("--baselines", nargs="+", help="Folder names or all (default)")
    parser.add_argument("--datasets", nargs="+")
    parser.add_argument("--features", nargs="+", default=["sift"])
    parser.add_argument("--routes", nargs="+", help="Route suffixes, e.g. mid top")
    parser.add_argument("--plans-only", action="store_true")
    args = parser.parse_args()
    if args.baselines == ["all"]:
        args.baselines = None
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
    summaries, queries = [], []
    for group, methods in sorted(groups.items()):
        if args.pivot not in methods:
            continue
        selected = args.baselines or sorted(set(methods) - {args.pivot})
        if not selected or args.pivot in selected or len(selected) != len(set(selected)):
            parser.error(f"Select distinct baselines for {group} alongside {args.pivot}")
        missing = set(selected) - methods.keys()
        if missing:
            parser.error(f"Missing {sorted(missing)} for {group}")
        reference = np.loadtxt(methods[args.pivot] / "stamped_Twc.txt", ndmin=2)
        if len(reference) < 2 or np.any(np.diff(reference[:, 0]) <= 0):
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
