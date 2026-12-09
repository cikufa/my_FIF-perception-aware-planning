#!/usr/bin/env python3
"""Verify query accounting and summarize measured pose errors."""
import argparse
import csv
import math
import statistics
from pathlib import Path

import yaml


def rows(path):
    with path.open() as stream:
        return [line.split() for line in stream if line.strip() and not line.lstrip().startswith("#")]


def check_translations(source, pivot, columns):
    raw = [tuple(float(row[i]) for i in columns) for row in rows(source)]
    pointed = [tuple(float(row[i]) for i in columns) for row in rows(pivot)]
    if not raw or len(raw) != len(pointed):
        raise ValueError("Pose lists differ in sample count: {} and {}".format(source, pivot))
    for index, (first, second) in enumerate(zip(raw, pointed)):
        if not all(math.isclose(a, b, rel_tol=0, abs_tol=1e-5) for a, b in zip(first, second)):
            raise ValueError("PIVOT changed pose order or translation at sample {}".format(index))
    print("Verified {} samples in {}".format(len(raw), pivot))


def summarize(folder, expected):
    gt = rows(folder / "rendering/img_name_to_colmap_Tcw.txt")
    errors = rows(folder / "pose_errors.txt")
    names = [row[0] for row in gt]
    if (len(names) != expected or len(set(names)) != expected
            or [row[0] for row in errors] != names):
        raise ValueError("Expected one ordered pose-error row per requested image in {}".format(folder))
    estimate_rows = rows(folder / "registered_poses_ue.txt")
    estimates = {row[0] for row in estimate_rows}
    if len(estimates) != len(estimate_rows):
        raise ValueError("Duplicate registered estimate in " + str(folder))
    finite = []
    for row in errors:
        name, te, re = row[:3]
        te, re = float(te), float(re)
        if math.isfinite(te) and math.isfinite(re):
            if name not in estimates:
                raise ValueError("Missing estimate for " + name)
            finite.append((te, re))
        elif not (math.isnan(te) and math.isnan(re) and name not in estimates):
            raise ValueError("Inconsistent registration status for " + name)
    if len(estimates) != len(finite):
        raise ValueError("Registered estimate list differs from the query ledger in " + str(folder))
    valid = len(finite)
    te_mean = statistics.mean(pair[0] for pair in finite) if valid else ""
    re_mean = statistics.mean(pair[1] for pair in finite) if valid else ""
    return valid, expected, expected - valid, (expected - valid) / expected, te_mean, re_mean


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("expected", type=int)
    parser.add_argument("trajectories", nargs="+")
    args = parser.parse_args()
    config_path = args.run / "trajopt_pipeline.yaml"
    config = yaml.safe_load(config_path.read_text()) if config_path.is_file() else {}
    methods = config.get("register_variants", {}).get("variations")
    if not methods:
        methods = ["none"] if args.expected == 5 else [
            "none", "pc_det", "pc_trace", "gp_det", "gp_trace", "quad_det", "quad_trace",
        ]
    optimized_subdir = config.get("optimized_subdir", "optimized_depthmap")
    summary = []
    for traj in args.trajectories:
        xyz = args.run / "traj_opt_xyz" / traj / (traj + "_none")
        optimized = xyz / optimized_subdir
        candidates = ("stamped_Twc_ue.txt", "stamped_Twc_ue_path_yaw.txt",
                      "optimized_stamped_Twc_ue.txt", "optimized_stamped_Twc_ue_path_yaw.txt")
        pivot_poses = next((optimized / name for name in candidates
                            if (optimized / name).is_file()), None)
        if pivot_poses is None:
            raise FileNotFoundError("Missing PIVOT UE poses in " + str(optimized))
        # The native Twc files retain timestamps. The UE exporter labels rows by index,
        # and the renderer consumes those rows in order.
        check_translations(xyz / "stamped_Twc.txt", optimized / "stamped_Twc.txt", (0, 4, 8, 12))
        check_translations(xyz / "stamped_Twc_ue.txt", pivot_poses, (1, 2, 3))
        variants = args.run / "traj_opt" / traj
        for method in methods:
            summary.append((traj, method) + summarize(variants / (traj + "_" + method), args.expected))
        summary.append((traj, "PIVOT") + summarize(optimized, args.expected))
    with (args.run / "query_summary.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("trajectory", "method", "registered", "total", "failed", "failure_rate",
                         "mean_translation_m", "mean_rotation_deg"))
        writer.writerows(summary)


if __name__ == "__main__":
    main()
