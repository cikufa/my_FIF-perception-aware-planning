#!/usr/bin/env python3
"""Audit paired warehouse captures and compare ActLoc with PIVOT on the same query set."""
import argparse
import csv
import json
import os
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "warehouse_rebuild"), str(ROOT / "act_map_exp/colmap_scripts")]
from check_results import rows, summarize
from my_render_ue import eulerToRotmatUE, ueTwcToStandard, ue_to_colmap_pose


def query_indices(n, limit):
    # run_planner_exp._limit_pose_list samples after planning the complete path.
    if limit <= 0 or limit >= n:
        return np.arange(n)
    if limit == 1:
        return np.array([0])
    return np.arange(limit) * (n - 1) // (limit - 1)


def check_poses(source, folder):
    raw = np.loadtxt(source / "stamped_Twc.txt", ndmin=2)
    stamped = np.loadtxt(folder / "stamped_Twc.txt", ndmin=2)
    ue = np.loadtxt(folder / "stamped_Twc_ue.txt", ndmin=2)
    if (stamped.shape != raw.shape or raw.shape[1] != 17 or ue.shape != (len(raw), 7)
            or not all(np.isfinite(a).all() for a in [raw, stamped, ue])):
        raise ValueError("Invalid or mismatched pose lists for " + str(folder))
    columns = [0, 4, 8, 12]
    np.testing.assert_allclose(stamped[:, columns], raw[:, columns], rtol=0, atol=1e-5)
    poses = stamped[:, 1:].reshape(-1, 4, 4)
    for pose, row in zip(poses, ue):
        transform = np.eye(4)
        transform[:3, :3] = eulerToRotmatUE(row[6], row[4], row[5])
        transform[:3, 3] = row[1:4]
        np.testing.assert_allclose(ueTwcToStandard(transform), pose, atol=1e-5, rtol=0)
    return ue, poses[:, :3, 2]


def check_registration(run, route, folder, queries, reference):
    from utils.colmap_read_model import read_images_binary

    registered, *_ = summarize(folder, len(queries))
    rendering = folder / "rendering"
    gt = rows(rendering / "img_name_to_colmap_Tcw.txt")
    cameras = rows(rendering / "img_nm_to_colmap_cam.txt")
    if len(cameras) != len(queries):
        raise ValueError("Incomplete calibration list")
    for i, (row, camera, pose) in enumerate(zip(gt, cameras, queries)):
        name = "{:05d}.png".format(i)
        if (row[0] != name or camera[:2] != [name, "PINHOLE"]
                or not (rendering / "images" / name).is_file()):
            raise ValueError("Unexpected query or camera at " + name)
        np.testing.assert_allclose(np.array(camera[2:], float), [640, 480, 320, 320, 320, 240])
        # my_render_ue rounds commanded angles to 0.01 degrees, then computes GT.
        qt = ue_to_colmap_pose(pose[1:4], [round(float(x), 2) for x in pose[4:]])
        actual = np.array(row[1:], float)
        if np.dot(actual[:4], qt[:4]) < 0:
            actual[:4] *= -1
        np.testing.assert_allclose(actual, qt, atol=1e-7, rtol=0)
    model = run / "reference" / (route + "_" + folder.name + "_path_yaw_sparse")
    after = read_images_binary(str(model / "images.bin"))
    if len(after) != len(reference) + registered:
        raise ValueError("Registered count disagrees with COLMAP in " + str(model))
    for idx, img in reference.items():
        if after[idx].name != img.name:
            raise ValueError("Reference image IDs changed")
        np.testing.assert_allclose(after[idx].Twc(), img.Twc(), rtol=0, atol=1e-7)
    errors = np.array([row[1:3] for row in rows(folder / "pose_errors.txt")], float)
    rel = os.path.relpath(rendering / "images", run / "reference/images")
    expected = {os.path.join(rel, row[0]) for row, error in zip(gt, errors) if np.isfinite(error[0])}
    if {img.name for i, img in after.items() if i not in reference} != expected:
        raise ValueError("COLMAP query names disagree with pose errors in " + str(model))
    return errors


def metrics(errors):
    te, re = errors.T
    valid = np.isfinite(te) & np.isfinite(re)

    def mean(values, mask):
        return float(values[mask].mean()) if mask.any() else ""

    result = dict(total=len(te), registered=int(valid.sum()), failed=int((~valid).sum()),
                  failure_rate=float((~valid).mean()), mean_translation_m=mean(te, valid),
                  mean_rotation_deg=mean(re, valid),
                  over_1m_rate=float((valid & (te > 1)).mean()),
                  over_10deg_rate=float((valid & (re > 10)).mean()))
    for distance, angle in [(0.1, 1), (0.25, 2), (0.5, 5), (5, 10)]:
        passed = valid & (te < distance) & (re < angle)
        result["success_{}m_{}deg".format(distance, angle)] = float(passed.mean())
    # ActLoc Table 2 conditions its means on the planning threshold.
    success = valid & (te < 5) & (re < 10)
    result.update(success_mean_translation_m=mean(te, success),
                  success_mean_rotation_deg=mean(re, success))
    return result


def motion(forward):
    forward = forward / np.linalg.norm(forward, axis=1, keepdims=True)
    dots = np.sum(forward[1:] * forward[:-1], axis=1)
    steps = np.degrees(np.arccos(np.clip(dots, -1, 1)))
    return dict(mean_step_deg=float(steps.mean()) if steps.size else 0.,
                max_step_deg=float(steps.max()) if steps.size else 0.)


def write_csv(path, data):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(data)
    print(path)


def compare(run, name, poses_only=False):
    cfg = yaml.safe_load((run / "trajopt_pipeline.yaml").read_text())
    if (Path(cfg["paths"]["trace_xyz"]).resolve() != run / "traj_opt_xyz"
            or Path(cfg["paths"]["base_model"]).resolve() != run / "reference"):
        raise ValueError("Stale run paths. Recreate the run with prepare_run.py.")
    settings = cfg["register_optimized"]
    flags = settings["extra_args"]
    limit = int(flags[flags.index("--max_reg_images") + 1])
    if not poses_only:
        from utils.colmap_read_model import read_images_binary

        reference = read_images_binary(str(run / "reference/sparse/0/images.bin"))
    summary, paired, pooled = [], [], []
    for route in settings["trajectories"]:
        source = run / "traj_opt_xyz" / route / (route + "_none")
        metadata = json.loads((source / name / "actloc.json").read_text())
        if metadata["dataset"] != cfg["dataset"]:
            raise ValueError("ActLoc dataset does not match run")
        indices = query_indices(metadata["samples"], limit)
        fallback = np.isin(indices, metadata["fallback_indices"])
        results = {}
        for method, folder in [("PIVOT", source / cfg["optimized_subdir"]), (name, source / name)]:
            ue, forward = check_poses(source, folder)
            if len(ue) != metadata["samples"]:
                raise ValueError("Stale ActLoc metadata")
            pointing = motion(forward)
            print(route, method, len(ue), "poses,", len(indices), "queries,", pointing)
            if poses_only:
                continue
            errors = check_registration(run, route, folder, ue[indices], reference)
            results[method] = errors
            summary.append(dict(trajectory=route, method=method, subset="all",
                                **metrics(errors), **pointing))
        if poses_only:
            continue
        for j, sample in enumerate(indices):
            paired.append(dict(trajectory=route, query=j, sample=int(sample), fallback=int(fallback[j]),
                               pivot_m=results["PIVOT"][j, 0], pivot_deg=results["PIVOT"][j, 1],
                               actloc_m=results[name][j, 0], actloc_deg=results[name][j, 1]))
        pooled.append((fallback, results))
    if poses_only:
        return
    gaps = np.concatenate([gap for gap, _ in pooled])
    combined = {method: np.concatenate([result[method] for _, result in pooled])
                for method in ("PIVOT", name)}
    both = np.isfinite(combined["PIVOT"][:, 0]) & np.isfinite(combined[name][:, 0])
    for method, errors in combined.items():
        for subset, mask in [("all", np.ones_like(gaps)), ("predicted", ~gaps), ("held", gaps),
                             ("both_registered", both), ("both_registered_no_hold", both & ~gaps)]:
            if mask.any():
                summary.append(dict(trajectory="pooled", method=method, subset=subset,
                                    **metrics(errors[mask])))
    write_csv(run / (name + "_pairs.csv"), paired)
    write_csv(run / (name + "_summary.csv"), summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--name", default="actloc")
    parser.add_argument("--poses-only", action="store_true")
    args = parser.parse_args()
    if not args.name.startswith("actloc") or not args.name.replace("_", "").isalnum():
        parser.error("Invalid ActLoc subdirectory name")
    compare(args.run.resolve(), args.name, args.poses_only)
