"""Independently remeasure pose errors, including the long-tail failures."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from jobs import FEATURES, MAPS, check_plan, jobs, key, validate_capture, compare
from report import table


def from_ledger(folder, gt):
    # Rebuild camera-to-world poses from the UE estimation ledger. Only the
    # requested pose ledger contains ground truth. Unregistered frames stay NaN.
    poses = np.full((100, 3, 4), np.nan)
    known = {row[0]: i for i, row in enumerate(gt)}
    for row in compare.rows(folder / "registered_poses_ue.txt"):
        i = known.pop(row[0])
        x, y, z, pitch, yaw, roll = map(float, row[1:])
        ue = np.eye(4)
        ue[:3, 3] = x, y, z
        ue[:3, :3] = compare.eulerToRotmatUE(roll, pitch, yaw)
        poses[i] = compare.ueTwcToStandard(ue)[:3]
    return poses


def audit_folder(folder, fif=False):
    if fif:
        ue, axes = compare.check_poses(folder, folder)
        motion = compare.motion(axes)
    else:
        ue, motion = check_plan(folder)
    gt = validate_capture(folder / "rendering", ue)
    poses = from_ledger(folder, gt)
    good = np.isfinite(poses).all(axis=(1, 2))
    truth = np.array([row[1:] for row in gt], dtype=float)
    rcw = Rotation.from_quat(truth[:, [1, 2, 3, 0]])
    centers = -rcw.inv().apply(truth[:, 4:])
    np.testing.assert_allclose(centers, np.loadtxt(folder / "stamped_Twc.txt")[:, [4, 8, 12]],
                               atol=1e-5, rtol=0)
    errors = np.full((len(gt), 2), np.nan)
    if good.any():
        errors[good, 0] = np.linalg.norm(poses[good, :, 3] - centers[good], axis=1)
        delta = rcw[good] * Rotation.from_matrix(poses[good, :, :3])
        errors[good, 1] = np.degrees(delta.magnitude())
    recorded = np.array([row[1:3] for row in compare.rows(folder / "pose_errors.txt")], float)
    np.testing.assert_allclose(errors, recorded, rtol=1e-9, atol=1e-6)
    stats = json.loads((folder / "checked.json").read_text())
    for k, v in {**compare.metrics(errors), **motion}.items():
        if v == "":
            assert stats[k] == ""
        else:
            np.testing.assert_allclose(stats[k], v, rtol=1e-9, atol=1e-6)
    hashes = [hashlib.sha256((folder / "rendering/images" / row[0]).read_bytes()).digest() for row in gt]
    valid = errors[good]
    details = dict(batch=key(folder), distinct_png=len(set(hashes)), estimates=len(valid),
                   wrong_5m_10deg=int(np.sum((valid[:, 0] >= 5) | (valid[:, 1] >= 10))),
                   median_m=np.median(valid[:, 0]) if len(valid) else "",
                   median_deg=np.median(valid[:, 1]) if len(valid) else "",
                   max_m=np.max(valid[:, 0]) if len(valid) else "",
                   max_deg=np.max(valid[:, 1]) if len(valid) else "")
    return details, poses, truth


def fif_jobs(root):
    for feature in FEATURES:
        run = root / "fif" / (feature + "_r1_a30")
        for method in ("fif_gp_det", "fif_gp_det_pitch"):
            yield run / "traj_opt_xyz/warehouse_mid/warehouse_mid_none" / method


def main(root, partial, fif=False):
    out = root / "report"
    archive, checks, queries, metrics = {}, [], [], []
    for folder in fif_jobs(root) if fif else jobs(root):
        if not (folder / "checked.json").exists():
            if partial:
                continue
            raise RuntimeError("Outstanding batch " + key(folder))
        details, poses, truth = audit_folder(folder, fif)
        checks.append(details)
        if fif:
            feature, dataset = folder.parents[3].name.split("_", 1)
            info = dict(features=feature, dataset=dataset, route=folder.parents[1].name, method=folder.name)
            trace = np.loadtxt(folder / "stamped_Twc.txt")
            primary = root / (feature + "_" + dataset) / folder.parent.relative_to(folder.parents[3])
            fixed = np.loadtxt(primary / "optimized_depthmap/stamped_Twc.txt")
            np.testing.assert_allclose(trace[:, 0], fixed[:, 0], rtol=0, atol=1e-8)
            separation = np.linalg.norm((trace - fixed)[:, [4, 8, 12]], axis=1)
            archive[key(folder)] = trace
            scores = json.loads((folder / "checked.json").read_text())
            metrics.append(dict(**info, **scores, mean_separation_m=separation.mean(),
                                max_separation_m=separation.max()))
            for i, row in enumerate(compare.rows(folder / "pose_errors.txt")):
                queries.append(dict(**info, sample=i, translation_m=row[1], rotation_deg=row[2],
                                    separation_m=separation[i]))
        archive[key(folder) + "-Twc"] = poses
        archive[key(folder) + "-ground-truth-Tcw"] = truth
        if (folder / "estimates").exists():
            data = [json.loads((folder / "estimates" / f"{i:05d}.json").read_text()) for i in range(100)]
            archive[key(folder) + "-support"] = np.array([
                (r["keypoints"], r["correspondences"], r["inliers"]) for r in data])
    if fif:
        table(out, "fif_queries.csv", queries)
        table(out, "fif_metrics.csv", metrics)
    else:
        landmarks = {}
        for f in FEATURES:
            for ds in MAPS:
                name = f + "_" + ds
                landmarks[name] = np.loadtxt(root / name / "pivot_landmarks/points3D.txt",
                                             usecols=(1, 2, 3), dtype=np.float32)
        np.savez_compressed(out / "landmarks.npz", **landmarks)
    prefix = "fif_" if fif else ""
    table(out, prefix + "audit.csv", checks)
    np.savez_compressed(out / (prefix + "localizations.npz"), **archive)
    print("Audited", len(checks), "batches and", sum(r["estimates"] for r in checks), "estimates.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--partial", action="store_true")
    parser.add_argument("--fif", action="store_true", help="Audit the separate time-aligned GP-D runs")
    args = parser.parse_args()
    main(args.root.resolve(), args.partial, args.fif)
