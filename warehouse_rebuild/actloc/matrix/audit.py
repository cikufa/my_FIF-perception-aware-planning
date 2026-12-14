"""Independently remeasure pose errors, including the long-tail failures."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from jobs import check_plan, jobs, key, validate_capture, compare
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


def audit_folder(folder):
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


def main(root, partial):
    out = root / "report"
    archive, checks = {}, []
    for folder in jobs(root):
        if not (folder / "checked.json").exists():
            if partial:
                continue
            raise RuntimeError("Outstanding batch " + key(folder))
        details, poses, truth = audit_folder(folder)
        checks.append(details)
        archive[key(folder) + "-Twc"] = poses
        archive[key(folder) + "-ground-truth-Tcw"] = truth
        if (folder / "estimates").exists():
            data = [json.loads((folder / "estimates" / f"{i:05d}.json").read_text()) for i in range(100)]
            archive[key(folder) + "-support"] = np.array([
                (r["keypoints"], r["correspondences"], r["inliers"]) for r in data])
    table(out, "audit.csv", checks)
    np.savez_compressed(out / "localizations.npz", **archive)
    print("Audited", len(checks), "batches and", sum(r["estimates"] for r in checks), "estimates.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--partial", action="store_true")
    args = parser.parse_args()
    main(args.root.resolve(), args.partial)
