"""Reconstruct scores with camera-frame bearings and audit the controlled plans."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from scipy.special import expit
from scipy.spatial.transform import Rotation


def recompute(method, config, x, points, R):
    # Reproduce native float inputs, then evaluate an independent double model.
    d = points.astype(float) - x.astype(float)
    alpha = np.deg2rad(float(config["FOV_OPT_FOV_SCHEDULE"]))
    z = (d @ R[:, 2]) / np.linalg.norm(d, axis=1)
    v = expit(float(config["FOV_OPT_KS"]) * (z - np.cos(alpha)))
    count = int((z >= np.cos(alpha)).sum())
    if method == "pivot":
        ranges = np.linalg.norm(points-x, axis=1)
        if not len(ranges):
            return 0., 0
        weights = 1 - (ranges-ranges.min()) / max(1e-6, np.ptp(ranges))
        return v @ weights, count
    # FIF (12) and (14) in the rendered camera frame. Form the complete
    # weighted Gram matrix for both PC objectives and use LU for an independent logdet.
    pc = d @ R
    lengths = np.linalg.norm(pc, axis=1)[:, None, None]
    D = np.eye(3)/lengths - pc[:, :, None]*pc[:, None, :]/lengths**3
    skew = np.cross(points[:, None, :].astype(float), np.eye(3)).transpose(0, 2, 1)
    B = np.concatenate([np.broadcast_to(-np.eye(3), skew.shape), skew], axis=2)
    J = D @ R.T @ B / float(config["PC_SIGMA"])
    F = (v[:, None, None] * (J.transpose(0, 2, 1) @ J)).sum(axis=0)
    if method == "pc_trace":
        return np.trace(F), count
    sign, score = np.linalg.slogdet(F + float(config["PC_EPSILON"])*np.eye(6))
    if sign <= 0:
        raise ValueError("Nonpositive regularized determinant")
    return score, count


def audit(root, output, localization):
    output.mkdir(exist_ok=True, parents=True)
    plans, checks, controls, estimates = {}, {}, {}, {}
    if localization:
        actloc = Path(__file__).resolve().parents[1] / "actloc"
        sys.path[:0] = [str(actloc), str(actloc / "matrix")]
        from matrix.audit import audit_folder
        from utils.colmap_read_model import read_cameras_binary, read_images_binary
    for path in json.loads((root / "jobs.json").read_text()):
        folder = root / path
        method = folder.name
        route = folder.parents[1].name
        run = folder.parents[3]
        key = "-".join((run.name, route, method))
        config = json.loads((folder / "settings.json").read_text())
        if float(config["FOV_OPT_TRAJECTORY_JACOBIAN_STEP"]) != 0 or method != config["PC_METHOD"]:
            raise ValueError("Unexpected settings")
        source = np.loadtxt(folder.parent / "stamped_Twc.txt")
        poses = np.loadtxt(folder / "stamped_Twc.txt")
        cols = [0, 4, 8, 12]
        np.testing.assert_array_equal(source[:, cols], poses[:, cols])
        R = poses[:, 1:].reshape(-1, 4, 4)[:, :3, :3]
        np.testing.assert_allclose(R, Rotation.from_matrix(R).as_matrix(), atol=1e-10)
        np.testing.assert_allclose(poses[[0, -1]][:, [3, 7, 11]],
                                   source[[0, -1]][:, [3, 7, 11]], atol=1e-6)
        xyz = run / "pivot_landmarks/points3D.txt"
        retained = folder / "occlusion_visible_indices.txt"
        points = np.loadtxt(xyz, usecols=(1, 2, 3), dtype=np.float32)
        indices = [list(map(int, r.split())) for r in retained.read_text().splitlines()
                   if r.strip() and not r.startswith("#")]
        with (folder / "waypoints.csv").open() as f:
            rows = list(csv.DictReader(f))
        if len(rows) != len(poses) or len(indices) != len(poses):
            raise ValueError("Missing samples")
        errors = []
        for i, (row, ids) in enumerate(zip(rows, indices)):
            x = source[i, [4, 8, 12]].astype(np.float32)
            if ids[0] != i or int(row["sample"]) != i or len(ids)-1 != int(row["retained"]):
                raise ValueError(f"Invalid point index at {key} {i}")
            score, count = recompute(method, config, x, points[ids[1:]], R[i])
            if count != int(row["visible"]):
                raise ValueError(f"Unexpected hard FoV count at {key} {i}")
            errors.append(abs(score-float(row["objective"]))/max(1., abs(score)))
        if not np.isfinite(errors).all() or max(errors) > 1e-5:
            raise ValueError(f"Score mismatch at {key} {np.argmax(errors)}: {max(errors)}")
        common = {k: v for k, v in config.items() if k not in ("PC_METHOD", "process_s")}
        for file in (xyz, retained, folder.parent / "stamped_Twc.txt"):
            common[file.name] = sha256(file.read_bytes()).hexdigest()
        if controls.setdefault((run.name, route), common) != common:
            raise ValueError(f"Mismatched inputs in {key}")
        checks[key] = dict(**common, samples=len(poses), landmarks=len(points),
                           max_scaled_score_error=max(errors),
                           restarts_won=np.bincount([int(r["restart"]) for r in rows[1:-1]],
                                                    minlength=int(config["PC_STARTS"])).tolist())
        print(key, "max scaled error", max(errors))
        plans[key] = poses
        plans[key+"-waypoints"] = np.loadtxt(folder / "waypoints.csv", delimiter=",", skiprows=1)
        if localization:
            details, est, truth = audit_folder(folder)
            model = run / "reference" / f"{route}_{method}_path_yaw_sparse"
            cameras = read_cameras_binary(str(model / "cameras.bin"))
            images = read_images_binary(str(model / "images.bin"))
            for image in images.values():
                if "/rendering/images/" in image.name:
                    camera = cameras[image.camera_id]
                    if (camera.model, camera.width, camera.height) != ("PINHOLE", 640, 480):
                        raise ValueError("Unexpected registered camera")
                    np.testing.assert_allclose(camera.params, [320, 320, 320, 240], rtol=0, atol=1e-8)
            checks[key].update(details)
            # Only the legacy worker produced a per-frame recovery ledger.
            quality = folder / "quality.json"
            if quality.exists():
                checks[key]["recaptured"] = json.loads(quality.read_text())["uniform"]
            estimates[key+"-Twc"] = est
            estimates[key+"-truth-Tcw"] = truth
    if localization:
        np.savez_compressed(output / "localizations.npz", **estimates)
    np.savez_compressed(output / "plans.npz", **plans)
    (output / "audit.json").write_text(json.dumps(checks, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--localization", action="store_true")
    args = parser.parse_args()
    audit(args.root, args.output, args.localization)
