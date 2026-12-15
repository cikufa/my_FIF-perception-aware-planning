#!/usr/bin/env python3
"""Point the camera along the warehouse xyz trace with the released ActLoc checkpoint."""
import argparse
import hashlib
import json
import logging
from pathlib import Path
import subprocess
import sys
from time import perf_counter

import numpy as np
import torch
import yaml

from cpu_attention import import_cpu_model

ROOT = Path(__file__).resolve().parents[2]
REVISION = "8614dc4a9c470736871d24cf92dde8f8e7f45cf9"
WEIGHTS = "326783de90ff8502001d99013bdd9b766e66859e73c0ddf0201d68061ccac6f4"


def check_release(path):
    checkpoint = path / "checkpoints/trained_actloc.pth"
    revision = subprocess.check_output(["git", "-C", str(path), "rev-parse", "HEAD"], text=True)
    if revision.strip() != REVISION or hashlib.sha256(checkpoint.read_bytes()).hexdigest() != WEIGHTS:
        raise ValueError("Unexpected ActLoc release or checkpoint. See setup.sh.")
    subprocess.run(["git", "-C", str(path), "diff", "--quiet", "HEAD", "--", "*.py"], check=True)
    return checkpoint


def load_scene(run, landmarks):
    from actloc_core.io import load_sfm_model
    from actloc_core.processing import filter_points_by_error

    _, images, points = load_sfm_model(str(run / "reference/sparse/0"))
    reference_size = len(points)
    if landmarks == "planner":
        subset = np.loadtxt(run / "pivot_landmarks/points3D.txt", usecols=(0, 1, 2, 3), ndmin=2)
        ids = subset[:, 0].astype(int)
        if len(set(ids)) != len(ids):
            raise ValueError("Duplicate PIVOT landmark IDs")
        np.testing.assert_allclose([points[i].xyz for i in ids], subset[:, 1:], atol=1e-9, rtol=0)
        points = {i: points[i] for i in ids}
    xyz, rgb = filter_points_by_error(points)
    stats = dict(reference_points=reference_size, input_points=len(points),
                 retained_points=len(xyz), mapping_poses=len(images))
    return (xyz, rgb, images), stats


def predict(centres, scene, model, backend, device, dtype, empty):
    from actloc_core.processing import (transform_data, crop_to_bounding_box,
                                        prepare_features_for_one_waypoint)
    points, colors, images = scene
    scores = np.full((len(centres), 6, 18), np.nan, dtype=np.float32)
    counts = np.zeros(len(centres), dtype=int)
    for i, centre in enumerate(centres.astype(np.float32)):
        xyz, rgb, rotations, cameras = transform_data(points, colors, images, centre)
        try:
            xyz, rgb = crop_to_bounding_box(xyz, rgb)
        except ValueError as error:
            if str(error) != "No points remain after bounding box cropping" or empty == "error":
                raise ValueError("ActLoc crop failed at sample {}".format(i)) from error
            continue
        counts[i] = len(xyz)
        features = prepare_features_for_one_waypoint(xyz, rgb, rotations, cameras)
        batch = backend.create_single_sample_batch_for_inference(*features, device, dtype)
        with torch.inference_mode(), torch.autocast(device.type, enabled=device.type == "cuda",
                                                    dtype=dtype if device.type == "cuda" else None):
            scores[i] = model(**batch).softmax(dim=1)[0, 0].float().cpu().numpy()
        if not np.isfinite(scores[i]).all():
            raise ValueError("Non-finite prediction at sample {}".format(i))
    return scores, counts


def select(scores, counts, penalty, initial_cell=None):
    from planning import hybrid_cost_vp_selection

    # A missing crop supplies no evidence. Holding preserves the previous cell as
    # the motion prior for the next valid prediction. Default to +X for legacy leading gaps.
    valid = counts > 0
    if not valid.any():
        raise ValueError("No ActLoc predictions on this route")
    maps = scores[valid]
    seeded = initial_cell is not None or not valid[0]
    if seeded:
        prior = np.zeros_like(scores[0])
        prior[(3, 9) if initial_cell is None else initial_cell] = 1.0
        maps = np.concatenate(([prior], maps))
    cells, _ = hybrid_cost_vp_selection(maps, penalty)
    index = np.cumsum(valid) - int(not seeded)
    return np.asarray(cells)[index]


def poses_for_cells(cells, centres):
    from planning import vps_to_extrinsic
    from my_render_ue import standardTwcToUEPose

    # The demo returns world-to-camera matrices with an extra singleton dimension.
    tcw = vps_to_extrinsic(cells, centres)[:, 0]
    twc = np.tile(np.eye(4), (len(cells), 1, 1))
    twc[:, :3, :3] = tcw[:, :3, :3].transpose(0, 2, 1)
    twc[:, :3, 3] = centres  # retain the planner's double precision
    ue = np.array([standardTwcToUEPose(pose) for pose in twc])
    return twc, ue


def plan_route(source, args, scene, model, backend, device, dtype, metadata):
    raw = np.loadtxt(source / "stamped_Twc.txt", ndmin=2)
    if raw.shape[1] != 17 or not np.isfinite(raw).all() or (np.diff(raw[:, 0]) <= 0).any():
        raise ValueError("Expected ordered, finite stamped 4x4 poses in " + str(source))
    centres = raw[:, [4, 8, 12]]
    output = source / args.name
    if output.exists():
        raise FileExistsError("Use a fresh --name to keep previous results: " + str(output))
    start = perf_counter()
    scores, counts = predict(centres, scene, model, backend, device, dtype, args.empty)
    inferred = perf_counter()
    write_selection(output, raw, scores, counts, metadata, inferred-start)


def write_selection(output, raw, scores, counts, metadata, inference_s, initial_cell=None):
    start = perf_counter()
    centres = raw[:, [4, 8, 12]]
    cells = select(scores, counts, metadata["penalty"], initial_cell)
    twc, ue = poses_for_cells(cells, centres)
    elapsed = inference_s + perf_counter() - start
    chosen = scores[np.arange(len(cells)), cells[:, 0], cells[:, 1]]
    output.mkdir()
    np.savetxt(output / "stamped_Twc.txt", np.c_[raw[:, 0], twc.reshape(len(raw), 16)], fmt="%.17g")
    np.savetxt(output / "stamped_Twc_ue.txt", np.c_[np.arange(len(raw)), ue], fmt="%.17g")
    np.savez_compressed(output / "locmaps.npz", scores=scores, cells=cells, counts=counts)
    np.savetxt(output / "decisions.csv", np.c_[np.arange(len(raw)), raw[:, 0], counts, cells,
                                               chosen, ue[:, 3:5], counts == 0],
               fmt="%d,%.17g,%d,%d,%d,%.9g,%.6f,%.6f,%d", comments="",
               header="index,time_s,points,row,col,p_good,ue_pitch_deg,ue_yaw_deg,fallback")
    info = dict(metadata, samples=len(raw), fallback_indices=np.flatnonzero(counts == 0).tolist(),
                preprocess_inference_s=inference_s, pointing_s=elapsed)
    (output / "actloc.json").write_text(json.dumps(info, indent=2) + "\n")
    print(output, json.dumps(info), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="prepared warehouse run with PIVOT xyz poses")
    parser.add_argument("--repo", type=Path, default=ROOT / ".actloc/ActLoc")
    parser.add_argument("--device", choices=["cpu", "cuda"], default="cpu")
    parser.add_argument("--resume", action="store_true", help="skip complete plans with matching settings")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--lambda", dest="penalty", type=float, default=0.02,
                        help="released multi-view penalty, zero for single-view selection")
    parser.add_argument("--empty", choices=["hold", "error"], default="hold")
    parser.add_argument("--landmarks", choices=["planner", "reference"], default="planner")
    parser.add_argument("--name", default="actloc", help="new output subdirectory, e.g. actloc_single")
    args = parser.parse_args()
    if not args.name.startswith("actloc") or not args.name.replace("_", "").isalnum():
        parser.error("Use an actloc-prefixed output name with letters, digits or underscores")
    if not np.isfinite(args.penalty) or args.penalty < 0 or args.threads < 1:
        parser.error("Use a finite, nonnegative penalty and positive thread count")
    run = args.run.resolve()
    cfg = yaml.safe_load((run / "trajopt_pipeline.yaml").read_text())
    checkpoint = check_release(args.repo)
    sys.path[:0] = [str(args.repo.resolve()), str(ROOT / "act_map_exp/colmap_scripts")]
    device = torch.device(args.device)
    if device.type == "cpu":
        torch.set_num_threads(args.threads)
        backend = import_cpu_model()
        dtype = torch.float32
    else:
        from actloc_core import torch_utils as backend
        dtype = torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    # The upstream modules install a root logger on import.
    logging.getLogger().setLevel(logging.ERROR)
    start = perf_counter()
    scene, stats = load_scene(run, args.landmarks)
    model = backend.load_model(str(checkpoint), device).to(dtype=dtype)
    if device.type == "cuda":
        torch.cuda.synchronize()
    metadata = dict(stats, dataset=cfg["dataset"], revision=REVISION, checkpoint_sha256=WEIGHTS,
                    torch=torch.__version__, device=str(device), dtype=str(dtype),
                    threads=torch.get_num_threads(), landmarks=args.landmarks, empty=args.empty,
                    penalty=args.penalty, scene_and_model_load_s=perf_counter()-start)
    for route in cfg["register_optimized"]["trajectories"]:
        source = run / "traj_opt_xyz" / route / (route + "_none")
        path = source / args.name
        if args.resume and (path / "actloc.json").exists():
            saved = json.loads((path / "actloc.json").read_text())
            if any(saved.get(k) != v for k, v in metadata.items() if k != "scene_and_model_load_s"):
                raise ValueError("Settings changed for " + str(path))
            from compare import check_poses
            check_poses(source, path)
            continue
        plan_route(source, args, scene, model,
                   backend, device, dtype, metadata)


if __name__ == "__main__":
    main()
