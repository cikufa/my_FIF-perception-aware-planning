"""Build fixed-pose SuperPoint maps from the shared warehouse reference cameras."""
from pathlib import Path
import os
import shutil
import sys

import h5py
import numpy as np
import pycolmap
import torch
import yaml
from hloc import extract_features, pairs_from_poses, triangulation
from hloc.utils.database import COLMAPDatabase
from hloc.utils.geometry import compute_epipolar_errors


def mutual(a, b):
    """hloc NN-superpoint with 0.7 distance cutoff, FP32 and no padding."""
    if not a.shape[1] or not b.shape[1]:
        return np.empty((0, 2), dtype=np.int64)
    sim = a.T @ b
    values, best = sim.max(dim=1)
    reverse = sim.argmax(dim=0)
    keep = (2 * (1 - values) <= 0.7 ** 2) & (reverse[best] == torch.arange(len(best)))
    return torch.stack([torch.where(keep)[0], best[keep]], dim=1).numpy()


def build_database(root, ref, feats):
    path = root / "superpoint.db"
    if path.exists():
        return path
    temp = path.with_suffix(".partial")
    sfm = pycolmap.Reconstruction(ref / "sparse/0")
    ids = triangulation.create_db_from_model(sfm, temp)
    triangulation.import_features(ids, temp, feats)
    db = COLMAPDatabase.connect(temp)
    desc, norm, thresholds = {}, {}, {}
    with h5py.File(feats) as data:
        assert len(data) == len(ids) == 444
        for name, idx in ids.items():
            group = data[name]
            desc[idx] = torch.from_numpy(group["descriptors"][()])
            cam = sfm.cameras[sfm.images[idx].camera_id]
            norm[idx] = cam.cam_from_img(group["keypoints"][()] + 0.5)
            thresholds[idx] = cam.cam_from_img_threshold(4. * group["keypoints"].attrs["uncertainty"])
    # Use only known mapping poses for match preselection and epipolar checks.
    images = pairs_from_poses.read_images_binary(ref / "sparse/0/images.bin")
    keys, distance, angles = pairs_from_poses.get_pairwise_distances(images)
    pairs = set()
    for i, idx in enumerate(keys):
        usable = np.where((angles[i] < 100) & (distance[i] > 0.01))[0]
        for j in usable[np.argsort(distance[i, usable])[:60]]:
            pairs.add(tuple(sorted((int(idx), int(keys[j])))))
    print(len(pairs), "mapping pairs", flush=True)
    for count, (a, b) in enumerate(sorted(pairs)):
        matches = mutual(desc[a], desc[b])
        if len(matches):
            relative = sfm.images[b].cam_from_world * sfm.images[a].cam_from_world.inverse()
            errors = compute_epipolar_errors(relative, norm[a][matches[:, 0]], norm[b][matches[:, 1]])
            keep = (errors[0] <= thresholds[a]) & (errors[1] <= thresholds[b])
            db.add_matches(a, b, matches.copy())
            db.add_two_view_geometry(a, b, matches[keep])
        if count % 1000 == 0:
            print(count, "verified", flush=True)
    db.commit()
    db.close()
    temp.replace(path)
    return path


def build_map(root, dataset, max_error, angle, db):
    source = root / ("sift_" + dataset)
    run = root / ("superpoint_" + dataset)
    if (run / "ready").exists():
        return
    model = run / "reference/sparse/0"
    model.mkdir(exist_ok=True, parents=True)
    # Keep the ID-to-keypoint mapping of the first input database in both runs.
    original = root / "sift_r1_a30/reference/sparse/0"
    cfg = yaml.safe_load((source / "trajopt_pipeline.yaml").read_text())
    for k, path in cfg["paths"].items():
        cfg["paths"][k] = path.replace(str(source), str(run))
    (run / "trajopt_pipeline.yaml").write_text(yaml.safe_dump(cfg))
    for filename in ("camera.env", "pivot_params.yaml"):
        shutil.copyfile(source / filename, run / filename)
    opts = pycolmap.IncrementalPipelineOptions()
    opts.mapper.filter_max_reproj_error = max_error
    opts.mapper.filter_min_tri_angle = angle
    opts.num_threads = 6
    print(dataset, opts.mapper.summary())
    result = pycolmap.triangulate_points(
        pycolmap.Reconstruction(original), str(db), str(source / "reference/images"),
        str(model), options=opts, clear_points=True, refine_intrinsics=False)
    print(result.summary())
    old = pycolmap.Reconstruction(original)
    assert result.num_reg_images() == 444
    for idx, image in result.images.items():
        assert old.images[idx].name == image.name
        np.testing.assert_allclose(image.cam_from_world.matrix(), old.images[idx].cam_from_world.matrix(),
                                   rtol=0, atol=1e-8)
        np.testing.assert_array_equal(result.cameras[image.camera_id].params, old.cameras[image.camera_id].params)
    colors = np.array([p.color for p in result.points3D.values()])
    if not len(colors) or not colors.any() or not colors.std():
        raise RuntimeError("Check SuperPoint landmark colors")
    result.write_text(str(model))
    folder = run / "pivot_landmarks"
    folder.mkdir(exist_ok=True)
    shutil.copyfile(model / "points3D.txt", folder / "points3D.txt")
    (run / "ready").write_text(result.summary())


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    ref = root / "sift_r1_a30/reference"
    torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", 4)))
    feats = root / "reference.h5"
    extract_features.main(extract_features.confs["superpoint_aachen"], ref / "images",
                          as_half=False, feature_path=feats)
    db = build_database(root, ref, feats)
    build_map(root, "r1_a30", 1., 30., db)
    build_map(root, "r2_a20", 2., 20., db)
