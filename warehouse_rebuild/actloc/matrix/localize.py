"""Exhaustive hloc NN-superpoint localization against the frozen warehouse model."""
import json
import os
import time

import cv2
import h5py
import numpy as np
import pycolmap
import torch
from hloc.extractors.superpoint import SuperPoint
from hloc.localize_sfm import QueryLocalizer

from jobs import compare
from my_render_ue import standardTwcToUEPose


def mapped_matches(query, reference, mapped):
    """Exactly the mutual NN test, skipping impossible unmapped reference winners.

    First choose the best query for each mapped feature. A candidate must still
    be the query's nearest neighbor among *all* features of this reference.
    """
    if not len(mapped) or not query.shape[1]:
        return np.empty((0, 2), dtype=np.int64)
    values, q = (reference[:, mapped].T @ query).max(dim=1)
    keep = 2 * (1 - values) <= 0.7 ** 2
    q, r = q[keep], mapped[keep]
    if not len(q):
        return np.empty((0, 2), dtype=np.int64)
    ok = (query[:, q].T @ reference).argmax(dim=1) == r
    return torch.stack([q[ok], r[ok]], dim=1).numpy()


class Localizer:
    def __init__(self, run):
        self.run = run
        torch.set_num_threads(int(os.environ.get("OMP_NUM_THREADS", 3)))
        self.model = SuperPoint({"nms_radius": 3, "max_keypoints": 4096}).eval()
        model = pycolmap.Reconstruction(run / "reference/sparse/0")
        self.pnp = QueryLocalizer(model, {"estimation": {"ransac": {"max_error": 12.0}}})
        self.refs = []
        with h5py.File(run.parent / "reference.h5") as images:
            for im in sorted(model.images.values(), key=lambda x: x.name):
                if not im.num_points3D:
                    continue
                group = images[im.name]
                points = list(im.points2D)
                ids = np.array([pt.point3D_id if pt.has_point3D() else -1 for pt in points])
                mapped = np.flatnonzero(ids >= 0)
                np.testing.assert_allclose(group["keypoints"][()][mapped] + 0.5,
                                           [points[i].xy for i in mapped], atol=1e-4, rtol=0)
                self.refs.append((torch.from_numpy(group["descriptors"][()]),
                                  torch.from_numpy(mapped), ids))

    @torch.inference_mode()
    def estimate(self, image):
        gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
        if gray is None or gray.shape != (480, 640):
            raise ValueError("Invalid frame " + str(image))
        data = self.model({"image": torch.from_numpy(gray).float()[None, None] / 255.})
        xy = data["keypoints"][0].numpy() + 0.5
        desc = data["descriptors"][0]
        correspondences = set()
        for ref, mapped, ids in self.refs:
            matches = mapped_matches(desc, ref, mapped)
            correspondences.update(zip(matches[:, 0].tolist(), ids[matches[:, 1]].tolist()))
        info = dict(keypoints=len(xy), correspondences=len(correspondences), inliers=0, Twc=None)
        if len(correspondences) >= 10:
            indexes, points = zip(*sorted(correspondences))
            cam = pycolmap.Camera(model="PINHOLE", width=640, height=480, params=[320, 320, 320, 240])
            ret = self.pnp.localize(xy, list(indexes), list(points), cam)
            if ret is not None:
                info["inliers"] = int(ret["num_inliers"])
                if info["inliers"] >= 10:
                    pose = np.eye(4)
                    pose[:3] = ret["cam_from_world"].inverse().matrix()
                    info["Twc"] = pose.tolist()
        return info

    def process(self, folder, gt):
        cache = folder / "estimates"
        cache.mkdir(exist_ok=True)
        for i in range(100):
            target = cache / f"{i:05d}.json"
            if not target.exists():
                t = time.perf_counter()
                result = self.estimate(folder / "rendering/images" / f"{i:05d}.png")
                result["seconds"] = time.perf_counter() - t
                tmp = target.with_suffix(".tmp")
                tmp.write_text(json.dumps(result))
                tmp.replace(target)
        # Ground truth enters scoring only, after all independent estimates are saved.
        from scipy.spatial.transform import Rotation
        errors = np.full((100, 2), np.nan)
        with (folder / "registered_poses_ue.txt").open("w") as poses:
            for i, row in enumerate(gt):
                result = json.loads((cache / f"{i:05d}.json").read_text())
                if result["Twc"] is None:
                    continue
                twc = np.array(result["Twc"])
                print(row[0], *standardTwcToUEPose(twc), file=poses)
                truth = np.array(row[1:], float)
                rcw = Rotation.from_quat(truth[[1, 2, 3, 0]])
                errors[i, 0] = np.linalg.norm(twc[:3, 3] + rcw.inv().apply(truth[4:]))
                errors[i, 1] = np.degrees((rcw * Rotation.from_matrix(twc[:3, :3])).magnitude())
        with (folder / "pose_errors.txt").open("w") as stream:
            for row, error in zip(gt, errors):
                print(row[0], *error, file=stream)
        compare.summarize(folder, 100)
        return errors
