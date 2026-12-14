"""Queue of fixed 100-query jobs. One atomic directory per rendering or evaluation."""
from contextlib import contextmanager
import fcntl
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import compare

METHODS = ("optimized_depthmap", "optimized_none", "actloc", "actloc_single")
ROUTES = ("mid", "top", "diagonal", "bottom", "left", "right", "side")
MAPS = ("r1_a30", "r2_a20")
FEATURES = ("superpoint", "sift")


def jobs(root, features=FEATURES):
    for suffix in ROUTES:
        route = "warehouse_" + suffix
        for dataset in MAPS:
            for method in METHODS:
                for f in features:
                    run = root / (f + "_" + dataset)
                    yield run / "traj_opt_xyz" / route / (route + "_none") / method


def key(folder):
    return "-".join([folder.parents[3].name, folder.parents[1].name, folder.name])


def check_plan(folder):
    source = folder.parent
    run = folder.parents[3]
    common = run.parent / "sift_r1_a30/traj_opt" / folder.parents[1].name / source.name
    if (common / "stamped_Twc.txt").read_bytes() != (source / "stamped_Twc.txt").read_bytes():
        raise ValueError("Source camera paths changed")
    ue, axes = compare.check_poses(source, folder)
    np.testing.assert_array_equal(ue[:, 0], np.arange(100))
    return ue, compare.motion(axes)


@contextmanager
def claim(root, folder, stage):
    with (root / "logs" / (key(folder) + "." + stage + ".lock")).open("a") as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            yield False
        else:
            yield True


def validate_capture(rendering, poses):
    gt = compare.rows(rendering / "img_name_to_colmap_Tcw.txt")
    cameras = compare.rows(rendering / "img_nm_to_colmap_cam.txt")
    if len(gt) != 100 or len(cameras) != 100 or len(list((rendering / "images").glob("*.png"))) != 100:
        raise ValueError("Incomplete rendering " + str(rendering))
    for idx, (row, intr, pose) in enumerate(zip(gt, cameras, poses)):
        fn = f"{idx:05d}.png"
        if row[0] != fn or intr[:2] != [fn, "PINHOLE"] or not (rendering / "images" / fn).stat().st_size:
            raise ValueError("Invalid frame " + fn)
        np.testing.assert_allclose(np.array(intr[2:], float), [640, 480, 320, 320, 320, 240])
        qt = compare.ue_to_colmap_pose(pose[1:4], [round(float(x), 2) for x in pose[4:]])
        actual = np.array(row[1:], float)
        if np.dot(actual[:4], qt[:4]) < 0:
            actual[:4] *= -1
        np.testing.assert_allclose(actual, qt, atol=1e-7, rtol=0)
    return gt
