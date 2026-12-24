"""Queue of fixed 100-query jobs. One atomic directory per rendering or evaluation."""
from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[1])]
import compare
from fif_variants import JOINT

METHODS = ("optimized_depthmap", "optimized_none", "actloc", "actloc_single")
ROUTES = ("mid", "top", "diagonal", "bottom", "left", "right", "side")
MAPS = ("r1_a30", "r2_a20")
FEATURES = ("superpoint", "sift")


def pointing_config(root):
    path = (root.parent if (root / "quality").is_dir() else root) / "pointing.json"
    return json.loads(path.read_text()) if path.exists() else {}


def methods(root):
    if (root / "experiment.json").exists():
        config = json.loads((root / "experiment.json").read_text())
        return (config["pivot"], *config["baselines"])
    return METHODS + ("fif_pointing",) if pointing_config(root) else METHODS


def jobs(root, features=FEATURES):
    if (root / "experiment.json").exists():
        # The integrated selector publishes only complete, checked queues.
        for relative in json.loads((root / "jobs.json").read_text()):
            if Path(relative).parts[0].split("_", 1)[0] in features:
                yield root / relative
        return
    config = pointing_config(root)
    selected = methods(root)
    for suffix in config.get("routes", ROUTES):
        route = "warehouse_" + suffix
        for dataset in MAPS:
            for method in selected:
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
    if folder.name in JOINT:
        # The joint planner solves xyz as well. Pair by time and verify its
        # own camera transforms rather than imposing the fixed lens centers.
        ue, axes = compare.check_poses(folder, folder)
        times = np.loadtxt(common / "stamped_Twc.txt", usecols=0)
        if len(times) != 100:
            raise ValueError("Expected 100 joint timestamps")
        np.testing.assert_allclose(ue[:, 0], times, atol=1e-9, rtol=0)
        np.testing.assert_allclose(np.loadtxt(folder / "stamped_Twc.txt", usecols=0),
                                   times, atol=1e-9, rtol=0)
        return ue, compare.motion(axes)
    ue, axes = compare.check_poses(source, folder)
    np.testing.assert_array_equal(ue[:, 0], np.arange(100))
    config = pointing_config(run.parent)
    # Original native archives predate the world-level export contract.
    legacy_native = (config.get("pivot_mode") == "native" and "pivot_export" not in config
                     and folder.name.startswith("optimized_"))
    if config and not legacy_native:
        raw = np.loadtxt(source / "stamped_Twc.txt")
        planned = np.loadtxt(folder / "stamped_Twc.txt")
        cols = [0, 4, 8, 12]
        np.testing.assert_array_equal(planned[:, cols], raw[:, cols])
        np.testing.assert_allclose(ue[:, 6], 0, atol=1e-5)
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
