"""Register completed batches with native SIFT COLMAP or SuperPoint hloc."""
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import time
import traceback

import numpy as np

from jobs import claim, jobs, key, check_plan, validate_capture, compare, HERE, FEATURES

localizers = {}


def sift(folder, poses):
    from utils.colmap_read_model import read_images_binary

    run, route = folder.parents[3], folder.parents[1].name
    reference, render = run / "reference", folder / "rendering"
    name = route + "_" + folder.name + "_path_yaw"
    model = reference / (name + "_sparse")
    script = Path(os.environ["FIF_REPO"]) / "act_map_exp/colmap_scripts"
    env = dict(os.environ, PATH=str(HERE / "bin") + ":" + os.environ["PATH"], PYTHONPATH="")
    binary = Path(os.environ["FIF_PY3"]) / "bin/python"
    images = render / "images"
    with (run.parent / "logs" / (key(folder) + ".sift.log")).open("ab") as log:
        def command(*args):
            sp.run([binary, *args], env=env, check=True, stdout=log, stderr=sp.STDOUT, timeout=14400)
        if not (model / "images.bin").exists():
            command(script / "generate_img_rel_path.py", "--base_dir", reference / "images",
                    "--img_dir", images, "--img_nm_to_cam_list", render / "img_nm_to_colmap_cam.txt")
            command(script / "register_images_to_model.py", reference, "--reg_name", name,
                    "--reg_list_fn", images / "rel_img_path.txt", "--img_nm_to_colmap_cam_list",
                    images / "rel_img_nm_to_cam_list.txt", "--upref_no_time", "--min_num_inliers", "10")
        command(script / "calculate_pose_errors.py", "--reg_model_dir", model,
                "--reg_img_dir", images, "--reg_img_name_to_colmap_Tcw", render / "img_name_to_colmap_Tcw.txt",
                "--output_path", folder, "--acc_trans_thresh", "0.5", "--acc_rot_thresh", "10")
    initial = read_images_binary(str(reference / "sparse/0/images.bin"))
    return compare.check_registration(run, route, folder, poses, initial)


def score(folder):
    run = folder.parents[3]
    poses, motion = check_plan(folder)
    gt = validate_capture(folder / "rendering", poses)
    if feature == "sift":
        errors = sift(folder, poses)
    else:
        from localize import Localizer
        if run not in localizers:
            localizers[run] = Localizer(run)
        errors = localizers[run].process(folder, gt)
    if errors.shape != (100, 2) or not np.array_equal(np.isnan(errors[:, 0]), np.isnan(errors[:, 1])):
        raise ValueError("Inconsistent error ledger")
    info = dict(**compare.metrics(errors), **motion)
    target = folder / "checked.json"
    tmp = target.with_suffix(".tmp")
    tmp.write_text(json.dumps(info, indent=2) + "\n")
    tmp.replace(target)
    print(time.ctime(), key(folder), "registered", info["registered"], flush=True)


def main():
    retry = {}
    while True:
        todo = [f for f in jobs(root, (feature,)) if not (f / "checked.json").exists()]
        if not todo:
            return
        for folder in todo:
            if not (folder / "rendering").exists() or retry.get(folder, 0) > time.time():
                continue
            with claim(root, folder, "score") as got:
                if not got or (folder / "checked.json").exists():
                    continue
                print(time.ctime(), "scoring", key(folder), flush=True)
                try:
                    score(folder)
                except Exception:
                    traceback.print_exc()
                    retry[folder] = time.time() + 300
                break
        else:
            time.sleep(10)


if __name__ == "__main__":
    root, feature = Path(sys.argv[1]).resolve(), sys.argv[2]
    if feature not in FEATURES:
        raise ValueError(feature)
    main()
