"""Extra viewer captures for archived GP-D runs. Never pool with fixed-center trials."""

import json
import os
from pathlib import Path
import shutil
import sys


import render
from evaluate import sift
from jobs import compare, validate_capture, claim


def prepare(root, original):
    base = root / "fif"
    (base / "logs").mkdir(exist_ok=True, parents=True)
    run = base / "sift_r1_a30"
    run.mkdir(exist_ok=True)
    if not (run / "reference").exists():
        reference = Path(os.environ["FIF_REPO"]) / "act_map_exp/exp_data/warehouse_base_model_r1_a30"
        shutil.copytree(reference, run / "reference")
    for variant, name in (("legacy_joint", "fif_gp_det"), ("joint_yaw_pitch", "fif_gp_det_pitch")):
        source = original / "planned" / variant / (variant + "_gp_det")
        dest = run / "traj_opt_xyz/warehouse_mid/warehouse_mid_none" / name
        ue, axes = compare.check_poses(source, source)
        if len(ue) != 100:
            raise ValueError("Expected 100 original GP-D samples")
        if not dest.exists():
            shutil.copytree(source, dest)
        rel = dest.relative_to(run)
        sp = base / "superpoint_r1_a30" / rel
        sp.mkdir(exist_ok=True, parents=True)
        for fn in ("stamped_Twc.txt", "stamped_Twc_ue.txt", "rendering"):
            if not (sp / fn).is_symlink():
                (sp / fn).symlink_to(dest / fn)
        yield dest, sp, ue, compare.motion(axes)


def main(root, port):
    original = Path(
        (Path(os.environ["FIF_ASSETS"]) / "pitch-validation-run-path.txt").read_text().strip()
    )
    pairs = list(prepare(root, original))
    render.configure(root, port)
    try:
        for folder, _, ue, _ in pairs:
            if not (folder / "rendering").exists():
                render.capture(folder, ue)
            validate_capture(folder / "rendering", ue)
    finally:
        render.stop()
    from localize import Localizer

    loc = Localizer(root / "superpoint_r1_a30")
    for side in (1, 0):
        for item in pairs:
            folder = item[side]
            _, _, ue, motion = item
            target = folder / "checked.json"
            if target.exists():
                continue
            gt = validate_capture(folder / "rendering", ue)
            errors = loc.process(folder, gt) if side else sift(folder, ue)
            metrics = dict(**compare.metrics(errors), **motion)
            tmp = target.with_suffix(".tmp")
            tmp.write_text(json.dumps(metrics, indent=2) + "\n")
            tmp.replace(target)
            print(folder, metrics, flush=True)


if __name__ == "__main__":
    directory = Path(sys.argv[1]).resolve()
    with claim(
        directory,
        directory / "fif/sift_r1_a30/traj_opt_xyz/warehouse_mid/warehouse_mid_none/gp",
        "viewer",
    ) as got:
        if got:
            main(directory, int(sys.argv[2]))
