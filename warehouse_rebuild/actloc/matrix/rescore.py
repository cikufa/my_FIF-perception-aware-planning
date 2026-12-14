"""Re-register only uniform-image replacements, then audit the complete 100-pose ledger."""

import json
import os
from pathlib import Path
import shutil
import sys
import time
import traceback

import numpy as np

from audit import audit_folder
from evaluate import sift
from jobs import compare, claim, key, validate_capture
from recover import paths, write_json, link


def sift_subset(root, folder, dest, bad, ue):
    """Localize the new frames against the same frozen reference. Queries are independent."""
    base = root / "recovery/subsets"
    (base / "logs").mkdir(exist_ok=True, parents=True)
    run = base / folder.parents[3].name
    if not (run / "reference").exists():
        source = (
            Path(os.environ["FIF_REPO"])
            / "act_map_exp/exp_data"
            / ("warehouse_base_model_" + run.name[5:])
        )
        run.mkdir(exist_ok=True)
        tmp = run / ("copy-" + str(time.time_ns()))
        shutil.copytree(source, tmp)
        tmp.rename(run / "reference")
    case = run / folder.relative_to(folder.parents[3])
    render = case / "rendering"
    (render / "images").mkdir(exist_ok=True, parents=True)
    names = {}
    for j, i in enumerate(bad):
        name = f"{j:05d}.png"
        names[name] = f"{i:05d}.png"
        path = render / "images" / name
        if not path.exists():
            os.link(dest / "rendering/images" / names[name], path)
    for filename in ("img_nm_to_colmap_cam.txt", "img_name_to_colmap_Tcw.txt"):
        rows = compare.rows(dest / "rendering" / filename)
        with (render / filename).open("w") as out:
            for j, i in enumerate(bad):
                print(f"{j:05d}.png", *rows[i][1:], file=out)
    replacements = sift(case, ue[bad])
    original = np.array([row[1:3] for row in compare.rows(folder / "pose_errors.txt")], float)
    if not np.isnan(original[bad]).all():
        raise ValueError("A uniform image registered. Check before merging.")
    original[bad] = replacements
    results = {row[0]: row[1:] for row in compare.rows(folder / "registered_poses_ue.txt")}
    for row in compare.rows(case / "registered_poses_ue.txt"):
        results[names[row[0]]] = row[1:]
    with (dest / "registered_poses_ue.txt").open("w") as out:
        for name, values in sorted(results.items()):
            print(name, *values, file=out)
    with (dest / "pose_errors.txt").open("w") as out:
        for i, error in enumerate(original):
            print(f"{i:05d}.png", *error, file=out)
    compare.summarize(dest, 100)
    return original


def run_batch(root, folder, dest, localizers):
    bad = json.loads((root / "recovery/quality" / (key(folder) + ".json")).read_text())["uniform"]
    assert bad and not dest.is_symlink()
    ue, axes = compare.check_poses(folder, dest)
    gt = validate_capture(dest / "rendering", ue)
    name = folder.parents[3].name
    if name.startswith("sift"):
        errors = sift_subset(root, folder, dest, bad, ue)
    else:
        from localize import Localizer

        if name not in localizers:
            localizers[name] = Localizer(root / name)
        (dest / "estimates").mkdir(exist_ok=True)
        for i in range(100):
            if i not in bad:
                file = f"{i:05d}.json"
                source = folder / "estimates" / file
                if not source.is_file():
                    raise ValueError(f"Missing original estimate {source}")
                link(source, dest / "estimates" / file)
        errors = localizers[name].process(dest, gt)
    before = np.array([row[1:3] for row in compare.rows(folder / "pose_errors.txt")], float)
    unchanged = np.setdiff1d(np.arange(100), bad)
    np.testing.assert_allclose(before[unchanged], errors[unchanged], atol=1e-8, rtol=1e-10)
    metrics = dict(**compare.metrics(errors), **compare.motion(axes))
    write_json(dest / "checked.json", metrics)
    try:
        audit_folder(dest, fif=folder.name.startswith("fif_"))
    except Exception:
        (dest / "checked.json").unlink()
        raise
    print(
        time.ctime(),
        "rescored",
        key(folder),
        len(bad),
        "captures",
        metrics["registered"],
        "registered",
        flush=True,
    )


def main(root):
    retry, localizers = {}, {}
    while True:
        done = 0
        for folder in paths(root):
            dest = root / "recovery" / folder.relative_to(root)
            if (dest / "checked.json").exists():
                done += 1
                continue
            if not (folder / "checked.json").is_file() or not (dest / "rendering").is_dir():
                continue
            if retry.get(folder, 0) > time.time():
                continue
            with claim(root, folder, "rescore") as got:
                if not got:
                    continue
                print(time.ctime(), "rescoring", key(folder), flush=True)
                try:
                    run_batch(root, folder, dest, localizers)
                except Exception:
                    traceback.print_exc()
                    retry[folder] = time.time() + 240
                break
        else:
            if done == len(list(paths(root))):
                return
            time.sleep(15)


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
