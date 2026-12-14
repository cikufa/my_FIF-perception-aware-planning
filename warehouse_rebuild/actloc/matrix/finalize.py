"""Verify both complete experiments and save an audit trail of every replacement."""

from pathlib import Path
import argparse
import hashlib
import json

import numpy as np

import audit
from jobs import compare, jobs, key
from recover import paths, uniform, write_json
from report import planning, report, table


def verify_pair(folder, corrected, bad):
    poses = np.loadtxt(folder / "stamped_Twc_ue.txt")
    np.testing.assert_array_equal(poses, np.loadtxt(corrected / "stamped_Twc_ue.txt"))
    for file in ("img_name_to_colmap_Tcw.txt", "img_nm_to_colmap_cam.txt"):
        if (folder / "rendering" / file).read_bytes() != (corrected / "rendering" / file).read_bytes():
            raise ValueError(f"Pose or calibration changed in {corrected}")

    def errors(d):
        return np.array([r[1:3] for r in compare.rows(d / "pose_errors.txt")], float)

    original, updated = errors(folder), errors(corrected)
    unchanged = np.setdiff1d(np.arange(len(poses)), bad)
    np.testing.assert_allclose(original[unchanged], updated[unchanged], atol=1e-8, rtol=1e-10)
    if not np.isnan(original[bad]).all():
        raise ValueError(f"Uniform frame registered in {folder}")
    rows = []
    for i in range(len(poses)):
        name = f"{i:05d}.png"
        raw = folder / "rendering/images" / name
        current = corrected / "rendering/images" / name
        if (i in bad) != uniform(raw):
            raise ValueError(f"Image-quality flag changed at {raw}")
        if i not in bad:
            if not raw.samefile(current) and raw.read_bytes() != current.read_bytes():
                raise ValueError(f"Valid frame modified at {raw}")
            continue
        if uniform(current):
            raise ValueError(f"Still uniform at {current}")
        te, re = updated[i]
        rows.append(
            dict(
                batch=key(folder),
                sample=i,
                original_sha256=hashlib.sha256(raw.read_bytes()).hexdigest(),
                recapture_sha256=hashlib.sha256(current.read_bytes()).hexdigest(),
                translation_m=te,
                rotation_deg=re,
            )
        )
    return rows


def main(root):
    corrected = root / "recovery"
    output = corrected / "report"
    output.mkdir(exist_ok=True, parents=True)
    targets = list(paths(root))
    for folder in targets:
        for d in (folder, corrected / folder.relative_to(root)):
            if not (d / "checked.json").is_file():
                raise RuntimeError(f"Pending {d}")
    for directory in (root, corrected):
        out = directory / "report"
        report(directory, out, planning(directory, out))
        audit.main(directory, False)
        if (root / "fif").exists():
            audit.main(directory, False, fif=True)
    changes = []
    for folder in targets:
        bad = json.loads((corrected / "quality" / (key(folder) + ".json")).read_text())["uniform"]
        changes += verify_pair(folder, corrected / folder.relative_to(root), bad)
    table(output, "capture_quality.csv", changes)
    summary = dict(
        batches=len(targets),
        matrix_batches=len(list(jobs(root))),
        queries=100 * len(targets),
        recaptured_queries=len(changes),
        matrix_recaptures=sum("-fif_" not in row["batch"] for row in changes),
    )
    write_json(output / "complete.json", summary)
    print(summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    main(parser.parse_args().root.resolve())
