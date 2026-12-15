"""Repeat all planning stages with a resident depth map and verify identical decisions."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np

REPO = Path(__file__).resolve().parents[2]


def measure(folder, repeats):
    env = {k: v for k, v in os.environ.items() if not k.startswith("FOV_OPT_")}
    lib = REPO.parent / "tools/bionic-root/usr/lib"
    env["LD_LIBRARY_PATH"] = f"{lib}/x86_64-linux-gnu:{lib}"
    settings = json.loads((folder / "settings.json").read_text())
    env.update({k: str(v) for k, v in settings.items() if k.startswith(("PC_", "FOV_OPT_"))})
    run = folder.parents[3]
    points = run / "pivot_landmarks/points3D.txt"
    with tempfile.TemporaryDirectory() as temp:
        outputs = [Path(temp) / str(i) for i in range(repeats + 1)]
        for output in outputs:
            output.mkdir()
        jobs = "".join(f"JOB\t{folder.parent}\t{dest}\t0\t{points}\n" for dest in outputs)
        proc = subprocess.run([REPO / ".actloc/pc/pc_planner", "--server"], env=env, cwd=temp,
                              input=jobs+"EXIT\n", text=True, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE)
        if proc.returncode or proc.stdout.count("RESULT\t0\t") != len(outputs):
            raise RuntimeError(proc.stderr)
        for i, dest in enumerate(outputs):
            for name in ("waypoints.csv", "occlusion_visible_indices.txt"):
                if (folder / name).read_bytes() != (dest / name).read_bytes():
                    raise ValueError(f"Different {name} at trial {i}")
            original = np.loadtxt(folder / "stamped_Twc.txt")
            repeat = np.loadtxt(dest / "stamped_Twc.txt")
            np.testing.assert_allclose(original[:, [3, 7, 11]], repeat[:, [3, 7, 11]], atol=2e-6)
            if i == 0:
                continue
            with (dest / "optimization_timing.csv").open() as f:
                row = next(csv.DictReader(f))
            pre = float(row["occlusion_prefilter_ms"])
            cache = float(row["cache_ms"])
            yield dict(dataset=run.name[5:], route=folder.parents[1].name, method=folder.name,
                       trial=i, prefilter_ms=pre, cache_ms=cache, preprocess_ms=pre+cache,
                       optimization_ms=float(row["optimization_core_ms"]),
                       total_ms=float(row["total_measured_ms"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--repeats", type=int, default=10)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("Expected at least one repeat")
    rows = []
    for path in json.loads((args.root / "jobs.json").read_text()):
        batch = list(measure(args.root.resolve() / path, args.repeats))
        print(path, "median ms", np.median([r["total_ms"] for r in batch]), flush=True)
        rows.extend(batch)
    with args.csv.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
