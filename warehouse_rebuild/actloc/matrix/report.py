"""Write atomic reports. Compare methods only on common, fully evaluated routes."""
from collections import defaultdict
import csv
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from jobs import compare, jobs, check_plan, methods, key


def table(directory, name, rows):
    if rows:
        path = directory / name
        temp = path.with_suffix(f".{os.getpid()}.tmp")
        compare.write_csv(temp, rows)
        temp.replace(path)


def planning(root, out):
    rows, archive = [], {}
    for folder in jobs(root):
        if not (folder / "stamped_Twc_ue.txt").is_file():
            continue
        run, route = folder.parents[3], folder.parents[1].name
        f, dataset = run.name.split("_", 1)
        _, motion = check_plan(folder)
        prefix = key(folder)
        archive[prefix] = np.loadtxt(folder / "stamped_Twc.txt")
        meta = json.loads((folder.parent / "actloc/actloc.json").read_text())
        with np.load(folder.parent / "actloc/locmaps.npz") as data:
            counts = data["counts"]
            if folder.name == "actloc":
                archive[prefix + "-scores"] = data["scores"]
                archive[prefix + "-counts"] = counts
            if folder.name.startswith("actloc"):
                with np.load(folder / "locmaps.npz") as selection:
                    np.testing.assert_array_equal(counts, selection["counts"])
                    np.testing.assert_allclose(data["scores"], selection["scores"], atol=2e-6, rtol=0)
                    archive[prefix + "-cells"] = selection["cells"]
                settings = json.loads((folder / "actloc.json").read_text())
                penalty = 0.02 if folder.name == "actloc" else 0.
                if settings["penalty"] != penalty or settings["fallback_indices"] != np.flatnonzero(counts == 0).tolist():
                    raise ValueError("Wrong selection settings")
            elif folder.name.startswith("optimized_"):
                with (folder / "optimization_timing.csv").open() as stream:
                    if next(csv.DictReader(stream))["prefilter_backend"] != folder.name.split("_")[1]:
                        raise ValueError("Wrong visibility filter")
        rows.append(dict(features=f, dataset=dataset, route=route, method=folder.name, poses=len(counts),
                         landmarks=meta["input_points"], actloc_retained=meta["retained_points"],
                         actloc_empty=int((counts == 0).sum()), actloc_median_points=float(np.median(counts)),
                         **motion))
    table(out, "planning.csv", rows)
    np.savez_compressed(out / "plans.npz", **archive)
    return rows


def report(root, out, plans):
    rows, queries, results = [], [], defaultdict(dict)
    for folder in jobs(root):
        if not (folder / "checked.json").exists():
            continue
        run, route = folder.parents[3], folder.parents[1].name
        f, dataset = run.name.split("_", 1)
        scores = json.loads((folder / "checked.json").read_text())
        rows.append(dict(features=f, dataset=dataset, route=route, method=folder.name, **scores))
        errors = np.array([row[1:3] for row in compare.rows(folder / "pose_errors.txt")], float)
        if errors.shape != (100, 2) or any(scores[k] != v for k, v in compare.metrics(errors).items()):
            raise ValueError("Metrics changed " + key(folder))
        locmaps = folder.parent / "actloc/locmaps.npz"
        if not locmaps.exists() and (root / "quality").is_dir():
            # A different method may finish recovery before ActLoc has been scanned.
            locmaps = root.parent / locmaps.relative_to(root)
        with np.load(locmaps) as data:
            counts = data["counts"]
        for i, (te, re) in enumerate(errors):
            queries.append(dict(features=f, dataset=dataset, route=route, method=folder.name, sample=i,
                                actloc_points=int(counts[i]), translation_m=te, rotation_deg=re))
        results[f, dataset, route][folder.name] = (errors, counts)
    table(out, "metrics.csv", rows)
    table(out, "queries.csv", queries)
    selected = methods(root)
    common = defaultdict(list)
    for (f, dataset, route), group in results.items():
        if set(group) == set(selected):
            common[f, dataset].append((route, group))
    pooled = []
    for (f, dataset), items in common.items():
        errors = {m: np.vstack([item[m][0] for _, item in items]) for m in selected}
        counts = np.concatenate([item["actloc"][1] for _, item in items])
        both = np.isfinite(errors["actloc"][:, 0]) & np.isfinite(errors["optimized_depthmap"][:, 0])
        joint = np.logical_and.reduce([np.isfinite(e[:, 0]) for e in errors.values()])
        for name, mask in [("all", counts >= 0), ("nonempty", counts > 0), ("empty", counts == 0),
                           ("all_registered_nonempty", joint & (counts > 0)),
                           ("primary_pair_registered_nonempty", both & (counts > 0))]:
            if not mask.any():
                continue
            for method in selected:
                if name.startswith("primary") and method not in ("actloc", "optimized_depthmap"):
                    continue
                pooled.append(dict(features=f, dataset=dataset, routes=len(items), subset=name, method=method,
                                   **compare.metrics(errors[method][mask])))
    table(out, "pooled.csv", pooled)
    status = dict(plans=len(plans), rendered=sum((d / "rendering").is_dir() for d in jobs(root)),
                  scored=len(rows), paired_groups=sum(map(len, common.values())), total=len(list(jobs(root))))
    tmp = out / f"status.{os.getpid()}.tmp"
    tmp.write_text(json.dumps(status, indent=2) + "\n")
    tmp.replace(out / "status.json")
    print(time.ctime(), status, flush=True)
    return status["scored"] == status["total"]


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    output = root / "report"
    output.mkdir(exist_ok=True)
    # Recovery shares all plans with the original experiment.
    plans = planning(root.parent if (root / "quality").is_dir() else root, output)
    previous = None
    while True:
        state = tuple((p / f).exists() for p in jobs(root) for f in ("rendering", "checked.json"))
        if state != previous:
            if report(root, output, plans):
                break
            previous = state
        if "--watch" not in sys.argv:
            break
        time.sleep(15)
