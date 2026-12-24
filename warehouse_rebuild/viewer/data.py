"""Read the run directories without modifying the experimental data."""

from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from zipfile import ZipFile

import numpy as np
import pandas as pd
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
ARCHIVE = HERE.parent / "actloc/matrix"
ROOT = Path(os.environ.get("PIVOT_MATRIX", REPO / "act_map_exp/trace_actloc/matrix")).expanduser()
ROUTES = ["warehouse_" + r for r in ("mid", "top", "diagonal", "bottom", "left", "right", "side")]
DATASETS = ["r1_a30", "r2_a20"]
FRONTS = ["superpoint", "sift"]
NAMES = {
    "optimized_depthmap": "PIVOT · Depth",
    "optimized_none": "PIVOT · No depth",
    "actloc": "ActLoc · Multi",
    "actloc_single": "ActLoc · Single",
    "fif_gp_det": "FIF · GP-D",
    "fif_gp_det_pitch": "FIF · GP-D + pitch",
    "gp_det": "FIF · GP-D",
    "gp_trace": "FIF · GP-T",
    "quad_det": "FIF · Quad-D",
    "quad_trace": "FIF · Quad-T",
    "pc_det": "FIF · PC-D",
    "pc_trace": "FIF · PC-T",
    "none": "FIF · No info",
    "optimized": "PIVOT",
    "fif_pointing": "FIF · GP-D yaw/pitch",
}
COLORS = [
    "#00796f",
    "#2789bf",
    "#7554c3",
    "#b25293",
    "#d26a23",
    "#bb3c4e",
    "#b77914",
    "#58769e",
    "#5b8741",
    "#965981",
    "#605f99",
    "#855e45",
    "#475569",
]
PRIMARY = list(NAMES)[:4]
POINTING = (ROOT / "pointing.json").exists()
if POINTING:
    PRIMARY.append("fif_pointing")
    ROUTES = ["warehouse_" + r for r in json.loads((ROOT / "pointing.json").read_text())["routes"]]
PAPER_LIMIT = (1.0, 10.0)
THRESHOLDS = {
    "1 m / 10°": PAPER_LIMIT,
    "5 m / 10°": (5.0, 10.0),
    "0.5 m / 5°": (0.5, 5.0),
    "0.25 m / 2°": (0.25, 2.0),
    "0.1 m / 1°": (0.1, 1.0),
}


def nonempty(path):
    """A power loss can leave a filename behind before its data reaches disk."""
    return path.is_file() and path.stat().st_size > 0


@dataclass(frozen=True)
class View:
    front: str
    dataset: str
    route: str
    method: str
    folder: Path
    source: str = "Matrix"
    corrected: bool = False

    @property
    def label(self):
        return NAMES.get(self.method, self.method.replace("_", " ")) + (
            " · " + self.source if self.source not in ("Matrix", "GP-D") else ""
        )

    @property
    def key(self):
        return f"{self.front}_{self.dataset}-{self.route}-{self.method}"

    @property
    def color(self):
        return (
            COLORS[list(NAMES).index(self.method) % len(COLORS)] if self.method in NAMES else "#48566e"
        )

    @property
    def archived(self):
        return self.source in ("Matrix", "GP-D") and not ROOT.exists()

    @property
    def archive_file(self):
        name = "fif_localizations.npz" if self.source == "GP-D" else "localizations.npz"
        return result_dir(self.corrected) / name

    @property
    def plan(self):
        if self.corrected and not self.archived:
            return ROOT / self.folder.relative_to(ROOT / "recovery")
        return self.folder

    @property
    def frames(self):
        return self.folder / "rendering/images"

    @property
    def preview_file(self):
        return ARCHIVE / "results/previews" / (self.route + ".zip")

    @property
    def preview(self):
        return self.archived and nonempty(self.preview_file)

    @property
    def ready(self):
        if self.archived:
            return self.key in archive_results(self.corrected)
        if self.source in ("Matrix", "GP-D") and not nonempty(self.folder / "checked.json"):
            return False
        return nonempty(self.folder / "pose_errors.txt")


def result_dir(corrected):
    path = ARCHIVE / "results"
    return path / "original" if not corrected and (path / "original").exists() else path


def has_recovery():
    if ROOT.exists():
        return (ROOT / "recovery/quality").is_dir()
    return (ARCHIVE / "results/original/queries.csv").is_file()


def discover(corrected=False):
    base = ROOT / "recovery" if corrected else ROOT
    entries = []
    for front in FRONTS:
        for ds in DATASETS:
            for route in ROUTES:
                sub = Path(f"{front}_{ds}") / "traj_opt_xyz" / route / (route + "_none")
                for method in PRIMARY:
                    d = ROOT / sub / method
                    if not ROOT.exists() or (d / "stamped_Twc.txt").exists():
                        entries.append(
                            View(front, ds, route, method, base / sub / method, corrected=corrected)
                        )
                if ds == "r1_a30" and route == "warehouse_mid":
                    for method in ("fif_gp_det", "fif_gp_det_pitch"):
                        d = ROOT / "fif" / sub / method
                        v = View(
                            front, ds, route, method, base / "fif" / sub / method, "GP-D", corrected
                        )
                        if (d / "stamped_Twc.txt").exists() or (v.archived and v.ready):
                            entries.append(v)
    # Optional native FIF run directories. Keep independent runs as separate series.
    for name in filter(None, os.getenv("PIVOT_EXTRA_RUNS", "").split(os.pathsep)):
        run = Path(name).expanduser()
        cfg = yaml.safe_load((run / "trajopt_pipeline.yaml").read_text())
        for route in ROUTES:
            for folder in sorted((run / "traj_opt" / route).glob(route + "_*")):
                method = folder.name[len(route) + 1 :]
                if (folder / "stamped_Twc.txt").is_file():
                    entries.append(View("sift", cfg["dataset"], route, method, folder, run.name))
    return entries


@lru_cache(maxsize=2)
def archive_results(corrected=False):
    files = [result_dir(corrected) / name for name in ("queries.csv", "fif_queries.csv")]
    tables = [pd.read_csv(path, float_precision="round_trip") for path in files if path.is_file()]
    if not tables:
        return {}
    frame = pd.concat(tables, ignore_index=True)
    return {
        f"{f}_{ds}-{route}-{m}": g.sort_values("sample")
        for (f, ds, route, m), g in frame.groupby(["features", "dataset", "route", "method"])
    }


def trace(v):
    if v.archived:
        with np.load(v.archive_file if v.source == "GP-D" else ARCHIVE / "plans.npz") as a:
            return a[v.key]
    return np.loadtxt(v.plan / "stamped_Twc.txt", ndmin=2)


@lru_cache(maxsize=1)
def archive_quality():
    path = ARCHIVE / "results/capture_quality.csv"
    if not path.is_file():
        return {}
    return {key: g["sample"].to_list() for key, g in pd.read_csv(path).groupby("batch")}


def uniform_samples(v):
    """Return original uniform indices or None while the image check is outstanding."""
    if v.source not in ("Matrix", "GP-D"):
        return None
    if v.archived:
        if not (ARCHIVE / "results/capture_quality.csv").exists():
            return None
        return archive_quality().get(v.key, [])
    path = ROOT / "recovery/quality" / (v.key + ".json")
    return json.loads(path.read_text())["uniform"] if nonempty(path) else None


def sample_indices(n, count):
    if count > n:
        raise ValueError("More queries than trajectory poses")
    return np.arange(count) * (n - 1) // max(count - 1, 1)


def query_data(v):
    """Return original pose indices and errors. Missing registration and pending are distinct."""
    if not v.ready:
        return np.array([], int), np.empty((0, 2))
    if v.archived:
        frame = archive_results(v.corrected)[v.key]
        return frame["sample"].to_numpy(int), frame[["translation_m", "rotation_deg"]].to_numpy()
    values = np.loadtxt(v.folder / "pose_errors.txt", usecols=(1, 2), ndmin=2)
    count = len(values)
    if not count:
        return np.array([], int), values
    return sample_indices(len(trace(v)), count), values


def outcomes(errors, limit):
    valid = np.isfinite(errors).all(axis=1)
    ok = valid & (errors[:, 0] < limit[0]) & (errors[:, 1] < limit[1])
    return np.where(ok, "Pass", np.where(valid, "Outside", "Miss"))


def paper_metrics(errors):
    """PIVOT Fig. 7 and Table I. Overflow uses all requests as denominator."""
    errors = np.asarray(errors, dtype=float).reshape(-1, 2)
    valid = np.isfinite(errors).all(axis=1)
    n = len(errors)
    registered = errors[valid]
    return dict(
        registration_failure_rate=float((~valid).mean()) if n else np.nan,
        translation_overflow_rate=float((valid & (errors[:, 0] > PAPER_LIMIT[0])).mean()) if n else np.nan,
        rotation_overflow_rate=float((valid & (errors[:, 1] > PAPER_LIMIT[1])).mean()) if n else np.nan,
        mean_m=float(registered[:, 0].mean()) if len(registered) else np.nan,
        mean_deg=float(registered[:, 1].mean()) if len(registered) else np.nan,
    )


def summary(v, limit):
    _, e = query_data(v)
    state = outcomes(e, limit)
    valid = state != "Miss"
    ok = state == "Pass"
    axis = trace(v)[:, [3, 7, 11]]
    axis /= np.linalg.norm(axis, axis=1)[:, None]
    step = np.rad2deg(np.arccos(np.clip((axis[:-1] * axis[1:]).sum(1), -1, 1)))
    bad = uniform_samples(v)
    return dict(
        front=v.front,
        map=v.dataset,
        route=v.route,
        method=v.label,
        requested=len(e),
        original_uniform=len(bad) if bad is not None else None,
        registered=int(valid.sum()),
        passed=int(ok.sum()),
        missed=int((~valid).sum()),
        outside=int((valid & ~ok).sum()),
        success=ok.mean(),
        **paper_metrics(e),
        pass_m=e[ok, 0].mean() if ok.any() else np.nan,
        pass_deg=e[ok, 1].mean() if ok.any() else np.nan,
        median_m=np.median(e[valid, 0]) if valid.any() else np.nan,
        median_deg=np.median(e[valid, 1]) if valid.any() else np.nan,
        mean_step=step.mean() if len(step) else 0.0,
        max_step=step.max() if len(step) else 0.0,
    )


def register_previews(v, indices):
    """Extract just this series from a route pack. Use the original frame on marked misses."""
    prefix = v.key.replace("superpoint_", "sift_", 1) if v.source == "GP-D" else v.key
    updated = v.preview_file.stat().st_mtime_ns
    folder = hashlib.sha256(f"{prefix}:{v.corrected}:{updated}".encode()).hexdigest()[:24]
    target = HERE / "static" / folder
    target.mkdir(exist_ok=True, parents=True)
    original = set(uniform_samples(v) or []) if not v.corrected else set()
    names = {}
    with ZipFile(v.preview_file) as pack:
        for i in indices:
            name = f"{i:05d}.webp"
            file = target / name
            if not file.exists():
                source = "uniform.webp" if i in original else prefix + "/" + name
                contents = pack.read(source)
                with tempfile.NamedTemporaryFile(dir=target, delete=False) as tmp:
                    tmp.write(contents)
                os.replace(tmp.name, file)
            names[int(i)] = f"app/static/{folder}/{name}"
    return names


def register_images(v, indices):
    """Expose only the selected run's named query PNGs to Streamlit's loopback server."""
    if v.preview:
        return register_previews(v, indices)
    if not v.frames.is_dir():
        return {}
    path = v.frames.resolve()
    identifier = hashlib.sha256(f"{path}:{path.stat().st_mtime_ns}".encode()).hexdigest()[:24]
    target = HERE / "static" / identifier
    target.mkdir(exist_ok=True, parents=True)
    names = {}
    for index, sample in enumerate(indices):
        name = f"{index:05d}.png"
        image, output = path / name, target / name
        if image.is_symlink() or not nonempty(image):
            continue
        if not output.exists():
            try:
                os.link(image, output)
            except FileExistsError:
                pass
            except OSError:
                with tempfile.NamedTemporaryFile(dir=target, delete=False) as tmp:
                    with image.open("rb") as src:
                        shutil.copyfileobj(src, tmp)
                os.replace(tmp.name, output)
        names[int(sample)] = f"app/static/{identifier}/{name}"
    return names


def map_points(v):
    archive = ARCHIVE / "results/landmarks.npz"
    if v.archived and archive.is_file():
        with np.load(archive) as a:
            return a[f"{v.front}_{v.dataset}"]
    path = ROOT / f"{v.front}_{v.dataset}/pivot_landmarks/points3D.txt"
    return np.loadtxt(path, usecols=(1, 2, 3), ndmin=2) if path.is_file() else np.empty((0, 3))


def estimates(v, n, indices):
    centers = np.full((n, 3), np.nan)
    if v.archived and v.ready:
        with np.load(v.archive_file) as a:
            centers[indices] = a[v.key + "-Twc"][:, :3, 3]
    elif v.ready and (v.folder / "registered_poses_ue.txt").exists():
        for row in (v.folder / "registered_poses_ue.txt").read_text().splitlines():
            cols = row.split()
            if cols and not row.startswith("#"):
                idx = int(Path(cols[0]).stem)
                centers[indices[idx]] = np.array(cols[1:4], float) * [1, -1, 1]
    return centers


def clean(arr, precision=6):
    a = np.round(arr, precision)
    return np.where(np.isfinite(a), a.astype(object), None).tolist()


def view_data(v, limit):
    raw = trace(v)
    n = len(raw)
    poses = raw[:, 1:].reshape(n, 4, 4)
    idx, errors = query_data(v)
    queried = idx
    if not v.ready and v.frames.is_dir():
        queried = sample_indices(n, len(list(v.frames.glob("*.png"))))
    frames = register_images(v, queried)
    states = np.full(n, "Pending" if not v.ready else "Unsampled", dtype=object)
    states[idx] = outcomes(errors, limit)
    full = np.full((n, 2), np.nan)
    full[idx] = errors
    result = dict(
        id=v.source + ":" + v.key,
        title=v.label,
        plan_source=(
            f"{v.archive_file.name if v.source == 'GP-D' else 'plans.npz'} / {v.key}"
            if v.archived else str((v.plan / "stamped_Twc.txt").relative_to(
                ROOT if v.source in ("Matrix", "GP-D") else v.plan.parents[2].parent
            ))
        ),
        method=v.method,
        color=v.color,
        corrected=v.corrected,
        uniform=uniform_samples(v),
        front=v.front,
        fixed=v.source == "Matrix",
        ready=v.ready,
        frames=frames,
        n=n,
        state=states.tolist(),
        errors=clean(full, 8),
        times=clean(raw[:, 0], 3),
        pose=clean(poses[:, :3]),
        estimated=clean(estimates(v, n, idx)),
        passed=int(np.count_nonzero(states == "Pass")),
        total=len(idx),
    )
    if v.method.startswith("actloc") and v.source == "Matrix":
        if v.archived:
            with np.load(ARCHIVE / "plans.npz") as a:
                k = v.key.removesuffix("_single")
                cells, scores, counts = a[v.key + "-cells"], a[k + "-scores"], a[k + "-counts"]
        else:
            with np.load(v.plan / "locmaps.npz") as a:
                cells, scores, counts = a["cells"], a["scores"], a["counts"]
        result.update(cells=cells.tolist(), grid=clean(scores, 4), counts=counts.tolist())
    if v.ready and v.front == "superpoint":
        if v.archived:
            with np.load(v.archive_file) as a:
                result["support"] = a[v.key + "-support"].tolist()
        elif (v.folder / "estimates").exists():
            recs = [json.loads(p.read_text()) for p in sorted((v.folder / "estimates").glob("*.json"))]
            result["support"] = [[r["keypoints"], r["correspondences"], r["inliers"]] for r in recs]
    return result


def paired_samples(a, b, limit):
    """Keep missing poses in the denominator, aligning independently sampled runs by time."""
    if (a.route, a.dataset) != (b.route, b.dataset):
        raise ValueError("Comparisons require one route and map")
    tables = []
    for v in (a, b):
        idx, e = query_data(v)
        trace_at_query = trace(v)[idx]
        bad = uniform_samples(v)
        empty = np.zeros(len(idx), dtype=bool)
        if v.source == "Matrix" and v.method.startswith("actloc"):
            path = ARCHIVE / "plans.npz" if v.archived else v.folder / "locmaps.npz"
            key = v.key.removesuffix("_single") + "-counts" if v.archived else "counts"
            with np.load(path) as data:
                empty = data[key][idx] == 0
        tables.append(
            pd.DataFrame(
                dict(
                    time_s=trace_at_query[:, 0].round(6),
                    sample=idx,
                    feature=v.front,
                    method=v.label,
                    x=trace_at_query[:, 4],
                    y=trace_at_query[:, 8],
                    z=trace_at_query[:, 12],
                    translation_m=e[:, 0],
                    rotation_deg=e[:, 1],
                    status=outcomes(e, limit),
                    held=empty,
                    original_uniform=np.isin(idx, bad) if bad is not None else None,
                )
            )
        )
    pairs = tables[0].merge(tables[1], on="time_s", suffixes=("_a", "_b"), validate="1:1")
    pairs.insert(0, "route", a.route)
    pairs.insert(1, "map", a.dataset)
    pairs["separation_m"] = np.sqrt(sum((pairs[k + "_a"] - pairs[k + "_b"]) ** 2 for k in "xyz"))
    a_ok, b_ok = pairs.status_a == "Pass", pairs.status_b == "Pass"
    pairs["outcome"] = np.select([a_ok & b_ok, a_ok, b_ok], ["Both", "A only", "B only"], "Neither")
    return pairs
