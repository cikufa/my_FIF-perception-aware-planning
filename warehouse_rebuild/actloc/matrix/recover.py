"""Separate same-pose recapture experiment for uniform RGB images, blind to pose errors."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from PIL import Image

from audit import fif_jobs
from jobs import claim, jobs, key, validate_capture, HERE, FEATURES, MAPS
import render


def write_json(path, info):
    tmp = path.with_suffix(f".{os.getpid()}.tmp")
    tmp.write_text(json.dumps(info, indent=2) + "\n")
    tmp.replace(path)


def link(source, dest):
    if not dest.is_symlink() and source.exists():
        dest.symlink_to(source)


def paths(root):
    if (root / "fif").is_dir():
        yield from fif_jobs(root)
    yield from jobs(root)


def uniform(file):
    with Image.open(file) as im:
        if im.size != (640, 480):
            raise ValueError(f"Invalid size in {file}")
        return all(low == high for low, high in im.convert("RGB").getextrema())


def prepare(root, folder):
    """Read each PNG before looking at any registration. Leave original captures intact."""
    working = root / "recovery"
    dest = working / folder.relative_to(root)
    out = working / "quality" / (key(folder) + ".json")
    if out.exists():
        return json.loads(out.read_text())
    if not (folder / "rendering").is_dir():
        return None
    dest.parent.mkdir(exist_ok=True, parents=True)
    ue = np.loadtxt(folder / "stamped_Twc_ue.txt")
    gt = validate_capture(folder / "rendering", ue)
    bad = [i for i, row in enumerate(gt) if uniform(folder / "rendering/images" / row[0])]
    for file in ("stamped_Twc.txt", "stamped_Twc_ue.txt"):
        link(folder.parent / file, dest.parent / file)
    if not bad:
        link(folder, dest)
    else:
        dest.mkdir(exist_ok=True)
        for file in (
            "stamped_Twc.txt",
            "stamped_Twc_ue.txt",
            "optimization_timing.csv",
            "locmaps.npz",
            "actloc.json",
            "decisions.csv",
        ):
            link(folder / file, dest / file)
        if "fif" in folder.parts and folder.parents[3].name.startswith("superpoint"):
            shared = working / "fif/sift_r1_a30" / dest.relative_to(dest.parents[3])
            if not (dest / "rendering").is_symlink():
                (dest / "rendering").symlink_to(shared / "rendering")
        else:
            pending = dest / "pending"
            (pending / "images").mkdir(exist_ok=True, parents=True)
            for name in ("img_nm_to_colmap_cam.txt", "img_name_to_colmap_Tcw.txt"):
                link(folder / "rendering" / name, pending / name)
            for i, row in enumerate(gt):
                if i not in bad:
                    image = pending / "images" / row[0]
                    if not image.exists():
                        os.link(folder / "rendering/images" / row[0], image)
    info = dict(batch=key(folder), uniform=bad)
    write_json(out, info)
    print(time.ctime(), "scanned", key(folder), len(bad), "uniform", flush=True)
    return info


def scan(root):
    work = root / "recovery"
    for feature in FEATURES:
        for dataset in MAPS:
            run = work / (feature + "_" + dataset)
            run.mkdir(exist_ok=True)
            for name in ("traj_opt", "pivot_landmarks"):
                link(root / run.name / name, run / name)
    while True:
        done = 0
        for folder in paths(root):
            if prepare(root, folder) is not None:
                done += 1
        if done == len(list(paths(root))):
            return
        time.sleep(15)


def capture(root, port):
    render.configure(root, port)
    work = root / "recovery"
    while True:
        done = 0
        for folder in paths(root):
            dest = work / folder.relative_to(root)
            if (dest / "rendering").is_dir():
                done += 1
                continue
            if (
                not (work / "quality" / (key(folder) + ".json")).is_file()
                or not (dest / "pending").is_dir()
            ):
                continue
            with claim(root, folder, "recapture") as got:
                if not got or (dest / "rendering").is_dir():
                    continue
                render.start()
                meta = work / "quality" / (key(folder) + ".json")
                bad = json.loads(meta.read_text())["uniform"]
                print(time.ctime(), "capturing", key(folder), len(bad), flush=True)
                with subprocess.Popen(
                    [render.binary, "-u", HERE / "recapture.py", dest, meta]
                ) as client:
                    previous, last = -1, time.monotonic()
                    while client.poll() is None:
                        count = len(list((dest / "pending/images").glob("*.png")))
                        if count != previous:
                            previous, last = count, time.monotonic()
                        if render.renderer.poll() is not None or time.monotonic() - last > 110:
                            client.kill()
                            raise RuntimeError("Recapture engine stopped returning images")
                        time.sleep(2)
                    if client.returncode:
                        raise RuntimeError("Recapture exited with code %d" % client.returncode)
                for i in bad:
                    if uniform(dest / "pending/images" / f"{i:05d}.png"):
                        raise ValueError(f"Uniform recapture in {dest} at {i}")
                validate_capture(dest / "pending", np.loadtxt(folder / "stamped_Twc_ue.txt"))
                (dest / "pending").rename(dest / "rendering")
                print(time.ctime(), "complete", key(folder), flush=True)
                break
        else:
            if done == len(list(paths(root))):
                return
            render.stop()
            time.sleep(15)


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    (root / "recovery/quality").mkdir(exist_ok=True, parents=True)
    if sys.argv[2] == "scan":
        scan(root)
    elif sys.argv[2] == "capture":
        try:
            capture(root, int(sys.argv[3]))
        finally:
            render.stop()
    else:
        raise ValueError(sys.argv[2])
