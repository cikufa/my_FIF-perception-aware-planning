"""Drive a private renderer, recovering from UnrealCV timeouts without losing completed batches."""
import os
from pathlib import Path
import subprocess as sp
import tempfile
import sys
import time
import traceback

from jobs import check_plan, claim, jobs, key, validate_capture, HERE

binary = Path(os.environ["FIF_PY3"]) / "bin/python"
repo = Path(os.environ["FIF_REPO"])
renderer = None


def configure(directory, number):
    global root, port
    root, port = directory, number
    os.environ["UNREALCV_PORT"] = str(port)


def stop():
    if renderer and renderer.poll() is None:
        renderer.terminate()
        try:
            renderer.wait(timeout=10)
        except sp.TimeoutExpired:
            renderer.kill()
            renderer.wait()


def start():
    global renderer
    if renderer and renderer.poll() is None:
        return
    with (root / "logs" / f"engine{port}.log").open("ab") as log:
        renderer = sp.Popen(["bash", HERE / "renderer.sh", root, str(port)], stdout=log, stderr=sp.STDOUT)
    # A raw TCP probe leaves a half-open UnrealCV connection in this UE build.
    time.sleep(26)
    if renderer.poll() is not None:
        raise RuntimeError(f"UE exited {renderer.returncode}")
    # Warm up in two reference views before moving the camera on the query path.
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        path = Path(tmp)
        for name in ("camera.env", "reference"):
            (path / name).symlink_to(root / "sift_r1_a30" / name)
        sp.run([binary, HERE.parents[1] / "probe_renderer.py", repo, path],
               timeout=100, check=True)


def capture(folder, poses=None):
    if poses is None:
        poses, _ = check_plan(folder)
    start()
    incoming = folder / ("frames-" + str(time.time_ns()))
    with (root / "logs" / (key(folder) + ".render.log")).open("ab") as log:
        process = sp.Popen([binary, repo / "act_map_exp/colmap_scripts/my_render_ue.py",
                folder / "stamped_Twc_ue.txt", "--sleep", "2", "--save_dir", incoming],
               stdout=log, stderr=sp.STDOUT)
        previous, last = -1, time.monotonic()
        while process.poll() is None:
            count = len(list((incoming / "images").glob("*.png")))
            if count != previous:
                previous, last = count, time.monotonic()
            if renderer.poll() is not None or time.monotonic() - last > 100:
                process.kill()
                process.wait()
                raise RuntimeError("UnrealCV stopped delivering frames")
            time.sleep(3)
        if process.returncode:
            raise RuntimeError(f"Capture exited {process.returncode}")
    validate_capture(incoming, poses)
    incoming.rename(folder / "rendering")


def main():
    failed = {}
    while True:
        todo = [f for f in jobs(root) if not (f / "rendering").exists()]
        if not todo:
            return
        for folder in todo:
            if not (folder / "stamped_Twc_ue.txt").exists() or failed.get(folder, 0) > time.time():
                continue
            if (folder / "capture").is_dir() and time.time() - (folder / "capture/images").stat().st_mtime < 180:
                continue
            with claim(root, folder, "render") as got:
                if not got or (folder / "rendering").exists():
                    continue
                print(time.ctime(), "start", key(folder), flush=True)
                try:
                    capture(folder)
                    print(time.ctime(), "done", key(folder), flush=True)
                except Exception:
                    traceback.print_exc()
                    failed[folder] = time.time() + 120
                    stop()
                    time.sleep(10)
                break
        else:
            stop()
            time.sleep(20)


if __name__ == "__main__":
    configure(Path(sys.argv[1]).resolve(), int(sys.argv[2]))
    try:
        main()
    finally:
        stop()
