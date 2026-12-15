"""Use one existing UnrealCV renderer and the selected warehouse localization pipeline."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

MATRIX = Path(__file__).resolve().parents[1] / "actloc/matrix"
sys.path.insert(0, str(MATRIX))
import jobs
import evaluate as matrix_eval


def capture(folder, port, delay):
    poses, _ = jobs.check_plan(folder)
    rendering = folder / "rendering"
    if rendering.exists():
        # Validate existing frames. A failed batch needs inspection, and is never
        # silently replaced or selectively recaptured by this runner.
        from PIL import Image
        jobs.validate_capture(rendering, poses)
        for image in sorted((rendering / "images").glob("*.png")):
            with Image.open(image) as frame:
                if all(lo == hi for lo, hi in frame.convert("RGB").getextrema()):
                    raise RuntimeError(f"Uniform RGB in {image}. Inspect this batch before continuing.")
    else:
        incoming = folder / ("capture-" + str(time.time_ns()))
        env = dict(os.environ, UNREALCV_PORT=str(port))
        script = Path(os.environ["FIF_REPO"]) / "act_map_exp/colmap_scripts/my_render_ue.py"
        binary = Path(os.environ["FIF_PY3"]) / "bin/python"
        log = folder.parents[4] / "logs" / (jobs.key(folder) + ".render.log")
        with log.open("ab") as stream:
            subprocess.run([binary, script, folder / "stamped_Twc_ue.txt",
                            "--sleep", str(delay), "--fail-on-uniform", "--save_dir", incoming],
                           env=env, stdout=stream, stderr=subprocess.STDOUT,
                           timeout=1800, check=True)
        jobs.validate_capture(incoming, poses)
        incoming.rename(rendering)
    (folder / "captured").touch()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--port", type=int, default=9000, help="Existing UnrealCV renderer")
    parser.add_argument("--sleep", type=float, default=0.3, help="Original capture settle delay")
    parser.add_argument("--jobs", nargs="+", type=int, help="Only these zero-based jobs.json indices")
    args = parser.parse_args()
    if not (0 <= args.sleep < 60):
        parser.error("Use a finite capture delay between 0 and 60 seconds")
    root = args.root.resolve()
    paths = json.loads((root / "jobs.json").read_text())
    if args.jobs is not None:
        paths = [paths[i] for i in sorted(set(args.jobs))]
    # Original stages remain ordered: capture, feature extraction, matching,
    # fixed-reference registration, then pose-error scoring. No worker starts,
    # restarts, or modifies the renderer.
    for path in paths:
        folder = root / path
        matrix_eval.feature = folder.parents[3].name.split("_", 1)[0]
        if matrix_eval.feature not in jobs.FEATURES:
            raise ValueError("Unknown localization pipeline in " + path)
        if not (folder / "checked.json").exists():
            print("Capture", jobs.key(folder), flush=True)
            capture(folder, args.port, args.sleep)
            print("Register", jobs.key(folder), flush=True)
            matrix_eval.score(folder)


if __name__ == "__main__":
    main()
