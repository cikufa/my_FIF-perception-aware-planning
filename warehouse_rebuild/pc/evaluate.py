"""Use one existing UnrealCV renderer and the selected warehouse localization pipeline."""
import argparse
import json
import os
import shutil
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


def reuse_capture(root, folder):
    """Copy raw frames from the other frontend only when the commanded poses match."""
    if (folder / "rendering").exists():
        return
    run = folder.parents[3]
    feature, dataset = run.name.split("_", 1)
    relative = folder.relative_to(run)
    for other in jobs.FEATURES:
        if other == feature:
            continue
        source = root / (other + "_" + dataset) / relative
        if not (source / "captured").is_file() or not (source / "rendering").is_dir():
            continue
        if (source / "stamped_Twc_ue.txt").read_bytes() != (folder / "stamped_Twc_ue.txt").read_bytes():
            continue
        poses, _ = jobs.check_plan(folder)
        rendering = source / "rendering"
        jobs.validate_capture(rendering, poses)
        incoming = folder / ("capture-reuse-" + str(time.time_ns()))
        incoming.mkdir()
        (incoming / "images").mkdir()
        for image in (rendering / "images").glob("*.png"):
            shutil.copyfile(image, incoming / "images" / image.name)
        for name in ("img_name_to_colmap_Tcw.txt", "img_nm_to_colmap_cam.txt"):
            shutil.copyfile(rendering / name, incoming / name)
        jobs.validate_capture(incoming, poses)
        (incoming / "capture_source.json").write_text(json.dumps({"source": str(rendering)}, indent=2) + "\n")
        incoming.rename(folder / "rendering")
        return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--port", type=int, default=9000, help="Existing UnrealCV renderer")
    parser.add_argument("--sleep", type=float, default=0.3, help="Original capture settle delay")
    parser.add_argument("--jobs", nargs="+", type=int, help="Only these zero-based jobs.json indices")
    parser.add_argument("--features", nargs="+", choices=jobs.FEATURES,
                        help="Evaluate only the selected localization frontends in the prepared queue.")
    args = parser.parse_args()
    if not (0 <= args.sleep < 60):
        parser.error("Use a finite capture delay between 0 and 60 seconds")
    root = args.root.resolve()
    paths = json.loads((root / "jobs.json").read_text())
    config_path = root / "experiment.json"
    config = json.loads(config_path.read_text()) if config_path.exists() else {}
    shared_plans = config.get("planning_feature") in jobs.FEATURES
    if args.jobs is not None:
        paths = [paths[i] for i in sorted(set(args.jobs))]
    if args.features:
        available = {Path(path).parts[0].split("_", 1)[0] for path in paths}
        missing = set(args.features) - available
        if missing:
            parser.error("No prepared jobs for: " + ", ".join(sorted(missing)))
        paths = [path for path in paths if Path(path).parts[0].split("_", 1)[0] in args.features]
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
            if shared_plans:
                reuse_capture(root, folder)
            capture(folder, args.port, args.sleep)
            print("Register", jobs.key(folder), flush=True)
            matrix_eval.score(folder)


if __name__ == "__main__":
    main()
