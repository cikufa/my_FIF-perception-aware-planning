"""Run matched S2 multistart objectives on saved PIVOT xyz paths."""
import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from time import perf_counter

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(HERE.parent / "pointing"), str(HERE.parent / "actloc/matrix")]
import angles
from jobs import MAPS, ROUTES, key, check_plan

DATA = REPO / "act_map_exp/exp_data"
METHODS = ("pivot", "pc_trace", "pc_logdet")


def plan(source, method, args):
    run = source.parents[2]
    output = source / method
    output.mkdir()
    env = {k: v for k, v in os.environ.items() if not k.startswith("FOV_OPT_")}
    lib = REPO.parent / "tools/bionic-root/usr/lib"
    env["LD_LIBRARY_PATH"] = f"{lib}/x86_64-linux-gnu:{lib}"
    settings = yaml.safe_load((run / "pivot_params.yaml").read_text())["fixed_params"]
    settings.update(trajectory_jacobian_step=0, occlusion_backend="depthmap",
                    visibility_depthmap_path=DATA / "warehouse_depth_and_landmarks/depthmap.proto")
    env.update({"FOV_OPT_" + k.upper(): str(v) for k, v in settings.items()})
    env.update(PC_METHOD=method, PC_SIGMA=str(args.sigma), PC_EPSILON=str(args.epsilon),
               PC_STARTS=str(args.starts))
    job = f"JOB\t{source}\t{output}\t0\t{run / 'pivot_landmarks/points3D.txt'}\nEXIT\n"
    with (run.parent / "logs" / (key(output) + ".plan.log")).open("w") as log:
        start = perf_counter()
        proc = subprocess.run([REPO / ".actloc/pc/pc_planner", "--server"], env=env, cwd=output,
                              input=job, text=True, stdout=subprocess.PIPE, stderr=log, check=True)
        elapsed = perf_counter() - start
    if "RESULT\t0\t" not in proc.stdout:
        raise RuntimeError(proc.stdout)
    with (output / "optimization_timing.csv").open() as f:
        timing = next(csv.DictReader(f))
    if timing["prefilter_backend"] != "depthmap":
        raise ValueError("Missing depth filter")
    # Keep the original double centers/times and choose one level roll convention
    # for all S2 solutions. Native PIVOT stores positions and rotations as float.
    raw = np.loadtxt(source / "stamped_Twc.txt")
    native = np.loadtxt(output / "stamped_Twc.txt")
    np.testing.assert_array_equal(native[:, 0], raw[:, 0])
    cols = [4, 8, 12]
    np.testing.assert_array_equal(native[:, cols], raw[:, cols].astype(np.float32))
    x, y, z = native[:, [3, 7, 11]].T
    angles.save(output, raw, np.column_stack((np.arctan2(y, x), np.arctan2(z, np.hypot(x, y)))))
    check_plan(output)
    planned = np.loadtxt(output / "stamped_Twc.txt")
    np.testing.assert_array_equal(planned[:, [0]+cols], raw[:, [0]+cols])
    np.testing.assert_allclose(planned[:, [3, 7, 11]], native[:, [3, 7, 11]], atol=2e-6)
    info = {k: v for k, v in env.items() if k.startswith(("FOV_OPT_", "PC_"))}
    info["process_s"] = elapsed
    (output / "settings.json").write_text(json.dumps(info, indent=2) + "\n")
    print(key(output), timing, flush=True)
    return (output / "occlusion_visible_indices.txt").read_bytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--matrix", type=Path, default=REPO / "act_map_exp/trace_actloc/matrix")
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=["mid"])
    parser.add_argument("--sigma", type=float, default=1.)
    parser.add_argument("--epsilon", type=float, default=1e-6)
    parser.add_argument("--starts", type=int, choices=range(1, 7), default=3)
    args = parser.parse_args()
    if not all(np.isfinite(v) and v > 0 for v in (args.epsilon, args.sigma)):
        parser.error("epsilon and sigma must be finite and positive")
    root = args.output.resolve()
    root.mkdir(parents=True)
    (root / "logs").mkdir()
    folders = []
    for ds in MAPS:
        run = root / ("sift_" + ds)
        original = args.matrix / run.name
        shutil.copytree(original / "pivot_landmarks", run / "pivot_landmarks")
        for name in ("camera.env", "pivot_params.yaml"):
            shutil.copyfile(original / name, run / name)
        shutil.copytree(DATA / ("warehouse_base_model_" + ds), run / "reference")
        for suffix in args.routes:
            route = "warehouse_" + suffix
            path = Path(route) / (route + "_none") / "stamped_Twc.txt"
            common = root / "sift_r1_a30/traj_opt" / path
            if not common.exists():
                common.parent.mkdir(parents=True)
                shutil.copyfile(args.matrix / "sift_r1_a30/traj_opt" / path, common)
            source = run / "traj_opt_xyz" / path.parent
            source.mkdir(parents=True)
            shutil.copyfile(common, source / path.name)
            indices = [plan(source, method, args) for method in METHODS]
            if not indices[0] or len(set(indices)) != 1:
                raise ValueError("Different retained landmarks")
            folders.extend(str((source / method).relative_to(root)) for method in METHODS)
    (root / "jobs.json").write_text(json.dumps(folders, indent=2) + "\n")


if __name__ == "__main__":
    main()
