"""Plan camera directions for the warehouse localization matrix, without changing xyz."""
import argparse
from contextlib import closing
import json
import logging
import os
from pathlib import Path
import shutil
import subprocess
import sys
from time import perf_counter

import numpy as np
import torch
import yaml

import angles
import fif
from angles import REPO

sys.path.insert(0, str(REPO / "warehouse_rebuild/actloc/matrix"))
from jobs import ROUTES, MAPS, FEATURES
import plan as actloc
import report

DATA = REPO / "act_map_exp/exp_data"
RELEASE = REPO / ".actloc/ActLoc"


def stage(root, matrix, xyz, routes, datasets=MAPS, features=FEATURES, *, xyz_inputs=None, fields=None):
    """Stage a fresh run. The caller reserves root before preparing any missing translations."""
    (root / "logs").mkdir()
    (root / "reference.h5").symlink_to(matrix / "reference.h5")
    common = root / "sift_r1_a30/traj_opt"
    paths = []
    for suffix in routes:
        route = "warehouse_" + suffix
        path = Path(route) / (route + "_none")
        source = xyz_inputs[suffix] if xyz_inputs is not None else xyz / path / "stamped_Twc.txt"
        raw = np.loadtxt(source)
        angles.save(common / path, raw, angles.forward(raw))
        paths.append(path)
    for ds in datasets:
        for feature in features:
            run = root / (feature + "_" + ds)
            original = matrix / run.name
            shutil.copytree(original / "pivot_landmarks", run / "pivot_landmarks")
            for name in ("camera.env", "pivot_params.yaml"):
                shutil.copyfile(original / name, run / name)
            reference = run / "reference"
            if feature == "sift":
                base = DATA / ("warehouse_base_model_" + ds)
                shutil.copytree(base, reference)
            else:
                shutil.copytree(original / "reference", reference)
            shutil.copytree(common, run / "traj_opt_xyz")
    config = dict(routes=routes, xyz=str(xyz), matrix=str(matrix), initial="level camera path tangent",
                  actloc_grid=[6, 18], pivot_mode="native", pivot_export="world_z_zero_roll")
    if fields is None:
        config["field"] = "GP-D (SIFT)"
    else:
        config["fif"] = fields
    (root / "pointing.json").write_text(json.dumps(config, indent=2) + "\n")
    return paths


def pivot(run, paths, backend, env):
    settings = yaml.safe_load((run / "pivot_params.yaml").read_text())["fixed_params"]
    env = dict(env, FOV_OPT_OCCLUSION_BACKEND=backend)
    env.update({"FOV_OPT_" + key.upper(): str(value) for key, value in settings.items()})
    if backend == "depthmap":
        env["FOV_OPT_VISIBILITY_DEPTHMAP_PATH"] = str(DATA / "warehouse_depth_and_landmarks/depthmap.proto")
    name = "optimized_" + backend
    requests = []
    for source in paths:
        (source / name).mkdir()
        requests.append(f"JOB\t{source}\t{source / name}\t0\t{run / 'pivot_landmarks/points3D.txt'}\n")
    log = run.parent / "logs" / (run.name + "-" + name + ".log")
    binary = REPO / ".actloc/bin/pivot_pointing"
    with log.open("w") as stream:
        result = subprocess.run([binary, "--server"], env=env,
                                input="".join(requests)+"EXIT\n", stdout=subprocess.PIPE,
                                stderr=stream, text=True, check=True)
    if result.stdout.count("RESULT\t0\t") != len(paths):
        raise RuntimeError(f"PIVOT failed, see {log}")
    for source in paths:
        initial = np.loadtxt(source / "stamped_Twc.txt")
        planned = np.loadtxt(source / name / "stamped_Twc.txt")
        cols = [0, 4, 8, 12]
        np.testing.assert_allclose(planned[:, cols], initial[:, cols], rtol=0, atol=1e-5)
        # The native writer rounds poses. Preserve input timestamps and centers exactly.
        # The native exporter has already leveled the camera. Validate its
        # rotation before restoring double-precision positions and times.
        commands = angles.extract(planned)
        angles.save(source / name, initial, commands, allow_vertical=True)
        saved = np.loadtxt(source / name / "stamped_Twc.txt")
        np.testing.assert_array_equal(saved[:, cols], initial[:, cols])
        np.testing.assert_allclose(saved[:, [3, 7, 11]], planned[:, [3, 7, 11]], rtol=0, atol=2e-6)
    print(run.name, name, "complete", flush=True)


def learned(run, paths, model, backend, variants=("actloc", "actloc_single")):
    device = torch.device("cpu")
    scene, stats = actloc.load_scene(run, "planner")
    for source in paths:
        raw = np.loadtxt(source / "stamped_Twc.txt")
        yaw = angles.extract(raw)[0, 0]
        seed = (3, (9 + int(np.rint(yaw / np.deg2rad(20)))) % 18)
        start = perf_counter()
        scores, counts = actloc.predict(raw[:, [4, 8, 12]], scene, model, backend, device, torch.float32, "hold")
        inference = perf_counter() - start
        if scores.shape != (100, 6, 18):
            raise ValueError("Expected 108 ActLoc directions per sample")
        for name, penalty in (("actloc", 0.02), ("actloc_single", 0.)):
            if name not in variants:
                continue
            meta = dict(stats, dataset=run.name.split("_", 1)[1], revision=actloc.REVISION,
                        checkpoint_sha256=actloc.WEIGHTS, device="cpu", dtype="torch.float32",
                        landmarks="planner", empty="hold", penalty=penalty, initial_cell=seed)
            folder = source / name
            actloc.write_selection(folder, raw, scores, counts, meta, inference, seed)
            with np.load(folder / "locmaps.npz") as locmaps:
                row, col = locmaps["cells"].T
            selected = np.deg2rad(20 * np.column_stack((col - 9, 3 - row)))
            native = np.loadtxt(folder / "stamped_Twc.txt")[:, 1:].reshape(-1, 4, 4)
            np.testing.assert_allclose(native[:, :3, :3], angles.rotations(selected), atol=2e-6, rtol=0)
            angles.save(folder, raw, selected)


def load_actloc():
    checkpoint = actloc.check_release(RELEASE)
    # Patel and ActLoc each ship a top-level utils package. Keep the warehouse
    # COLMAP reader accessible and resolve ActLoc's own read_write_model too.
    import utils
    actloc_utils = str(RELEASE / "utils")
    if actloc_utils not in utils.__path__:
        utils.__path__.append(actloc_utils)
    sys.path.insert(0, str(RELEASE))
    torch.set_num_threads(3)
    backend = actloc.import_cpu_model()
    logging.getLogger().setLevel(logging.ERROR)
    model = backend.load_model(str(checkpoint), torch.device("cpu")).to(dtype=torch.float32)
    return model, backend


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New matrix directory")
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=ROUTES)
    parser.add_argument("--matrix", type=Path, default=REPO / "act_map_exp/trace_actloc/matrix")
    parser.add_argument("--xyz", type=Path, help="Translation-only traj_opt_xyz directory")
    args = parser.parse_args()
    root, matrix = args.output.resolve(), args.matrix.resolve()
    xyz = args.xyz.resolve() if args.xyz else matrix / "sift_r1_a30/traj_opt"
    env = {k: v for k, v in os.environ.items() if not k.startswith("FOV_OPT_")}
    lib = REPO.parent / "tools/bionic-root/usr/lib"
    env["LD_LIBRARY_PATH"] = f"{lib}/x86_64-linux-gnu:{lib}"
    root.mkdir(parents=True)
    paths = stage(root, matrix, xyz, args.routes)
    for ds in MAPS:
        with closing(fif.Field(ds, env)) as field:
            for path in paths:
                source = root / ("sift_" + ds) / "traj_opt_xyz" / path
                fif.plan(field, np.loadtxt(source / "stamped_Twc.txt"), source / "fif_pointing")
                # Both localization frontends evaluate the same precomputed GP-D field.
                shutil.copytree(source / "fif_pointing",
                                root / ("superpoint_" + ds) / "traj_opt_xyz" / path / "fif_pointing")
    model, backend = load_actloc()
    for ds in MAPS:
        for feature in FEATURES:
            run = root / (feature + "_" + ds)
            sources = [run / "traj_opt_xyz" / path for path in paths]
            for mode in ("none", "depthmap"):
                pivot(run, sources, mode, env)
            learned(run, sources, model, backend)
    output = root / "report"
    output.mkdir()
    report.report(root, output, report.planning(root, output))


if __name__ == "__main__":
    main()
