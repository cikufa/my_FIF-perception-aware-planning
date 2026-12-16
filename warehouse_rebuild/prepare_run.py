#!/usr/bin/env python3
"""Create fresh planning and evaluation configs from the fork's catalogues."""
import argparse
import math
import shlex
import shutil
import subprocess
from pathlib import Path
from collections import defaultdict, deque

import yaml


def read_yaml(path):
    return yaml.safe_load(path.read_text())


def write_yaml(path, data):
    path.write_text(yaml.safe_dump(data, default_flow_style=False))


def pinhole_settings(path):
    settings = set()
    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue
        _, model, width, height = fields[:4]
        width, height = int(width), int(height)
        params = list(map(float, fields[4:]))
        if model == "PINHOLE":
            fx, fy, cx, cy = params
        elif model == "SIMPLE_PINHOLE":
            fx, cx, cy = params
            fy = fx
        else:
            raise ValueError("Unsupported reference camera model: " + model)
        if not (width > 0 and height > 0 and math.isfinite(fx) and fx > 0
                and math.isclose(fx, fy, abs_tol=1e-5)
                and math.isclose(cx, width / 2, abs_tol=1e-5)
                and math.isclose(cy, height / 2, abs_tol=1e-5)):
            raise ValueError("Reference intrinsics cannot be represented by UnrealCV Width/Height/FOV")
        settings.add((width, height, fx))
    if len(settings) != 1:
        raise ValueError("Expected one shared reference calibration: " + str(path))
    width, height, fx = settings.pop()
    return width, height, math.degrees(2 * math.atan(width / (2 * fx)))


def write_planner_landmarks(map_points, sparse_points, output, expected):
    """Select the exact planning landmarks while preserving reference point IDs."""
    by_xyz = defaultdict(deque)
    count = 0
    for line in sparse_points.read_text().splitlines():
        fields = line.split()
        if fields and not fields[0].startswith("#"):
            by_xyz[tuple(map(float, fields[1:4]))].append(line)
            count += 1
    rows = []
    for line in map_points.read_text().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue
        xyz = tuple(map(float, fields))
        if not by_xyz[xyz]:
            raise ValueError("Planner landmark missing from the fixed COLMAP model: {}".format(xyz))
        rows.append(by_xyz[xyz].popleft())
    if len(rows) != expected:
        raise ValueError("Planner landmarks: expected {}, found {}".format(expected, len(rows)))
    output.write_text("# POINT3D_ID X Y Z R G B ERROR TRACK[]\n" + "\n".join(rows) + "\n")
    return count


def plan_selection(path, catalogue, names, variations, suffix, base_dir=None):
    write_yaml(path, {"all": {
        "base": {str((base_dir or catalogue) / (name + suffix + ".yaml")): name for name in names},
        "var": [str(catalogue / "variations" / (method + ".yaml")) for method in variations],
    }})


def joint_selection(run, catalogue, names, variations, camera_pitch, force_joint=False):
    """Keep generated bases separate from the original method variations."""
    path = run / "plan_variants.yaml"
    if not camera_pitch and not force_joint:
        plan_selection(path, catalogue, names, variations, "_base")
        return
    local_catalogue = run / "planner_inputs"
    local_catalogue.mkdir()
    suffix = "_yaw_pitch" if camera_pitch else "_joint"
    for name in names:
        base = read_yaml(catalogue / (name + "_base.yaml"))
        if force_joint and base["ceres_opt_type"] != "Joint":
            # Left's legacy base is position-only. For explicit joint requests
            # use the same joint costs as the other routes, retaining Left's geometry.
            if name != "warehouse_left":
                raise ValueError("Unexpected joint planning mode for " + name)
            template = read_yaml(catalogue / "warehouse_mid_base.yaml")
            base["ceres_opt_type"] = "Joint"
            base["ceres_cost"] = template["ceres_cost"]
            base.pop("save_traj_abs_dir", None)
        if camera_pitch:
            base["ceres_opt_type"] = "JointYawPitch"
            yaw_weight = next((entry["YawDynamic"] for entry in base["ceres_cost"]
                               if "YawDynamic" in entry), 2.0)
            base["ceres_cost"].append({"PitchDynamic": yaw_weight})
            for waypoint in base["waypoints"]:
                if len(waypoint) == 4:
                    waypoint.append(0.0)
        write_yaml(local_catalogue / (name + suffix + ".yaml"), base)
    plan_selection(path, catalogue, names, variations, suffix, base_dir=local_catalogue)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", type=Path)
    parser.add_argument("reference", type=Path, help="matching, pristine COLMAP workspace")
    parser.add_argument("run", type=Path, help="new output directory on guest ext4")
    parser.add_argument("dataset", choices=("r1_a30", "r2_a20"))
    parser.add_argument("protocol", choices=("smoke", "full"))
    parser.add_argument("--trajectories", nargs="+", help="subset of the trajectory catalogue")
    parser.add_argument("--variations", nargs="+", help="FIF baseline IDs; PIVOT is added separately")
    parser.add_argument("--queries", type=int, help="maximum evenly spaced query poses per method")
    parser.add_argument("--camera-pitch", action="store_true",
                        help="independently plan FIF xyz/yaw/camera-pitch with PitchDynamic")
    args = parser.parse_args()

    repo, reference, run = (p.resolve() for p in (args.repo, args.reference, args.run))
    catalogue = repo / "act_map_exp/params/quad_traj_opt/warehouse"
    cfg = read_yaml(repo / "fov_opt/trajopt_pipeline.yaml")
    for relative in ("database.db", "sparse/0/cameras.bin", "sparse/0/images.bin",
                     "sparse/0/points3D.bin"):
        path = reference / relative
        if not path.is_file() or not path.stat().st_size:
            raise FileNotFoundError(str(path))
    if not (reference / "images").is_dir():
        raise FileNotFoundError(str(reference / "images"))

    smoke = args.protocol == "smoke"
    names = args.trajectories or (["warehouse_mid"] if smoke else cfg["trajectories_all"])
    variations = args.variations or (["none"] if smoke else cfg["variations_all"])
    queries = args.queries if args.queries is not None else (5 if smoke else 100)
    if any(name not in cfg["trajectories_all"] for name in names):
        parser.error("Unknown trajectory; select from " + ", ".join(cfg["trajectories_all"]))
    if any(method not in cfg["variations_all"] for method in variations):
        parser.error("Unknown variation; select from " + ", ".join(cfg["variations_all"]))
    if len(names) != len(set(names)) or len(variations) != len(set(variations)):
        parser.error("Trajectory and variation lists must have unique entries")
    if queries <= 0:
        parser.error("--queries must be positive")
    if smoke and args.camera_pitch:
        parser.error("Use protocol full with --camera-pitch; smoke copies the xyz-only baseline")
    if smoke and variations != ["none"]:
        parser.error("Use protocol full for independently planned FIF variations")
    run.mkdir(parents=True, exist_ok=False)
    # Dereference archive symlinks so COLMAP cannot write into the source assets.
    shutil.copytree(str(reference), str(run / "reference"))
    model = run / "reference/sparse/0"
    if not ((model / "cameras.txt").is_file() and (model / "points3D.txt").is_file()):
        subprocess.check_call(["colmap", "model_converter", "--input_path", str(model),
                               "--output_path", str(model), "--output_type", "TXT"])
    width, height, hfov = pinhole_settings(model / "cameras.txt")
    landmarks = repo / "act_map_exp/exp_data/warehouse_depth_and_landmarks" / (
        "warehouse_points3D_{}.txt".format(args.dataset))
    target_points = {"r1_a30": 1445, "r2_a20": 3470}[args.dataset]
    pivot_landmarks = run / "pivot_landmarks"
    pivot_landmarks.mkdir()
    reference_points = write_planner_landmarks(
        landmarks, model / "points3D.txt", pivot_landmarks / "points3D.txt", target_points)
    (run / "logs").mkdir()
    (run / "logs/landmarks.txt").write_text(
        "{} planning landmarks from {}; {} points in untouched reference model\n".format(
            target_points, landmarks, reference_points))
    cfg["dataset"] = args.dataset
    cfg["optimized_subdir"] = "optimized_depthmap"
    cfg["paths"] = {
        "repo_root": str(repo), "trace_variants": str(run / "traj_opt"),
        "trace_xyz": str(run / "traj_opt_xyz"), "base_model": str(run / "reference"),
        "generated_dir": str(run / "generated"),
    }
    flags = ["--max_reg_images", queries, "--render_width", width,
             "--render_height", height, "--render_fov", hfov, "--render_sleep", 2.0,
             "--fail_on_error", "--show_subprocess"]
    for section, methods in (("register_variants", variations), ("register_optimized", ["none"])):
        cfg[section].update(trajectories=names, variations=methods, extra_args=flags)
    cfg["analyze"].update(trajectories=names, variations=variations, extra_args=[
        "--analysis-artifacts-dir", str(run),
    ])
    write_yaml(run / "trajopt_pipeline.yaml", cfg)
    plan_selection(run / "plan_xyz.yaml", catalogue, names, ["none"], "_xyz_only")
    joint_selection(run, catalogue, names, variations, args.camera_pitch)
    if args.camera_pitch:
        cfg["planner_orientation"] = "body_yaw_camera_pitch"
        write_yaml(run / "trajopt_pipeline.yaml", cfg)

    params = read_yaml(repo / "fov_opt/optuna/optuna_best_params.yaml")
    params["fixed_params"].update(max_iteration=30, trajectory_jacobian_step=0.2,
                                  fov_schedule={"r1_a30": "30", "r2_a20": "20"}[args.dataset])
    write_yaml(run / "pivot_params.yaml", {"fixed_params": params["fixed_params"]})
    env = {
        "FIF_WIDTH": width, "FIF_HEIGHT": height, "FIF_HFOV": hfov,
        "FIF_QUERIES": queries, "FIF_TRAJS": " ".join(names),
    }
    (run / "camera.env").write_text("".join(
        "{}={}\n".format(key, shlex.quote(str(value))) for key, value in env.items()))
    print("Created {} for {}, camera {}x{}, horizontal FoV {:.8f} deg".format(
        run, args.dataset, width, height, hfov))


if __name__ == "__main__":
    main()
