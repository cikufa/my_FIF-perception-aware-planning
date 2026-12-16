"""Matched-path adaptation of Patel et al. (CRV 2019), III-B.4, Eq. (5)."""
import csv
from dataclasses import dataclass
import json
from time import perf_counter

import numpy as np
import yaml

import angles
from utils.colmap_read_model import read_images_binary

# Same pole guard as PIVOT's yaw_pitch_only update in trajectory_optimizer_copy.h.
PITCH_LIMIT = np.pi / 2 - 1e-5


@dataclass
class Scene:
    image_ids: np.ndarray
    centers: np.ndarray
    tracks: list
    xyz: np.ndarray
    half_angle_deg: float


def load_scene(run):
    """Build the row index once per frontend/map from mapping observations only."""
    start = perf_counter()
    images = read_images_binary(run / "reference/sparse/0/images.bin")
    ids = sorted(images)
    centers = np.array([images[i].twc() for i in ids])
    if not ids or not np.isfinite(centers).all():
        raise ValueError("Missing or invalid mapping cameras")
    # PIVOT's exported indices refer to input rows, NOT COLMAP point IDs.
    # Keep the original order, reject duplicate IDs and verify the track links.
    tracks = {i: set() for i in ids}
    xyz, seen = [], set()
    with (run / "pivot_landmarks/points3D.txt").open() as stream:
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            fields = line.split()
            pid = int(fields[0])
            if pid < 0 or pid in seen or len(fields) < 10 or len(fields) % 2:
                raise ValueError(f"Invalid planner landmark or track {pid}")
            seen.add(pid)
            for image, keypoint in zip(map(int, fields[8::2]), map(int, fields[9::2])):
                if (image not in images or not 0 <= keypoint < len(images[image].point3D_ids)
                        or images[image].point3D_ids[keypoint] != pid):
                    raise ValueError(f"Inconsistent COLMAP association {pid} in image {image}")
                tracks[image].add(len(xyz))
            xyz.append([float(x) for x in fields[1:4]])
    if not xyz or not np.isfinite(xyz).all():
        raise ValueError("Missing or invalid planner landmarks")
    params = yaml.safe_load((run / "pivot_params.yaml").read_text())["fixed_params"]
    scene = Scene(np.array(ids), centers, [tracks[i] for i in ids], np.array(xyz),
                  float(params["fov_schedule"]))
    info = dict(mapping_images=len(ids), planner_points=len(xyz), half_angle_deg=scene.half_angle_deg,
                load_and_index_s=perf_counter() - start)
    (run / "patel_map.json").write_text(json.dumps(info, indent=2) + "\n")
    return scene


def read_mask(pivot, xyz, samples):
    """Reuse the full-cloud position mask, including depth-grid competition."""
    with (pivot / "optimization_timing.csv").open() as stream:
        timing = next(csv.DictReader(stream))
    elapsed = float(timing["occlusion_prefilter_ms"])
    if timing["prefilter_backend"] != "depthmap" or not np.isfinite(elapsed) or elapsed < 0:
        raise ValueError("Expected a timed PIVOT depthmap prefilter")
    # trajectory_test.cpp writes the actual loaded float cloud to six significant digits.
    cloud = np.loadtxt(pivot / "trajectory_pointcloud.csv", delimiter=",", ndmin=2)
    np.testing.assert_allclose(cloud, xyz, rtol=6e-6, atol=1e-10)
    mask = np.zeros((samples, len(xyz)), dtype=bool)
    count = 0
    with (pivot / "occlusion_visible_indices.txt").open() as stream:
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            sample, *rows = map(int, line.split())
            if (sample != count or sample >= samples or len(rows) != len(set(rows))
                    or any(i < 0 or i >= len(xyz) for i in rows)):
                raise ValueError("Invalid PIVOT visibility row")
            mask[sample, rows] = True
            count += 1
    if count != samples:
        raise ValueError("Incomplete PIVOT visibility mask")
    return mask, elapsed


def point(scene, centers, initial, k, mask=None):
    """Return feasible commands and decisions. Retrieval stays inside the route timer."""
    if k < 1:
        raise ValueError("Expected at least one keyframe")
    start = perf_counter()
    commands = initial.copy()
    decisions = []
    retrieval = filtering = 0.
    for i, x in enumerate(centers):
        before = perf_counter()
        # Stable order breaks equal distances by ascending COLMAP image ID.
        delta = scene.centers - x
        frames = np.argsort(np.sum(delta * delta, axis=1), kind="stable")[:k]
        retrieved = perf_counter()
        retrieval += retrieved - before
        rows = np.array(sorted(set().union(*(scene.tracks[j] for j in frames))), dtype=int)
        unique = len(rows)
        if mask is not None:
            rows = rows[mask[i, rows]]
            # PIVOT also discards degenerate float bearings after its depth check.
            offset = scene.xyz[rows].astype(np.float32) - x.astype(np.float32)
            rows = rows[np.linalg.norm(offset, axis=1) > 1e-6]
        filtering += perf_counter() - retrieved

        mu = scene.xyz[rows].mean(axis=0) if len(rows) else None
        direction = None
        if mu is not None:
            ray = mu - x
            length = np.linalg.norm(ray)
            if length > 1e-12:
                direction = ray / length
        if i == 0 or i == len(centers) - 1:
            action = "fixed_endpoint"
        elif direction is None:
            action = "hold_empty" if mu is None else "hold_coincident"
            commands[i] = commands[i-1]
        else:
            dx, dy, dz = direction
            horizontal = np.hypot(dx, dy)
            yaw = np.arctan2(dy, dx) if horizontal > 1e-12 else commands[i-1, 0]
            pitch = np.arctan2(dz, horizontal)
            commands[i] = yaw, np.clip(pitch, -PITCH_LIMIT, PITCH_LIMIT)
            action = "pitch_clipped" if abs(pitch) > PITCH_LIMIT else "centroid"
        decisions.append((frames, unique, len(rows), action, mu, direction))
    commands[:, 0] = np.unwrap(commands[:, 0])
    timing = dict(optimization_core_ms=1000 * (perf_counter() - start),
                  retrieval_ms=1000 * retrieval, submap_filter_ms=1000 * filtering)
    records = []
    for i, (frames, unique, retained, action, mu, direction) in enumerate(decisions):
        ids = scene.image_ids[frames]
        row = dict(sample=i, nearest_image=int(ids[0]), image_ids=" ".join(map(str, ids)),
                   unique=unique, retained=retained, action=action)
        for prefix, vector in (("mu", mu), ("c", direction)):
            for j, axis in enumerate("xyz"):
                row[f"{prefix}_{axis}"] = vector[j] if vector is not None else ""
        records.append(row)
    return commands, records, timing


def write_csv(path, records):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def plan(scene, source, method, pivot_name, k):
    raw = np.loadtxt(source / "stamped_Twc.txt")
    centers = raw[:, [4, 8, 12]]
    initial = angles.extract(raw)
    pivot = source / pivot_name
    np.testing.assert_array_equal(np.loadtxt(pivot / "stamped_Twc.txt", usecols=(0, 4, 8, 12)),
                                  raw[:, [0, 4, 8, 12]])
    mask, prefilter = None, 0.
    if method == "patel_centroid_occ":
        mask, prefilter = read_mask(pivot, scene.xyz, len(raw))
    elif method != "patel_centroid_native":
        raise ValueError("Unknown Patel variant")
    commands, records, timing = point(scene, centers, initial, k, mask)
    timing.update(prefilter_backend="depthmap" if mask is not None else "none",
                  occlusion_prefilter_ms=prefilter,
                  total_measured_ms=prefilter + timing["optimization_core_ms"])
    output = source / method
    angles.save(output, raw, commands)
    # Post-plan hard cone count across the available map, never a selection gate.
    boundary = np.cos(np.deg2rad(scene.half_angle_deg))
    for i, axis in enumerate(angles.rotations(commands)[:, :, 2]):
        points = scene.xyz if mask is None else scene.xyz[mask[i]]
        offsets = points - centers[i]
        distances = np.linalg.norm(offsets, axis=1)
        records[i]["visible"] = int(np.sum((distances > 1e-6) &
                                           (np.sum(offsets * axis, axis=1) >= boundary * distances)))
    write_csv(output / "waypoints.csv", records)
    write_csv(output / "optimization_timing.csv", [timing])
