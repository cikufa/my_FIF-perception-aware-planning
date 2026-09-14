#!/usr/bin/env python3
"""Score corrected-smoothness lambda runs with the same ESDF visibility cache."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load_points(path: Path) -> np.ndarray:
    points = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip() or line.startswith("#"):
                continue
            fields = line.split()
            points.append([float(fields[1]), float(fields[2]), float(fields[3])])
    return np.asarray(points, dtype=float)


def load_twc(path: Path) -> tuple[np.ndarray, np.ndarray]:
    rows = np.loadtxt(path, dtype=float)
    matrices = rows[:, 1:17].reshape((-1, 4, 4))
    return matrices[:, :3, 3], matrices[:, :3, 2]


def load_cache(path: Path) -> list[np.ndarray]:
    cache = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.strip() or line.startswith("#"):
                continue
            fields = np.fromstring(line, dtype=np.int64, sep=" ")
            cache.append(fields[1:])
    return cache


def sigmoid(x: np.ndarray) -> np.ndarray:
    out = np.empty_like(x)
    positive = x >= 0
    out[positive] = 1.0 / (1.0 + np.exp(-x[positive]))
    exp_x = np.exp(x[~positive])
    out[~positive] = exp_x / (1.0 + exp_x)
    return out


def score_run(
    points: np.ndarray,
    positions: np.ndarray,
    axes: np.ndarray,
    cache: list[np.ndarray],
    alpha_deg: float,
    ks: float,
) -> dict[str, float]:
    cos_alpha = float(np.cos(np.deg2rad(alpha_deg)))
    visible_counts = []
    visibility_scores = []
    cache_counts = []
    for position, axis, indices in zip(positions, axes, cache):
        cache_counts.append(len(indices))
        if len(indices) == 0:
            visible_counts.append(0)
            visibility_scores.append(0.0)
            continue
        rays = points[indices] - position
        norms = np.linalg.norm(rays, axis=1)
        valid = norms > 1e-12
        dots = np.full(len(indices), -1.0, dtype=float)
        dots[valid] = (rays[valid] / norms[valid, None]) @ axis
        visible_counts.append(int(np.count_nonzero(dots >= cos_alpha)))
        visibility_scores.append(float(sigmoid(ks * (dots - cos_alpha)).sum()))

    adjacent_dots = np.clip(np.sum(axes[:-1] * axes[1:], axis=1), -1.0, 1.0)
    adjacent_angles = np.rad2deg(np.arccos(adjacent_dots))
    return {
        "poses": float(len(axes)),
        "edges": float(len(adjacent_angles)),
        "esdf_candidates_mean": float(np.mean(cache_counts)),
        "zero_esdf_candidate_poses": float(np.count_nonzero(np.asarray(cache_counts) == 0)),
        "visible_count_mean": float(np.mean(visible_counts)),
        "visible_count_total": float(np.sum(visible_counts)),
        "visibility_score_mean": float(np.mean(visibility_scores)),
        "visibility_score_total": float(np.sum(visibility_scores)),
        "adjacent_angle_mean_deg": float(np.mean(adjacent_angles)),
        "adjacent_angle_median_deg": float(np.median(adjacent_angles)),
        "adjacent_angle_p95_deg": float(np.percentile(adjacent_angles, 95)),
        "adjacent_angle_max_deg": float(np.max(adjacent_angles)),
        "continuity_dot_mean": float(np.mean(adjacent_dots)),
        "continuity_dot_sum": float(np.sum(adjacent_dots)),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace-root", type=Path, required=True)
    parser.add_argument("--points3d", type=Path, required=True)
    parser.add_argument("--cache-subdir", default="optimized_fixed_smooth_w_occ_cache_reference")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--paper-fig-dir", type=Path)
    parser.add_argument("--alpha-deg", type=float, default=15.0)
    parser.add_argument("--ks", type=float, default=40.93328581559948)
    parser.add_argument("subdirs", nargs="+")
    args = parser.parse_args()

    points = load_points(args.points3d)
    per_run_rows: list[dict[str, object]] = []
    aggregate_rows: list[dict[str, object]] = []

    for subdir in args.subdirs:
        run_rows = []
        effective_lambda = float("nan")
        raw_weight = float("nan")
        for trajectory_dir in sorted(args.trace_root.glob("warehouse_*")):
            input_dir = trajectory_dir / f"{trajectory_dir.name}_none"
            result_dir = input_dir / subdir
            cache_path = input_dir / args.cache_subdir / "occlusion_visible_indices.txt"
            pose_path = result_dir / "stamped_Twc.txt"
            if not pose_path.exists() or not cache_path.exists():
                continue
            positions, axes = load_twc(pose_path)
            cache = load_cache(cache_path)
            if len(cache) != len(axes):
                raise RuntimeError(f"Pose/cache length mismatch for {result_dir}")
            manifest_path = result_dir / "optimization_run_manifest.json"
            if manifest_path.exists():
                manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                effective_lambda = float(manifest["effective_smoothness_lambda"])
                raw_weight = float(
                    manifest["environment"]["FOV_OPT_TRAJECTORY_JACOBIAN_STEP"]
                )
            scores = score_run(points, positions, axes, cache, args.alpha_deg, args.ks)
            row: dict[str, object] = {
                "subdir": subdir,
                "trajectory": trajectory_dir.name,
                "effective_lambda": effective_lambda,
                "trajectory_jacobian_step": raw_weight,
                **scores,
            }
            run_rows.append(row)
            per_run_rows.append(row)

        if not run_rows:
            continue
        pose_weight = np.asarray([float(r["poses"]) for r in run_rows])
        edge_weight = np.asarray([float(r["edges"]) for r in run_rows])
        aggregate: dict[str, object] = {
            "subdir": subdir,
            "effective_lambda": effective_lambda,
            "trajectory_jacobian_step": raw_weight,
            "trajectories": len(run_rows),
            "poses": int(pose_weight.sum()),
            "edges": int(edge_weight.sum()),
        }
        for key in (
            "esdf_candidates_mean",
            "visible_count_mean",
            "visibility_score_mean",
        ):
            aggregate[key] = float(
                np.average([float(r[key]) for r in run_rows], weights=pose_weight)
            )
        for key in ("adjacent_angle_mean_deg", "continuity_dot_mean"):
            aggregate[key] = float(
                np.average([float(r[key]) for r in run_rows], weights=edge_weight)
            )
        aggregate["adjacent_angle_p95_deg"] = float(
            np.average(
                [float(r["adjacent_angle_p95_deg"]) for r in run_rows],
                weights=edge_weight,
            )
        )
        aggregate["adjacent_angle_max_deg"] = float(
            max(float(r["adjacent_angle_max_deg"]) for r in run_rows)
        )
        aggregate["visible_count_total"] = float(
            sum(float(r["visible_count_total"]) for r in run_rows)
        )
        aggregate["visibility_score_total"] = float(
            sum(float(r["visibility_score_total"]) for r in run_rows)
        )
        aggregate["zero_esdf_candidate_poses"] = int(
            sum(float(r["zero_esdf_candidate_poses"]) for r in run_rows)
        )
        aggregate_rows.append(aggregate)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    for path, rows in (
        (args.output_dir / "lambda_sweep_per_trajectory.csv", per_run_rows),
        (args.output_dir / "lambda_sweep_aggregate.csv", aggregate_rows),
    ):
        if rows:
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)

    try:
        import matplotlib.pyplot as plt

        rows = sorted(aggregate_rows, key=lambda row: float(row["effective_lambda"]))
        lambdas = [float(row["effective_lambda"]) for row in rows]
        visibility = [float(row["visibility_score_mean"]) for row in rows]
        angles = [float(row["adjacent_angle_mean_deg"]) for row in rows]
        fig, axis_visibility = plt.subplots(figsize=(6.4, 4.2))
        axis_smoothness = axis_visibility.twinx()
        axis_visibility.plot(lambdas, visibility, "o-", color="#0072B2", label="ESDF-filtered visibility")
        axis_smoothness.plot(lambdas, angles, "s-", color="#D55E00", label="Adjacent view angle")
        axis_visibility.set_xlabel(r"Effective smoothness weight $\lambda$")
        axis_visibility.set_ylabel("Mean visibility score", color="#0072B2")
        axis_smoothness.set_ylabel("Mean adjacent angle (deg)", color="#D55E00")
        axis_visibility.grid(alpha=0.25)
        fig.tight_layout()
        figure_path = args.output_dir / "lambda_visibility_smoothness_tradeoff.pdf"
        fig.savefig(figure_path, bbox_inches="tight")
        fig.savefig(figure_path.with_suffix(".png"), dpi=220, bbox_inches="tight")
        if args.paper_fig_dir:
            args.paper_fig_dir.mkdir(parents=True, exist_ok=True)
            fig.savefig(
                args.paper_fig_dir / "lambda_visibility_smoothness_tradeoff.pdf",
                bbox_inches="tight",
            )
        plt.close(fig)
    except ImportError:
        pass


if __name__ == "__main__":
    main()
