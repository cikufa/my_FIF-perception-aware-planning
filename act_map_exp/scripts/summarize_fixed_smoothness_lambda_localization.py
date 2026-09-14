#!/usr/bin/env python3
"""Summarize full-frame localization and view continuity for lambda runs."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


PAPER_TRAJECTORIES = (
    "warehouse_bottom",
    "warehouse_diagonal",
    "warehouse_left",
    "warehouse_mid",
    "warehouse_right",
    "warehouse_side",
    "warehouse_top",
)


def load_pose_errors(path: Path) -> tuple[np.ndarray, np.ndarray]:
    values = np.genfromtxt(path, usecols=(1, 2), dtype=float)
    return values[:, 0], values[:, 1]


def load_axes(path: Path) -> np.ndarray:
    rows = np.loadtxt(path, dtype=float)
    matrices = rows[:, 1:17].reshape((-1, 4, 4))
    return matrices[:, :3, 2]


def summarize(trace_root: Path, subdir: str, label: str) -> dict[str, object]:
    trans_all = []
    rot_all = []
    adjacent_angles_all = []
    effective_lambda = float("nan")
    raw_weight = float("nan")
    for trajectory in PAPER_TRAJECTORIES:
        run_dir = trace_root / trajectory / f"{trajectory}_none" / subdir
        trans, rot = load_pose_errors(run_dir / "pose_errors.txt")
        trans_all.append(trans)
        rot_all.append(rot)
        axes = load_axes(run_dir / "stamped_Twc.txt")
        dots = np.clip(np.sum(axes[:-1] * axes[1:], axis=1), -1.0, 1.0)
        adjacent_angles_all.append(np.rad2deg(np.arccos(dots)))
        manifest_path = run_dir / "optimization_run_manifest.json"
        if manifest_path.exists():
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            effective_lambda = float(manifest["effective_smoothness_lambda"])
            raw_weight = float(
                manifest["environment"]["FOV_OPT_TRAJECTORY_JACOBIAN_STEP"]
            )

    trans = np.concatenate(trans_all)
    rot = np.concatenate(rot_all)
    angles = np.concatenate(adjacent_angles_all)
    registered = np.isfinite(trans) & np.isfinite(rot)
    high_error = registered & ((trans > 1.0) | (rot > 10.0))
    within_threshold = registered & ~high_error
    finite_trans = trans[registered]
    finite_rot = rot[registered]
    total = len(trans)
    no_pose_count = int((~registered).sum())
    return {
        "label": label,
        "subdir": subdir,
        "effective_lambda": effective_lambda,
        "trajectory_jacobian_step": raw_weight,
        "queries": total,
        "registered": int(registered.sum()),
        "registration_success_percent": 100.0 * registered.sum() / total,
        "within_threshold": int(within_threshold.sum()),
        "within_threshold_percent": 100.0 * within_threshold.sum() / total,
        "high_error": int(high_error.sum()),
        "no_pose": no_pose_count,
        "translation_mean_m": float(finite_trans.mean()),
        "translation_std_m": float(finite_trans.std(ddof=1)),
        "translation_median_m": float(np.median(finite_trans)),
        "translation_over_1m": int((finite_trans > 1.0).sum()),
        "rotation_mean_deg": float(finite_rot.mean()),
        "rotation_std_deg": float(finite_rot.std(ddof=1)),
        "rotation_median_deg": float(np.median(finite_rot)),
        "rotation_over_10deg": int((finite_rot > 10.0).sum()),
        "penalized_translation_mean_m": float(
            (finite_trans.sum() + no_pose_count * 1.0) / total
        ),
        "penalized_rotation_mean_deg": float(
            (finite_rot.sum() + no_pose_count * 10.0) / total
        ),
        "adjacent_angle_mean_deg": float(angles.mean()),
        "adjacent_angle_median_deg": float(np.median(angles)),
        "adjacent_angle_p95_deg": float(np.percentile(angles, 95)),
        "adjacent_angle_max_deg": float(angles.max()),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace-root", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--paper-fig-dir", type=Path)
    parser.add_argument(
        "runs",
        nargs="+",
        help="LABEL=SUBDIR entries; use a descriptive label for each run",
    )
    args = parser.parse_args()

    rows = []
    for item in args.runs:
        label, separator, subdir = item.partition("=")
        if not separator:
            raise ValueError(f"Expected LABEL=SUBDIR, got {item}")
        rows.append(summarize(args.trace_root, subdir, label))

    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = args.output_dir / "lambda_localization_comparison.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    candidates = [row for row in rows if np.isfinite(float(row["effective_lambda"]))]
    candidates.sort(key=lambda row: float(row["effective_lambda"]))
    try:
        import matplotlib.pyplot as plt

        lambdas = [float(row["effective_lambda"]) for row in candidates]
        success = [float(row["within_threshold_percent"]) for row in candidates]
        angles = [float(row["adjacent_angle_mean_deg"]) for row in candidates]
        fig, success_axis = plt.subplots(figsize=(6.4, 4.2))
        angle_axis = success_axis.twinx()
        success_axis.plot(
            lambdas, success, "o-", color="#0072B2", label="Within-threshold localization"
        )
        angle_axis.plot(
            lambdas, angles, "s-", color="#D55E00", label="Adjacent view angle"
        )
        success_axis.set_xlabel(r"Effective smoothness weight $\lambda$")
        success_axis.set_ylabel("Within-threshold queries (%)", color="#0072B2")
        angle_axis.set_ylabel("Mean adjacent angle (deg)", color="#D55E00")
        success_axis.grid(alpha=0.25)
        fig.tight_layout()
        for directory in filter(None, (args.output_dir, args.paper_fig_dir)):
            directory.mkdir(parents=True, exist_ok=True)
            fig.savefig(directory / "lambda_localization_smoothness_tradeoff.pdf", bbox_inches="tight")
            fig.savefig(
                directory / "lambda_localization_smoothness_tradeoff.png",
                dpi=220,
                bbox_inches="tight",
            )
        plt.close(fig)
    except ImportError:
        pass


if __name__ == "__main__":
    main()
