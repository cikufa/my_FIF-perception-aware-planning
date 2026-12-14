#!/usr/bin/env python3
"""Plot pointing, crop support and paired COLMAP outcomes. Use the warehouse Python."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np
import yaml


def plot(run, name, config, route, pairs):
    source = run / "traj_opt_xyz" / route / (route + "_none")
    series = [(config["optimized_subdir"], "PIVOT", "pivot", "#236699"),
              (name, "ActLoc", "actloc", "#b63d30")]
    counts = np.load(source / name / "locmaps.npz")["counts"]
    samples = np.array([int(row["sample"]) for row in pairs])
    fig, axes = plt.subplots(4, 1, figsize=(11, 7), sharex=True,
                             gridspec_kw={"height_ratios": [2, 1.5, 1.2, 1]})
    fig.subplots_adjust(left=.135, right=.973, bottom=.11, top=.845, hspace=.22)
    fig.text(.135, .94, "Camera pointing and localization", weight="bold", fontsize=17)
    fig.text(.135, .89, "{}    /    {}    /    {} paired queries".format(
        config["dataset"], route, len(pairs)), fontsize=11, color="#394963")
    for ax in axes:
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
        ax.spines["left"].set_visible(False)
        ax.spines["bottom"].set_color("#a7b2be")
        ax.tick_params(length=0, pad=7)
    for ax in axes[:3]:
        ax.grid(axis="y", color="#dfe6ed", linewidth=.7)
        ax.set_axisbelow(True)
        for i in np.flatnonzero(counts == 0):
            ax.axvspan(i - .5, i + .5, color="#ffebbc", linewidth=0)
    for level, (folder, label, key, color) in enumerate(series):
        poses = np.loadtxt(source / folder / "stamped_Twc.txt", ndmin=2)
        x, y, z = poses[:, [3, 7, 11]].T
        yaw = np.degrees(np.arctan2(y, x))
        pitch = np.degrees(np.arctan2(z, np.hypot(x, y)))
        axes[0].plot(yaw, ".-", color=color, label=label, linewidth=1.6, markersize=3)
        axes[1].plot(pitch, ".-", color=color, linewidth=1.6, markersize=3)
        te = np.array([float(row[key + "_m"]) for row in pairs])
        re = np.array([float(row[key + "_deg"]) for row in pairs])
        colors = np.where(~np.isfinite(te), "#bec7d2",
                          np.where((te < 5) & (re < 10), "#067668", "#8c419a"))
        axes[3].scatter(samples, np.full(len(samples), 1-level), color=colors,
                        marker="s", s=28, linewidth=0)
    axes[0].set_ylabel("Yaw (°)")
    axes[1].set_ylabel("Elevation (°)")
    axes[2].set_ylabel("Landmarks\nin crop")
    axes[2].bar(np.arange(len(counts)), counts, color="#55647c", width=.94)
    axes[3].set_yticks([0, 1])
    axes[3].set_yticklabels(["ActLoc", "PIVOT"])
    axes[3].set_ylim(-.65, 1.65)
    axes[3].set_xlim(-1, len(counts))
    axes[3].set_xlabel("Trajectory sample (zero-based)", labelpad=8)
    handles, _ = axes[0].get_legend_handles_labels()
    axes[0].legend(handles=handles+[Patch(color="#ffebbc", label="Held direction")],
                   loc="lower right", bbox_to_anchor=(1, 1.07), ncol=3, frameon=False)
    axes[3].legend(handles=[Patch(color=c, label=label) for c, label in [
        ("#067668", "Under 5 m and 10°"), ("#8c419a", "Registered outside threshold"),
        ("#bec7d2", "Unregistered")]], loc="upper center", bbox_to_anchor=(.5, -.94),
        frameon=False, ncol=3)
    dest = run / (name + "_" + route + ".png")
    fig.savefig(str(dest), dpi=150, bbox_inches="tight", pad_inches=.25)
    plt.close(fig)
    print(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--name", default="actloc")
    args = parser.parse_args()
    cfg = yaml.safe_load((args.run / "trajopt_pipeline.yaml").read_text())
    with (args.run / (args.name + "_pairs.csv")).open() as stream:
        data = list(csv.DictReader(stream))
    for trajectory in cfg["register_optimized"]["trajectories"]:
        plot(args.run, args.name, cfg, trajectory,
             [row for row in data if row["trajectory"] == trajectory])
