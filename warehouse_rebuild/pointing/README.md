# Warehouse rotation-only comparison

Use the [integrated selector](../../comparisons/README.md#full-fif-scope) for all six decoupled FIF objectives on nine routes and both maps. The standalone `run.py` below retains the earlier GP-D pilot and seven-route archive defaults. The integrated harness selects GP and quadratic trace/information layers by map, or native point-cloud evaluation from the GPInfo occupancy layer with depth, view and camera filters. Each objective gets its own threshold and `fif.json`. None of the additional variants has passed scientific review.

Run one position-only polynomial solve per route. The camera translations in
`stamped_Twc.txt` already include the 0.3 m body-to-camera offset. Freeze those
world coordinates and timestamps before changing orientation. Reapplying the
mount after rotation would move the lens. This is a camera-view experiment.
It does not establish that a rigidly mounted vehicle can execute each pose.

The initial optical axis follows the next horizontal camera displacement at
zero pitch. The last sample repeats the previous direction. Displacements
below 1 µm retain the preceding yaw, with +X as the initial fallback.
The optical frame uses right, down and forward columns. Positive yaw turns
from world +X toward +Y and positive pitch looks up. Roll is always zero.

| Output folder | Decision at fixed camera centers |
| --- | --- |
| `optimized_depthmap`, `optimized_none` | Native PIVOT SO(3) steps for visibility and continuity. At export, preserve the optimized optical axis, set roll to zero relative to world +Z, and restore exact input centers and times. At vertical views retain the previous yaw, initially zero. Depth prefilter enabled or disabled. |
| `patel_centroid_occ`, `patel_centroid_native` | [Integrated selector only](../../comparisons/patel-centroid/README.md). Aim at the unique landmarks’ centroid from the nearest mapping cameras. OCC uses the shared PIVOT position mask. |
| `fif_pointing` | Continuous quintic yaw and pitch splines fit to the prebuilt GP-D field. One SIFT field per map, with identical output for both localization front ends. |
| `actloc`, `actloc_single` | Released checkpoint and selector on 6 × 18 directions spaced by 20°. Multi uses motion penalty 0.02. Single uses 0. Both share a single inference pass. |

PIVOT and FIF fix the first and last directions to the forward input.
ActLoc predicts from geometry at each center. Its model has no orientation input.
Multi starts its motion prior at the nearest grid cell to the first forward
direction. Single chooses the maximum independently. Empty crops hold the
previous selection, starting from that same cell. The first selected view can
differ from the forward input. The selector never interpolates cells.

FIF uses a separate rotation-only optimizer. It interpolates the initial
directions at the 100 sample times, then minimizes integrated squared angular
accelerations and the GP-D log-determinant potential weighted by path length
(all weights 2). A missing field query contributes no information term. The
smoothness term remains. The native random landmark calibration runs once per
map, so thresholds can vary slightly between runs. Each `fif.json` records
threshold, missing indices, costs and convergence. `polynomial.npz` contains
SciPy BSpline knots, coefficients and degree. Per-method timing scopes differ
and exclude some startup costs. Use separate end-to-end measurements for runtime comparisons.

## Plan on the configured VM

The [original matrix](../actloc/matrix/README.md) supplies the frozen
landmark sets, SuperPoint references and settings. Keep it available for
`reference.h5`. The build uses the sibling PIVOT checkout and writes isolated
binaries in `.actloc/bin`. It leaves existing runs and legacy binaries intact.

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
bash warehouse_rebuild/pointing/build.sh
root="$PWD/act_map_exp/trace_actloc/pointing-$(date -u +%Y%m%dT%H%M%SZ)"
```

To reuse the saved position-only plans without ROS or Unreal, run the following.
Append `--routes mid` for a one-route run. Use `--xyz /path/to/traj_opt_xyz`
to supply another tree of position-only plans with 100 samples per route.

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3 .actloc/venv/bin/python warehouse_rebuild/pointing/run.py "$root"
```

To recompute translation first, start the ROS master and GPInfo node per the
[runbook](../RUNBOOK.md#4-start-the-renderer-and-ros). Use this command with a
fresh root in place of the preceding command. It writes translation results
to `$root-translation` and invokes the same pointing pipeline once.

```bash
bash warehouse_rebuild/pointing/fresh.sh "$root"
```

## Inspect and evaluate

Set `root` to your completed directory. The first seven-route run is under
`$FIF_REPO/act_map_exp/trace_actloc/pointing`. Select **3D trajectories** in
the viewer to inspect the common forward ray and per-sample angles.

```bash
PIVOT_MATRIX="$root" VIEWER_PORT=8502 bash warehouse_rebuild/viewer/run.sh
```

The shared input and five method folders each include `yaw_pitch.csv`,
`stamped_Twc.txt` and `stamped_Twc_ue.txt`. The matrix report checks exact
camera centers and timestamps, zero roll and conversion to renderer coordinates.
A full run has 140 planning batches and 14,000 camera poses. Planning creates
no query images. To render and register, use the existing desktop workers with
free ports and no competing matrix workers.

```bash
bash warehouse_rebuild/actloc/matrix/start.sh "$root" 'render 9012' 'render 9013' \
  'evaluate sift' 'evaluate superpoint' 'report --watch'
cat "$root/report/status.json"
```

Pooled metrics require all five results on a route. Older matrices retain
their original four-method schedule.
