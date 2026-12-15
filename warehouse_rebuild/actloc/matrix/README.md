# Seven-route localization experiment

For the five-policy comparison with fixed camera centers, continuous PIVOT and FIF yaw and pitch, and 108 discrete ActLoc directions, see the [rotation-only runbook](../../pointing/README.md). This page documents the original four-policy experiment.

For the data sources, hardware, planner flowcharts, image recovery, metrics and fairness decisions, see the [complete PIVOT, ActLoc and FIF evaluation guide](../../localization/README.md).

The experiment crosses two visual pipelines, two map settings and four pointing policies. Each combination uses the seven fixed warehouse paths with 100 positions per path. This gives 112 plans and 11,200 requested query registrations. Each route follows the same ordered xyz samples at 0.1 s intervals throughout. The [planning ledger](planning.csv) and [pose and score archive](plans.npz) contain the plans for this run. Array names combine run, route and method. Pose arrays contain time and a row-major 4×4 camera-to-world matrix. ActLoc score arrays are indexed by sample, row and column.

## Inputs and frozen settings

| Front end | Setting | Shared planner points | After ActLoc error filter | Empty ActLoc neighborhoods out of 700 |
|---|---|---:|---:|---:|
| SIFT | r1_a30 | 1,445 | 1,315 | 139 |
| SIFT | r2_a20 | 3,470 | 2,583 | 106 |
| SuperPoint | r1_a30 | 5,924 | 3,687 | 24 |
| SuperPoint | r2_a20 | 16,772 | 3,757 | 9 |

The two SIFT models use the released warehouse subsets for planning and the full fixed models for localization. The SuperPoint models use every triangulated landmark. The 444 mapping images, intrinsics and poses agree by filename across references. Numeric IDs for 00181.png and 00196.png are swapped in the second SIFT database. Both SuperPoint variants use the r1 ID assignment consistently. We verified both reconstructions against the mapping poses and checked RGB variation.

- **SuperPoint mapping.** We used [hloc](https://github.com/cvg/Hierarchical-Localization/tree/3bdf494c852f157db57a1cf2039a6c826d52e702) with its SuperPoint Aachen configuration, native resolution, grayscale, 4,096 keypoint cap and full precision. The original reference feature extraction used hloc c13273b. Its extraction files and model submodule are identical at the pinned revision used for triangulation and localization. For each mapping camera we take up to 60 nearest other cameras with separation above 1 cm and optical axis difference below 100°. This gave 15,666 unordered pairs. Mutual nearest-neighbor matches with descriptor distance at most 0.7 undergo known-pose epipolar verification using four times the reported keypoint uncertainty. PyCOLMAP 0.6.1 triangulates at fixed intrinsics and poses. Reprojection and triangulation angle filters are 1 px and 30° for r1, 2 px and 20° for r2.
- **Pointing.** PIVOT runs with the same trajectory, optimizer settings and landmark file with visibility set to depthmap or none. PIVOT's optimizer half-angle remains 30° on r1 and 20° on r2. ActLoc uses the released policy with penalties 0.02 and 0. Both variants use the [same hold rule](../README.md) for empty crops. No fitting or parameter search on these seven routes took place in this run.
- **Queries.** Each policy renders at 640×480 and 90° horizontal field of view, with the same two-second settle delay. The two previously scored r1 SIFT mid-route runs for depth-filtered PIVOT and multi-view ActLoc had byte-identical commanded poses. We reused their captures and registered models and checked the results again. The five-query smoke test contributes no scores to this matrix.
- **Localization.** SIFT uses the original warehouse scripts and CPU COLMAP with all reference images. SuperPoint uses all references with mapped points. We apply hloc's NN-superpoint rule, keeping mutual matches to landmarks, deduplicating query-index and landmark-ID pairs, then calling hloc QueryLocalizer with 12 px RANSAC and fixed intrinsics. The optimized lookup still checks nearest neighbors against every descriptor, including unmapped ones. Both front ends require at least 10 inliers. No query pose is used to select references. We record missing estimates as NaNs.
- **Interpretation.** Compare policies within a given front end and map. Changing the front end changes the reconstruction, matching and pose estimation. ActLoc's paper does not identify an exact matcher. These are warehouse transfer experiments. The additional matched-motion, 20 cm sampling and validation-only tuning controls in [the comparison proposal](../FAIRNESS.md) are separate from this matrix.

## Repeat on the warehouse VM

Start the ROS master and GPInfo node as in [the runbook](../../RUNBOOK.md#4-start-the-renderer-and-ros). The workers start private copies of the packaged renderer with a shared read-only scene. Use a new root for a fresh experiment. Do not run two matrices concurrently on the same ports.

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
tools="$FIF_HANDOFF/actloc/matrix"
root="$FIF_REPO/act_map_exp/trace_actloc/matrix-$(date -u +%Y%m%dT%H%M%SZ)"
bash "$tools/setup.sh"
bash "$tools/prepare.sh" "$root"
bash "$tools/start.sh" "$root" 'render 9012' 'render 9013' 'render 9014' 'render 9015' \
  'evaluate sift' 'evaluate superpoint' 'report --watch'
```

The development run uses `act_map_exp/trace_actloc/matrix`. The workers run as transient user services until their queue finishes. Keep the VM and desktop session active. After a reboot or a service interruption, use the same start command and the existing root. Completed render folders and checked registrations are reused. A crashed capture is retried in a new directory. Failed captures remain separate from the validated batches. A new plan requires a fresh run root. The scripts expect the staged warehouse software, desktop credentials and the systemd user manager described in the runbook.

```bash
cat "$root/report/status.json"
tail "$root"/logs/evaluate*.log
systemctl --user list-units 'actloc-*'
# Regenerate the tables once from saved files
bash "$tools/worker.sh" "$root" report
```

`report/metrics.csv` and `report/queries.csv` cover only validated batches. `report/pooled.csv` appears when at least one route and map combination has all four results. It pools only those complete groups, separately by front end and map. The primary pair is PIVOT with depth and ActLoc with λ = 0.02. Registration and success fractions use every requested sample in the indicated subset. Means over registered images retain outliers, and successful-only means use both strict thresholds of 5 m and 10°. The paired nonempty rows condition on joint registrations and an ActLoc prediction. See [the pilot definitions](../README.md#results-and-accounting).

## Archived results

The [final results](results/README.md) cover all seven routes. The main [status file](results/status.json) covers 112 batches, with the four FIF batches reported separately. The results directory holds the recaptured run, and [original](results/original/) preserves the first pass. The [audit](audit.py) recomputes errors from the saved ground truth and Unreal estimate lists. Run it with the isolated Python environment and the same root, using `--partial` for a checkpoint. The [audit ledger](results/audit.csv) includes counts of estimates outside the planning threshold and distinct image hashes. The [localization archive](results/localizations.npz) stores per-batch 3×4 camera-to-world estimates with NaNs for missed poses, the ground truth in COLMAP order (qw, qx, qy, qz, tx, ty, tz), and SuperPoint support counts (keypoints, distinct correspondences, inliers).

## Image inspection and recapture

Use the [Streamlit viewer](../../viewer/README.md) for synchronized images, per-sample estimates, thresholds, 3D geometry and paired results. This run exposed a renderer failure that the pose and intrinsics checks cannot detect. The software renderer sometimes returned solid black RGB after the normal two-second settling delay and one same-pose retry. At one fixed camera pose we observed valid, black and valid images in three consecutive requests. Only RGB quality determines recapture eligibility. We preserve the original run, including all failures, and report a second version with exactly the same number of requested queries.

The optional FIF supplement evaluates both archived [GP-D plans](../../PITCH_VALIDATION.md) at the original 100 timestamps on Mid / R1. Both optimizations reached the iteration cap. Their xyz coordinates differ from the main plans. The two localizers use the same captured images for a given GP-D variant. The SuperPoint condition re-evaluates a trajectory planned on the original SIFT field. It does not rebuild that field. FIF is kept outside the 112-batch matrix and its pooled totals.

To reproduce this supplement and the recapture pass on the VM, run the FIF worker first or start it while the main experiment is running. The supplement requires the archived pitch-validation run referenced by `$FIF_ASSETS/pitch-validation-run-path.txt`. Wait until the FIF plans are staged under `$root/fif` before starting the optional recovery queue. The capture clients require private UnrealCV ports and the same camera calibration. The experiment can also run without the supplement.

```bash
bash "$tools/worker.sh" "$root" fif 9016
bash "$tools/start.sh" "$root" 'recover scan' 'recover capture 9017' 'recover capture 9018' 'rescore'
# After both ledgers finish, independently audit and summarize all scores
bash "$tools/worker.sh" "$root" finalize
```

The scanner decodes every requested RGB image and flags a frame only when all three channels have zero range. It never sees a registration score. The recapture clients revisit only those frames, check the camera readback, take the first nonuniform image and retain completed frames between retries. A reset can revisit a reference pose before restoring the query. Normal and replacement captures both use software OpenGL 4.3, 640×480 PNGs and a 90° horizontal field of view. The primary experiment started on the VM desktop and switched to a private Xorg display with the dummy video driver after the desktop display server stalled. The reference probes must pass on every renderer launch.

The recovery directory links unchanged images and estimates. SuperPoint evaluates missing entries in the estimate cache. SIFT runs a separate query-to-reference registration for replacement images only. A subset ledger maps those names back to the original sample indices. The final audit checks the hashes of changed frames, verifies identical camera lists and calibration, remeasures errors from the independent pose ledgers, checks every unchanged score, and fails if any replacement remains uniform. Results in `$root/report` describe the original run. The corrected results and provenance are in `$root/recovery/report`. Both include missing poses in the denominator.
