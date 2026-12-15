# PIVOT baseline comparisons

The revision tests whether distance-weighted visibility gives competitive localization at lower planning cost for independently steerable cameras following a prescribed path. Joint planners answer a whole-trajectory question. No baseline has user sign-off for final reporting here.

| Comparison | Implementation provenance in the FIF repository | Measured coverage | Open decision |
|---|---|---|---|
| [No Info smoke control](no-info/README.md) | Rebuild on `revbuild` | R1 Mid, five queries | Historical reproduction and full-planner scope |
| [ActLoc](actloc/README.md) | `actloc`, matrix archive at `13ac338` | Seven routes, two maps, SIFT and SuperPoint, original and recaptured | Fair camera budget and timing boundaries |
| [FIF decoupled](fif-decoupled/README.md) | FIF checkpoint 3 · `0c317cf` | Five-method pointing run, plans only | Trace versus determinant and matching field |
| [Native joint FIF GP-D](fif-joint/README.md) | FIF checkpoint 1 · `3cb32d7` | R1 Mid, two localizers | Whole-trajectory claim and solver convergence |
| [Joint FIF GP-D with pitch](fif-joint-pitch/README.md) | FIF checkpoint 2 · `1c77fe3` | R1 Mid, two localizers | Pitch feasibility, convergence and wider coverage |
| [PC-Trace](pc-trace/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Complete single-capture localization |
| [PC-LogDet](pc-logdet/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Same, confirm regularization |

## Selecting an experiment

[Live baseline review in Notion](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) tracks pending decisions and sign-off. Use this checkout for commands and evidence. The [master revision plan](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) holds the reviewer text and proposed protocols.

The three FIF checkpoints form one ancestry chain on the shared `fif` branch. The existing `revbuild` and `poly-yaw-pitch` references remain historical pointers. The PIVOT repository has its own `pivot` branch at `8464574`, which records the optional yaw/pitch code on top of `f2e154b`. The PC build takes the pinned `f2e154b` source and applies the shared comparison patch. Each is a complete Git tree. Run the modes from the integrated checkout using the installed ROS planner and field reader. The commit IDs identify implementation history. The experiment manifest records the actual checkout revisions and any tracked source differences separately. Historical reproduction also requires the runtime and map assets described below.

| Selector | Source and scope |
|---|---|
| `fif_gp_det` | `3cb32d7` · original Joint xyz and body yaw. The archived control ran the retained Joint mode in the later pitch-capable build. |
| `fif_gp_det_pitch` | `1c77fe3` · JointYawPitch adds independent camera pitch. |
| `fif_pointing` | `0c317cf` · decoupled GP-D on the frozen xyz path. This commit also contains the ActLoc integration. |
| `actloc` | `actloc` branch · Multi. Select `actloc_single` separately for the zero-penalty variation. |
| `pc_trace` | `pc-trace-det` · direct point-cloud Fisher trace, fixed centers. |
| `pc_logdet` | `pc-trace-det` · direct regularized log-determinant, fixed centers. The historical joint PC-D objective is a different method. |

Choose one PIVOT comparator with `--pivot native` for continuous SO(3), `--pivot yaw-pitch` for the roll-free version, or `--pivot multistart` for the matched PC search. Specify any subset after `--baselines`. The shortcut `all` selects all six with ActLoc Multi. The first two PIVOT modes also support `--visibility none`. PC always uses depth and zero continuity weight. The multistart comparator shares the PC search settings. Mixed selections answer different questions. The reports identify whole-trajectory rows and measure center separation relative to PIVOT.

From the FIF repository, preview the exact selection without starting any planner or creating a run.

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
run="$FIF_REPO/act_map_exp/trace_actloc/review-mid-01"
.actloc/venv/bin/python fov_opt/experiment.py "$run" --pivot multistart --baselines all --dry-run
```

For an actual run, remove `--dry-run` and choose a fresh directory. Use `--datasets r1_a30 r2_a20`, `--routes mid left right side top bottom diagonal` or `--features sift superpoint` to expand coverage. The defaults are R1, Mid and SIFT. By default all fixed-center methods use the saved xyz-only camera positions and timestamps from the matrix. Supply `--xyz` for another 100-pose xyz-only tree. ActLoc uses a forward-grid prior. The two joint GP-D modes require the ROS master and GPInfo server and independently solve the original route task. Left's legacy base requests Position and omits yaw and information costs. The selector generates a run-local Joint base for Left with its own waypoints and the common Mid joint costs. Review this choice before historical comparison. The pitch base adds a pitch cost with the yaw weight. Original catalogues stay intact.

[Build the pointing executables](../warehouse_rebuild/pointing/README.md) and [PC executable](../warehouse_rebuild/pc/README.md) as needed. The prebuilt GP fields originate from SIFT even for SuperPoint evaluation. Every selected plan must pass the time and pose checks before the runner publishes `jobs.json`. The sequential evaluator uses an existing UnrealCV renderer. Each capture requests one image per pose and stops on uniform RGB. Keep the run available for diagnosis after any failed stage.

```bash
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --plans-only --output "$run/report"
bash warehouse_rebuild/pc/evaluate.sh "$run" --port 9000
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --output "$run/report"
```

For existing archives, give the comparator one or more source roots and one PIVOT folder name. This example reads the recaptured R1 Mid evidence for both joint variants and ActLoc with the original matrix PIVOT. The command writes summaries into an independent report directory.

```bash
archive=act_map_exp/trace_actloc/matrix/recovery
.actloc/venv/bin/python fov_opt/compare_baselines.py "$archive" "$archive/fif" \
  --pivot optimized_depthmap --baselines fif_gp_det fif_gp_det_pitch actloc \
  --datasets r1_a30 --routes mid --features sift superpoint --output /tmp/pivot-review-mid
```

The comparator checks requested methods for each selected group. Use `--plans-only` when any selected method lacks registration. `recall` is the registered fraction, `success_*` columns use strict joint error thresholds over all requests, and finite-error summaries include outliers. Blank timers are unknown. Solver and pointing timers cover different work. The manifest's total planning wall time includes input staging and every selected method.

## Sources and scope

Read the [working PIVOT manuscript](https://www.overleaf.com/project/6a95dd79347f1aacdcb1d1b7), the [revision plan and reviewer comments](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a), and the baseline paper cited in the comparison before changes. The current plan calls for a common pose stream, feasible camera motion, matched visibility inputs and stage timing (AE-2, R1-M3, R2-20/21/23, R10-4). Its proposed decoupled FIF trace objective and sampled-view FIF19 control are distinct from the implemented continuous GP determinant variant. Proposed Patel centroid and orientation matching, forward/side controls, dense search, coarse-to-fine, incremental replay and other items remain in the live plan. Track implementation evidence before calling an item done.

## Evidence shared across comparisons

The local [PIVOT manuscript copy](../../PIVOT__Copy_.pdf), §V-C and Tables I–II, describes simulator RGB/depth and mapping poses, a COLMAP SIFT map, a regular-grid occlusion depth map, a piecewise polynomial xyz path, path-aligned initialization and 100 queries per route. Table I separates registration failures from finite error distributions. Its PIVOT failure rates are 29.6% / 2.4% for R1/R2. Table II reports 0.045 / 0.061 s for PIVOT and separates FIF field construction from planning. These are historical manuscript values. Their exact route aggregates, binary, computer and timer boundaries must be reconciled before using the new runs to update those tables. [Original experimental formulation](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

The two-map calibration is PINHOLE 640 × 480 with fx = fy = 320 and 90° horizontal FoV. The R1/R2 names refer to reconstruction filters. PIVOT’s 30°/20° optimizer half-cones and the released FIF field’s visibility approximation are separate settings. SIFT pointing uses the 1,445/3,470 planner subsets, with the 1,462/3,504-point fixed references used for localization. SuperPoint uses separately triangulated 5,924/16,772-point maps. [Environment, per-stage settings and provenance](../warehouse_rebuild/localization/README.md) · [Resolved settings by route and map](../warehouse_rebuild/localization/run.json)

The matrix original pass allowed a same-pose retry on a uniform image. The recaptured version replaced 1,284 fixed-center images plus 17 shared FIF images, affecting 1,318 of 11,600 scores. These are paired versions of the same requests. The sequential PC experiment uses one image request per pose and stops on uniform RGB. Record which capture policy supports every table. Cross-method end-to-end runtime, fully split stage timing and physical camera limits remain open. For historical equivalence, confirm routes, initialization, cone schedule, continuity weight, landmark list and visibility source against the original final configs. [Capture ledger](../warehouse_rebuild/actloc/matrix/results/capture_quality.csv) · [Historical audit](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

The seven-route native full protocol also defines PC-D/T, GP-D/T and Quad-D/T as whole-trajectory methods. Treat their configuration as staged until a run supplies a complete result ledger. Fixed-center PC-Trace and PC-LogDet have separate dossiers above. The native FIF runs share source history with the pitch extension. For the yaw/pitch comparison use the sibling PIVOT source at `8464574`. Retain the original executable and identify the binary actually used in each run.

## Maintaining a baseline

Each named folder is the entry point for its formulation, implementation, runs, sanity evidence and current results. The run links reach the original data in place. Shared experiments keep one copy of the frames and databases, including relative COLMAP image paths. The seven-route matrix uses Bottom, Diagonal, Left, Mid, Right, Side and Top, 100 timed positions per route. Record the actual subset per experiment.

1. State the scientific question and identify the matching PIVOT variant, baseline paper/version, equation, adaptation, revision-plan item and reviewer IDs. Record repo/branch/commit for both planners and any local source differences needed to reproduce a binary.
2. Record every input and producer, map version, environment, route, calibration, pose convention, limits, time grid, seed, hardware, threads and ground-truth access. Distinguish visual landmark map, visibility geometry, and collision ESDF. The warehouse uses a released FIF depth layer for PIVOT visibility and Voxblox ESDF for translation clearance. Verify upstream generation before attributing the depth layer to a particular producer.
3. For each run record command, configuration, run root, PIVOT comparator, shared stages, isolated stages, outputs and capture policy. Preserve first-pass, repaired and incomplete runs with separate IDs. For the next sanity review record the check, tolerance and why it applies, observed value, evidence path, date, revision and outcome. Advance one branch or modification at a time.
4. Link complete per-query, per-route and aggregate metrics with units and denominators. Include requested, registered, failed and failure rate, translation and rotation error (registered mean, median, RMSE, p95), joint recall at declared thresholds, inlier count/ratio, visibility and objective, angular steps, speed, total motion and limit violations where measured. Retain outliers and misses and label conditional subsets. Report paired route variability, seeds and independent trial count.
5. Record stage times for setup/load, map or field build/update, translation, occlusion/range filtering, caching, ranking, restarts, solve, export, render/transfer, feature extraction, matching/verification, pose estimation and scoring. Record measured wall time for pointing, whole planning, localization and end-to-end with start/stop boundaries. Distinguish one-time costs, warm repetitions and cold starts. Never add overlapping timers or fill an unavailable stage with zero. Where the historical archive lacks a split, name it as unmeasured and revisit it at the branch sanity check.
6. Keep the complete measured values in the linked ledgers and summarize the metrics and timing suitable for the stated claim in the baseline README. Record fairness limitations, pending decisions and user sign-off. Update the live review with progress and unresolved decisions. Log accepted formulations, checks and reportable results there upon explicit request.

## Workspace dependencies

Both project repositories, the manuscript PDF and `warehouse.env` are active project inputs. Under `~/fov_ws`, `colmap-3.7-install` supplies CPU SIFT and registration. `colmap-3.7-source` preserves the clean offline source at ea40ef9. The disposable CMake object tree `colmap-3.7-build` was moved to Trash and can be regenerated from the [runbook](../warehouse_rebuild/RUNBOOK.md). `Manifold_cpp-release` supplies the native PIVOT binary and depth-map library. `tools` provides the staged ROS/compiler runtime, `warehouse-py3` runs rendering and scoring, `warehouse_assets` holds pinned assets and provenance, and `runs` holds smoke, regression and pitch evidence. These paths are consumed by scripts and stored run configurations.
