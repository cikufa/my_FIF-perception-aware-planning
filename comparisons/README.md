# PIVOT baseline comparisons

The revision tests whether distance-weighted visibility gives competitive localization at lower planning cost for independently steerable cameras following a prescribed path. Joint planners answer a whole-trajectory question. No baseline has user sign-off for final reporting here.

| Comparison | Implementation provenance in the FIF repository | Measured coverage | Open decision |
|---|---|---|---|
| [No Info smoke control](no-info/README.md) | Rebuild on `revbuild` | R1 Mid, five queries | Historical reproduction and full-planner scope |
| [ActLoc](actloc/README.md) | `actloc`, matrix archive at `13ac338` | Seven routes, two maps, SIFT and SuperPoint, original and recaptured | Fair camera budget and timing boundaries |
| [FIF decoupled](fif-decoupled/README.md) | FIF checkpoint 3 · `0c317cf` | GP-D pilot, seven routes, both maps, plans only | Check all six objectives with identical centers |
| [Native joint FIF](fif-joint/README.md) | FIF checkpoint 1 · `3cb32d7` | GP-D pilot, R1 Mid, two localizers | Whole-trajectory claim and solver convergence |
| [Joint FIF with pitch](fif-joint-pitch/README.md) | FIF checkpoint 2 · `1c77fe3` | GP-D pilot, R1 Mid, two localizers | Pitch feasibility, convergence and wider coverage |
| [PC-Trace](pc-trace/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Complete single-capture localization |
| [PC-LogDet](pc-logdet/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Same, confirm regularization |

## Comparison and pipeline tables

The planned warehouse benchmark uses nine routes on both maps. The available localization archive covers seven routes for ActLoc and one for joint FIF. The tables below describe what each comparison measures. The detailed baseline pages give the archived values and the decisions that still affect reporting.

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Original joint FIF · 3cb32d7 | Route waypoints, Voxblox ESDF, camera mount and released SIFT representation. Ceres optimizes polynomial xyz and body yaw with motion, collision and information costs. | Same route task, calibration, timestamps and localizer. FIF chooses its own camera centers. | Whole-trajectory localization and solver time. GP-D has an R1 Mid pilot. Show center separation and convergence alongside errors. Review Left’s generated joint costs. |
| Joint FIF with independent pitch · 1c77fe3 | Original joint inputs plus camera pitch in the polynomial and a pitch-acceleration penalty with the yaw weight. | Pair with original joint using the same objective, map, route, costs and solver budget. PIVOT supplies the reference trajectory. | Camera transforms, pitch profile, clearance, solver summary and registration. GP-D has an R1 Mid pilot. Check mount, feasibility and iteration cap before attributing a change to pitch. |
| Decoupled FIF · GP-D prototype 0c317cf, expanded reader be5076e | Freeze xyz-only camera centers and times. Fit quintic yaw and pitch splines using angular acceleration and the selected information potential weighted by path length. | Match forward initialization, endpoints and centers to yaw/pitch PIVOT. Spline basis, native visibility model, objective and optimizer differ. | Pose trace, spline coefficients, threshold, missing samples, costs, iterations and pointing time. Archive contains GP-D plans. Localization and matched total time remain open. |
| ActLoc Multi / Single · actloc, upstream 8614dc4 | Planner landmark xyz, RGB and errors plus 444 mapping poses. Filter, crop and score 108 directions with the HM3D checkpoint. Select with penalty 0.02 or 0. Empty crops hold the prior direction. | Shared centers, timestamps, frontend and localization map. The grid, motion prior, available cues and access to route lookahead differ from PIVOT. | Grid scores, point counts, chosen cells, poses and localization. Report transfer by map and frontend, capture sensitivity and empty-crop counts. Camera budget and timing boundaries need review. |
| Matched PC-Trace · pc-trace-det | SIFT planner points, common depth prefilter and weighted bearing Fisher matrix. Optimize its trace with three starts and zero continuity. | Pair with multistart PIVOT using the same candidates, update, visibility mask, endpoints and stopping budget. Changes the score. | Objective, visible count, restart, evaluation count, angular motion and timings. R1/R2 Mid have archived planning data. Complete paired localization is pending after uniform frames. |
| Matched PC-LogDet · pc-trace-det | Same points, visibility and search, with regularized log-determinant, ε = 10⁻⁶ and bearing noise σ = 1. | Same objective-isolation design as matched PC-Trace. Native FIF PC-D uses its own camera model and potential. | Same outputs as matched PC-Trace. Report warm pointing and cold process time separately. Confirm regularization, noise convention and capture health. |
| No Info smoke · revbuild | Copied xyz-only poses supply the smoke control. PIVOT optimizes pointing along the same path with depth. | Five evenly spaced R1 Mid queries share centers and a frozen SIFT reference. The full native No Info planner would solve xyz and yaw. | Integration evidence. Each registered 2/5. An independent native solve is required for a whole-trajectory baseline claim. |

### Environment, map provenance and localization

| Input or stage | Producer, settings and consumer |
|---|---|
| Scene and camera | UZH RPG FIF release, synthetic NVIDIA Isaac warehouse rendered through UnrealCV. PINHOLE 640 × 480, fx = fy = 320, horizontal FoV 90°. The archived CPU runs used Ubuntu 18.04.6 in VirtualBox, i9-14900K guest identification, 30 logical CPUs and software rendering. |
| Translation and collision | Released Voxblox ESDF in warehouse_voxblox/tsdf_esdf_max10.vxblx. The position-only polynomial planner consumes route waypoints and ESDF. At export, camera centers include the 0.3 m mount offset. |
| Occlusion and information | The separate warehouse depth scan supplies warehouse_depth_and_landmarks/depthmap.proto. PIVOT Depth prefilters landmarks with that layer. Native PC uses occupancy landmarks with depth, camera and view filters. GP and Quad query released SIFT information or trace fields. Exact historical field-generation seeds are unknown. |
| Maps | Both conditions use 444 mapping views. R1-a30 has 1,445 SIFT planner points and 1,462 reference points. R2-a20 has 3,470 and 3,504. SuperPoint uses maps triangulated at the fixed mapping poses with 5,924 and 16,772 points. Native FIF plans reuse the SIFT representation for both frontends. PIVOT’s R1/R2 optimizer half-cones are 30°/20°. |
| Routes and sample unit | Mid, Top, Diagonal, Bottom, Left, Right, Side, Small U and Big U. Each route has 100 requested poses. Seven archived paths have saved xyz. Both U routes have position-only catalogue inputs and await generated paths. Pair fixed-center methods by map, route, frontend and sample. For joint methods pair by task and timestamp and measure center separation. |
| PIVOT variants | Position-only path followed by continuous orientation optimization with distance-weighted landmark visibility. Native optimizes SO(3), yaw/pitch constrains roll, and matched multistart shares the PC candidate search. Record initialization, cone, continuity, depth setting and binary for each comparison. |
| SIFT localization | Render query RGB and match CPU SIFT against all 444 frozen mapping views. Apply ratio/distance tests, cross-check and geometric verification. COLMAP image_registrator uses fixed intrinsics, 12 px absolute-pose threshold and at least ten inliers. |
| SuperPoint localization | Extract grayscale SuperPoint descriptors. Match against the mapped references with mutual nearest neighbors at distance 0.7. Link reference observations to 3D tracks and deduplicate query-keypoint/landmark pairs. hloc and PyCOLMAP estimate pose with 12 px RANSAC and at least ten inliers. |
| Scoring | Commanded camera poses supply render and scoring ground truth. Failed registration stays in the request denominator. Translation is camera-center distance in meters. Rotation is the full relative rotation angle in degrees. For each threshold pair, both errors must be strictly below their limits. |
| Capture history | The original matrix allowed same-pose retries. The recapture archive replaced 1,284 fixed-center images plus 17 shared FIF images, affecting 1,318 scores among 11,600 requests. Use both versions for sensitivity. The sequential PC run stopped at uniform RGB. |

### Which timings and metrics can go in the paper?

| Quantity | What the current evidence supports | What still needs measurement or review |
|---|---|---|
| Localization | Requested, registered, failed and failure rate. All-request recall at 0.1 m/1°, 0.25 m/2°, 0.5 m/5° and 5 m/10°. Finite error means include outliers. Also inspect median, tails and success-conditioned means. | Confirm frontend, map, route aggregation, capture policy and extreme estimates. Report paired route variability. Full-grid final values await review. |
| Map cost | Record offline map/field construction separately, along with loading and visibility resources. SIFT fields were supplied with the release. | Rebuild and update time on matched hardware, memory, cold load and amortization. A supplied field has unknown build cost in this run. |
| Planning cost | PIVOT has prefilter and optimization timers. Matched PC also has cache and process timers. ActLoc has scene/model load, preprocessing with inference, and pointing. Joint FIF has Ceres total, gradient and logger times. Decoupled FIF has pointing time. | Split translation, preprocessing, range/occlusion, cache, ranking, restarts, solver and export where available. The Ceres and inference sub-timers overlap their totals. Include whole planning wall time with explicit boundaries. |
| Localization and end-to-end cost | Archived planning timers cover only their named stages. Registration and pose errors are measured on the scored conditions. | Time rendering and transfer, feature extraction, matching, geometric verification, PnP, scoring, and elapsed start-to-finish time. A blank timer is unmeasured. No matched end-to-end total has been established for the full grid. |
| Sanity and fairness | Inspect camera/time alignment, map IDs, angular motion, visibility, empty crops, inlier support, path separation, solver termination and capture integrity. The dossiers identify the available checks and their scopes. | Review each modification with the author before selecting a manuscript number. PIVOT §V-C and Tables I–II and FIF §VII-B/Table V describe the historical comparisons. AE-2, R1-M3 and R2-20 motivate the matched controls. |

### Detailed tables in both locations

| Comparison or ledger | Notion | Local record |
|---|---|---|
| Original joint FIF · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3816e90ece9e2a362f84c) | [Open local tables](fif-joint/review-tables.md) |
| Joint FIF with pitch · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3812da06fd212847e050c) | [Open local tables](fif-joint-pitch/review-tables.md) |
| Decoupled FIF · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3818d87c3cc2cc1aaf6ef) | [Open local tables](fif-decoupled/review-tables.md) |
| ActLoc Multi and Single · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3815fa2d8ee0945977c28) | [Open local tables](actloc/review-tables.md) |
| Matched PC-Trace · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea381e5a2c1d1a53e63837e) | [Open local tables](pc-trace/review-tables.md) |
| Matched PC-LogDet · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea38169b803de987897ea69) | [Open local tables](pc-logdet/review-tables.md) |
| No Info smoke control · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3811c9e25ce84341ecab1) | [Open local tables](no-info/review-tables.md) |
| SIFT · original route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381699870dbe85ef1643e) | [Open local tables](actloc/original-sift.md) |
| SUPERPOINT · original route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea38131ada5defaac4394a6) | [Open local tables](actloc/original-superpoint.md) |
| SIFT · recaptured route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381a58f40fc26b6b79629) | [Open local tables](actloc/recaptured-sift.md) |
| SUPERPOINT · recaptured route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381debe7af606555c349d) | [Open local tables](actloc/recaptured-superpoint.md) |

The live Notion review also holds a downloadable ZIP of the full-precision measurement ledgers. Its source files live under `warehouse_rebuild/actloc/matrix/results`, `warehouse_rebuild/pc/results` and `act_map_exp/trace_actloc`.

## Selecting an experiment

[Live baseline review in Notion](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) tracks pending decisions and sign-off. Use this checkout for commands and evidence. The [master revision plan](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) holds the reviewer text and proposed protocols.

The three FIF checkpoints form one ancestry chain on the shared `fif` branch. The existing `revbuild` and `poly-yaw-pitch` references remain historical pointers. The PIVOT repository has its own `pivot` branch at `8464574`, which records the optional yaw/pitch code on top of `f2e154b`. The PC build takes the pinned `f2e154b` source and applies the shared comparison patch. Each is a complete Git tree. Run the modes from the integrated checkout using the installed ROS planner and field reader. The commit IDs identify implementation history. The experiment manifest records the actual checkout revisions and any tracked source differences separately. Historical reproduction also requires the runtime and map assets described below.

### Full FIF scope

Each of three modes covers the six original warehouse objectives. GP-D was the pilot. No mode is restricted to that objective or to Mid. Use `--baselines fif` for the full grid, any column heading for a whole mode, or mix individual names across columns. The GP-D pointing alias `fif_gp_det_pointing` resolves to the original `fif_pointing` directory.

| Native objective | `fif_joint` | `fif_pitch` | `fif_decoupled` |
|---|---|---|---|
| GP-T | `fif_gp_trace` | `fif_gp_trace_pitch` | `fif_gp_trace_pointing` |
| GP-D | `fif_gp_det` | `fif_gp_det_pitch` | `fif_pointing` |
| Quad-T | `fif_quad_trace` | `fif_quad_trace_pitch` | `fif_quad_trace_pointing` |
| Quad-D | `fif_quad_det` | `fif_quad_det_pitch` | `fif_quad_det_pointing` |
| PC-T | `fif_pc_trace` | `fif_pc_trace_pitch` | `fif_pc_trace_pointing` |
| PC-D | `fif_pc_det` | `fif_pc_det_pitch` | `fif_pc_det_pointing` |

**Default benchmark** covers Mid, Top, Diagonal, Bottom, Left, Right, Side, Small U (`smallU`) and Big U (`bigU`) on R1 (`r1_a30`) and R2 (`r2_a20`). The [nine-route catalogue](../act_map_exp/params/quad_traj_opt/warehouse/warehouse_all.yaml) defines those paths. Keep the seven-route legacy archive intact. Per localizer, 3 modes × 6 objectives × 9 routes × 2 maps gives 324 FIF batches. PIVOT is shared once per map and route, adding 18 batches. The 342 batches represent 34,200 requested poses at 100 per batch. These counts describe the schedule. No full-grid run or scientific validation has been performed here.

The joint mode traces to `3cb32d7`, pitch to `1c77fe3` and the GP-D decoupled prototype to `0c317cf`. The expanded decoupled reader belongs to the integrated harness. The historical commits do not each contain this selector. Compare pitch with joint under the **same** objective, map and route. For decoupling compare frozen lens centers and times. Joint planners solve their own translations and can only be paired by task and time. Treat objectives, maps and frontends as separate conditions.

Native FIF PC-T/D use the camera model, occupancy landmarks, depth and view filtering and the native information potential. Keep them distinct from `pc_trace` and `pc_logdet` on `pc-trace-det`, which use the separate matched multistart search. The `actloc` selector uses Multi, with `actloc_single` available separately. `--baselines all` selects all 18 FIF variants, ActLoc Multi and the two matched PC baselines. Including PIVOT this gives 396 batches per localizer. The No Info smoke archive is a separate control.

Choose one PIVOT comparator with `--pivot native` for continuous SO(3), `--pivot yaw-pitch` for the roll-free version, or `--pivot multistart` for the matched PC search. Specify any subset after `--baselines`. The first two PIVOT modes also support `--visibility none`. Matched PC-Trace and PC-LogDet always use depth and zero continuity weight. The multistart comparator shares the PC search settings. Mixed selections answer different questions. The reports identify whole-trajectory rows and measure center separation relative to PIVOT.

From the FIF repository, preview the exact selection without starting any planner or creating a run.

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
run="$FIF_REPO/act_map_exp/trace_actloc/review-fif-01"
.actloc/venv/bin/python fov_opt/experiment.py "$run" --pivot yaw-pitch --baselines fif --dry-run
.actloc/venv/bin/python fov_opt/test_experiment.py
```

The preview lists objectives, checkpoint ancestry, input paths, expected counts, ROS nodes and translations to generate. The configuration tests only read metadata, write temporary YAML/JSON and check queue structure. The current instruction is to prepare the harness and wait for the user to choose each validation. The example PIVOT mode is a preview choice. No comparator or results have been approved.

SIFT is the default. Use `--features sift superpoint` to select both. Use explicit filters such as `--datasets r1_a30 --routes mid` only for a requested subset and record any omissions. The fixed-center methods reuse seven saved xyz-only paths. The two U paths have catalogue YAML but no saved trajectories here. On a future run, the selector requests each missing U translation once from the GPInfo ROS service with the shared ESDF, Position and `none`. It stores the fresh paths in `translation/planned` and uses identical centers across the requested conditions. An explicit `--xyz` tree must contain every selected path. The harness must stop on missing data instead of silently dropping paths. Do not infer that historical manuscript numbers used all nine routes.

Joint planning needs a ROS master and the selected servers. GP-D and native PC-T/D use `gp_info`, GP-T uses `gp_trace`, Quad-D uses `quadratic_info` and Quad-T uses `quadratic_trace`. The selector generates per-mode YAML under `joint/<dataset>/<mode>`. Left's legacy base requests Position and omits yaw and information costs. As in the previous GP-D selector, the harness generates a run-local Joint base for Left with its own waypoints and Mid's joint costs. Review that choice before claiming historical equivalence. The pitch base adds a pitch cost with the yaw weight. The original catalogues stay intact.

[Build the pointing executables](../warehouse_rebuild/pointing/README.md) and [PC executable](../warehouse_rebuild/pc/README.md) as needed. The native FIF layers originate from SIFT even for SuperPoint evaluation. The two localizers reuse each FIF plan. Review PIVOT’s planning landmark source per frontend. ActLoc uses a forward-grid prior. Every selected plan must pass the time and pose checks before the runner publishes `jobs.json`. For a future approved run, use a fresh directory and omit `--dry-run`. The sequential evaluator uses an existing UnrealCV renderer. Each capture requests one image per pose and stops on uniform RGB. Keep the run available for diagnosis after any failed stage.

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

Read the [working PIVOT manuscript](https://www.overleaf.com/project/6a95dd79347f1aacdcb1d1b7), the [revision plan and reviewer comments](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a), and the baseline paper cited in the comparison before changes. The current plan calls for a common pose stream, feasible camera motion, matched visibility inputs and stage timing (AE-2, R1-M3, R2-20/21/23, R10-4). The new selector includes continuous decoupled Quad-T alongside the other five objectives. Its spline optimizer still differs from the proposed shared orientation solver. The sampled-view FIF19 control is separate. Proposed Patel centroid and orientation matching, forward/side controls, dense search, coarse-to-fine, incremental replay and other items remain in the live plan. Track implementation evidence before calling an item done.

## Evidence shared across comparisons

The local [PIVOT manuscript copy](../../PIVOT__Copy_.pdf), §V-C and Tables I–II, describes simulator RGB/depth and mapping poses, a COLMAP SIFT map, a regular-grid occlusion depth map, a piecewise polynomial xyz path, path-aligned initialization and 100 queries per route. Table I separates registration failures from finite error distributions. Its PIVOT failure rates are 29.6% / 2.4% for R1/R2. Table II reports 0.045 / 0.061 s for PIVOT and separates FIF field construction from planning. These are historical manuscript values. Their exact route aggregates, binary, computer and timer boundaries must be reconciled before using the new runs to update those tables. [Original experimental formulation](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

The two-map calibration is PINHOLE 640 × 480 with fx = fy = 320 and 90° horizontal FoV. The R1/R2 names refer to reconstruction filters. PIVOT’s 30°/20° optimizer half-cones and the released FIF field’s visibility approximation are separate settings. SIFT pointing uses the 1,445/3,470 planner subsets, with the 1,462/3,504-point fixed references used for localization. SuperPoint uses separately triangulated 5,924/16,772-point maps. [Environment, per-stage settings and provenance](../warehouse_rebuild/localization/README.md) · [Resolved settings by route and map](../warehouse_rebuild/localization/run.json)

The matrix original pass allowed a same-pose retry on a uniform image. The recaptured version replaced 1,284 fixed-center images plus 17 shared FIF images, affecting 1,318 of 11,600 scores. These are paired versions of the same requests. The sequential PC experiment uses one image request per pose and stops on uniform RGB. Record which capture policy supports every table. Cross-method end-to-end runtime, fully split stage timing and physical camera limits remain open. For historical equivalence, confirm routes, initialization, cone schedule, continuity weight, landmark list and visibility source against the original final configs. [Capture ledger](../warehouse_rebuild/actloc/matrix/results/capture_quality.csv) · [Historical audit](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

**Harness verification only** · The selector tests check YAML, ROS node mappings, layer paths, both map IDs, unique queue paths and counts. They provide no evidence of solver convergence, derivative accuracy, path feasibility, renderer health or localization quality. Before each approved review, inspect the original joint, pitch and decoupled source pins, confirm the actual binaries and capture their versions. Use the PIVOT source at `8464574` for yaw/pitch and identify any differences from the installed executable. Retain original archives and record future evidence links in the corresponding mode folder with objective, map, route and frontend.

## Maintaining a baseline

Each named folder is the entry point for its formulation, implementation, runs, sanity evidence and current results. The run links reach the original data in place. Shared experiments keep one copy of the frames and databases, including relative COLMAP image paths. The archived seven-route matrix omits Small U and Big U. Record the actual subset per experiment and list missing cells against the nine-route target.

1. State the scientific question and identify the matching PIVOT variant, baseline paper/version, equation, adaptation, revision-plan item and reviewer IDs. Record repo/branch/commit for both planners and any local source differences needed to reproduce a binary.
2. Record every input and producer, map version, environment, route, calibration, pose convention, limits, time grid, seed, hardware, threads and ground-truth access. Distinguish visual landmark map, visibility geometry, and collision ESDF. The warehouse uses a released FIF depth layer for PIVOT visibility and Voxblox ESDF for translation clearance. Verify upstream generation before attributing the depth layer to a particular producer.
3. For each run record command, configuration, run root, PIVOT comparator, shared stages, isolated stages, outputs and capture policy. Preserve first-pass, repaired and incomplete runs with separate IDs. For the next sanity review record the check, tolerance and why it applies, observed value, evidence path, date, revision and outcome. Advance one branch or modification at a time.
4. Link complete per-query, per-route and aggregate metrics with units and denominators. Include requested, registered, failed and failure rate, translation and rotation error (registered mean, median, RMSE, p95), joint recall at declared thresholds, inlier count/ratio, visibility and objective, angular steps, speed, total motion and limit violations where measured. Retain outliers and misses and label conditional subsets. Report paired route variability, seeds and independent trial count.
5. Record stage times for setup/load, map or field build/update, translation, occlusion/range filtering, caching, ranking, restarts, solve, export, render/transfer, feature extraction, matching/verification, pose estimation and scoring. Record measured wall time for pointing, whole planning, localization and end-to-end with start/stop boundaries. Distinguish one-time costs, warm repetitions and cold starts. Never add overlapping timers or fill an unavailable stage with zero. Where the historical archive lacks a split, name it as unmeasured and revisit it at the branch sanity check.
6. Keep the complete measured values in the linked ledgers and summarize the metrics and timing suitable for the stated claim in the baseline README. Record fairness limitations, pending decisions and user sign-off. Update the live review with progress and unresolved decisions. Log accepted formulations, checks and reportable results there upon explicit request.

## Workspace dependencies

Both project repositories, the manuscript PDF and `warehouse.env` are active project inputs. Under `~/fov_ws`, `colmap-3.7-install` supplies CPU SIFT and registration. `colmap-3.7-source` preserves the clean offline source at ea40ef9. The disposable CMake object tree `colmap-3.7-build` was moved to Trash and can be regenerated from the [runbook](../warehouse_rebuild/RUNBOOK.md). `Manifold_cpp-release` supplies the native PIVOT binary and depth-map library. `tools` provides the staged ROS/compiler runtime, `warehouse-py3` runs rendering and scoring, `warehouse_assets` holds pinned assets and provenance, and `runs` holds smoke, regression and pitch evidence. These paths are consumed by scripts and stored run configurations.
