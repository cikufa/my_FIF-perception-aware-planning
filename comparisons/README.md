# PIVOT baseline comparisons

## Planning pipeline

| Method | Geometry input | Feature / model input | Occlusion / FoV | Translation | Orientation optimizer | Objective | Pose constraints | Outputs |
|---|---|---|---|---|---|---|---|---|
| FIF joint | Waypoints, Voxblox ESDF, camera mount | COLMAP SIFT → GP / Quad field or occupancy landmarks | GP / Quad field lookup or native PC visibility | Joint polynomial xyz | Polynomial body yaw, Ceres L-BFGS | Position snap + yaw acceleration + ESDF + information potential | Fixed mount, body tilt from acceleration | Body and camera poses, cost trace, solver timing |
| FIF joint + pitch | Same route, ESDF and mount | Same six FIF objectives | Same as joint | Joint polynomial xyz | Polynomial body yaw + independent quintic camera pitch, Ceres L-BFGS | Joint costs + pitch acceleration | Camera pitch about mount x-axis | Joint outputs + camera pitch profile |
| FIF decoupled · yaw + pitch | Waypoints + Voxblox ESDF → shared lens centers and times | COLMAP SIFT → GP / Quad field or PC occupancy landmarks | GP / Quad: field lookup. PC: depth + view + camera filters | Frozen polynomial xyz | Quintic yaw + pitch splines, L-BFGS-B | Information potential × path length + yaw and pitch acceleration penalties | Zero roll, fixed forward endpoints | Poses, yaw/pitch, spline coefficients, threshold, misses, timing |
| PIVOT native / yaw-pitch | ESDF → fixed lens centers and times | SfM planner xyz for selected frontend | Depth variant filters occluded points per center. No Depth uses all valid points. Soft cone in both | Position-only polynomial | SO(3) updates / yaw-pitch updates | Distance-weighted visibility + adjacent-view continuity | Forward initialization, fixed end directions, yaw-pitch mode fixes roll | Camera poses, retained indices for Depth, stage times |
| PIVOT matched multistart | Same fixed path | Same planner xyz as matched PC | Shared depth mask + soft cone | Position-only polynomial | Rank 6 directions, 3 SO(3) starts | Distance-weighted visibility, continuity 0 | Fixed end directions, zero-roll export | Poses, visibility counts, scores, winning starts, stage times |
| Matched PC-Trace | Same fixed path | SfM planner xyz, bearing noise σ = 1 | Same depth mask + soft cone | Position-only polynomial | Same multistart search | Trace of weighted bearing Fisher matrix | Same endpoints and export | Poses, visible counts, scores, evaluations, stage times |
| Matched PC-LogDet | Same fixed path | Same xyz and σ, ε = 10⁻⁶ | Same depth mask + soft cone | Position-only polynomial | Same multistart search | log det(F + εI), Cholesky solve | Same endpoints and export | Poses, visible counts, scores, evaluations, stage times |
| Patel-Centroid OCC / native-style | Same fixed path, COLMAP camera centers | SIFT or SuperPoint planner tracks | OCC uses PIVOT range + depth mask. Native-style skips both. No FoV gate | Position-only polynomial | Direct yaw/pitch | Aim at mean of unique landmarks from K nearest cameras | Fixed forward ends, zero roll, bounded pitch, hold on empty | Poses, image IDs, counts, centroid, direction, decisions |
| ActLoc Multi / Single | Same fixed path, 444 mapping poses | SfM xyz, RGB, reprojection errors, HM3D checkpoint | Error < 0.5 px, crop ±4 m xy / ±2 m z, learned view scores | Position-only polynomial | CPU inference, 6 × 18 yaw/pitch grid, 20° steps | Multi: score − 0.02 × grid displacement. Single: highest score | Zero roll, forward-grid prior in integrated harness, empty crop holds last cell | Poses, score grids, cell IDs, crop counts, fallback flags, pointing time |
| No Info | Waypoints, Voxblox ESDF, camera mount | Mapping geometry for collision only | No information cost | Smoke: shared xyz. Full native: polynomial xyz | Smoke: copy xyz-only orientation. Full native: joint body yaw | Dynamics + clearance | Native mount | Poses, native solver summary for full solve |

### Native FIF objectives in all three modes

| Objective | Landmark source | Offline information representation | Online visibility / occlusion | Online score |
|---|---|---|---|---|
| GP-T / GP-D | Released COLMAP SIFT map | Build GP trace / GP information layer | Interpolate saved field at camera pose, GP FoV approximation | Trace / log-determinant potential |
| Quad-T / Quad-D | Released COLMAP SIFT map | Build quadratic trace / information layer | Interpolate saved field, quadratic FoV approximation | Trace / log-determinant potential |
| PC-T / PC-D | SIFT occupancy landmarks + view directions | Occupancy layer, depth grid, camera calibration | Per-pose depth occlusion, distance, viewing direction and pinhole FoV filters | Direct bearing Fisher trace / log-determinant potential |

GP and Quad reuse released fields. The exact occlusion settings used to build those files are unverified.

## Timing boundaries

**Offline** = once per map or pretrained model. **Online** = computation for a planning request, including full-route solvers. **Evaluation** = render and localize the planned poses.

| Method | Offline preparation | Startup / load | Online translation | Online pointing or joint solve | Export | Implemented timing output |
|---|---|---|---|---|---|---|
| FIF joint / + pitch | SfM + ESDF + visibility assets; GP/Quad field build or PC occupancy preparation | ROS maps, solver, information threshold | Included in joint solve | Joint Ceres solve: dynamics + ESDF + field lookup or direct PC evaluation; pitch term in pitch mode | Sample trajectory and camera transforms | Ceres total, gradient evaluation, logger. Gradient and logger are within solver timing. Released field build time unavailable |
| FIF decoupled · yaw + pitch | SfM + ESDF + depth grid + field / occupancy build | Load field or PC inputs, calibrate threshold | Shared xyz solve once per route | Spline setup + yaw/pitch optimization + final queries | Poses + splines | Pointing wall through final query. Load, xyz and export separate |
| PIVOT native / yaw-pitch | SfM + ESDF; depth grid for Depth | Binary, point list, depth layer if used | Shared xyz solve | Depth prefilter if selected + rotation optimization | Poses + visibility indices | Prefilter + optimization core = measured planning kernel |
| PIVOT matched / PC-Trace / PC-LogDet | SfM + ESDF + depth grid | Binary, point list, depth layer | Shared xyz solve | Prefilter + cache (rays / scalar trace / 6 × 6 matrix) + optimization core (ranking, starts, selection) | Poses + waypoint ledger | Prefilter, cache, core, measured total and process wall. Process wall includes startup |
| Patel-Centroid OCC / native-style | SfM + ESDF, depth grid for OCC | Mapping centers and track index | Shared xyz solve | Retrieve K cameras, deduplicate, filter, average, project | Poses + waypoint ledger | Core includes retrieval and filtering. OCC adds shared prefilter once. Map load timed separately |
| ActLoc Multi / Single | SfM + ESDF + pretrained HM3D model | Scene + checkpoint | Shared xyz solve | Crop / tokenize + network inference + cell selection | Poses + grids + decisions | Preprocess/inference and inclusive pointing time; scene/model load where recorded |
| No Info | Collision map; SfM reference for evaluation | Map load | Smoke uses shared xyz; native solves jointly | Native dynamics + clearance | Sample poses | Full native joint time pending |

**Timing convention** · End-to-end planning = load + translation + pointing + export, or load + joint solve + export. Record shared xyz once per route. Report map/field build separately. Evaluation wall = render/transfer + feature extraction + matching/verification + pose estimation + scoring.

## Shared benchmark and evaluation

| Environment | Maps | Routes | Sampling | Camera | Comparison unit |
|---|---|---|---|---|---|
| FIF Unreal warehouse, Ubuntu 18.04 VM, CPU | R1-a30, R2-a20 | Mid, Top, Diagonal, Bottom, Left, Right, Side, Small U, Big U | 100 poses per 10 s route | PINHOLE 640 × 480, fx = fy = 320, 90° horizontal FoV | Fixed path: same lens center + time. Joint: same task + time, measure center separation |

| Asset | Producer | Planner use |
|---|---|---|
| Collision ESDF | Voxblox, released warehouse scan | Obstacle clearance during xyz planning |
| Spherical depth grid | Unreal depth scans → FIF depth-map builder, 1 m voxels / 2° angular samples | Shared PIVOT Depth, matched PC and Patel OCC mask. Native FIF PC visibility |
| SIFT map | Released COLMAP SfM from 444 mapping views | R1/R2 planner subsets: 1,445 / 3,470 points. Frozen references: 1,462 / 3,504 |
| SuperPoint map | hloc features triangulated at fixed mapping poses | R1/R2: 5,924 / 16,772 points. Native FIF reuses SIFT-planned trajectories |
| Optimizer FoV | PIVOT route configuration | PIVOT / matched PC half-cones: R1 30°, R2 20° |

| Frontend | Query | Matching | Pose estimation | Scored outputs |
|---|---|---|---|---|
| SIFT | UnrealCV RGB → CPU SIFT | All 444 references, ratio/distance, cross-check, geometric verification | COLMAP fixed reference, 12 px, ≥10 inliers | Registered/failed counts and rate, translation m, rotation °, inlier support |
| SuperPoint | UnrealCV RGB → SuperPoint | Mutual nearest descriptors, distance 0.7, mapped tracks | hloc / PyCOLMAP PnP-RANSAC, fixed intrinsics, 12 px, ≥10 inliers | Same metrics. Joint recall over all requests at 0.1 m/1°, 0.25 m/2°, 0.5 m/5°, 5 m/10° for both frontends |

### Detailed tables in both locations

| Comparison or ledger | Notion | Local record |
|---|---|---|
| Original joint FIF · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3816e90ece9e2a362f84c) | [Open local tables](fif-joint/review-tables.md) |
| Joint FIF with pitch · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3812da06fd212847e050c) | [Open local tables](fif-joint-pitch/review-tables.md) |
| Decoupled FIF · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3818d87c3cc2cc1aaf6ef) | [Open local tables](fif-decoupled/review-tables.md) |
| ActLoc Multi and Single · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3815fa2d8ee0945977c28) | [Open local tables](actloc/review-tables.md) |
| Matched PC-Trace · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea381e5a2c1d1a53e63837e) | [Open local tables](pc-trace/review-tables.md) |
| Matched PC-LogDet · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea38169b803de987897ea69) | [Open local tables](pc-logdet/review-tables.md) |
| Patel-Centroid · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea381a38f94cae041d31bf5) | [Implementation and checks](patel-centroid/README.md) |
| No Info smoke control · PIVOT comparison | [Open in Notion](https://app.notion.com/p/4389e1c6aea3811c9e25ce84341ecab1) | [Open local tables](no-info/review-tables.md) |
| SIFT · original route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381699870dbe85ef1643e) | [Open local tables](actloc/original-sift.md) |
| SUPERPOINT · original route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea38131ada5defaac4394a6) | [Open local tables](actloc/original-superpoint.md) |
| SIFT · recaptured route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381a58f40fc26b6b79629) | [Open local tables](actloc/recaptured-sift.md) |
| SUPERPOINT · recaptured route metrics | [Open in Notion](https://app.notion.com/p/4389e1c6aea381debe7af606555c349d) | [Open local tables](actloc/recaptured-superpoint.md) |

The [measurement archive in Notion](https://app.notion.com/p/4389e1c6aea381fb837efeaca665045a) holds a downloadable ZIP of the full-precision ledgers. See the [local review notes](review-notes.md). Its source files live under `warehouse_rebuild/actloc/matrix/results`, `warehouse_rebuild/pc/results` and `act_map_exp/trace_actloc`.

## Selecting an experiment

[Live baseline review in Notion](https://app.notion.com/p/4379e1c6aea3813ba77dd7781dc1dbff) tracks pending decisions and sign-off. Use this checkout for commands and evidence. The [master revision plan](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a) holds the reviewer text and proposed protocols.

The three FIF checkpoints form one ancestry chain on the shared `fif` branch. The existing `revbuild` and `poly-yaw-pitch` references remain historical pointers. The PIVOT repository has its own `pivot` branch at `8464574`, which records the optional yaw/pitch code on top of `f2e154b`. The PC build takes the pinned `f2e154b` source and applies the shared comparison patch. Each is a complete Git tree. Run the modes from the integrated checkout using the installed ROS planner and field reader. The commit IDs identify implementation history. The experiment manifest records the actual checkout revisions and any tracked source differences separately. Historical reproduction also requires the runtime and map assets described below.

### Full FIF scope

Each of three modes covers the six original warehouse objectives. GP-D was the pilot. No mode is restricted to that objective or to Mid. Use `--baselines fif` for the full grid, any column heading for a whole mode, or mix individual names across columns. Use `--baselines fif_decoupled_yaw_pitch` for the existing six `fif_decoupled` objectives. Both names resolve to the same output folders. The GP-D pointing alias `fif_gp_det_pointing` resolves to the original `fif_pointing` directory.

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

SIFT is the default localization frontend. Use `--features sift superpoint` to prepare both, `--features sift` for SIFT alone, or `--features superpoint` for SuperPoint alone. This applies to every method in the integrated selector. `--baselines all-supported` includes all 18 FIF variants, both ActLoc variants, both matched PC methods, both Patel-Centroid variants and the native joint No Info control. Use yaw-pitch or multistart PIVOT when including Patel. The historical `all` selector retains its existing membership.

For a comparison of localizers on the same camera views, set `--planning-feature sift` or `--planning-feature superpoint`. PIVOT, matched PC, Patel and ActLoc plan once per map and route using that landmark source, and their plans are copied to each selected localization frontend. Native FIF continues to use its released SIFT layers and No Info uses collision geometry. With the default `--planning-feature matched`, map-dependent planners use the landmark map corresponding to each localization frontend. The experiment manifest and comparison CSV identify the planning feature separately from the localization frontend.

```bash
# Preview the full selector with one fixed planning map and both localizers.
.actloc/venv/bin/python fov_opt/experiment.py "$run" \
  --pivot yaw-pitch --baselines all-supported \
  --planning-feature sift --features sift superpoint --dry-run
```

Use explicit filters such as `--datasets r1_a30 --routes mid` only for a requested subset and record any omissions. The fixed-center methods reuse seven saved xyz-only paths. The two U paths have catalogue YAML but no saved trajectories here. On a future run, the selector requests each missing U translation once from the GPInfo ROS service with the shared ESDF, Position and `none`. It stores the fresh paths in `translation/planned` and uses identical centers across the requested conditions. An explicit `--xyz` tree must contain every selected path. The harness must stop on missing data instead of silently dropping paths. Do not infer that historical manuscript numbers used all nine routes.

Joint planning needs a ROS master and the selected servers. GP-D and native PC-T/D use `gp_info`, GP-T uses `gp_trace`, Quad-D uses `quadratic_info` and Quad-T uses `quadratic_trace`. The selector generates per-mode YAML under `joint/<dataset>/<mode>`. Left's legacy base requests Position and omits yaw and information costs. As in the previous GP-D selector, the harness generates a run-local Joint base for Left with its own waypoints and Mid's joint costs. Review that choice before claiming historical equivalence. The pitch base adds a pitch cost with the yaw weight. The original catalogues stay intact.

[Build the pointing executables](../warehouse_rebuild/pointing/README.md) and [PC executable](../warehouse_rebuild/pc/README.md) as needed. The native FIF layers originate from SIFT even for SuperPoint evaluation. The two localizers reuse each FIF plan. Review PIVOT’s planning landmark source per frontend. ActLoc uses a forward-grid prior. Every selected plan must pass the time and pose checks before the runner publishes `jobs.json`. For a future approved run, use a fresh directory and omit `--dry-run`. The sequential evaluator uses an existing UnrealCV renderer. Each capture requests one image per pose and stops on uniform RGB. Keep the run available for diagnosis after any failed stage.

```bash
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --plans-only --output "$run/report"
# Choose either prepared localizer independently, or omit --features to run both.
bash warehouse_rebuild/pc/evaluate.sh "$run" --port 9000 --features sift
bash warehouse_rebuild/pc/evaluate.sh "$run" --port 9000 --features superpoint
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --output "$run/report"
```

For fixed planning-feature runs, the second localization frontend copies the first completed capture when their commanded poses match byte-for-byte, preserving the PNGs and calibration/ground-truth ledgers. Each frontend has its own reference and registration output. The copied capture records its origin in `rendering/capture_source.json`. Report a single completed frontend using `compare_baselines.py --features sift` or `--features superpoint` while the other is pending. Configuration and queue checks passed on the integrated FIF tree (6fc1a4e with local modifications) and PIVOT 8464574, under supervisor release 596d00fe8057123171676c552d34cf067b67b6d0b91bed5a4f7ff805b37025fb. The full dry-run schedules 936 batches across both frontends. Planning, capture and registration validation remain pending.

For existing archives, give the comparator one or more source roots and one PIVOT folder name. This example reads the recaptured R1 Mid evidence for both joint variants and ActLoc with the original matrix PIVOT. The command writes summaries into an independent report directory.

```bash
archive=act_map_exp/trace_actloc/matrix/recovery
.actloc/venv/bin/python fov_opt/compare_baselines.py "$archive" "$archive/fif" \
  --pivot optimized_depthmap --baselines fif_gp_det fif_gp_det_pitch actloc \
  --datasets r1_a30 --routes mid --features sift superpoint --output /tmp/pivot-review-mid
```

The viewer also computes the paper's Table I registration-failure rate and Fig. 7 separate finite-overflow rates (> 1 m and > 10°) using all requested poses as denominator, and means over all finite estimates. Its default joint-success threshold is 1 m / 10° with strict inequality; historical CSV thresholds and source results remain available. See warehouse_rebuild/viewer/README.md.

The comparator checks requested methods for each selected group. Use `--plans-only` when any selected method lacks registration. `recall` is the registered fraction, `success_*` columns use strict joint error thresholds over all requests, and finite-error summaries include outliers. Blank timers are unknown. Solver and pointing timers cover different work. The manifest's total planning wall time includes input staging and every selected method.

### Patel-Centroid on the fixed path

Choose `--pivot yaw-pitch --baselines patel_centroid_occ --patel-keyframes 5` for the matched range and depth mask. The alias `patel_centroid` selects OCC. Add `patel_centroid_native` for the unfiltered control. Both are opt-in and leave `all` unchanged. The [baseline record](patel-centroid/README.md) covers the paper adaptation, source revisions, build, software tests and preview. Each variant adds 18 batches per frontend. K is configurable and untuned. The [two-route SIFT pilot](patel-centroid/pilot.md) compares OCC against yaw-pitch PIVOT on Mid and Diagonal for R1 and R2.

## Sources and scope

Read the [working PIVOT manuscript](https://www.overleaf.com/project/6a95dd79347f1aacdcb1d1b7), the [revision plan and reviewer comments](https://app.notion.com/p/4319e1c6aea380e78904f54ee973fb4a), and the baseline paper cited in the comparison before changes. The current plan calls for a common pose stream, feasible camera motion, matched visibility inputs and stage timing (AE-2, R1-M3, R2-20/21/23, R10-4). The new selector includes continuous decoupled Quad-T alongside the other five objectives. Its spline optimizer still differs from the proposed shared orientation solver. The sampled-view FIF19 control is separate. Proposed Patel orientation matching, forward/side controls, dense search, coarse-to-fine, incremental replay and other items remain in the live plan. Track implementation evidence before calling an item done.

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
