# Review notes and measurement archive

| Comparison | Implementation provenance in the FIF repository | Measured coverage | Open decision |
|---|---|---|---|
| [No Info smoke control](no-info/README.md) | Rebuild on `revbuild` | R1 Mid, five queries | Historical reproduction and full-planner scope |
| [ActLoc](actloc/README.md) | `actloc`, matrix archive at `13ac338` | Seven routes, two maps, SIFT and SuperPoint, original and recaptured | Fair camera budget and timing boundaries |
| [FIF decoupled](fif-decoupled/README.md) | FIF checkpoint 3 · `0c317cf` | GP-D pilot, seven routes, both maps, plans only | Check all six objectives with identical centers |
| [Native joint FIF](fif-joint/README.md) | FIF checkpoint 1 · `3cb32d7` | GP-D pilot, R1 Mid, two localizers | Whole-trajectory claim and solver convergence |
| [Joint FIF with pitch](fif-joint-pitch/README.md) | FIF checkpoint 2 · `1c77fe3` | GP-D pilot, R1 Mid, two localizers | Pitch feasibility, convergence and wider coverage |
| [PC-Trace](pc-trace/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Complete single-capture localization |
| [PC-LogDet](pc-logdet/README.md) | `pc-trace-det`, shared PC implementation | R1/R2 Mid planning and timings | Same, confirm regularization |

## Evidence shared across comparisons

The local [PIVOT manuscript copy](../../PIVOT__Copy_.pdf), §V-C and Tables I–II, describes simulator RGB/depth and mapping poses, a COLMAP SIFT map, a regular-grid occlusion depth map, a piecewise polynomial xyz path, path-aligned initialization and 100 queries per route. Table I separates registration failures from finite error distributions. Its PIVOT failure rates are 29.6% / 2.4% for R1/R2. Table II reports 0.045 / 0.061 s for PIVOT and separates FIF field construction from planning. These are historical manuscript values. Their exact route aggregates, binary, computer and timer boundaries must be reconciled before using the new runs to update those tables. [Original experimental formulation](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

The two-map calibration is PINHOLE 640 × 480 with fx = fy = 320 and 90° horizontal FoV. The R1/R2 names refer to reconstruction filters. PIVOT’s 30°/20° optimizer half-cones and the released FIF field’s visibility approximation are separate settings. SIFT pointing uses the 1,445/3,470 planner subsets, with the 1,462/3,504-point fixed references used for localization. SuperPoint uses separately triangulated 5,924/16,772-point maps. [Environment, per-stage settings and provenance](../warehouse_rebuild/localization/README.md) · [Resolved settings by route and map](../warehouse_rebuild/localization/run.json)

The matrix original pass allowed a same-pose retry on a uniform image. The recaptured version replaced 1,284 fixed-center images plus 17 shared FIF images, affecting 1,318 of 11,600 scores. These are paired versions of the same requests. The sequential PC experiment uses one image request per pose and stops on uniform RGB. Record which capture policy supports every table. Cross-method end-to-end runtime, fully split stage timing and physical camera limits remain open. For historical equivalence, confirm routes, initialization, cone schedule, continuity weight, landmark list and visibility source against the original final configs. [Capture ledger](../warehouse_rebuild/actloc/matrix/results/capture_quality.csv) · [Historical audit](../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

**Harness verification only** · The selector tests check YAML, ROS node mappings, layer paths, both map IDs, unique queue paths and counts. They provide no evidence of solver convergence, derivative accuracy, path feasibility, renderer health or localization quality. Before each approved review, inspect the original joint, pitch and decoupled source pins, confirm the actual binaries and capture their versions. Use the PIVOT source at `8464574` for yaw/pitch and identify any differences from the installed executable. Retain original archives and record future evidence links in the corresponding mode folder with objective, map, route and frontend.
