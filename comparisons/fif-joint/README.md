# PIVOT and native joint FIF

[Comparison tables and archived measurements in Notion](https://app.notion.com/p/4389e1c6aea3816e90ece9e2a362f84c) · [Local comparison tables](review-tables.md)

FIF source checkpoint `3cb32d7` · use `--baselines fif_joint` with the [experiment selector](../README.md#full-fif-scope).

## Requested scope and pending review

PIVOT §V-C and Tables I–II, [FIF §VII-B and Table V](https://arxiv.org/abs/2008.03324), AE-2, R1-M3, R2-20 and R10-3a.2 motivate separating the planning architecture, camera freedom and information objective. The claim concerns whole-trajectory localization and cost with xyz and body yaw optimized jointly. Keep the fixed camera mount. Check the legacy mode against its original source, Left’s generated joint costs, ESDF clearance and termination for each objective.

Use GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D on R1 and R2 for all nine routes, including Small U and Big U. This is 108 planned batches per frontend for this mode. Use the [selector grid and input sources](../README.md#full-fif-scope). GP and Quad use their released SIFT trace or information layers. Native PC uses the GPInfo occupancy layer plus the warehouse camera and depth map. Keep the separate matched PC methods out of the native FIF counts.

The [configuration checks](../../fov_opt/test_experiment.py) cover selection only. No new experiment, localization results or sign-off. Record per-objective manifests and links under `runs/` and review evidence under `sanity/` when authorized. Report failures, finite errors, recall, motion and timings with the [shared definitions](../README.md#maintaining-a-baseline). All new measurement cells remain pending.

## Historical GP-D pilot

The R1 Mid whole-trajectory comparison uses the released SIFT GP information field and common Voxblox ESDF. FIF jointly optimizes polynomial xyz and body yaw with a fixed camera mount. Compare with PIVOT Depth on its xyz-only path at equal times. The 100 poses per route use 640 × 480 warehouse calibration. The same FIF images were scored with both localizers. SuperPoint uses the frozen SIFT-planned path. [FIF paper](https://arxiv.org/abs/2008.03324) · [Formulation](../../warehouse_rebuild/FIF_PITCH_FORMULATION.pdf) · [Planning and localization](../../warehouse_rebuild/localization/README.md#6-fif)

Interpret as route performance. Maximum center separation from PIVOT is 3.44 m. Both FIF plans hit the iteration limit. Check convergence, clearance, camera motion and route coverage before final reporting. Use the native/pitch pair for the added-pitch question. The Ceres summary records 0.852 s total, 0.505 s gradient evaluation and 0.328 s custom logging. Those measurements overlap. Shared map build, full planning wall time and localization stage/end-to-end comparisons remain incomplete. [Solver record](runs/solver/ceres_summary.yaml)

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 100 | 0 (0.0%) | 0.017999 | 0.090367 | 100.0% |
| sift | r1_a30 | optimized_depthmap | 100 | 43 (43.0%) | 0.031379 | 0.18903 | 57.0% |
| superpoint | r1_a30 | fif_gp_det | 100 | 0 (0.0%) | 1133.7 | 21.09 | 80.0% |
| sift | r1_a30 | fif_gp_det | 100 | 44 (44.0%) | 0.041893 | 0.25908 | 56.0% |

All recorded thresholds, conditional errors, motion, archived estimates and capture provenance are in [metrics.csv](../../warehouse_rebuild/actloc/matrix/results/metrics.csv), [queries.csv](../../warehouse_rebuild/actloc/matrix/results/queries.csv), [capture_quality.csv](../../warehouse_rebuild/actloc/matrix/results/capture_quality.csv), [original](../../warehouse_rebuild/actloc/matrix/results/original), [fif_metrics.csv](../../warehouse_rebuild/actloc/matrix/results/fif_metrics.csv), [fif_queries.csv](../../warehouse_rebuild/actloc/matrix/results/fif_queries.csv), [fif_audit.csv](../../warehouse_rebuild/actloc/matrix/results/fif_audit.csv), [fif_localizations.npz](../../warehouse_rebuild/actloc/matrix/results/fif_localizations.npz).

## Evidence

Run roots on the experiment VM: [solver](runs/solver), [fif-capture](runs/fif-capture), [paired-matrix](runs/paired-matrix), [recapture](runs/recapture).

Sanity evidence and checks to review: [validation.md](sanity/validation.md), [regression.json](sanity/regression.json), [audit.csv](sanity/audit.csv).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
