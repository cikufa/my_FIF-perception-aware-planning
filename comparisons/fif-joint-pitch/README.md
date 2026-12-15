# PIVOT and joint FIF GP-D with independent camera pitch

FIF source checkpoint `1c77fe3` · use `--baselines fif_gp_det_pitch` with the [experiment selector](../README.md#selecting-an-experiment).

The R1 Mid whole-trajectory comparison uses the released SIFT GP information field and common Voxblox ESDF. FIF jointly optimizes polynomial xyz and body yaw plus independent quintic camera pitch and a pitch-acceleration cost. Compare with PIVOT Depth on its xyz-only path at equal times. The 100 poses per route use 640 × 480 warehouse calibration. The same FIF images were scored with both localizers. SuperPoint uses the frozen SIFT-planned path. [FIF paper](https://arxiv.org/abs/2008.03324) · [Formulation](../../warehouse_rebuild/FIF_PITCH_FORMULATION.pdf) · [Planning and localization](../../warehouse_rebuild/localization/README.md#6-fif)

Interpret as route performance. Maximum center separation from PIVOT is 1.92 m. Both FIF plans hit the iteration limit. Check convergence, clearance, camera motion and route coverage before final reporting. Use the native/pitch pair for the added-pitch question. The Ceres summary records 0.796 s total, 0.464 s gradient evaluation and 0.318 s custom logging. Those measurements overlap. Shared map build, full planning wall time and localization stage/end-to-end comparisons remain incomplete. [Solver record](runs/solver/ceres_summary.yaml)

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 100 | 0 (0.0%) | 0.017999 | 0.090367 | 100.0% |
| sift | r1_a30 | optimized_depthmap | 100 | 43 (43.0%) | 0.031379 | 0.18903 | 57.0% |
| superpoint | r1_a30 | fif_gp_det_pitch | 100 | 0 (0.0%) | 274.23 | 11.279 | 93.0% |
| sift | r1_a30 | fif_gp_det_pitch | 100 | 53 (53.0%) | 0.036055 | 0.23387 | 47.0% |

All recorded thresholds, conditional errors, motion, archived estimates and capture provenance are in [metrics.csv](../../warehouse_rebuild/actloc/matrix/results/metrics.csv), [queries.csv](../../warehouse_rebuild/actloc/matrix/results/queries.csv), [capture_quality.csv](../../warehouse_rebuild/actloc/matrix/results/capture_quality.csv), [original](../../warehouse_rebuild/actloc/matrix/results/original), [fif_metrics.csv](../../warehouse_rebuild/actloc/matrix/results/fif_metrics.csv), [fif_queries.csv](../../warehouse_rebuild/actloc/matrix/results/fif_queries.csv), [fif_audit.csv](../../warehouse_rebuild/actloc/matrix/results/fif_audit.csv), [fif_localizations.npz](../../warehouse_rebuild/actloc/matrix/results/fif_localizations.npz).

## Evidence

Run roots on the experiment VM: [solver](runs/solver), [fif-capture](runs/fif-capture), [paired-matrix](runs/paired-matrix), [recapture](runs/recapture).

Sanity evidence and checks to review: [validation.md](sanity/validation.md), [regression.json](sanity/regression.json), [audit.csv](sanity/audit.csv).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
