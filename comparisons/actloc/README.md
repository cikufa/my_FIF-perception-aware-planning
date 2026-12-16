# PIVOT and ActLoc

[Comparison tables and archived measurements in Notion](https://app.notion.com/p/4389e1c6aea3815fa2d8ee0945977c28) · [Local comparison tables](review-tables.md)

The native-policy transfer comparison uses the released HM3D checkpoint on seven frozen warehouse camera paths, R1 and R2. In each SIFT or SuperPoint condition, the policies share camera centers, timestamps, calibration, renderer, reference and localizer. ActLoc consumes landmark xyz, RGB, reprojection errors and mapping camera poses. It filters and crops points, predicts scores for 108 directions and selects a cell with penalty 0.02 (Multi) or 0 (Single). The wrapper holds the previous direction on an empty crop. PIVOT uses continuous rotations, neighborhood continuity and optional FIF depth filtering. Both SIFT maps come from the release. SuperPoint maps are triangulated at the 444 reference poses. [ActLoc paper](https://proceedings.mlr.press/v305/li25b.html) · [Implementation, parameters and outputs](../../warehouse_rebuild/actloc/README.md)

Review R2-22 and R10-3a.1/3a.3/5. This tests zero-shot warehouse transfer. Lookahead, intrinsic motion limits, available map cues and empty-crop behavior differ. Report per-front-end outcomes and original/recapture sensitivity. R1 SIFT Mid pilot ActLoc recorded 0.455 s scene/model load, 3.801 s combined preprocessing/inference and 3.808 s pointing; the comparable PIVOT file records 11.372 ms prefilter, 9.637 ms optimization and 21.009 ms measured total. These timers have different scopes. A matched end-to-end cost and independent full-pipeline stage breakdown remain open. [Pilot stage records](../../warehouse_rebuild/actloc/validation/r1_a30_mid/)

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 700 | 0 (0.0%) | 163.4 | 8.9853 | 91.6% |
| superpoint | r1_a30 | optimized_none | 700 | 0 (0.0%) | 189.86 | 12.529 | 89.7% |
| superpoint | r1_a30 | actloc | 700 | 0 (0.0%) | 3.8026e+11 | 24.783 | 74.9% |
| superpoint | r1_a30 | actloc_single | 700 | 0 (0.0%) | 864.21 | 31.594 | 71.4% |
| sift | r1_a30 | optimized_depthmap | 700 | 272 (38.9%) | 0.043997 | 0.29832 | 61.1% |
| sift | r1_a30 | optimized_none | 700 | 280 (40.0%) | 0.047407 | 0.31663 | 60.0% |
| sift | r1_a30 | actloc | 700 | 374 (53.4%) | 0.26796 | 1.5209 | 45.4% |
| sift | r1_a30 | actloc_single | 700 | 393 (56.1%) | 0.25749 | 2.122 | 42.4% |
| superpoint | r2_a20 | optimized_depthmap | 700 | 0 (0.0%) | 441.97 | 6.764 | 93.6% |
| superpoint | r2_a20 | optimized_none | 700 | 0 (0.0%) | 548.04 | 10.695 | 91.7% |
| superpoint | r2_a20 | actloc | 700 | 0 (0.0%) | 3033.4 | 27.383 | 70.0% |
| superpoint | r2_a20 | actloc_single | 700 | 0 (0.0%) | 3139.7 | 28.801 | 71.9% |
| sift | r2_a20 | optimized_depthmap | 700 | 120 (17.1%) | 0.27907 | 1.2882 | 79.6% |
| sift | r2_a20 | optimized_none | 700 | 149 (21.3%) | 0.1585 | 1.355 | 76.6% |
| sift | r2_a20 | actloc | 700 | 274 (39.1%) | 0.29499 | 1.8105 | 59.3% |
| sift | r2_a20 | actloc_single | 700 | 237 (33.9%) | 0.36841 | 1.7026 | 63.6% |

All recorded thresholds, conditional errors, motion, archived estimates and capture provenance are in [metrics.csv](../../warehouse_rebuild/actloc/matrix/results/metrics.csv), [queries.csv](../../warehouse_rebuild/actloc/matrix/results/queries.csv), [capture_quality.csv](../../warehouse_rebuild/actloc/matrix/results/capture_quality.csv), [original](../../warehouse_rebuild/actloc/matrix/results/original), [pooled.csv](../../warehouse_rebuild/actloc/matrix/results/pooled.csv), [audit.csv](../../warehouse_rebuild/actloc/matrix/results/audit.csv), [localizations.npz](../../warehouse_rebuild/actloc/matrix/results/localizations.npz).

## Evidence

Run roots on the experiment VM: [matrix](runs/matrix), [recaptured](runs/recaptured), [r1-mid](runs/r1-mid), [r2-mid](runs/r2-mid), [r2-smoke](runs/r2-smoke).

Sanity evidence and checks to review: [pilot.md](sanity/pilot.md), [policy-tests.py](sanity/policy-tests.py), [matrix-audit.csv](sanity/matrix-audit.csv), [fairness.md](sanity/fairness.md).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
