# Matched PC-LogDet · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Matched PC-LogDet · pc-trace-det | Same points, visibility and search, with regularized log-determinant, ε = 10⁻⁶ and bearing noise σ = 1. | Same objective-isolation design as matched PC-Trace. Native FIF PC-D uses its own camera model and potential. | Same outputs as matched PC-Trace. Report warm pointing and cold process time separately. Confirm regularization, noise convention and capture health. |

Review R1-M2, R2-20 and R5-M1 plus R2-1. At fixed warehouse Mid centers, compare PIVOT's distance-weighted visibility with the regularized log-determinant of the weighted bearing Fisher matrix. Use the released SIFT landmarks on R1/R2, FIF depth prefilter and 30°/20° objective half-cones. Both methods share the SO(3) update, three-start search, candidate directions, fixed endpoints and zero continuity weight. PC uses isotropic bearing noise σ=1 and regularization ε=1e−6. The reference task uses independent query images and the fixed SIFT localizer. [FIF paper](https://arxiv.org/abs/2008.03324) · Formulation and reproducible commands

This isolates the objective within the adapted multistart planner. Confirm common camera feasibility, the intended update space, stopping rules and noise, regularization and aggregation conventions. The concurrent pilot suffered black frames. The fresh sequential run stopped at a uniform frame. Registration failure, errors and end-to-end time are unavailable for a complete paired comparison. Report planning timings only at this stage. Ten warm repeats per map/method, median per column, setup excluded. The core timer bundles ranking and starts. Cold invocation and waypoint metrics are separately recorded. Raw timing trials · Planning and process times

| Mid map | Method | Prefilter ms | Cache ms | Optimize ms | Measured total ms |
|---|---|---:|---:|---:|---:|
| r1_a30 | pivot | 11.597 | 0.550 | 25.794 | 37.961 |
| r1_a30 | pc_logdet | 11.683 | 1.917 | 126.342 | 139.958 |
| r2_a20 | pivot | 26.801 | 1.130 | 53.953 | 82.263 |
| r2_a20 | pc_logdet | 27.936 | 6.222 | 278.811 | 312.905 |

## Cold invocation, component times and camera motion

| features | dataset | route | method | total | mean_visible | mean_step_deg | max_step_deg | total_step_deg | prefilter_ms | cache_ms | preprocess_ms | optimization_ms | total_ms | process_ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sift | r1_a30 | mid | pivot | 100 | 84.29 | 5.4625 | 121.34 | 540.787 | 17.5541 | 0.922351 | 18.4765 | 46.5089 | 64.9853 | 5678.36 |
| sift | r1_a30 | mid | pc_logdet | 100 | 78.02 | 12.6145 | 155.159 | 1248.83 | 17.4091 | 4.35893 | 21.7681 | 145.141 | 166.909 | 4032.94 |
| sift | r2_a20 | mid | pivot | 100 | 97.35 | 13.58 | 163.45 | 1344.42 | 36.7737 | 1.72121 | 38.4949 | 93.1782 | 131.673 | 4128.62 |
| sift | r2_a20 | mid | pc_logdet | 100 | 78.09 | 16.0623 | 167.181 | 1590.16 | 25.8258 | 5.22299 | 31.0488 | 173.075 | 204.124 | 4094.19 |

Cold process time covers binary invocation. Prefilter plus cache gives preprocessing. Optimize and preprocess are components of the measured total. The warm table above reports medians from ten repeated trials per map and method.

## Individual warm trials in milliseconds

| dataset | route | method | trial | prefilter_ms | cache_ms | preprocess_ms | optimization_ms | total_ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| r1_a30 | warehouse_mid | pivot | 1 | 11.7829 | 0.557415 | 12.3403 | 25.7522 | 38.0925 |
| r1_a30 | warehouse_mid | pivot | 2 | 11.5568 | 0.534787 | 12.0916 | 25.8442 | 37.9358 |
| r1_a30 | warehouse_mid | pivot | 3 | 11.5791 | 0.558402 | 12.1375 | 25.9021 | 38.0397 |
| r1_a30 | warehouse_mid | pivot | 4 | 11.6765 | 0.55669 | 12.2332 | 25.7478 | 37.981 |
| r1_a30 | warehouse_mid | pivot | 5 | 11.6097 | 0.555012 | 12.1647 | 26.0632 | 38.2279 |
| r1_a30 | warehouse_mid | pivot | 6 | 11.6923 | 0.540734 | 12.233 | 25.7938 | 38.0268 |
| r1_a30 | warehouse_mid | pivot | 7 | 11.5477 | 0.542487 | 12.0902 | 25.6878 | 37.778 |
| r1_a30 | warehouse_mid | pivot | 8 | 11.4952 | 0.573425 | 12.0686 | 25.7949 | 37.8636 |
| r1_a30 | warehouse_mid | pivot | 9 | 11.584 | 0.545975 | 12.13 | 25.8117 | 37.9417 |
| r1_a30 | warehouse_mid | pivot | 10 | 11.6396 | 0.536239 | 12.1758 | 25.6835 | 37.8594 |
| r1_a30 | warehouse_mid | pc_logdet | 1 | 11.8517 | 1.9492 | 13.8009 | 126.556 | 140.357 |
| r1_a30 | warehouse_mid | pc_logdet | 2 | 11.6746 | 1.94373 | 13.6184 | 126.199 | 139.818 |
| r1_a30 | warehouse_mid | pc_logdet | 3 | 11.6122 | 1.9222 | 13.5344 | 126.844 | 140.379 |
| r1_a30 | warehouse_mid | pc_logdet | 4 | 11.6921 | 1.89017 | 13.5822 | 126.394 | 139.976 |
| r1_a30 | warehouse_mid | pc_logdet | 5 | 11.7706 | 1.85364 | 13.6242 | 125.799 | 139.423 |
| r1_a30 | warehouse_mid | pc_logdet | 6 | 11.7438 | 1.87888 | 13.6226 | 126.884 | 140.506 |
| r1_a30 | warehouse_mid | pc_logdet | 7 | 11.5229 | 1.93853 | 13.4614 | 125.822 | 139.284 |
| r1_a30 | warehouse_mid | pc_logdet | 8 | 11.6044 | 1.95475 | 13.5592 | 125.45 | 139.009 |
| r1_a30 | warehouse_mid | pc_logdet | 9 | 11.5608 | 1.9115 | 13.4723 | 126.608 | 140.08 |
| r1_a30 | warehouse_mid | pc_logdet | 10 | 11.7707 | 1.87924 | 13.6499 | 126.291 | 139.941 |
| r2_a20 | warehouse_mid | pivot | 1 | 25.902 | 1.1573 | 27.0593 | 52.589 | 79.6483 |
| r2_a20 | warehouse_mid | pivot | 2 | 26.2419 | 1.13687 | 27.3787 | 55.5394 | 82.9182 |
| r2_a20 | warehouse_mid | pivot | 3 | 28.3627 | 1.1106 | 29.4733 | 54.1062 | 83.5794 |
| r2_a20 | warehouse_mid | pivot | 4 | 26.6892 | 1.11814 | 27.8073 | 53.7997 | 81.607 |
| r2_a20 | warehouse_mid | pivot | 5 | 26.035 | 1.12223 | 27.1573 | 53.6115 | 80.7688 |
| r2_a20 | warehouse_mid | pivot | 6 | 26.2328 | 1.09738 | 27.3302 | 53.0944 | 80.4246 |
| r2_a20 | warehouse_mid | pivot | 7 | 26.9119 | 1.10942 | 28.0213 | 53.0308 | 81.052 |
| r2_a20 | warehouse_mid | pivot | 8 | 92.576 | 2.94188 | 95.5179 | 106.198 | 201.716 |
| r2_a20 | warehouse_mid | pivot | 9 | 40.7813 | 1.99097 | 42.7722 | 103.038 | 145.81 |
| r2_a20 | warehouse_mid | pivot | 10 | 41.1276 | 1.9415 | 43.0691 | 97.5898 | 140.659 |
| r2_a20 | warehouse_mid | pc_logdet | 1 | 28.0421 | 6.07906 | 34.1212 | 277.762 | 311.883 |
| r2_a20 | warehouse_mid | pc_logdet | 2 | 27.8648 | 6.15488 | 34.0197 | 278.38 | 312.4 |
| r2_a20 | warehouse_mid | pc_logdet | 3 | 27.7721 | 6.60433 | 34.3764 | 280.683 | 315.06 |
| r2_a20 | warehouse_mid | pc_logdet | 4 | 28.0526 | 6.23684 | 34.2894 | 264.959 | 299.249 |
| r2_a20 | warehouse_mid | pc_logdet | 5 | 40.5598 | 13.5638 | 54.1235 | 472.412 | 526.535 |
| r2_a20 | warehouse_mid | pc_logdet | 6 | 27.8524 | 6.18234 | 34.0347 | 278.9 | 312.935 |
| r2_a20 | warehouse_mid | pc_logdet | 7 | 28.0079 | 6.1459 | 34.1538 | 278.722 | 312.876 |
| r2_a20 | warehouse_mid | pc_logdet | 8 | 27.7147 | 6.25481 | 33.9695 | 279.035 | 313.005 |
| r2_a20 | warehouse_mid | pc_logdet | 9 | 27.8332 | 6.20762 | 34.0408 | 274.452 | 308.492 |
| r2_a20 | warehouse_mid | pc_logdet | 10 | 33.7814 | 7.61054 | 41.3919 | 333.538 | 374.93 |

## Archived score checks

| Batch | Samples | Landmarks | Max scaled score error | Wins per start |
| --- | --- | --- | --- | --- |
| sift_r1_a30-warehouse_mid-pivot | 100 | 1445 | 1.43501e-07 | [72, 26, 0] |
| sift_r1_a30-warehouse_mid-pc_logdet | 100 | 1445 | 5.44033e-07 | [84, 8, 6] |
| sift_r2_a20-warehouse_mid-pivot | 100 | 3470 | 1.53968e-07 | [61, 32, 5] |
| sift_r2_a20-warehouse_mid-pc_logdet | 100 | 3470 | 3.73832e-07 | [52, 29, 17] |

The soft visibility weight multiplies each bearing Jacobian contribution JᵀJ/σ². Trace caches one scalar per point. LogDet caches the full 6 × 6 matrix and uses a Cholesky solve with εI. The perturbation uses global translation-first coordinates. Review origin, angular feasibility and stopping criteria before reporting objective effects.

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| interrupted | act_map_exp/trace_actloc/pc-mid |
| sequential | act_map_exp/trace_actloc/pc-mid-sequential |
