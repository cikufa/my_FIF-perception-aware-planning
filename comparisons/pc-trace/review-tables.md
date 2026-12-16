# Matched PC-Trace · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Matched PC-Trace · pc-trace-det | SIFT planner points, common depth prefilter and weighted bearing Fisher matrix. Optimize its trace with three starts and zero continuity. | Pair with multistart PIVOT using the same candidates, update, visibility mask, endpoints and stopping budget. Changes the score. | Objective, visible count, restart, evaluation count, angular motion and timings. R1/R2 Mid have archived planning data. Complete paired localization is pending after uniform frames. |

Review R1-M2, R2-20 and R5-M1. At fixed warehouse Mid centers, compare PIVOT's distance-weighted visibility with the trace of the weighted bearing Fisher matrix. Use the released SIFT landmarks on R1/R2, FIF depth prefilter and 30°/20° objective half-cones. Both methods share the SO(3) update, three-start search, candidate directions, fixed endpoints and zero continuity weight. PC uses isotropic bearing noise σ=1. The reference task uses independent query images and the fixed SIFT localizer. [FIF paper](https://arxiv.org/abs/2008.03324) · Formulation and reproducible commands

This isolates the objective within the adapted multistart planner. Confirm common camera feasibility, the intended update space, stopping rules and noise/origin conventions. The concurrent pilot suffered black frames. The fresh sequential run stopped at a uniform frame. Registration failure, errors and end-to-end time are unavailable for a complete paired comparison. Report planning timings only at this stage. Ten warm repeats per map/method, median per column, setup excluded. The core timer bundles ranking and starts. Cold invocation and waypoint metrics are separately recorded. Raw timing trials · Planning and process times

| Mid map | Method | Prefilter ms | Cache ms | Optimize ms | Measured total ms |
|---|---|---:|---:|---:|---:|
| r1_a30 | pivot | 11.597 | 0.550 | 25.794 | 37.961 |
| r1_a30 | pc_trace | 10.345 | 1.075 | 23.064 | 34.475 |
| r2_a20 | pivot | 26.801 | 1.130 | 53.953 | 82.263 |
| r2_a20 | pc_trace | 27.598 | 2.690 | 56.430 | 86.591 |

## Cold invocation, component times and camera motion

| features | dataset | route | method | total | mean_visible | mean_step_deg | max_step_deg | total_step_deg | prefilter_ms | cache_ms | preprocess_ms | optimization_ms | total_ms | process_ms |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sift | r1_a30 | mid | pivot | 100 | 84.29 | 5.4625 | 121.34 | 540.787 | 17.5541 | 0.922351 | 18.4765 | 46.5089 | 64.9853 | 5678.36 |
| sift | r1_a30 | mid | pc_trace | 100 | 79.87 | 6.31231 | 117.86 | 624.918 | 10.3057 | 1.1472 | 11.4529 | 23.6297 | 35.0827 | 3659.97 |
| sift | r2_a20 | mid | pivot | 100 | 97.35 | 13.58 | 163.45 | 1344.42 | 36.7737 | 1.72121 | 38.4949 | 93.1782 | 131.673 | 4128.62 |
| sift | r2_a20 | mid | pc_trace | 100 | 89.36 | 15.3124 | 166.096 | 1515.93 | 24.484 | 2.4957 | 26.9797 | 50.441 | 77.4207 | 3311.98 |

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
| r1_a30 | warehouse_mid | pc_trace | 1 | 10.3497 | 1.08373 | 11.4335 | 24.8352 | 36.2687 |
| r1_a30 | warehouse_mid | pc_trace | 2 | 10.4247 | 1.06972 | 11.4944 | 23.3292 | 34.8236 |
| r1_a30 | warehouse_mid | pc_trace | 3 | 10.3909 | 1.07347 | 11.4643 | 23.1977 | 34.662 |
| r1_a30 | warehouse_mid | pc_trace | 4 | 10.411 | 1.06154 | 11.4725 | 23.0672 | 34.5397 |
| r1_a30 | warehouse_mid | pc_trace | 5 | 10.3397 | 1.06139 | 11.4011 | 22.9179 | 34.319 |
| r1_a30 | warehouse_mid | pc_trace | 6 | 10.3626 | 1.07588 | 11.4384 | 23.0602 | 34.4986 |
| r1_a30 | warehouse_mid | pc_trace | 7 | 10.3055 | 1.0681 | 11.3736 | 23.0771 | 34.4507 |
| r1_a30 | warehouse_mid | pc_trace | 8 | 10.2202 | 1.08587 | 11.3061 | 22.9205 | 34.2266 |
| r1_a30 | warehouse_mid | pc_trace | 9 | 10.2901 | 1.08017 | 11.3703 | 23.0119 | 34.3823 |
| r1_a30 | warehouse_mid | pc_trace | 10 | 10.3017 | 1.07639 | 11.3781 | 22.8799 | 34.258 |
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
| r2_a20 | warehouse_mid | pc_trace | 1 | 39.9475 | 6.52866 | 46.4762 | 83.6765 | 130.153 |
| r2_a20 | warehouse_mid | pc_trace | 2 | 27.6442 | 2.68806 | 30.3323 | 56.5793 | 86.9116 |
| r2_a20 | warehouse_mid | pc_trace | 3 | 27.9084 | 2.73055 | 30.639 | 56.5032 | 87.1421 |
| r2_a20 | warehouse_mid | pc_trace | 4 | 27.9205 | 2.69252 | 30.613 | 56.6504 | 87.2634 |
| r2_a20 | warehouse_mid | pc_trace | 5 | 27.5509 | 2.75293 | 30.3038 | 57.0939 | 87.3977 |
| r2_a20 | warehouse_mid | pc_trace | 6 | 27.2595 | 2.65496 | 29.9145 | 56.3559 | 86.2704 |
| r2_a20 | warehouse_mid | pc_trace | 7 | 27.9573 | 2.78176 | 30.7391 | 52.3188 | 83.0579 |
| r2_a20 | warehouse_mid | pc_trace | 8 | 24.8035 | 2.49103 | 27.2946 | 52.3253 | 79.6199 |
| r2_a20 | warehouse_mid | pc_trace | 9 | 25.3229 | 2.45335 | 27.7763 | 51.9406 | 79.7169 |
| r2_a20 | warehouse_mid | pc_trace | 10 | 24.994 | 2.40277 | 27.3968 | 50.5089 | 77.9057 |

## Archived score checks

| Batch | Samples | Landmarks | Max scaled score error | Wins per start |
| --- | --- | --- | --- | --- |
| sift_r1_a30-warehouse_mid-pivot | 100 | 1445 | 1.43501e-07 | [72, 26, 0] |
| sift_r1_a30-warehouse_mid-pc_trace | 100 | 1445 | 1.4886e-07 | [64, 25, 9] |
| sift_r2_a20-warehouse_mid-pivot | 100 | 3470 | 1.53968e-07 | [61, 32, 5] |
| sift_r2_a20-warehouse_mid-pc_trace | 100 | 3470 | 1.08348e-07 | [79, 13, 6] |

The soft visibility weight multiplies each bearing Jacobian contribution JᵀJ/σ². Trace caches one scalar per point. LogDet caches the full 6 × 6 matrix and uses a Cholesky solve with εI. The perturbation uses global translation-first coordinates. Review origin, angular feasibility and stopping criteria before reporting objective effects.

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| interrupted | act_map_exp/trace_actloc/pc-mid |
| sequential | act_map_exp/trace_actloc/pc-mid-sequential |
