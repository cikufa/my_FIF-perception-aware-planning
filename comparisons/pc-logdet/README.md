# PIVOT and PC-LOGDET

[Comparison tables and archived measurements in Notion](https://app.notion.com/p/4389e1c6aea38169b803de987897ea69) · [Local comparison tables](review-tables.md)

Review R1-M2, R2-20 and R5-M1 plus R2-1. At fixed warehouse Mid centers, compare PIVOT's distance-weighted visibility with the regularized log-determinant of the weighted bearing Fisher matrix. Use the released SIFT landmarks on R1/R2, FIF depth prefilter and 30°/20° objective half-cones. Both methods share the SO(3) update, three-start search, candidate directions, fixed endpoints and zero continuity weight. PC uses isotropic bearing noise σ=1 and regularization ε=1e−6. The reference task uses independent query images and the fixed SIFT localizer. [FIF paper](https://arxiv.org/abs/2008.03324) · [Formulation and reproducible commands](../../warehouse_rebuild/pc/README.md)

This isolates the objective within the adapted multistart planner. Confirm common camera feasibility, the intended update space, stopping rules and noise, regularization and aggregation conventions. The concurrent pilot suffered black frames. The fresh sequential run stopped at a uniform frame. Registration failure, errors and end-to-end time are unavailable for a complete paired comparison. Report planning timings only at this stage. Ten warm repeats per map/method, median per column, setup excluded. The core timer bundles ranking and starts. Cold invocation and waypoint metrics are separately recorded. [Raw timing trials](../../warehouse_rebuild/pc/results/sequential/timings.csv) · [Planning and process times](../../warehouse_rebuild/pc/results/sequential/planning.csv)

| Mid map | Method | Prefilter ms | Cache ms | Optimize ms | Measured total ms |
|---|---|---:|---:|---:|---:|
| r1_a30 | pivot | 11.597 | 0.550 | 25.794 | 37.961 |
| r1_a30 | pc_logdet | 11.683 | 1.917 | 126.342 | 139.958 |
| r2_a20 | pivot | 26.801 | 1.130 | 53.953 | 82.263 |
| r2_a20 | pc_logdet | 27.936 | 6.222 | 278.811 | 312.905 |

## Evidence

Run roots on the experiment VM: [sequential](runs/sequential), [interrupted](runs/interrupted).

Sanity evidence and checks to review: [gradient-and-score-audit.json](sanity/gradient-and-score-audit.json), [objective-tests.cpp](sanity/objective-tests.cpp), [capture-tests.py](sanity/capture-tests.py), [render-diagnosis.md](sanity/render-diagnosis.md).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
