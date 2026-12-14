# Comparing PIVOT and ActLoc on the same visual features

The [evaluation guide](../localization/README.md) traces the recorded run from inputs to scores. Its [decision table](../localization/README.md#10-fairness-decisions) separates the controls already tested from the proposed next experiments, including FIF.

**We evaluated both planners with SIFT and SuperPoint on each map and route.** The [seven-route experiment](matrix/README.md) extends the [SIFT pilot](VALIDATION.md) with a shared SuperPoint and hloc pipeline, a PIVOT ablation without depth filtering and single-view ActLoc. The [results](matrix/results/README.md) also show how renderer failures and empty ActLoc neighborhoods affect the comparison.

## Why the feature family matters

[ActLoc §3.4 and Appendix A](https://raw.githubusercontent.com/mlresearch/v305/main/assets/li25b/li25b.pdf) describe SuperPoint reconstruction in hloc and labels from hloc and COLMAP localization. The [network inputs](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/actloc_core/processing.py) are relative 3D coordinates, RGB and mapping poses. SuperPoint influences which landmarks exist and which views receive successful labels. PIVOT can consume the resulting xyz coordinates through its existing COLMAP point loader. Neither planner needs retraining for this experiment.

The paper reports 91.92% ActLoc success with SuperPoint and 22.22% with SIFT at 0.1 m and 1° on ScanNet (Tables 1 and 9). The corresponding upper bounds also change from 100% to 56.57%. This is evidence that reconstruction and localization affect achievable performance. These single-view numbers cannot predict the effect on a warehouse trajectory.

## Warehouse comparison design

The steps below explain how to set up the shared inputs. The [implemented protocol](matrix/README.md) records the exact configurations. Matching the two pipelines on density, motion constraints, tuning budget and sampling distance would require additional runs.

1. **Reuse the mapping cameras.** The two warehouse references contain the same 444 registered images, with identical image hashes, intrinsics and extrinsics. Extract SuperPoint once with [hloc](https://github.com/cvg/Hierarchical-Localization), cache matches and triangulate at the fixed metric poses. Preserve image names, scale, RGB, reprojection errors and observation tracks. Verify colors explicitly because ActLoc uses them.
2. **Build separate map variants.** Follow the [warehouse reconstruction settings](../../act_map_exp/mapping_with_UE.md) for maximum reprojection error and minimum triangulation angle. Use 1 px and 30° for r1, 2 px and 20° for r2. Record actual point counts, crop coverage and track lengths. The thresholds need not yield equal densities across feature families. For a density study, also hold PIVOT's optimizer half-angle fixed across maps. The current [run preparation](../prepare_run.py) changes that angle with the map. The shared renderer uses a 90° horizontal field of view.
3. **Generate new planner inputs.** Add a separate preparation path that derives and validates IDs and xyz against each new reconstruction. The current script checks the released SIFT coordinates and counts (1,445 and 3,470). Give both planners the same starting landmark list per map. Keep the original SIFT data and checks intact.
4. **Replan, render and register both methods.** Freeze camera centers, query indices, intrinsics and image settings. Use SuperPoint for every query, and the same reference selection policy, matcher, PnP/RANSAC settings and acceptance tests for both methods. Prevent query-to-query matches and reference pose updates. The [current COLMAP wrapper](../../act_map_exp/colmap_scripts/utils/colmap_utils.py) has no SuperPoint backend. Use hloc for the new condition and record the configuration. The paper does not identify an exact matcher. Changing the matcher together with the extractor measures the complete pipeline. To isolate the extractor, add a control with one compatible matcher and filtering rule across both feature families.

## What else to control

| Risk | Proposed check |
|---|---|
| Different information | PIVOT uses precomputed depth for visibility. ActLoc uses RGB and mapping poses. Report native systems separately from an ablation with depth filtering disabled for PIVOT. |
| Different motion constraints | ActLoc selects from 108 roll-free views. PIVOT can use continuous orientations and roll. Report angular changes and evaluate a common roll, pitch and slew limit. For a score-only comparison, evaluate both on the same reachable direction grid. |
| Tuning and sampling | PIVOT uses [Optuna settings](../../fov_opt/optuna/optuna_best_params.yaml) with overrides. Our ActLoc uses the [release](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/planning.py) default λ = 0.02. The paper tunes λ and samples every 20 cm. The pilot samples every 0.1 s, so distances vary. Give both a comparable tuning budget on disjoint validation routes, freeze parameters and repeat at 20 cm for both planners. Treat the inspected mid route as exploratory. |
| Empty neighborhoods and scene transfer | ActLoc trained on HM3D interiors. Its fixed crop and error filter left 10 of 100 r1 positions empty. Holding the last view is our fallback. Report coverage, results with holds, and both planners on the same nonempty subset. |
| Selection bias | Count every requested query in the success denominator. Report registration, joint thresholds, successful-only means as in §4.2, and errors on the same jointly registered positions. Report results by route and map before pooling. Adjacent frames are correlated. |
| Compute | The paper matched processing time against LWL. Compare runtimes only with consistent hardware, warm-up, preprocessing and timing boundaries. The CPU pilot does not establish a GPU result. |
