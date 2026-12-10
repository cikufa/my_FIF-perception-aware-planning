# Review of the supplied historical warehouse commands

This review compares the user's pasted command history with the pinned source trees and the completed rebuild smoke run. It does not change experiment settings or establish which settings produced historical paper results. The history contains successive RRT, polynomial, manual-localization and wrapper workflows.

## What agrees

- ROS Melodic planning in the warehouse, using the original common ESDF and dataset-specific FIF layers.
- Four planner server variants for GP determinant/trace and quadratic determinant/trace, with the direct point-cloud baselines dispatched through GPInfo.
- Separate polynomial xyz-only planning for PIVOT and joint-planning configurations for FIF baselines.
- Original packaged Isaac/UnrealCV renderer, followed by relative image-path generation, COLMAP registration and pose-error calculation.
- Query localization against the corresponding released warehouse model. The rebuild makes a working copy to protect the original model/database.
- The later along-path optimizer family is present in the pinned fork. The rebuilt PIVOT wrapper uses that family.

## Material differences and unresolved choices

| Topic | Historical notes / pinned source evidence | Rebuild behavior | Interpretation |
|---|---|---|---|
| Planning algorithm | Notes contain both RRT and polynomial workflows | Completed acceptance test is polynomial only | Matches the original rebuild request; no RRT experiment was verified |
| Machine boundary | Planning on VM, copying traces to a simulation machine | All acceptance stages ran in VM | Execution placement changed; original renderer and assets retained |
| Route catalogue | `quad_traj_opt/warehouse/warehouse_all.yaml` and `warehouse_all_xyz_only.yaml` each list nine routes, including `warehouse_smallU` and `warehouse_bigU` | Newer `fov_opt/trajopt_pipeline.yaml` lists seven, excluding those two | Historical final route selection remains unresolved |
| PIVOT settings | Saved `optuna_best_params.yaml`: `fov_schedule: 60,30,15`, raw `trajectory_jacobian_step: 0.13672388108767802` | Prepared run: fixed `30` for r1 / `20` for r2, raw smoothness `0.2`, effective lambda `0.1`, max iterations `30` | These are explicit reconstruction choices; not an unchanged replay of the Optuna best file |
| PIVOT initialization | Older notes compare normal and along-path modes | Current wrapper supports only along-path; constructs camera yaw from horizontal path direction unless warm-start input overrides it | Need historical final-run configuration to establish exact match |
| No Info | Polynomial `_base.yaml` uses joint planning with yaw-dynamic cost; `_xyz_only.yaml` uses position planning | Full protocol plans No Info with `_base`; smoke copies the xyz-only result as No Info | Smoke checks matched-translation pointing; it is not the complete paper No Info comparison |
| Landmark input | Old direct binary invocation does not identify its landmark file; generic current optimizer defaults can use the full reference model | Rebuild constructs the exact 1,445/3,470 planner subset, preserving reference point IDs | Need old resolved paths to establish identical optimizer landmark input |
| Visibility backend | Pasted commands do not explicitly identify it | `FOV_OPT_OCCLUSION_BACKEND=depthmap`, checked in timing metadata | Explicitly matches the rebuild request; historical backend remains unproven |
| Query selection | Manual rendering uses every input pose; notes do not set a query limit | Five evenly spaced queries for smoke; configured 100 for full | Acceptance subset is separate from full evaluation |
| Display/debug tools | RViz, separate Voxblox node and mesh generation | Direct map loading into each planner's embedded server | Same intended collision-map input, different loading path; optional visualization not part of acceptance |

The pinned best-parameter file's raw smoothness corresponds to effective lambda approximately `0.06836194054` under the current implementation. The rebuild's raw `0.2` corresponds to `0.1`. Optimizer parameters, FoV schedule, initialization, landmark set and visibility backend can change localization outcomes, so these differences matter beyond command spelling.

## FoV terminology needs care

The released FIF dataset suffixes originate from mapping filters: r2-a20 uses less than 2 px average reprojection error and a 20-degree parallax condition; r1-a30 uses 1 px and 30 degrees. This is described in the FIF paper's motion-planning setup. Dataset names alone do not establish the physical render FoV.

The retained FIF GP launch uses `fov45_fs70_lm1000_k15`; the quadratic launch sets `vis_half_fov_rad0=0.7854`, approximately 45 degrees. The released camera calibration and actual renderer are 640x480, fx=fy=320, or 90 degrees horizontal FoV. Those baseline settings were retained.

The supplied PIVOT paper explicitly describes alpha=30/20 for the two datasets, and the original rebuild request explicitly required those target half-angles. The prepared PIVOT runs follow that requirement. Thus the workspace currently has a 90-degree physical renderer, retained FIF visibility settings, and a 30/20-degree PIVOT objective target. This is an explicit configuration distinction to reconcile when claiming exact historical or paper reproduction. Changing the renderer to 60/40 degrees without changing the corresponding reference calibration/model would invalidate the fixed-reference comparison. No such change was made.

## Historical commands that are stale in the pinned fork

| Historical command | Current behavior / replacement |
|---|---|
| `run_planner_exp.py ... --skip_render --skip_reg --skip_eval` | Current default is also `skip_plan=True`; this can skip every stage. Use `--mode plan`. |
| `optimize.sh --both` or `--normal` | Current optimizer wrapper explicitly rejects these flags. Default is along-path. Use the polynomial `optimize_trajopt.sh` with explicit run inputs. |
| `register.sh --optimized --normal` | Current registration wrapper explicitly rejects `--normal`. |
| `tune.sh --fixed ...` | Current tuning wrapper rejects `--fixed`; fixed execution is optimize then register. |
| Plain `register.sh`, `optimize.sh`, `analyze.sh` | Generic defaults belong to the RRT family. Use the `*_trajopt.sh` family for the rebuilt polynomial comparison. |
| `manifold_test_trajectory "base" "reg"` | Direct two-argument invocation uses normal input orientation and implicit point-file lookup. Current main wrapper explicitly selects along-path mode, landmark file and parameters. |
| `--only --only_optimized ...` | `--only` is an ambiguous argparse prefix with current `--only_optimized` / `--only_along_path`; use the full intended option only. |

Other copy/paste issues: source ROS before starting `roscore` from a new terminal; resolve the inconsistent `~/FIF_ws` / `~/fov/FIF_ws` paths; `/quad_traj_opt/play_planned_traj` is a polynomial-node service mixed into the RRT section; typographic option dashes and the final `--make_video>` should not be pasted as shell commands.

## Evidence locations

- Baseline catalogues and variation settings: `~/fov_ws/my_FIF-perception-aware-planning/act_map_exp/params/quad_traj_opt/warehouse/`.
- Newer seven-route selection: `~/fov_ws/my_FIF-perception-aware-planning/fov_opt/trajopt_pipeline.yaml`.
- Saved Optuna best file: `~/fov_ws/my_FIF-perception-aware-planning/fov_opt/optuna/optuna_best_params.yaml`.
- Actual acceptance settings: `~/fov_ws/runs/r1_a30-smoke-20261209T022055Z/pivot_params.yaml`, `trajopt_pipeline.yaml`, and the PIVOT `optimization_run_manifest.json`.
- Actual PIVOT initialization implementation: `My_FoV_Optimization/Manifold_cpp/trajectory_test.cpp`, `BuildPathYaw` and `RunOptimizationJob`.
- Original map-publication helper: `act_map_exp/scripts/ask_for_esdf.sh` calls `/voxblox_node/publish_map`; current loader uses each planner's `load_esdf_map` service.
- Papers saved in `~/fov_ws/warehouse_assets/papers/`.

Neither restored source tree contains the historical `act_map_exp/trace` or `act_map_exp/localization` output directory referenced in the pasted notes. The notes establish the broad workflow, but do not identify a complete final resolved configuration. The current environment is a working reconstruction at the supplied revisions with documented changes; exact historical experimental equivalence remains to be established from final configs/manifests/results.

See [RUNBOOK.md](RUNBOOK.md) for current commands. Pending user clarification: seven versus nine routes, final normal/along-path choice, and whether the final published results used the saved Optuna best file or later paper-oriented parameter settings. Keep the existing acceptance outputs and run configs unchanged while reconciling those choices.
