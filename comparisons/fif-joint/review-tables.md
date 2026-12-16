# Original joint FIF · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Original joint FIF · 3cb32d7 | Route waypoints, Voxblox ESDF, camera mount and released SIFT representation. Ceres optimizes polynomial xyz and body yaw with motion, collision and information costs. | Same route task, calibration, timestamps and localizer. FIF chooses its own camera centers. | Whole-trajectory localization and solver time. GP-D has an R1 Mid pilot. Show center separation and convergence alongside errors. Review Left’s generated joint costs. |

FIF source checkpoint `3cb32d7` · use `--baselines fif_joint` with the experiment selector.

## Requested scope and pending review

PIVOT §V-C and Tables I–II, [FIF §VII-B and Table V](https://arxiv.org/abs/2008.03324), AE-2, R1-M3, R2-20 and R10-3a.2 motivate separating the planning architecture, camera freedom and information objective. The claim concerns whole-trajectory localization and cost with xyz and body yaw optimized jointly. Keep the fixed camera mount. Check the legacy mode against its original source, Left’s generated joint costs, ESDF clearance and termination for each objective.

Use GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D on R1 and R2 for all nine routes, including Small U and Big U. This is 108 planned batches per frontend for this mode. Use the selector grid and input sources. GP and Quad use their released SIFT trace or information layers. Native PC uses the GPInfo occupancy layer plus the warehouse camera and depth map. Keep the separate matched PC methods out of the native FIF counts.

The configuration checks cover selection only. No new experiment, localization results or sign-off. Record per-objective manifests and links under `runs/` and review evidence under `sanity/` when authorized. Report failures, finite errors, recall, motion and timings with the shared definitions. All new measurement cells remain pending.

## Historical GP-D pilot

The R1 Mid whole-trajectory comparison uses the released SIFT GP information field and common Voxblox ESDF. FIF jointly optimizes polynomial xyz and body yaw with a fixed camera mount. Compare with PIVOT Depth on its xyz-only path at equal times. The 100 poses per route use 640 × 480 warehouse calibration. The same FIF images were scored with both localizers. SuperPoint uses the frozen SIFT-planned path. [FIF paper](https://arxiv.org/abs/2008.03324) · Formulation · Planning and localization

Interpret as route performance. Maximum center separation from PIVOT is 3.44 m. Both FIF plans hit the iteration limit. Check convergence, clearance, camera motion and route coverage before final reporting. Use the native/pitch pair for the added-pitch question. The Ceres summary records 0.852 s total, 0.505 s gradient evaluation and 0.328 s custom logging. Those measurements overlap. Shared map build, full planning wall time and localization stage/end-to-end comparisons remain incomplete. Solver record

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 100 | 0 (0.0%) | 0.017999 | 0.090367 | 100.0% |
| sift | r1_a30 | optimized_depthmap | 100 | 43 (43.0%) | 0.031379 | 0.18903 | 57.0% |
| superpoint | r1_a30 | fif_gp_det | 100 | 0 (0.0%) | 1133.7 | 21.09 | 80.0% |
| sift | r1_a30 | fif_gp_det | 100 | 44 (44.0%) | 0.041893 | 0.25908 | 56.0% |

## Six objectives for this mode

| Objective | Input and computation | Evidence here |
| --- | --- | --- |
| GP-T | Released GP trace layer | Awaiting run and review |
| GP-D | Released GP information layer, determinant metric | Archived pilot |
| Quad-T | Released quadratic trace layer | Awaiting run and review |
| Quad-D | Released quadratic information layer, determinant metric | Awaiting run and review |
| PC-T | Occupancy landmarks with native camera and depth filters, direct trace | Awaiting run and review |
| PC-D | Same native visibility and occupancy landmarks, direct determinant metric | Awaiting run and review |

## Recaptured · R1 Mid, 100 requests per row

| features | dataset | route | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg | mean_step_deg | max_step_deg | mean_separation_m | max_separation_m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| superpoint | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0179992 | 0.0903673 | 0 | 0 | 1 | 1 | 1 | 1 | 0.0179992 | 0.0903673 | 2.4137 | 53.4307 | — | — |
| sift | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 57 | 43 | 0.43 | 0.0313788 | 0.189033 | 0 | 0 | 0.54 | 0.56 | 0.57 | 0.57 | 0.0313788 | 0.189033 | 3.02484 | 47.2408 | — | — |
| superpoint | r1_a30 | warehouse_mid | fif_gp_det | 100 | 100 | 0 | 0 | 1133.72 | 21.0896 | 0.2 | 0.16 | 0.79 | 0.8 | 0.8 | 0.8 | 0.0215845 | 0.130845 | 4.52757 | 8.54196 | 1.02937 | 3.44012 |
| sift | r1_a30 | warehouse_mid | fif_gp_det | 100 | 56 | 44 | 0.44 | 0.0418933 | 0.259075 | 0 | 0 | 0.53 | 0.54 | 0.56 | 0.56 | 0.0418933 | 0.259075 | 4.52757 | 8.54196 | 1.02937 | 3.44012 |

## Original · R1 Mid, 100 requests per row

| features | dataset | route | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg | mean_step_deg | max_step_deg | mean_separation_m | max_separation_m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| superpoint | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0179992 | 0.0903673 | 0 | 0 | 1 | 1 | 1 | 1 | 0.0179992 | 0.0903673 | 2.4137 | 53.4307 | — | — |
| sift | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 57 | 43 | 0.43 | 0.0313788 | 0.189033 | 0 | 0 | 0.54 | 0.56 | 0.57 | 0.57 | 0.0313788 | 0.189033 | 3.02484 | 47.2408 | — | — |
| superpoint | r1_a30 | warehouse_mid | fif_gp_det | 100 | 83 | 17 | 0.17 | 1311.38 | 22.3801 | 0.16 | 0.14 | 0.66 | 0.67 | 0.67 | 0.67 | 0.0192108 | 0.130712 | 4.52757 | 8.54196 | 1.02937 | 3.44012 |
| sift | r1_a30 | warehouse_mid | fif_gp_det | 100 | 46 | 54 | 0.54 | 0.0402579 | 0.269555 | 0 | 0 | 0.43 | 0.44 | 0.46 | 0.46 | 0.0402579 | 0.269555 | 4.52757 | 8.54196 | 1.02937 | 3.44012 |

## Ceres timer boundaries

| Solver record | Value |
| --- | --- |
| optimized_camera_pitch | false |
| pitch_unit | radians |
| time_cost_eval | 0 |
| custom_solve_time | 0.8523185870000001 |
| custom_logger_time | 0.327895114 |
| time_grad_eval | 0.5050520909717306 |
| total_time | 0.852314227988245 |
| num_grad_eval | 142 |
| n_iter | 101 |
| num_cost_eval | 0 |

Times are seconds. The solver total contains gradient evaluation and custom logging. Both GP-D runs reached their iteration budget. The legacy export had zero camera pitch. Added pitch ranged from −27.2634° to +34.2423°. Maximum camera export error was 9.6 × 10⁻¹⁴. The archived pitch gradient check measured 7.89 × 10⁻⁴ against tolerance 0.002. Those checks covered the GP-D pilot.

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| fif-capture | act_map_exp/trace_actloc/matrix/fif |
| paired-matrix | act_map_exp/trace_actloc/matrix |
| recapture | act_map_exp/trace_actloc/matrix/recovery |
| solver | ../runs/polynomial-pitch-validation-20261209T203245Z/planned/legacy_joint/legacy_joint_gp_det |
