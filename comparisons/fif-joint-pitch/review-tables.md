# Joint FIF with pitch · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Joint FIF with independent pitch · 1c77fe3 | Original joint inputs plus camera pitch in the polynomial and a pitch-acceleration penalty with the yaw weight. | Pair with original joint using the same objective, map, route, costs and solver budget. PIVOT supplies the reference trajectory. | Camera transforms, pitch profile, clearance, solver summary and registration. GP-D has an R1 Mid pilot. Check mount, feasibility and iteration cap before attributing a change to pitch. |

FIF source checkpoint `1c77fe3` · use `--baselines fif_pitch` with the experiment selector.

## Requested scope and pending review

PIVOT §V-C and Tables I–II, [FIF §VII-B and Table V](https://arxiv.org/abs/2008.03324), AE-2, R1-M3, R2-20 and R10-3a.2 motivate separating the planning architecture, camera freedom and information objective. Pair every objective with the original joint mode on the same route and map. Check the pitch axis, mount offset, initialization, limits, pitch derivatives and termination. Measure center differences. Equal task endpoints do not guarantee identical paths.

Use GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D on R1 and R2 for all nine routes, including Small U and Big U. This is 108 planned batches per frontend for this mode. Use the selector grid and input sources. GP and Quad use their released SIFT trace or information layers. Native PC uses the GPInfo occupancy layer plus the warehouse camera and depth map. Keep the separate matched PC methods out of the native FIF counts.

The configuration checks cover selection only. No new experiment, localization results or sign-off. Record per-objective manifests and links under `runs/` and review evidence under `sanity/` when authorized. Report failures, finite errors, recall, motion and timings with the shared definitions. All new measurement cells remain pending.

## Historical GP-D pilot

The R1 Mid whole-trajectory comparison uses the released SIFT GP information field and common Voxblox ESDF. FIF jointly optimizes polynomial xyz and body yaw plus independent quintic camera pitch and a pitch-acceleration cost. Compare with PIVOT Depth on its xyz-only path at equal times. The 100 poses per route use 640 × 480 warehouse calibration. The same FIF images were scored with both localizers. SuperPoint uses the frozen SIFT-planned path. [FIF paper](https://arxiv.org/abs/2008.03324) · Formulation · Planning and localization

Interpret as route performance. Maximum center separation from PIVOT is 1.92 m. Both FIF plans hit the iteration limit. Check convergence, clearance, camera motion and route coverage before final reporting. Use the native/pitch pair for the added-pitch question. The Ceres summary records 0.796 s total, 0.464 s gradient evaluation and 0.318 s custom logging. Those measurements overlap. Shared map build, full planning wall time and localization stage/end-to-end comparisons remain incomplete. Solver record

## Archived localization

Rates use every request. Mean errors use registered poses, including finite outliers. Results below use the recapture archive. The original pass is retained for sensitivity analysis.

| Front end | Map | Policy | Requests | Failed | Mean m | Mean ° | Pass <5 m and <10° |
|---|---|---|---:|---:|---:|---:|---:|
| superpoint | r1_a30 | optimized_depthmap | 100 | 0 (0.0%) | 0.017999 | 0.090367 | 100.0% |
| sift | r1_a30 | optimized_depthmap | 100 | 43 (43.0%) | 0.031379 | 0.18903 | 57.0% |
| superpoint | r1_a30 | fif_gp_det_pitch | 100 | 0 (0.0%) | 274.23 | 11.279 | 93.0% |
| sift | r1_a30 | fif_gp_det_pitch | 100 | 53 (53.0%) | 0.036055 | 0.23387 | 47.0% |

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
| superpoint | r1_a30 | warehouse_mid | fif_gp_det_pitch | 100 | 100 | 0 | 0 | 274.228 | 11.2793 | 0.07 | 0.07 | 0.93 | 0.93 | 0.93 | 0.93 | 0.0215845 | 0.117225 | 2.46469 | 7.8872 | 0.879138 | 1.9175 |
| sift | r1_a30 | warehouse_mid | fif_gp_det_pitch | 100 | 47 | 53 | 0.53 | 0.0360549 | 0.233869 | 0 | 0 | 0.42 | 0.46 | 0.47 | 0.47 | 0.0360549 | 0.233869 | 2.46469 | 7.8872 | 0.879138 | 1.9175 |

## Original · R1 Mid, 100 requests per row

| features | dataset | route | method | total | registered | failed | failure_rate | mean_translation_m | mean_rotation_deg | over_1m_rate | over_10deg_rate | success_0.1m_1deg | success_0.25m_2deg | success_0.5m_5deg | success_5m_10deg | success_mean_translation_m | success_mean_rotation_deg | mean_step_deg | max_step_deg | mean_separation_m | max_separation_m |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| superpoint | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 100 | 0 | 0 | 0.0179992 | 0.0903673 | 0 | 0 | 1 | 1 | 1 | 1 | 0.0179992 | 0.0903673 | 2.4137 | 53.4307 | — | — |
| sift | r1_a30 | warehouse_mid | optimized_depthmap | 100 | 57 | 43 | 0.43 | 0.0313788 | 0.189033 | 0 | 0 | 0.54 | 0.56 | 0.57 | 0.57 | 0.0313788 | 0.189033 | 3.02484 | 47.2408 | — | — |
| superpoint | r1_a30 | warehouse_mid | fif_gp_det_pitch | 100 | 100 | 0 | 0 | 274.228 | 11.2793 | 0.07 | 0.07 | 0.93 | 0.93 | 0.93 | 0.93 | 0.0215845 | 0.117225 | 2.46469 | 7.8872 | 0.879138 | 1.9175 |
| sift | r1_a30 | warehouse_mid | fif_gp_det_pitch | 100 | 47 | 53 | 0.53 | 0.0360549 | 0.233869 | 0 | 0 | 0.42 | 0.46 | 0.47 | 0.47 | 0.0360549 | 0.233869 | 2.46469 | 7.8872 | 0.879138 | 1.9175 |

## Ceres timer boundaries

| Solver record | Value |
| --- | --- |
| custom_solve_time | 0.795587987 |
| n_iter | 101 |
| num_grad_eval | 134 |
| num_cost_eval | 0 |
| time_cost_eval | 0 |
| optimized_camera_pitch | true |
| time_grad_eval | 0.4635768402658869 |
| custom_logger_time | 0.3178133430000001 |
| pitch_unit | radians |
| total_time | 0.7955494119960349 |

Times are seconds. The solver total contains gradient evaluation and custom logging. Both GP-D runs reached their iteration budget. The legacy export had zero camera pitch. Added pitch ranged from −27.2634° to +34.2423°. Maximum camera export error was 9.6 × 10⁻¹⁴. The archived pitch gradient check measured 7.89 × 10⁻⁴ against tolerance 0.002. Those checks covered the GP-D pilot.

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| fif-capture | act_map_exp/trace_actloc/matrix/fif |
| paired-matrix | act_map_exp/trace_actloc/matrix |
| recapture | act_map_exp/trace_actloc/matrix/recovery |
| solver | ../runs/polynomial-pitch-validation-20261209T203245Z/planned/joint_yaw_pitch/joint_yaw_pitch_gp_det |
