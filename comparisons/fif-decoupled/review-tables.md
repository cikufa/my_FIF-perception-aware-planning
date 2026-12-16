# Decoupled FIF · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| Decoupled FIF · GP-D prototype 0c317cf, expanded reader be5076e | Freeze xyz-only camera centers and times. Fit quintic yaw and pitch splines using angular acceleration and the selected information potential weighted by path length. | Match forward initialization, endpoints and centers to yaw/pitch PIVOT. Spline basis, native visibility model, objective and optimizer differ. | Pose trace, spline coefficients, threshold, missing samples, costs, iterations and pointing time. Archive contains GP-D plans. Localization and matched total time remain open. |

FIF source checkpoint `0c317cf` · use `--baselines fif_decoupled_yaw_pitch` with the experiment selector.

## Implemented yaw and pitch

| Stage | Inputs | Computation |
|---|---|---|
| Translation | Waypoints + Voxblox ESDF | Shared polynomial xyz → freeze lens centers and timestamps |
| GP / Quad | SIFT landmarks + view directions + depth grid at field build | Query released factors at the fixed centers. Historical build flags unverified |
| Native PC | Occupancy landmarks + depth grid + camera | Per-pose depth, range, view and FoV checks |
| Rotation | Forward yaw, initial pitch 0, fixed end directions | Jointly fit both angles at 98 interior samples, zero roll |

`fif_decoupled_yaw_pitch` and `fif_decoupled` select the same six objectives. Pitch was present in `0c317cf`. PIVOT's per-center landmark mask is a distinct visibility policy.

## Requested scope and pending review

PIVOT §V-C and Tables I–II, [FIF §VII-B and Table V](https://arxiv.org/abs/2008.03324), AE-2, R1-M3, R2-20 and R10-3a.2 motivate separating the planning architecture, camera freedom and information objective. Freeze the shared camera centers and timestamps, including the original mount offset. Compare yaw and pitch against roll-free PIVOT. Check endpoints, derivatives, missing samples, camera limits and solver behavior separately by objective. The spline solver remains distinct from the common-optimizer proposal and sampled FIF19 control.

Use GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D on R1 and R2 for all nine routes, including Small U and Big U. This is 108 planned batches per frontend for this mode. Use the selector grid and input sources. GP and Quad use their released SIFT trace or information layers. Native PC uses the GPInfo occupancy layer plus the warehouse camera and depth map. Keep the separate matched PC methods out of the native FIF counts.

The configuration checks cover selection only. No new experiment, localization results or sign-off. Record per-objective manifests and links under `runs/` and review evidence under `sanity/` when authorized. Report failures, finite errors, recall, motion and timings with the shared definitions. All new measurement cells remain pending.

## Historical GP-D pilot

Review R1-M2/M3, R2-20, R10-3a.2/3b.2. The archived adaptation freezes the xyz-only polynomial camera centers including mount offset and their timestamps. It fits continuous yaw and pitch using a quintic spline, GP-D potential and angular acceleration penalties. Compare with the roll-free yaw/pitch PIVOT variant using the same forward initial directions and endpoints. R1/R2 use the released SIFT GP fields, including for SuperPoint conditions. The five-policy run covers the seven routes. Outputs include poses, spline coefficients, field misses, costs, convergence and pointing time. [FIF paper](https://arxiv.org/abs/2008.03324) · Protocol

Recorded status is 140 planning batches and zero scored across five methods. Example SIFT R1 Mid FIF reported 0.06518 s pointing, 35 iterations, cost 6535.11 to 5735.37 and zero missing samples. See each run's fif.json and PIVOT optimization_timing.csv for its boundaries. Registration failures, errors, full stage timing and end-to-end time await measurement. The revision plan proposes quadratic trace with a common orientation optimizer and separately a sampled-view FIF19-ROT-T. The pilot used a determinant field and its own parameterization. The six-objective reader was added later. Confirm which claim this version supports, camera constraints, field provenance and the PIVOT yaw/pitch binary against sibling commit `8464574` before reporting. Recorded planning metrics

## Six objectives for this mode

| Objective | Input and computation | Evidence here |
| --- | --- | --- |
| GP-T | Released GP trace layer | Awaiting run and review |
| GP-D | Released GP information layer, determinant metric | Archived pilot |
| Quad-T | Released quadratic trace layer | Awaiting run and review |
| Quad-D | Released quadratic information layer, determinant metric | Awaiting run and review |
| PC-T | Occupancy landmarks with native camera and depth filters, direct trace | Awaiting run and review |
| PC-D | Same native visibility and occupancy landmarks, direct determinant metric | Awaiting run and review |

## Archived GP-D pointing solves

Each SIFT-derived trajectory was reused by both localization frontends. These rows count each solve once.

| Map condition | Route | Initial cost | Final cost | Threshold | Iterations | Converged | Missing samples | Pointing s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sift_r1_a30 | warehouse_bottom | 5987.4 | 5406.5 | 26.0696 | 19 | True | 0 | 0.0386414 |
| sift_r1_a30 | warehouse_diagonal | 7563.63 | 7009.09 | 26.0696 | 49 | True | 0 | 0.0936954 |
| sift_r1_a30 | warehouse_left | 7036.6 | 6053.94 | 26.0696 | 36 | True | 0 | 0.0703285 |
| sift_r1_a30 | warehouse_mid | 6535.11 | 5735.37 | 26.0696 | 35 | True | 0 | 0.065176 |
| sift_r1_a30 | warehouse_right | 7112.08 | 6719.36 | 26.0696 | 30 | True | 1 | 0.0734421 |
| sift_r1_a30 | warehouse_side | 3788.43 | 3761.9 | 26.0696 | 20 | True | 1 | 0.0434609 |
| sift_r1_a30 | warehouse_top | 3674.7 | 3537.48 | 26.0696 | 16 | True | 0 | 0.0335924 |
| sift_r2_a20 | warehouse_bottom | 4770.02 | 3410.54 | 26.1272 | 31 | True | 0 | 0.0554024 |
| sift_r2_a20 | warehouse_diagonal | 6087.27 | 4818.03 | 26.1272 | 31 | True | 0 | 0.056816 |
| sift_r2_a20 | warehouse_left | 5986.28 | 4653.86 | 26.1272 | 32 | True | 0 | 0.0587615 |
| sift_r2_a20 | warehouse_mid | 5800.77 | 4376.08 | 26.1272 | 33 | True | 0 | 0.0631309 |
| sift_r2_a20 | warehouse_right | 6348.49 | 4642.68 | 26.1272 | 48 | True | 1 | 0.0988598 |
| sift_r2_a20 | warehouse_side | 3644.12 | 3033.38 | 26.1272 | 34 | True | 1 | 0.0629422 |
| sift_r2_a20 | warehouse_top | 2885.51 | 2670.95 | 26.1272 | 17 | True | 0 | 0.0348684 |

## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| pointing | act_map_exp/trace_actloc/pointing |
