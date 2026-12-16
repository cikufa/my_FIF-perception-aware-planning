# PIVOT and decoupled FIF

[Comparison tables and archived measurements in Notion](https://app.notion.com/p/4389e1c6aea3818d87c3cc2cc1aaf6ef) · [Local comparison tables](review-tables.md)

FIF source checkpoint `0c317cf` · use `--baselines fif_decoupled_yaw_pitch` with the [experiment selector](../README.md#full-fif-scope).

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

Use GP-T, GP-D, Quad-T, Quad-D, PC-T and PC-D on R1 and R2 for all nine routes, including Small U and Big U. This is 108 planned batches per frontend for this mode. Use the [selector grid and input sources](../README.md#full-fif-scope). GP and Quad use their released SIFT trace or information layers. Native PC uses the GPInfo occupancy layer plus the warehouse camera and depth map. Keep the separate matched PC methods out of the native FIF counts.

The [configuration checks](../../fov_opt/test_experiment.py) cover selection only. No new experiment, localization results or sign-off. Record per-objective manifests and links under `runs/` and review evidence under `sanity/` when authorized. Report failures, finite errors, recall, motion and timings with the [shared definitions](../README.md#maintaining-a-baseline). All new measurement cells remain pending.

## Historical GP-D pilot

Review R1-M2/M3, R2-20, R10-3a.2/3b.2. The archived adaptation freezes the xyz-only polynomial camera centers including mount offset and their timestamps. It fits continuous yaw and pitch using a quintic spline, GP-D potential and angular acceleration penalties. Compare with the roll-free yaw/pitch PIVOT variant using the same forward initial directions and endpoints. R1/R2 use the released SIFT GP fields, including for SuperPoint conditions. The five-policy run covers the seven routes. Outputs include poses, spline coefficients, field misses, costs, convergence and pointing time. [FIF paper](https://arxiv.org/abs/2008.03324) · [Protocol](../../warehouse_rebuild/pointing/README.md)

Recorded status is 140 planning batches and zero scored across five methods. Example SIFT R1 Mid FIF reported 0.06518 s pointing, 35 iterations, cost 6535.11 to 5735.37 and zero missing samples. See each run's fif.json and PIVOT optimization_timing.csv for its boundaries. Registration failures, errors, full stage timing and end-to-end time await measurement. The revision plan proposes quadratic trace with a common orientation optimizer and separately a sampled-view FIF19-ROT-T. The pilot used a determinant field and its own parameterization. The six-objective reader was added later. Confirm which claim this version supports, camera constraints, field provenance and the PIVOT yaw/pitch binary against sibling commit `8464574` before reporting. [Recorded planning metrics](runs/pointing/report/planning.csv)

## Evidence

Run roots on the experiment VM: [pointing](runs/pointing).

Sanity evidence and checks to review: [geometry-tests.py](sanity/geometry-tests.py), [recorded-status.json](sanity/recorded-status.json), [planning-checks](sanity/planning-checks).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
