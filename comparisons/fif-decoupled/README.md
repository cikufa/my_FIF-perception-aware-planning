# PIVOT and decoupled FIF

FIF source checkpoint `0c317cf` · use `--baselines fif_pointing` with the [experiment selector](../README.md#selecting-an-experiment).

Review R1-M2/M3, R2-20, R10-3a.2/3b.2. The existing adaptation freezes the xyz-only polynomial camera centers including mount offset and their timestamps. It fits continuous yaw and pitch using a quintic spline, GP-D potential and angular acceleration penalties. Compare with the roll-free yaw/pitch PIVOT variant using the same forward initial directions and endpoints. R1/R2 use the released SIFT GP fields, including for SuperPoint conditions. The five-policy run covers the seven routes. Outputs include poses, spline coefficients, field misses, costs, convergence and pointing time. [FIF paper](https://arxiv.org/abs/2008.03324) · [Protocol](../../warehouse_rebuild/pointing/README.md)

Recorded status is 140 planning batches and zero scored across five methods. Example SIFT R1 Mid FIF reported 0.06518 s pointing, 35 iterations, cost 6535.11 to 5735.37 and zero missing samples. See each run's fif.json and PIVOT optimization_timing.csv for its boundaries. Registration failures, errors, full stage timing and end-to-end time await measurement. The revision plan proposes quadratic trace with a common orientation optimizer and separately a sampled-view FIF19-ROT-T. The existing solver uses a determinant field and its own parameterization. Confirm which claim this version supports, camera constraints, field provenance and the PIVOT yaw/pitch binary against sibling commit `8464574` before reporting. [Recorded planning metrics](runs/pointing/report/planning.csv)

## Evidence

Run roots on the experiment VM: [pointing](runs/pointing).

Sanity evidence and checks to review: [geometry-tests.py](sanity/geometry-tests.py), [recorded-status.json](sanity/recorded-status.json), [planning-checks](sanity/planning-checks).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
