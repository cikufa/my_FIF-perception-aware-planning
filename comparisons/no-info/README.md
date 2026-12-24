# PIVOT and the No Info smoke control

[Comparison tables and archived measurements in Notion](https://app.notion.com/p/4389e1c6aea3811c9e25ce84341ecab1) · [Local comparison tables](review-tables.md)

R1 SIFT Mid acceptance run, five evenly spaced queries from the same xyz-only path, original warehouse assets, 90° camera and fixed reference. The smoke runner copied the xyz-only poses for No Info. PIVOT optimized pointing with the released depth layer. The native full-protocol No Info planner independently optimizes xyz/yaw. The smoke checks integration and paired translations. It cannot establish performance of that full baseline.

Both registered 2/5 and failed 3/5. Registered mean errors were 0.05341 m and 0.30345° for No Info and 0.05104 m and 0.23550° for PIVOT. Full end-to-end and matched stage times are unavailable. Retain as an infrastructure result. Confirm intended full route list and historical parameters. [Settings and historical differences](../../warehouse_rebuild/HISTORICAL_COMMAND_REVIEW.md)

The three additional December 15 smoke directories in [the workspace run archive](../../../runs/) are later attempts. Their presence alone does not establish a completed registration.

## Shared selector

`--baselines no_info` selects the native joint planner with the existing `none`
variation. The selector prepares it for `--features sift superpoint` and shares
the trajectory between localizers. It is also included in `all-supported`.
This configuration has only been previewed. See the [shared selector](../README.md#selecting-an-experiment).

## Evidence

Run roots on the experiment VM: [verified-smoke](runs/verified-smoke), [initial-smoke](runs/initial-smoke).

Sanity evidence and checks to review: [summary.csv](sanity/summary.csv), [protocol.md](sanity/protocol.md).

For review, retain the run-local manifests, pose and calibration ledgers and original logs. The [shared register](../README.md) specifies the timing boundaries, result definitions and user sign-off procedure.
