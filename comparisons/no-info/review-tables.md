# No Info smoke control · PIVOT comparison

## Comparison design

| Comparison with PIVOT | Inputs and planning pipeline | Shared stages and isolated change | Output, evidence and reporting decision |
|---|---|---|---|
| No Info smoke · revbuild | Copied xyz-only poses supply the smoke control. PIVOT optimizes pointing along the same path with depth. | Five evenly spaced R1 Mid queries share centers and a frozen SIFT reference. The full native No Info planner would solve xyz and yaw. | Integration evidence. Each registered 2/5. An independent native solve is required for a whole-trajectory baseline claim. |

R1 SIFT Mid acceptance run, five evenly spaced queries from the same xyz-only path, original warehouse assets, 90° camera and fixed reference. The smoke runner copied the xyz-only poses for No Info. PIVOT optimized pointing with the released depth layer. The native full-protocol No Info planner independently optimizes xyz/yaw. The smoke checks integration and paired translations. It cannot establish performance of that full baseline.

Both registered 2/5 and failed 3/5. Registered mean errors were 0.05341 m and 0.30345° for No Info and 0.05104 m and 0.23550° for PIVOT. Full end-to-end and matched stage times are unavailable. Retain as an infrastructure result. Confirm intended full route list and historical parameters. Settings and historical differences

The three additional December 15 smoke directories in the workspace run archive are later attempts. Their presence alone does not establish a completed registration.

## Verified smoke ledger

| trajectory | method | registered | total | failed | failure_rate | mean_translation_m | mean_rotation_deg |
| --- | --- | --- | --- | --- | --- | --- | --- |
| warehouse_mid | none | 2 | 5 | 3 | 0.6 | 0.0534084 | 0.303451 |
| warehouse_mid | PIVOT | 2 | 5 | 3 | 0.6 | 0.051038 | 0.235496 |


## Run evidence on the VM

| Run | Path relative to the existing FIF checkout |
| --- | --- |
| initial-smoke | ../runs/r1_a30-smoke-20261209T020257Z |
| verified-smoke | ../runs/r1_a30-smoke-20261209T022055Z |
