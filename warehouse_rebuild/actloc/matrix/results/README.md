# Warehouse localization results

Across the two maps and seven routes, **PIVOT Depth passed 1,296 of 1,400 SuperPoint queries (92.6%) and ActLoc Multi passed 1,014 (72.4%)**. Without depth filtering, PIVOT passed 1,270 (90.7%). On SIFT the corresponding counts were 985 (70.4%), 733 (52.4%) and 956 (68.3%). The planner comparison is meaningful within each pipeline. Switching pipelines also changes map density, matching and pose estimation.

The primary metric follows the [ActLoc planning evaluation, §4.2](https://proceedings.mlr.press/v305/li25b.html). Translation must be below 5 m and rotation below 10°. The strict column uses 0.1 m and 1°. Each row below covers seven routes at 100 shared camera positions per route. Both thresholds use all 700 requests as the denominator, including missing estimates.

**Image quality affected the comparison.** The original renderer produced 1,284 uniform images in 11,200 fixed-center queries. On SuperPoint, 186 of these affected PIVOT Depth and 16 affected ActLoc Multi. We kept the first nonuniform capture at each affected pose and preserved the original scores. A further 17 images were shared by both localizers in the 400 FIF queries. After a VM restart left 73 Side replacement files empty, we restored those captures at the same poses and repeated the affected registrations. The [audit](complete.json) covers both runs and all 1,318 affected queries. The original usable pairs below provide a comparison independent of any recaptures.

## Shared camera centers

The first four performance columns after the recapture count describe the corrected run. The last column includes the original uniform RGB images as failures.

| Features | Map | Method | Recaptures | Registered | Pass | 5 m / 10° | Strict | Original 5 m / 10° |
|---|---|---|---:|---:|---:|---:|---:|---:|
| SuperPoint | R1 | PIVOT Depth | 66 | 700 | 641 | 91.6% | 86.3% | 82.1% |
| SuperPoint | R1 | PIVOT No depth | 115 | 700 | 628 | 89.7% | 87.9% | 73.4% |
| SuperPoint | R1 | ActLoc Multi | 8 | 700 | 524 | 74.9% | 72.3% | 73.9% |
| SuperPoint | R1 | ActLoc Single | 28 | 700 | 500 | 71.4% | 67.7% | 67.6% |
| SuperPoint | R2 | PIVOT Depth | 120 | 700 | 655 | 93.6% | 85.6% | 76.7% |
| SuperPoint | R2 | PIVOT No depth | 120 | 700 | 642 | 91.7% | 85.6% | 75.0% |
| SuperPoint | R2 | ActLoc Multi | 8 | 700 | 490 | 70.0% | 68.9% | 68.9% |
| SuperPoint | R2 | ActLoc Single | 72 | 700 | 503 | 71.9% | 70.3% | 63.6% |
| SIFT | R1 | PIVOT Depth | 144 | 428 | 428 | 61.1% | 56.9% | 45.6% |
| SIFT | R1 | PIVOT No depth | 92 | 420 | 420 | 60.0% | 55.6% | 51.4% |
| SIFT | R1 | ActLoc Multi | 64 | 326 | 318 | 45.4% | 33.3% | 40.4% |
| SIFT | R1 | ActLoc Single | 77 | 307 | 297 | 42.4% | 30.4% | 38.3% |
| SIFT | R2 | PIVOT Depth | 125 | 580 | 557 | 79.6% | 72.1% | 66.0% |
| SIFT | R2 | PIVOT No depth | 165 | 551 | 536 | 76.6% | 70.1% | 56.1% |
| SIFT | R2 | ActLoc Multi | 22 | 426 | 415 | 59.3% | 50.0% | 57.0% |
| SIFT | R2 | ActLoc Single | 58 | 463 | 445 | 63.6% | 55.3% | 56.7% |

## Where the two primary methods differ

PIVOT Depth led on 12 of the 14 SuperPoint route and map combinations. ActLoc Multi led on R1 Side (88% vs 83%) and R1 Top (68% vs 66%). On SIFT, ActLoc Multi led on R1 Right, R1 Top and R2 Top. These are repeated measurements along correlated paths in one scene. The 1,400 requests per method are not independent trials.

When ActLoc had points in its crop, SuperPoint success was 1,263/1,367 for PIVOT Depth and 988/1,367 for ActLoc Multi. Excluding the 33 held views leaves a similar gap. At the stricter 0.1 m / 1° threshold PIVOT without depth passed 1,214 SuperPoint queries, slightly more than the 1,203 with depth.

All 5,600 corrected SuperPoint queries returned a pose. Only 4,583 passed both limits. For an example, open R1 Bottom, ActLoc Multi, frame 40 in the [viewer](../../../viewer/README.md). A pose with 21 inliers was about 2.66 × 10¹⁴ m away. The ledger retains such outliers as failures. They can dominate the mean translation error over registered queries.

The following counts pair PIVOT Depth and ActLoc Multi at the same positions at 5 m / 10°. The final two columns recompute their rates after excluding a timestamp if either original image was uniform. This sensitivity check uses the same reduced set of positions for both methods.

| Features | Map | Both pass | PIVOT only | ActLoc only | Both fail | Original usable pairs | PIVOT on pairs | ActLoc on pairs |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| SuperPoint | R1 | 496 | 145 | 28 | 31 | 629 | 90.6% | 73.0% |
| SuperPoint | R2 | 461 | 194 | 29 | 16 | 572 | 92.5% | 70.8% |
| SIFT | R1 | 274 | 154 | 44 | 228 | 494 | 57.9% | 50.4% |
| SIFT | R2 | 384 | 173 | 31 | 112 | 555 | 80.2% | 68.5% |

## Mid route on R1

The FIF paths share timestamps with PIVOT and ActLoc. They have independently optimized positions, with a maximum separation of 3.44 m for GP-D and 1.92 m for GP-D + pitch from the fixed path. Both GP-D variants used the original SIFT field for planning and reached the 100-iteration cap. SuperPoint re-evaluates those frozen paths. The FIF rows measure whole-trajectory performance and stay outside the pooled pointing experiment.

| Method | SuperPoint pass | SuperPoint registered | SIFT pass | SIFT registered |
|---|---:|---:|---:|---:|
| PIVOT Depth | 100% | 100/100 | 57% | 57/100 |
| PIVOT No depth | 100% | 100/100 | 55% | 55/100 |
| ActLoc Multi | 72% | 100/100 | 51% | 52/100 |
| ActLoc Single | 63% | 100/100 | 47% | 48/100 |
| FIF GP-D | 80% | 100/100 | 56% | 56/100 |
| FIF GP-D + pitch | 93% | 100/100 | 47% | 47/100 |

## Reading the files

The [main ledger](queries.csv) and [FIF ledger](fif_queries.csv) contain individual errors. The [original directory](original/) preserves pre-recapture metrics, estimates and errors. The [image audit](capture_quality.csv) identifies every replacement by batch and frame index with both PNG hashes. The [pooled breakdown](pooled.csv) includes nonempty ActLoc neighborhoods, jointly registered samples and conditional errors on successful poses.

The [viewer](../../../viewer/README.md) includes both versions and all seven routes. The full PNGs are on the experiment VM. [Preview packs](previews/) contain display copies. See the [run protocol](../README.md) and [fairness controls](../../FAIRNESS.md) for modeling assumptions and limits.
