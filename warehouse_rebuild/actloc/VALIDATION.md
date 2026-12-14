# ActLoc warehouse pilot

The [baseline](README.md) runs the published checkpoint on the camera centers from PIVOT's xyz plan. This pilot covers **one route**. It checks ActLoc's transfer from HM3D and SuperPoint to the warehouse and SIFT. It cannot establish performance across the seven-route benchmark or reproduce the ActLoc paper's reported numbers.

## Localization

On r1_a30, PIVOT localized more queries. ActLoc had smaller average errors on the 45 positions with a model prediction and two registered estimates. Neighboring camera poses are strongly correlated. This single trajectory gives no estimate of variation across routes.

| r1_a30, warehouse_mid | Registered | Below 0.1 m and 1° | Below 5 m and 10° | Mean over registered poses | Mean below 5 m and 10° |
|---|---:|---:|---:|---:|---:|
| PIVOT | 57/100 | 54/100 | 57/100 | 0.0314 m, 0.189° | 0.0314 m, 0.189° |
| ActLoc with hold | 52/100 | 45/100 | 51/100 | 0.2829 m, 1.017° | 0.0431 m, 0.247° |

Both registered 49 positions. Eight registered only for PIVOT, three only for ActLoc and 40 for neither. At sample 55 the crop was empty and ActLoc held the previous view. COLMAP returned a pose with 12.51 m and 40.27° error. This counts as registered in the PIVOT convention and unsuccessful under ActLoc's planning threshold. It explains most of the gap in the unconditional registered means.

| r1_a30 subset | PIVOT | ActLoc |
|---|---:|---:|
| Registered on 90 nonempty crops | 53/90 | 48/90 |
| Registered on 10 empty crops | 4/10 | 4/10 |
| Below 5 m and 10° on 10 empty crops | 4/10 | 3/10 |
| Mean on 45 jointly registered nonempty crops | 0.0222 m, 0.188° | 0.0166 m, 0.172° |

[All r1 metrics](validation/r1_a30_mid_summary.csv) · [Paired r1 queries](validation/r1_a30_mid_pairs.csv)

The r2_a20 smoke test sampled indices 0, 24, 49, 74 and 99 after full-sequence planning. Both methods registered three images. Only indices 49 and 74 registered for both methods. PIVOT also registered 24, and ActLoc also registered 99. All six estimates passed the tightest threshold. The five sampled positions had nonempty crops. [Summary](validation/r2_a20_smoke_summary.csv) · [Pairs](validation/r2_a20_smoke_pairs.csv)

## Verification and interpretation

- Used the saved `r1_a30-smoke-20261209T022055Z` xyz-only `warehouse_mid` poses and PIVOT pointing files. The r1 landmark subset and parameters matched the fresh run byte for byte. Recomputed r2 PIVOT against its own map on the same xyz trace. All query images and registrations were generated afresh. Neither method used the previous five estimates. No new ROS planning was needed.
- The 100 native timestamps match exactly. The largest absolute camera coordinate difference from the source is 1.84 µm for PIVOT and zero for ActLoc. Sample spacing is 0.1 seconds. Distance per step ranges from 0.00010 m to 0.765 m, with median 0.329 m. ActLoc's published 0.2 m sampling would change both the query set and the action of its per-step penalty.
- The software renderer crashed on its first attempt before producing a frame. After restart, two reference views passed the UnrealCV camera and depth probe. The renderer reported 90° horizontal FoV and both depth images had 307,200 valid pixels. Each method's 100 r1 images were 640×480, nonuniform and distinct within that method. Evaluation used the same two-second settle, query-to-reference matching and 10-inlier minimum for both methods. On r2 the PIVOT score subprocess stopped after writing the registered model. Running the same evaluator on the saved model recovered the ledger. BLAS is now limited to one thread by the wrapper.
- Both inputs use all 444 mapping poses. Of the 1,445 r1 and 3,470 r2 planner landmarks, 1,315 and 2,583 pass ActLoc's error filter. At the median sample, 8 and 11.5 points respectively remain inside the crop. Using the full SfM models retained 1,330 and 2,607 points and changed **zero** selected directions on either trace. The empty crops remained.
- r1 has no prediction at samples 29–34 and 55–58. r2 has none at 30–34 and 55–58. The hold policy maintains coverage without inventing scores. Its contribution is separated in the paired summary. The underlying model can be assessed on the `predicted` rows for both methods. An expanded crop would be a separate method because it changes feature scale and context.
- With the released checkpoint, replaying the upstream `run_inference_for_one_waypoint` helper through the same CPU adapter gave a maximum absolute probability difference of 2.1 × 10⁻⁷ across nonempty maps. Applying the release selector to valid maps gave identical cells at all 181 model-supported positions. This checks the wrapper and selector. There was no CUDA hardware for a FlashAttention numerical comparison.
- The unit tests check the attention operation against explicit scaled softmax, checkpoint loading, upstream helper agreement, yaw wrap, missing inputs, all 108 single-view vs multi-view vs UE directions, query accounting and rejection of pose mismatches.
- All four registered models preserved all 444 reference poses. An independent check using SciPy rotations and the binary models reproduced all 115 finite query errors within 10⁻⁷. A separate recovery test regenerated the missing r2 scores from the registered model and reproduced both comparison tables byte for byte.

## Motion sensitivity

The table reports optical-axis separation in degrees between consecutive **planned** directions on r1. Only the default ActLoc policy and PIVOT were rendered.

| Method | Mean step | Maximum step |
|---|---:|---:|
| PIVOT | 3.02° | 47.24° |
| ActLoc, independent maxima | 12.36° | 136.04° |
| ActLoc, λ = 0.02 | 5.24° | 118.02° |
| ActLoc, λ = 0.05 | 1.32° | 43.96° |

The first independent-maxima trial crashed during concurrent registration. The two sensitivity runs completed with `--threads 2` and one BLAS thread. The higher penalty produced only four direction changes over 99 steps. This trades responsiveness for smaller jumps. Its localization effect is unmeasured. Use held-out trajectories to choose a penalty before comparing under a new motion constraint.

## Saved results

The [r1 archive](validation/r1_a30_mid/) and [r2 archive](validation/r2_a20_smoke/) include the two 100-pose plans, ActLoc score grids and decisions, settings, timings and [r1](validation/r1_a30_mid/pointing.png) and [r2](validation/r2_a20_smoke/pointing.png) pointing plots. Only r1 includes the two additional penalty trials, which have decisions only.

Each `*_Twc.txt` row contains the time and a row-major camera-to-world matrix. The paired CSV maps a rendered query to its full plan sample. Each `*_ground_truth_Tcw.txt` contains the image name and commanded world-to-camera pose in COLMAP order (qw, qx, qy, qz, tx, ty, tz). Each `*_registered_ue.txt` contains only registered images with Unreal x, y, z in meters and pitch, yaw, roll in degrees. The `test_saved_pilots` test in [test_baseline.py](test_baseline.py) recomputes errors and checks the route summaries from these files without a renderer or database.

## Artifacts on this VM

The ignored `act_map_exp/trace_actloc/` directory holds `r1_a30-mid` (100 queries per method), `r2_a20-smoke` (five) and `r2_a20-mid` (100 planned poses, ready for evaluation). From the repository root, reproduce the pilot summaries and plots without ROS or UnrealCV.

```bash
source ~/fov_ws/warehouse.env
for run in act_map_exp/trace_actloc/{r1_a30-mid,r2_a20-smoke}; do
  bash warehouse_rebuild/actloc/run.sh "$run" analyze
  "$FIF_PY3/bin/python" warehouse_rebuild/actloc/plot.py "$run"
done
```

FIF base revision `1c77fe36b8088e0e370e65ac11e0341d4b0b8543`. ActLoc revision `8614dc4a9c470736871d24cf92dde8f8e7f45cf9`, checkpoint SHA-256 `326783de90ff8502001d99013bdd9b766e66859e73c0ddf0201d68061ccac6f4`. Python 3.10.18, PyTorch 2.6.0+cpu, NumPy 2.2.6 and SciPy 1.15.3. The existing warehouse environment handled rendering and fixed-model COLMAP. Timings are diagnostic, as the two implementations have different measurement boundaries and the VM ran concurrent work.
