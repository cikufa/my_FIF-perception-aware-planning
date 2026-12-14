# ActLoc as a PIVOT localization baseline

Open the [Streamlit viewer](../viewer/README.md) to inspect synchronized images, errors and 3D paths. The [warehouse results](matrix/results/README.md) separate fixed-center pointing from the supplementary FIF trajectories.

Use this for the fixed camera path in PIVOT §V-C. It compares the released multi-view ActLoc policy with the existing depth-filtered PIVOT optimizer. Both receive the same sampled camera centers from the xyz-only trajectory and use the same renderer, intrinsics, reference model and COLMAP registration. The result measures **zero-shot transfer to the warehouse SIFT maps**. The [pilot and checks](VALIDATION.md) document the tested scope.

The [seven-route experiment](matrix/README.md) adds the shared SuperPoint pipeline, PIVOT without depth filtering and single-view ActLoc. See the [fairness controls](FAIRNESS.md) for the rationale. The pilot commands below use SIFT.

## Run it

Run these commands in the FIF repository on the warehouse VM, outside ROS. The isolated Python environment and upstream checkout live in the ignored `.actloc/` directory. They are already set up on the development VM. On a new machine the CPU setup needs Git and [uv](https://docs.astral.sh/uv/). It leaves the warehouse Python 3.6 environment alone.

```bash
bash warehouse_rebuild/actloc/setup.sh
.actloc/venv/bin/python warehouse_rebuild/actloc/test_baseline.py -v
```

For an existing run, set `run` to the absolute directory created by [prepare_run.py](../prepare_run.py). It must contain `trajopt_pipeline.yaml`, the copied reference, `pivot_landmarks` and planned `traj_opt_xyz` with `optimized_depthmap`. Use a fresh method name for additional trials. The runner checks pose alignment before rendering and reuses complete registrations.

```bash
source ~/fov_ws/warehouse.env
run=$(cat "$FIF_ASSETS/smoke-run-path.txt")   # example existing five-query run
bash warehouse_rebuild/actloc/run.sh "$run" plan
# Start the renderer as in the warehouse runbook before the next step.
bash warehouse_rebuild/actloc/run.sh "$run" evaluate
# To regenerate just the paired tables from stored registrations
bash warehouse_rebuild/actloc/run.sh "$run" analyze
"$FIF_PY3/bin/python" warehouse_rebuild/actloc/plot.py "$run"
```

After an interrupted registration, repeat `evaluate`. It skips scored routes and can recover missing scores from a completed COLMAP model. It preserves partial captures and stops if the corresponding model is missing. In that case use a fresh run. If a heavily loaded VM has trouble running inference, add `--threads 2` to the planning command and run it before starting COLMAP.

For a new 100-query comparison, start the renderer, ROS master and GPInfo server as in the [warehouse runbook](../RUNBOOK.md#4-start-the-renderer-and-ros). The warehouse `smoke` planning mode can generate the xyz-only path without running the six joint FIF planners. Here `--queries 100` explicitly replaces its usual five-query cap. The new runner only registers PIVOT and ActLoc. For all seven trajectories, replace `--trajectories warehouse_mid` with `--trajectories warehouse_top warehouse_diagonal warehouse_bottom warehouse_left warehouse_right warehouse_mid warehouse_side`.

```bash
source ~/fov_ws/warehouse.env
dataset=r1_a30  # repeat with r2_a20
run="$HOME/fov_ws/runs/${dataset}-actloc-$(date -u +%Y%m%dT%H%M%SZ)"
runner="$HOME/fov_ws/tools/warehouse-bionic"
"$runner" "$FIF_PY3/bin/python" "$FIF_HANDOFF/prepare_run.py" \
  "$FIF_REPO" "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_$dataset" \
  "$run" "$dataset" smoke --trajectories warehouse_mid --queries 100
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" smoke "$run" plan
bash "$FIF_HANDOFF/actloc/run.sh" "$run" all
"$FIF_PY3/bin/python" "$FIF_HANDOFF/actloc/plot.py" "$run"
```

Both `plan` and `all` accept extra inference options. Each invocation plans the full xyz sequence before query subsampling. These two separate ablations reuse the existing PIVOT results.

```bash
ACTLOC_NAME=actloc_single bash warehouse_rebuild/actloc/run.sh "$run" all --lambda 0
ACTLOC_NAME=actloc_reference bash warehouse_rebuild/actloc/run.sh "$run" all --landmarks reference
```

To use the authors' CUDA kernels, supply their [environment](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/environment.yml) with SciPy 1.15.3 and PyYAML available. Set `ACTLOC_PYTHON=/absolute/path/to/python` and pass `--device cuda` to `plan` or `all`. Keep the pinned checkout and weights. CUDA is unverified here.

## From the paper to this implementation

The [CoRL paper](https://proceedings.mlr.press/v305/li25b.html) and [appendices](https://openreview.net/pdf?id=vLtS0ZDL73) describe a predictor of localization quality. It chooses orientations. A separate localizer estimates the pose from each resulting image.

1. **Supervision.** The authors map simulated single-floor HM3D scenes with SuperPoint and hloc. They sweep cameras at mapping locations and render candidate views at independently sampled query positions. Localizing these images against the reconstruction supplies per-direction binary labels. They use 90 scenes for training/validation and 10 for testing. The [release](https://github.com/cvg/ActLoc/tree/8614dc4a9c470736871d24cf92dde8f8e7f45cf9) supplies inference and a checkpoint. Its roadmap leaves the training and evaluation data and scripts unreleased. This baseline uses the trained binary model without fitting on warehouse queries.
2. **Inputs.** [Processing](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/actloc_core/processing.py) keeps SfM landmarks with reprojection error strictly below 0.5 px, shifts the origin to the waypoint and crops points to ±4 m in x and y and ±2 m in z. The axes stay fixed. Point tokens concatenate relative xyz and RGB divided by 255. Each mapping pose contributes its relative center `-Rcw.T @ tcw - waypoint` and canonical scalar-first world-to-camera quaternion. All reference poses stay in the input. No query image, registration output or PIVOT orientation enters inference.
3. **LocMap.** The [model](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/models/model.py) projects the two streams to width 256. Each uses six self-attention layers with eight heads. Four bidirectional cross-attention layers exchange information. Masked mean pooling, concatenation and the classifier produce two logits per cell. Softmax is over the two classes independently at each of 108 cells. The 6×18 class-zero scores need not sum to one.
4. **Selection.** [demo_multi.py](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/demo_multi.py) calls [planning.py](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/planning.py). The first choice maximizes the score. Each subsequent choice maximizes `p_good − λ (|Δrow| + min(|Δcol|, 18 − |Δcol|))`. Default λ is 0.02 per grid step. Zero reproduces independent maxima where the crop has evidence. Equation 2 describes a minimized mixed cost with a Mahalanobis term, while the code maximizes a reward minus wrapped Manhattan distance. The paper says λ was tuned. The release gives no covariance or per-scene values to recover that experiment. We use the released rule and default.
5. **Coordinates.** Multi-view `angles` are row/column indices. The released extrinsics are world-to-camera. We transpose the rotation and preserve the original double-precision center in `Twc`. A central cell (3,9) looks along +X. World elevation is `(3 − row) × 20°` and azimuth is `(col − 9) × 20°`. Positive ActLoc X rotation points down in this convention. The warehouse converter reflects world Y for UE and handles the camera axes. Native rows retain time. UE rows start with the sample index and carry meters followed by pitch, yaw and roll in degrees.
6. **Execution.** The paper evaluates single views in HM3D and ScanNet, and trajectories in five sparsified HM3D scenes with OMPL waypoints interpolated every 20 cm. Our camera positions follow PIVOT's polynomial trajectory and time grid. The camera center includes the body-to-camera offset. Using body xyz or independently replanning xyz would change the experiment.

## Controls and limitations

| Issue | Choice and consequence |
|---|---|
| Map input | By default both start from identical planning landmark IDs and coordinates. ActLoc gets the original RGB, errors and mapping poses, then filters internally. PIVOT uses depth-map visibility. Neither method gets the other method's filter. `--landmarks reference` uses the complete upstream-style SfM input. Both register to the full reference. |
| No points in crop | Upstream raises and the multi-view demo cannot consume that result. Default `--empty hold` keeps the last selected cell, with +X for a leading gap. Missing maps and probabilities stay NaN. An entirely empty route aborts. `--empty error` stops on the first gap. Other exceptions propagate. Report coverage and the common predicted subset alongside all queries. |
| Domain transfer | The warehouse uses SIFT and fixed-model COLMAP registration. The paper flags SIFT transfer in Appendix B.6, Table 9. Interpret performance as transfer under PIVOT's localizer. A second feature-domain study would need a separate SuperPoint reconstruction and identical hloc evaluation for both methods. |
| Calibration | The released mesh viewer uses 320×320 and focal 277. The shared warehouse renderer uses 640×480, focal 320 and 90° horizontal FoV. PIVOT's 30°/20° optimizer half-angles stay separate. The ActLoc model has no intrinsics input. |
| Motion | ActLoc is discrete and roll-free. PIVOT optimizes continuous directions. Both regularize changes softly. Their λ values have different units. Report direction changes and tune only on held-out routes if introducing a motion budget. A hard common rate limit would define another experiment. |
| CPU | [cpu_attention.py](cpu_attention.py) binds PyTorch scaled dot-product attention to the two FlashAttention imports in the pinned release. This is one unpadded sample in evaluation mode with FP32 inference. The model and checkpoint loader, feature functions, selector and pose code come from upstream. Do not infer GPU parity or compare wall times to the paper's RTX 4090. |

## Results and accounting

The output sibling of `optimized_depthmap/` is `traj_opt_xyz/ROUTE/ROUTE_none/actloc/` or the selected `ACTLOC_NAME`. Each contains its own rendered images, pose errors and registered poses. ActLoc also saves the per-sample `decisions.csv`, all class-zero grids in `locmaps.npz`, and `actloc.json` with release, weights digest, filter counts, gaps, precision and timing. Timing separates scene/model setup from preprocessing, inference, selection and pose conversion. Rendering and registration are outside both pointing timers.

[compare.py](compare.py) audits the ordered timestamps, camera centers, UE rotations, subsampling, calibration, rounded query ground truth, registration ledger and fixed reference poses. The run root receives `actloc_pairs.csv` and `actloc_summary.csv` or their method-prefixed equivalents. The existing FIF/PIVOT tables remain separate.

- Each requested image counts once. Failed registration has two NaNs. PIVOT-style means use all finite errors, including outliers. Fractions above 1 m or 10° use all queries as denominator.
- ActLoc-style success requires both errors strictly below the specified limits. All four rates include misses in the denominator. The final two error means use only successes at 5 m / 10°. The stock evaluator's conditional accuracy field has a different denominator.
- Pooled rows combine queries within a map. The `predicted` and `held` subsets use identical indices for both methods. The `both_registered` subset isolates the intersection for paired errors. The `both_registered_no_hold` row further excludes held views. Step angles are computed between consecutive unit optical axes on each **full** trace, before any rendering subsampling.
