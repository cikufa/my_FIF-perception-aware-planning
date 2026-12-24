# Mid and Diagonal SIFT pilot

[Baseline and paper](README.md) · [Evaluation directory](../../act_map_exp/trace_actloc/patel-mid-diagonal-03) · [Run manifest](../../act_map_exp/trace_actloc/patel-mid-diagonal-01/experiment.json) · [Timing and motion](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/report/planning.csv)

On 2026-12-15 the user requested two of the seven archived routes on both R1 and R2. Mid and Diagonal were selected before planning. One trial per map and route compares PIVOT yaw-pitch with Patel-Centroid-OCC using five mapping cameras and the same range and occlusion mask. This is an exploratory fixed-path test for R1-M4 and R2-20. All eight plans passed the pose checks. Capture and localization are in progress. No result is accepted.

## Scope and controls

- Four pairs of 100 queries per method, 800 requested images. The unused archived routes are Top, Bottom, Left, Right and Side. Small U and Big U are outside the seven-route archive. This excludes 28 of the full 36 SIFT batches including PIVOT, and all SuperPoint and native-style control batches.
- Both methods use the archived xyz-only lens centers and timestamps, forward endpoints and zero roll. The maximum paired center separation is 0 m. Both plans use the depth mask at the same centers. No pose estimate or query match is available to the planners. Ground truth for scoring comes from the renderer commands.
- SIFT uses 1,445 / 3,470 planner points and the fixed 444-image COLMAP reference on each map. PIVOT uses 30° / 20° half-cones, 30 optimization iterations and continuity weight 0.2. See each run’s `pivot_params.yaml`. Both methods use the same 640 × 480 PINHOLE camera with 90° horizontal FoV, fixed intrinsics, 12 px absolute pose threshold and ≥10 inliers.
- Ubuntu 18.04 VM, Intel Core i9-14900K, 30 logical CPUs, Mesa 20.0.8 llvmpipe, UnrealCV, CPU COLMAP ea40ef9. OpenBLAS 1, OpenMP 2, SIFT extraction 6 and matching 16 threads. No explicit random seed override or K tuning. One planning invocation, no timing repetitions.

## Reproduction

The selector ran from `fif` at `52568d38eaf2881bc43a2b6b009a9bbe9665e1dd`, the `centroid` revision, with the then-current tracked source edits preserved in [worktree.patch](../../act_map_exp/trace_actloc/patel-mid-diagonal-01/logs/worktree.patch). SHA-256 `9fc954e425ce5bcab710eeddf0e74454709628b7d06cdce97d598fc40d883d7b` matches the manifest. The patch covers FIF selector metadata and viewer edits. The Patel code and evaluator match the commit. PIVOT `pivot` at `846457438b02fbf178071168ba0ad5bd4a9f5265` had the existing deletion of `main.tex` and no planner changes. See the [binary and policy hashes](README.md#provenance).

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
run="$FIF_REPO/act_map_exp/trace_actloc/patel-mid-diagonal-01"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 SIFT_THREADS=16
.actloc/venv/bin/python fov_opt/experiment.py "$run" --pivot yaw-pitch --visibility depthmap --baselines patel_centroid_occ --patel-keyframes 5 --features sift --datasets r1_a30 r2_a20 --routes mid diagonal
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --plans-only --output "$run/report"
```

The selector requires a fresh run name. Use the recorded directory to inspect the existing plans. The shared translation was loaded, so there is no new xyz solve time. Planning and staging together took 7.676 s for both methods and both maps. Each standalone pointing total includes its core plus the shared prefilter once. Patel’s core includes retrieval and track filtering. Timing excludes setup, export, rendering and registration. Loading and indexing Patel’s map took 126.4 ms on R1 and 132.4 ms on R2 outside the timer. PIVOT has no corresponding isolated load time.

## Diagnostic attempts excluded from the comparison

The first two desktop engine launches crashed in Mesa before the first PNG. A single engine on private Xorg display :95 passed both reference pose checks. Strict capture stopped on uniform RGB at R1 Mid PIVOT frame 0 twice before a fresh full batch completed. Three R1 Mid Patel attempts stopped at frame 2 with uniform RGB. The first Diagonal attempt stopped because UnrealCV rejected a coordinate in scientific notation. Interrupted `capture-*` directories stay in place for diagnosis. The scoring stage requires all 100 queries. The integrated evaluator stops on uniform RGB. The legacy matrix also has a separate blind recovery protocol for failed images. Keep any decision about recovery explicit.

The Diagonal transport fix expands exponent notation to lossless decimal centimeters in `my_render_ue.py`. Four of 2,400 coordinate strings changed across the 800 commanded poses. All converted values round-trip to the original floats. The first completed Mid batch is unaffected. All three [capture tests](../../act_map_exp/trace_actloc/patel-mid-diagonal-01/logs/transport-tests.log) passed, including the original command and stop-on-uniform tests. The [transport patch](../../act_map_exp/trace_actloc/patel-mid-diagonal-01/logs/decimal-transport.patch) is additional to the planning manifest.

The first run used the original 0.3 s delay. On R1 Mid the correlation between the turn from the preceding pose and the reported rotation error was 0.992. The second image at a two-second delay correlated at 0.99984 with the **third** short-delay image. See the [timing check](../../act_map_exp/trace_actloc/patel-mid-diagonal-01/report/lag.txt). The short-delay images lagged the commands, so all of that run's localization results are excluded.

[Attempt 02](../../act_map_exp/trace_actloc/patel-mid-diagonal-02/logs/evaluation.log) used the original plans and two-second delay. Seven batches stopped at uniform images. A symlinked reference broke COLMAP's relative paths in the remaining batch. The spurious zero-registration output, generated database, lists and sparse output were moved to [diagnostics](../../act_map_exp/trace_actloc/patel-mid-diagonal-02/diagnostics/symlink). The original database, reference images and sparse model matched the initial copies byte for byte. Scoring with physical reference copies succeeded. Renderer synchronization tests still produced black frames, even when the viewport showed geometry. The display closed during a subsequent diagnostic. Attempt 02 contributes no comparison images or scores.

## Matched acquisition

[Run 03](../../act_map_exp/trace_actloc/patel-mid-diagonal-03) uses exact copies of the plans, pose ledgers and pointing timers from 01, with independent physical copies of the two reference workspaces. The checkout had advanced to FIF `6fc1a4eb27437133be256b7e7f236df93410d831` for evaluation. The intervening commit adds a FIF alias and selector metadata. It leaves Patel and the scoring code unchanged. See [local source differences](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/evaluation-source.patch). No additional planning took place.

A startup trial on port 9176 with a 128-bit llvmpipe vector width crashed before capture. A fresh stock renderer on display `:95`, port 9177, eight llvmpipe threads, passed [both reference checks](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/probe-9177.log) and [six camera checks](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/fresh-probe.log). No diagnostic PNG is used for evaluation. The [driver](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/matrix_pass.py) uses the seven-route matrix capture pattern with a two-second settle and exactly one UnrealCV lit PNG per commanded pose. It records uniform RGB separately, keeps all 100 requests in each denominator and makes no per-image retries or replacements. Each completed batch uses the same plan and calibration validators, native SIFT registration and error scorer. The strict capture check also runs on every batch free of uniform images.

The [replication commands](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/commands.sh) assume a fresh workspace prepared by [copy_plans.sh](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/copy_plans.sh) and the [private renderer](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/start_display_and_engine.sh). The display uses the Xorg dummy module staged in `/tmp/pc-display`. One renderer processes jobs in order 1, 0, 2, 3, 5, 4, 6, 7 from [jobs.json](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/jobs.json). One sequential SIFT worker can overlap capture of the next batch. The [event log](../../act_map_exp/trace_actloc/patel-mid-diagonal-03/logs/evaluation.log) measures capture through validation and localization from registration start through scoring. Feature extraction and matching times come from COLMAP. Per-stage totals can overlap across batches. Cold engine startup, probes, file staging and diagnostic attempts are excluded. No direct combined planning-to-score wall measurement was made across the restarts.
