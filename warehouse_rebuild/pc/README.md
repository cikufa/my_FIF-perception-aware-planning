# Point-cloud Fisher objectives at fixed camera centers

PC-Trace and PC-LogDet maximize soft-visible bearing Fisher information on the
saved PIVOT translation path. These are controlled soft-visibility adaptations
of the point-cloud Fisher baselines. FIF uses the exact camera visibility test
for its point-cloud reference. Its trajectory experiment optimizes a 4-DoF
position and yaw polynomial with dynamics, collision and information-potential
costs. Here the objective is a sum of per-waypoint traces or regularized
log-determinants. Regularization affects weakly observed directions, and summing
log-determinants weights waypoints differently from summing determinants.

## Mathematical conventions

The implementation follows FIF equations 10–15, available at
<https://arxiv.org/pdf/2008.03324>. Camera poses are camera-to-world. The bearing
measurement is `normalize(Rcw * (p - x))`. The perturbation is left multiplication
of `Twc` by a global SE(3) increment, with translation coordinates first. Its
Jacobian is

```
J = (I / range - pc * pc.T / range**3) * Rcw * [-I, skew(p_world)]
A = J.T * J / sigma**2
```

In particular, the skew matrix uses the world landmark position. Replacing it
with `p - x` changes the perturbation convention. Isotropic bearing noise makes
`A` independent of camera rotation at a fixed translation. Trace uses the exact
scalar `trace(A)` cache. LogDet caches the full 6 by 6 matrix. Neither PC method
uses PIVOT's additional distance heuristic.

Visibility is `sigmoid(ks * (c.dot(k) - cos(alpha)))`. The world rotation ascent
gradient uses `c.cross(k)`, with weight `trace(A)` or
`trace(solve(F + epsilon*I, A))`. A left rotation increment gives
`dc = delta.cross(c)`, hence `d(c.dot(k)) = delta.dot(c.cross(k))`.
The log-determinant differential is `trace(solve(F + epsilon*I, dF))`.
The planner converts the resulting world gradient to body coordinates for the
native update, which converts the step back to world coordinates before left
multiplication. LogDet uses Cholesky for its value and solves.
Linearity allows three solves against the three derivatives of F instead of a
solve for each point. No explicit inverse is formed. A failed factorization
stops with an error. There is no silent change to epsilon.

Defaults are sigma=1 and epsilon=1e-6. Both are configurable in plan.py. The
regularization is expressed in the global, translation-first coordinates. The
relative scale of translation, rotation, sigma and epsilon matters, particularly
in weak geometry. Trace also depends on the selected global coordinate origin.

## PIVOT integration and experiment choices

build.sh extracts PIVOT revision f2e154b515f500d005be5571b56b9a1fa3c22d01 into
`.actloc/pc`, applies pivot.patch, and builds a separate binary. It uses the
staged warehouse libraries. The sibling PIVOT checkout and its original binary
are preserved. With PC_METHOD unset the patched code calls the native optimizer.

On the R1 Mid path, running the comparison binary with PC_METHOD unset produced
byte-identical standard and Unreal pose ledgers and retained landmark indices to
the installed native planner. Both binaries wrote the same timing column names.

The comparison mode uses native SO(3) updates, adaptive step clipping, fixed
endpoints, point selection and depth-map occlusion filtering. It adds the six
octahedral candidate directions and three starts from PIVOT's single-pose code
to all three trajectory objectives. Candidate ranking, best-iterate selection,
restart selection and stopping use each method's own objective. A waypoint
stops updating after three changes below relative tolerance 1e-9. A maximum of
30 iterations per start is inherited from the warehouse configuration.

This multistart trajectory mode is an explicit comparison adaptation. The native
trajectory optimizer had one initialization and no objective stopping test.
Trace gradients are normalized by the sum of cached traces, LogDet by six,
and PIVOT by point count. They share native step limits and adaptation.

The primary comparison requires lambda=0 and one constant FoV stage. The
planner cone half-angle is 30° for R1 and 20° for R2. All images use the
reference calibration at 640 × 480 with a 90° horizontal FoV. Settings
are recorded per batch. Native PIVOT has no mechanical yaw/pitch or rate bound
in this SO(3) path. The comparison therefore adds no actuator constraint.
Export assigns a common zero-roll convention to the optimized optical axes,
and preserves the input double precision timestamps and camera centers.

## Build and validate

Run from the repository root on the configured warehouse VM.

```bash
bash warehouse_rebuild/pc/build.sh
g++ -std=gnu++14 -O2 -isystem ../tools/bionic-root/usr/include/eigen3 \
  warehouse_rebuild/pc/test_objective.cpp -o .actloc/pc/test_objective
.actloc/pc/test_objective
.actloc/venv/bin/python warehouse_rebuild/pc/test_capture.py
```

The objective checks compare the global bearing Jacobian with independent
measurement finite differences, compare camera rotations, check trace/logdet
against full matrix calculations, and check left and right SO(3) gradients.
Empty, repeated and collinear configurations are covered. The capture check
executes both the current script and the script from 6b586f0 with an instrumented
client and compares every command, saved PNG, calibration row and ground-truth
row. It also checks that strict mode saves a uniform frame once and stops.

## Plan, capture and localize

Choose a fresh output directory. Planning uses the existing matrix only as a
source of frozen landmarks, settings, references and translation paths. For new
experiments use the integrated selector, which supports independent SIFT and
SuperPoint evaluation of the same plans:

```bash
.actloc/venv/bin/python fov_opt/experiment.py "$run" --pivot multistart \
  --baselines pc_trace pc_logdet --planning-feature sift \
  --features sift superpoint --dry-run
```

See the [shared experiment selector](../../comparisons/README.md#selecting-an-experiment)
for the evaluation commands. The following standalone planner reproduces the
historical SIFT-only configuration.

```bash
.actloc/venv/bin/python warehouse_rebuild/pc/plan.py \
  act_map_exp/trace_actloc/pc-new --routes mid --sigma 1 --epsilon 1e-6 --starts 3
.actloc/venv/bin/python warehouse_rebuild/pc/audit.py \
  act_map_exp/trace_actloc/pc-new act_map_exp/trace_actloc/pc-new/report
```

Start one renderer using the existing warehouse runbook. Pass its port to the
evaluator. The evaluator connects to that process and processes batches in order.
It never starts or restarts an engine. Capture uses the original ordered location,
rotation and PNG commands. The default delay is the original 0.3 seconds. Use
`--sleep 2` to reproduce the settle delay used in the interrupted pilot.

```bash
bash warehouse_rebuild/pc/evaluate.sh act_map_exp/trace_actloc/pc-new --port 9000
.actloc/venv/bin/python warehouse_rebuild/pc/audit.py \
  act_map_exp/trace_actloc/pc-new act_map_exp/trace_actloc/pc-new/report --localization
.actloc/venv/bin/python fov_opt/compare_baselines.py \
  act_map_exp/trace_actloc/pc-new --baselines pc_trace pc_logdet \
  --output act_map_exp/trace_actloc/pc-new/report
```

A uniform frame stops capture immediately and remains available in the failed
capture directory. No frame is silently replaced. Existing captures are checked
before registration. The original reference-based SIFT feature extraction,
matching, fixed-model registration, calibration and scoring code are reused.
The localization scripts were not modified for the Fisher objectives.

The standalone comparison CLI is also committed on main. Omit --baselines or
pass --baselines all to include available methods. Additional run roots may be
supplied to include ActLoc or FIF plans. --plans-only works before localization.
Older runs use --pivot optimized_depthmap. It rejects duplicate methods or
mismatched timestamps/centers. Runtime boundaries in older metadata differ and
must be considered when combining runs.

## Saved pilot and limitations

The interrupted pilot is `act_map_exp/trace_actloc/pc-mid`. It contains 100 Mid
samples on each map for each objective. It is incomplete and contains selectively
recaptured images from the previous worker. Preserve it as diagnostic evidence.
Use a fresh run for a comparison with the corrected single-capture procedure.
No final localization or recall claims can be made from this pilot.

results/plans.npz and audit.json preserve the plans, waypoint scores and hashes.
The maximum scaled score difference in the independent camera-frame audit was
5.44e-7, with matching hard FoV counts for all 600 waypoints. Maximum scaled SO(3)
gradient differences were 5.07e-9 for Trace and 3.82e-7 for LogDet. The global
Jacobian and rotation-invariance checks were below 3e-10.

Initial optimization times, including all starts, were 22.54/22.55/75.88 ms
for PIVOT/Trace/LogDet on R1 and 50.68/49.95/162.70 ms on R2. Initial cache
construction took 0.48/1.09/1.69 ms on R1 and 1.08/2.44/5.13 ms on R2.
Occlusion filtering took approximately 10 ms and 24 ms respectively. These are
single measurements. The complete planner invocation, including model and depth
loading, is separately recorded in settings.json process_s, approximately
3.1 seconds per pilot batch. Native total_measured_ms covers occlusion filtering,
objective-cache construction, candidate ranking and optimization across all starts.

The fresh run is `act_map_exp/trace_actloc/pc-mid-sequential`. Ten timed repeats
per batch, after one warm-up in each planner process, are recorded in
[timings.csv](results/sequential/timings.csv). Each repeat checks the original
per-waypoint scores, winning starts, evaluations and retained landmark indices
byte for byte, and compares the optical axes numerically. Run the benchmark on
this VM with the following command.

```bash
taskset -c 20 env OPENBLAS_NUM_THREADS=1 .actloc/venv/bin/python \
  warehouse_rebuild/pc/benchmark.py act_map_exp/trace_actloc/pc-mid-sequential \
  warehouse_rebuild/pc/results/sequential/timings.csv --repeats 10
```

### Mid route planning measurements

Each row covers 100 poses. Times are per-stage medians in milliseconds over ten
repeats. Preprocessing includes occlusion filtering and cache construction.
Optimization includes ranking all six candidates and running three starts.
The final two columns give the mean number of retained landmarks inside the
planner cone and the mean change in optical axis between successive poses.
The [planning CSV](results/sequential/planning.csv) also contains the full
single-invocation wall time and maximum and total angular motion.

| Map | Objective | Preprocess ms | Cache ms | Optimize ms | Total ms | Visible | Step ° |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| R1-a30 | PIVOT | 12.15 | 0.55 | 25.79 | 37.96 | 84.29 | 5.46 |
| R1-a30 | PC-Trace | 11.42 | 1.07 | 23.06 | 34.47 | 79.87 | 6.31 |
| R1-a30 | PC-LogDet | 13.60 | 1.92 | 126.34 | 139.96 | 78.02 | 12.61 |
| R2-a20 | PIVOT | 27.91 | 1.13 | 53.95 | 82.26 | 97.35 | 13.58 |
| R2-a20 | PC-Trace | 30.32 | 2.69 | 56.43 | 86.59 | 89.36 | 15.31 |
| R2-a20 | PC-LogDet | 34.14 | 6.22 | 278.81 | 312.91 | 78.09 | 16.06 |

The timed planner process used one virtual CPU and a resident depth map while
the single-instance renderer was active. Each total is the median of the ten
per-trial totals. The fixed-path plan archive for the fresh run is byte-identical
to the pilot's [plans.npz](results/plans.npz).

Rendering diagnosis and the bounded reproduction results are recorded in
[RENDER_DIAGNOSIS.md](RENDER_DIAGNOSIS.md).
