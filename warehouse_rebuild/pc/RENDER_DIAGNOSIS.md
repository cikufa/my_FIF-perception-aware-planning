# Rendering diagnosis on 15 December 2026

The interrupted run launched six software-rendered Unreal instances. Original
capture counts of uniform black frames were 0/0/28 on R1 and 6/5/31 on R2 for
PIVOT/PC-Trace/PC-LogDet respectively, out of 100 frames per batch. A valid PNG
and an accepted camera command do not establish that a valid scene was rendered.

## Bounded reproduction

A single renderer reproduced the saved camera poses using the command sequence
from 6b586f0. The only change to the archived script was its connection port,
from 9000 to 9160. Camera coordinates, angle rounding, calibration, PNG request,
and ground-truth computation were preserved.

| Diagnostic | Observed result |
| --- | --- |
| Single instance, five selected views, including LogDet 28 and 95 | All five contained scene detail, reported poses matched commands |
| Mapped/unmapped/remapped window, two captures in each state | All six contained scene detail |
| Archived 6b586f0 script, R1 LogDet frames 70–84, one capture per pose | All 15 valid, including ten frames black in the interrupted run |
| Six concurrent instances, each at frames 74, 75 and 95 | At frame 95, ports 9164 and 9165 returned black, the other four returned scene detail |
| Corrected capture script, same consecutive 15 poses on one renderer | All 15 valid, calibration and ground-truth files byte-identical to archived-script run |

The concurrency test used exactly the same requested pose for all six instances.
All six reported `-999.994 -5029.606 200.766 1.500 48.350 -0.000` at frame 95.
The pixel extrema were `(0,0)` in every channel on two instances. Others had
normal spatial variation. Representative PNGs and the complete per-frame JSON
records are in results/render_diagnosis.

This reproduces a rendering failure in the multi-instance setup without changing
the camera geometry. It does not identify the exact Unreal/Mesa internal fault.
Resource pressure, render state and scene loading remain possible mechanisms.
The window-unmapping experiment did not reproduce the failure. There is no
basis to claim a change to the optimizer or camera calibration will fix it.

## Correction

The PC evaluator now attaches to one existing renderer, as the original warehouse
workflow did. It does not launch engines, run concurrent capture workers, restart
processes, revisit camera poses, or replace individual images. Its stages remain
capture, SIFT extraction, matching, fixed-reference registration and scoring.
Localization code and estimator options were left unchanged in this correction.

my_render_ue.py again sends one PNG request per pose. Coordinates use the original
string representation and angles retain the original rounding to 0.01 degrees.
The default settle delay remains 0.3 seconds. Optional --fail-on-uniform saves
the actual frame and calibration/ground truth, then stops immediately. This is
enabled by the PC evaluator. No retries take place. Without that flag, the script
preserves the original behavior of keeping the requested frame.

The preservation test compares the actual command list and all output files
against execution of the archived 6b586f0 script with an instrumented client.
Both tests pass, including the strict uniform-frame stop case.

## Diagnostic environment

After reboot, the normal desktop X display was absent. A diagnostic Xorg display
with the dummy driver was launched at :92. Its software renderer was the same
system Mesa 20.0.8 / LLVM 10 llvmpipe used by the interrupted run. The X server
and diagnostic engines used temporary files and private ports. No system packages
were installed and no global renderer or desktop configuration was changed.
The temporary diagnostic processes were stopped after verification.

The interrupted pc-mid captures and partial COLMAP databases are preserved.
Some images in that run were selectively recaptured by the previous worker.
They should remain diagnostic artifacts. A fresh run is required for a comparison
using the corrected capture procedure. Full localization was not restarted during
this diagnosis.

## Single-instance full-route check

In the fresh `pc-mid-sequential` run, the first engine exited with SIGSEGV when
moving to the first R1 PIVOT pose. Its crash stack starts in Mesa's
`swrast_dri.so` during UE's OpenGL indexed mesh draw. It produced no query PNG.
A single llvmpipe instance with `RENDER_THREADS=0` passed that pose and returned
91 nonuniform PNGs. At zero-based frame 91 it returned a 640 × 480 PNG with
zero in every RGB channel and 255 in alpha. Strict capture saved it and stopped.

The commands below give the settings and output root used in this run.
Planning requires a fresh directory. The renderer command ran in its own
terminal using the diagnostic Xorg display described above.

```bash
run=act_map_exp/trace_actloc/pc-mid-sequential
.actloc/venv/bin/python warehouse_rebuild/pc/plan.py "$run" \
  --routes mid --sigma 1 --epsilon 1e-6 --starts 3
DISPLAY=:92 XAUTHORITY=/tmp/pc-display-no-auth RENDER_THREADS=0 \
  bash warehouse_rebuild/actloc/matrix/renderer.sh "$run" 9160
```

```bash
run=act_map_exp/trace_actloc/pc-mid-sequential
SIFT_THREADS=16 bash warehouse_rebuild/pc/evaluate.sh "$run" --port 9160 --sleep 0.3
.actloc/venv/bin/python warehouse_rebuild/pc/audit.py "$run" "$run/report"
.actloc/venv/bin/python fov_opt/compare_baselines.py "$run" --plans-only \
  --baselines pc_trace pc_logdet --output "$run/report"
```

While the camera remained at that pose, the engine reported the requested
Unreal coordinates and rotation to its reporting precision. The viewport
contained the warehouse, and a depth query contained geometry spanning 0.164
to 42.188 in the returned depth units. After resizing the viewport for this
diagnostic, its RGB correlation with the earlier valid PNG at the exact pose
was 0.9905. The original black lit PNG was retained. The diagnostic viewport
is in `pc-mid-sequential/logs/r1-pivot-00091-viewport.png`.

The shipped binary's `UGTCaptureComponent::CapturePng` reads the offscreen
render target with `FRenderTarget::ReadPixels`. The readable UnrealCV 0.3.10
source also shows that path. The observations isolate a failure in the lit
image delivered for this query. They do not identify the internal cause or
establish that the earlier Mesa crash caused the black frame. A single renderer
reduces concurrency and still exhibits the failure.
