# PIVOT localization viewer

The [evaluation guide](../localization/README.md) explains where each frame and score came from, which comparisons share camera positions and [which controls are still needed](../localization/README.md#10-fairness-decisions).

[Open the viewer in the warehouse VM](http://127.0.0.1:8501). If it is stopped, run the following from the repository root. The setup script uses uv to create an isolated Python 3.10 environment. It is already installed on the development VM.

```bash
bash warehouse_rebuild/viewer/setup.sh
bash warehouse_rebuild/viewer/run.sh
```

The server listens on loopback only. A browser on another computer can use a local SSH forward to port 8501 on the VM if SSH is available. To use another local port set `VIEWER_PORT`. Set `VIEWER_PYTHON` to use another Python with the packages in [requirements.txt](requirements.txt).

## What to look at first

![The frame inspector at Mid, R1, SuperPoint, sample 24. PIVOT Depth and ActLoc Multi pass. FIF GP-D returns a pose 43.08 m away.](inspector.png)

1. Start on **Mid / R1 / SuperPoint**. The colored buttons toggle individual PIVOT, ActLoc and FIF variants. Choose **Compare both** in the sidebar to put SIFT and SuperPoint on screen together. Set the threshold before interpreting the counts.
2. In **Frame inspector**, select **Methods disagree**. Click or drag on a strip or error chart, use the arrow keys after focusing the viewer, or play the filtered sequence. The filter controls stepping and playback. You can still jump to any frame manually. Click a camera image to enlarge or save the full PNG or archived preview. Each title shows the method, pipeline and registration outcome.
3. **Head-to-head** aligns two series by timestamp on the selected map. Inspect samples where only one method passes or pool every shared route. The distributions show one error at a time. The pass rates require both limits. You can restrict the comparison to joint registrations, nonempty ActLoc crops or frames with two usable original images. Each restriction changes the denominator.
4. **Benchmarks** shows route heatmaps, common-route totals and downloadable measurements. When FIF is selected alongside PIVOT and ActLoc, a separate table preserves the fixed-center totals across seven routes. Blank cells have no applicable measurement. **3D trajectories** shows landmark clouds, planned camera frustums and registered camera centers. Toggle distant estimates to see gross errors. The second chart shows the angle between consecutive pointing directions.
5. **Run status** shows the source, capture counts and completed evaluations. Refresh results to pick up more checked batches in a running experiment.

## Interpretation

- Pass requires both errors strictly below the selected limits. Outside means a pose was returned but failed at least one limit. Miss means no registered pose. Unscored samples stay separate. A frame marked **Uniform RGB** failed at capture time. The original run counts it as a miss. **Recaptured** uses the first nonuniform image at the identical requested pose and retains all other measurements. Use **Original uniform RGB** in the player to step through the affected timestamps in either version.
- The four [main methods](../actloc/matrix/README.md) share camera centers. FIF GP-D and GP-D + pitch have separate optimized paths on Mid / R1. The viewer reports their separation from the other cameras. Both use frozen SIFT plans, even under SuperPoint evaluation. They provide a comparison of whole trajectories. They cannot isolate pointing quality.
- The projected dots use the planned pose, shared planner landmarks and 640×480 pinhole intrinsics. They include occluded points. They are geometric projections, independent of feature matches. The displayed SuperPoint counts refer to detected features, distinct 2D–3D correspondences and PnP inliers. The ActLoc heatmap shows the released network's scores before the motion penalty. An empty crop has no prediction.
- Camera coordinates are in the warehouse world frame. Yaw is measured from +X toward +Y. Positive pitch points up. The 2D map depicts horizontal pointing. In cross-feature mode the first enabled pipeline supplies the background cloud. The 3D plot supports both clouds.

## Data and tests

The default root is `act_map_exp/trace_actloc/matrix`. Set `PIVOT_MATRIX` to the absolute path of a different matrix before launching. The app uses that experiment alone while the directory exists. If it is absent the viewer reads the tracked [plans](../actloc/matrix/plans.npz) and [results](../actloc/matrix/results/) with all available measurements, predicted heatmaps and trajectories. The archive includes 320×240 WebP previews for every timestamp and identifies them on screen. Full-resolution query PNGs remain in the VM's run directories. All measurements use 640×480 captures. A preview is for visual inspection only. It cannot reproduce the feature extraction or the pose estimate.

[previews.py](previews.py) builds one ZIP per route from the checked captures. FIF shares the same images across its two feature pipelines. All uniform frames in this experiment have identical bytes, so each pack needs only one copy for original-mode playback. The builder checks this invariant. To regenerate the previews after finalizing the experiment, run the following from the repository root with the desired run selected by `PIVOT_MATRIX`.

```bash
.actloc/viewer_env/bin/python warehouse_rebuild/viewer/previews.py warehouse_rebuild/actloc/matrix/results/previews
```

You can optionally set `PIVOT_EXTRA_RUNS` to a colon-separated list of native SIFT runs prepared with the warehouse scripts. These need a `trajopt_pipeline.yaml` and `traj_opt/warehouse_ROUTE/warehouse_ROUTE_METHOD/stamped_Twc.txt`. Use distinct run directory names. Only evaluated methods with `pose_errors.txt` supply scores. Native subsamples follow the warehouse integer spacing rule. The time-aligned view joins on timestamps even for different sample counts.

The viewer only publishes selected numbered query PNGs or previews in its ignored `static/` directory using hard links, copies or on-demand extraction. Leave this directory for the viewer alone. You may clear it with the server stopped to release cached links. Do not modify the linked images. No renderer, ROS node or model is required for browsing.

```bash
.actloc/viewer_env/bin/python warehouse_rebuild/viewer/test_viewer.py -v
```
