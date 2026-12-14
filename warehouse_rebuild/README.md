# PIVOT/FIF warehouse reproduction

Start with the [PIVOT, ActLoc and FIF evaluation guide](localization/README.md) for the full pipeline, flowcharts, data provenance and [fairness decisions](localization/README.md#10-fairness-decisions). Open the [localization viewer](viewer/README.md) to compare frames or see the [seven-route experiment](actloc/matrix/README.md) for the protocol and saved results.

The [ActLoc baseline](actloc/README.md) runs the released checkpoint on PIVOT's fixed camera path and compares both methods with the same renderer and COLMAP reference. See the [paired pilot and limitations](actloc/VALIDATION.md).

Pitch extension: see [POLYNOMIAL_PITCH.md](POLYNOMIAL_PITCH.md) for the `poly-yaw-pitch` branch, model, inputs/outputs and run commands.

For the complete step-by-step guide, inputs/outputs, individual stages, method and trajectory selection, host fallback, troubleshooting, and rebuild commands, open [RUNBOOK.md](RUNBOOK.md). This README is the short startup reference.

The [historical command review](HISTORICAL_COMMAND_REVIEW.md) records differences between the supplied old command history and this reconstruction. Exact equivalence to historical final results remains unresolved for optimizer parameters, route selection, and initialization.

The VM is Ubuntu 18.04.6 amd64. The source checkouts are siblings under `~/fov_ws`. The catkin workspace is `~/fov/FIF_ws`, with `src/rpg_information_field` pointing to the FIF checkout. Builds, archives, and SQLite databases live on the guest’s ext4 filesystem.

The workspace uses signed Bionic and ROS packages staged under `~/fov_ws/tools/bionic-root`. The `warehouse-bionic` launcher makes those packages available to commands in the guest. This kept the build moving while the system sudo dialog waited for authentication. The original Isaac application runs directly on the desktop as the guest user.

- FIF `6b586f059c7b19ca3d16d2f00fb366bd0ccaa32d` and PIVOT `f4f8f0844d2c0116f3f589b8b1987f94765f1588`.
- Melodic, catkin_tools 0.6.1, CMake 3.22.6, GCC 7.5, Ceres 1.14.0, ROS OMPL 1.4.2, OpenCV 3.2, and Protobuf 3.0. The standalone COLMAP build is `ea40ef9aecf98eec7e14bd6eeedd2a5381c6b46b` (the upstream 3.7 tag, whose executable reports 3.8). It uses CPU SIFT. See `~/fov_ws/warehouse_assets/build-versions.txt`, `logs/bionic-packages.tsv`, `logs/python3-versions.txt`, and `~/fov/FIF_ws/dependencies-locked.yaml`.
- [FIF patch](workspace.patch) and [PIVOT CMake patch](pivot-cmake.patch) are relative to the pinned checkouts. The original FIF ZIP and extracted download were verified against each other and used as provenance.
- Original asset files are under `~/fov_ws/warehouse_assets/archives`. The three hashes are in `~/fov_ws/warehouse_assets/SHA256SUMS`. Layouts and the shipped UnrealCV ini are beside that file. Read-only SQLite checks and a coordinate multiset comparison confirmed that the 1,445 and 3,470 planner landmarks are exact subsets of the released fixed models, which contain 1,462 and 3,504 points respectively. Run preparation uses the exact planner subset for PIVOT and copies the unmodified reference model and database for registration. See `logs/warehouse-landmark-correspondence.log`.
- Both reference camera calibrations are PINHOLE, 640×480, `fx=fy=320`, `cx=320`, `cy=240`, and 90° horizontal FoV. The PIVOT optimizer uses 30° or 20° half-angle as specified in §V-C. [FIF paper](https://arxiv.org/pdf/2008.03324) · [PIVOT paper](https://arxiv.org/pdf/2609.19510)

## Verified smoke test

The r1_a30 warehouse_mid run completed planning, pointing optimization, rendering, fixed-model registration, and analysis.

| Method | Registered | Failed | Mean translation | Mean rotation |
|---|---:|---:|---:|---:|
| No Info | 2/5 | 3 (60%) | 0.0534 m | 0.303° |
| PIVOT | 2/5 | 3 (60%) | 0.0510 m | 0.235° |

Both methods used 100 identical sampled timestamps and translations that agree within 1.9 µm. The 99 sampled ESDF clearances were at least 1.9998 m. PIVOT recorded `prefilter_backend=depthmap`, and all 444 reference poses stayed fixed in both registered models.

The first pass contained a transient black frame. The table uses the rerun with the two-second settling time for both methods. The known-view probe from the first pass separately validated RGB, depth and pose conventions. The full 100-query protocols are staged for rerun.

[Final run](/home/vboxuser/fov_ws/runs/r1_a30-smoke-20261209T022055Z) · [Query summary](/home/vboxuser/fov_ws/runs/r1_a30-smoke-20261209T022055Z/query_summary.csv) · [Known-view RGB and depth](/home/vboxuser/fov_ws/runs/r1_a30-smoke-20261209T020257Z/renderer_probe)

## Start the renderer

From a desktop terminal, start the packaged UE 4.20.3 application. The stock guest software driver tops out at OpenGL 3.3 and the default launch reports `OpenGL 4.3 not supported by driver`. The guest launch below was verified through UnrealCV with two distinct RGB and depth captures and by registering the captures against the fixed reference model. The historical NVIDIA driver and CUDA packages were unnecessary for this guest.

```bash
source "$HOME/fov_ws/warehouse.env"
source "$FIF_ASSETS/renderer.env"
cd "$FIF_RENDERER"
grep -E '^(Port|Width|Height|FOV)=' IsaacSimProject/Binaries/Linux/unrealcv.ini
LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=4.3 MESA_GLSL_VERSION_OVERRIDE=430 \
  ./IsaacSimProject.sh -WINDOWED -opengl4 -stdout 2>&1 \
  | tee "$FIF_ASSETS/logs/renderer-desktop.log"
```

Use the shipped 9000 port and camera settings for both datasets. For a host-rendered fallback, start the identical package on a guest-reachable Linux host and export `UNREALCV_HOST` and, if needed, `UNREALCV_PORT` in the evaluation terminal. Run `probe_renderer.py` first to confirm the actual image transfer and calibration. Host rendering was unnecessary for the verified guest probe.

## Start ROS and the planners

In one fresh terminal:

```bash
source "$HOME/fov_ws/warehouse.env"
export ROS_HOME="$FIF_ASSETS/ros-home" ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
"$HOME/fov_ws/tools/warehouse-bionic" bash -c 'source /opt/ros/melodic/setup.bash; exec roscore'
```

In a second:

```bash
source "$HOME/fov_ws/warehouse.env"
export ROS_HOME="$FIF_ASSETS/ros-home" ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
"$HOME/fov_ws/tools/warehouse-bionic" bash -c '
  source /opt/ros/melodic/setup.bash
  source "$FIF_CATKIN/devel/setup.bash"
  cd "$FIF_REPO/act_map_exp/scripts/traj_opt"
  bash launch_quad_opt_gp_info_warehouse.sh > "$FIF_ASSETS/logs/gp-info.log" 2>&1 &
  bash launch_quad_opt_gp_trace_warehouse.sh > "$FIF_ASSETS/logs/gp-trace.log" 2>&1 &
  bash launch_quad_opt_quadratic_info_warehouse.sh > "$FIF_ASSETS/logs/quad-info.log" 2>&1 &
  bash launch_quad_opt_quadratic_trace_warehouse.sh > "$FIF_ASSETS/logs/quad-trace.log" 2>&1 &
  wait
'
```

The five-query smoke needs only the GPInfo node. The full comparison uses all four. Each run loads the shared Voxblox ESDF and dataset-specific FIF layers. The map load can also be invoked directly inside `warehouse-bionic` after sourcing the ROS and catkin setup files. The standalone PIVOT build has the required depthmap visibility reader; its optional Voxblox ESDF ray filter is disabled. ROS planner ESDF collision checking is available and was used.

```bash
bash "$FIF_HANDOFF/load_map.sh" r1_a30 full
bash "$FIF_HANDOFF/load_map.sh" r2_a20 full
```

## Repeat the experiment

In a third fresh terminal, run the applicable command while the renderer and ROS nodes are up. The run script uses a separate Python 3 virtual environment for rendering and evaluation. Its `plan` mode runs the polynomial planner and PIVOT, and `evaluate` mode renders, registers, and analyzes an existing planned run. `analyze` repeats the analysis from stored pose errors. `all` runs the complete workflow.

```bash
source "$HOME/fov_ws/warehouse.env"
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-smoke-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" all
```

For the full paper protocol, run the two datasets sequentially. Each run writes a distinct output tree and uses the same reference model within its dataset.

```bash
source "$HOME/fov_ws/warehouse.env"
runner="$HOME/fov_ws/tools/warehouse-bionic"
for dataset in r1_a30 r2_a20; do
  run="$HOME/fov_ws/runs/${dataset}-full-$(date -u +%Y%m%dT%H%M%SZ)"
  "$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" full "$run" all || break
done
```

The smoke uses the 10 s `warehouse_mid` xyz-only translation for the No Info and PIVOT pointings. The full runs use the seven trajectories and the separately planned No Info, PC-D/T, GP-D/T, and Quad-D/T baselines. The fixed trajectory PIVOT run uses the fork’s corrected smoothness setting (effective λ = 0.10) and the dataset-specific target angle. `logs/backends.log` records the verified `depthmap` backend. The configured optimizer parameters and trajectory catalogue are copied into each run. Both methods wait two seconds after each camera move. A uniform capture triggers one retry at the same pose and still counts as one requested query. Any reported wall-clock times are measurements from this VM.

The output tree includes `query_summary.csv`, method-specific `pose_errors.txt` and `registered_poses_ue.txt`, query RGB frames under each `rendering/images`, PIVOT timing and visibility metadata, and the fork’s analysis products. Each unregistered query carries a `NaN` translation and rotation error. The path in `~/fov_ws/warehouse_assets/initial-smoke-run-path.txt` contains `renderer_probe` with the real RGB/depth frames and known-pose registration. `~/fov_ws/warehouse_assets/offline-run-path.txt` points to independent tests using archived RGB reference images from both maps.
