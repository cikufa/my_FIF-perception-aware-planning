# PIVOT and FIF warehouse localization: complete runbook

Pitch extension: see [POLYNOMIAL_PITCH.md](POLYNOMIAL_PITCH.md) for the `poly-yaw-pitch` branch, model, inputs/outputs and run commands.

This document describes the rebuilt workspace in this Ubuntu 18.04.6 VM. Commands use the existing files under `/home/vboxuser`; start from a fresh Bash terminal as `vboxuser`. The verified experiment is the polynomial trajectory workflow for PIVOT §V-C. The fork also contains RRT entrypoints, which are separate experiments.

## Quick reference: the commands you actually run

**Start the three services below once, then use `run_protocol.sh` to run the experiment.** It calls map loading, FIF planning, PIVOT, rendering, COLMAP and analysis for you. All commands run in the VM. Keep each service terminal open; start only one renderer/master/server set.

### Terminal 1 — start the warehouse

**Input:** original warehouse package and shipped UnrealCV ini. **Output:** warehouse renderer listening on port 9000; RGB/depth available to the evaluation scripts.

```bash
source ~/fov_ws/warehouse.env
source "$FIF_ASSETS/renderer.env"
cd "$FIF_RENDERER"
LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=4.3 MESA_GLSL_VERSION_OVERRIDE=430 \
  ./IsaacSimProject.sh -WINDOWED -opengl4
```

Run this from the VM desktop and wait for the warehouse to finish loading.

### Terminal 2 — start ROS

**Input:** staged Melodic environment. **Output:** ROS master at `127.0.0.1:11311`.

```bash
source ~/fov_ws/warehouse.env
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
~/fov_ws/tools/warehouse-bionic bash -c '
  source /opt/ros/melodic/setup.bash
  exec roscore
'
```

### Terminal 3 — start FIF planning servers

**Input:** built FIF packages and warehouse launch configs. **Output:** four planner services; server logs in `$FIF_ASSETS/logs`. The experiment runner loads the selected maps into these servers.

```bash
source ~/fov_ws/warehouse.env
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
~/fov_ws/tools/warehouse-bionic bash -c '
  source /opt/ros/melodic/setup.bash
  source "$FIF_CATKIN/devel/setup.bash"
  cd "$FIF_REPO/act_map_exp/scripts/traj_opt"
  for type in gp_info gp_trace quadratic_info quadratic_trace; do
    bash "launch_quad_opt_${type}_warehouse.sh" > "$FIF_ASSETS/logs/${type}.log" 2>&1 &
  done
  wait
'
```

### Terminal 4 — run the experiment

**Input:** dataset ID, protocol, fresh output path; existing warehouse assets and planner/optimizer configs. **Output:** everything for this run beneath `$run`.

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
dataset=r1_a30                 # r1_a30 or r2_a20
protocol=smoke                 # smoke or full
run="$HOME/fov_ws/runs/${dataset}-${protocol}-$(date -u +%Y%m%dT%H%M%SZ)"
printf 'Save this run path: %s\n' "$run"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" "$protocol" "$run" all
cat "$run/query_summary.csv"
```

| Selection | What it runs |
|---|---|
| `smoke` | `warehouse_mid`; No Info copied from xyz-only + PIVOT; five queries per method |
| `full` | Seven configured routes; independently planned No Info, PC-D/T, GP-D/T, Quad-D/T + PIVOT; 100 queries per method/route |

For individual stages, **keep the same `dataset`, `protocol`, and absolute `run` path** and replace the final `all` argument:

| Script / final argument | Inputs | Outputs under `$run` |
|---|---|---|
| `run_protocol.sh ... plan` | Dataset ESDF/FIF layers, waypoints, landmarks, depth map, PIVOT parameters | Run configs + reference working copy; `traj_opt/` FIF poses; `traj_opt_xyz/` fixed path and `optimized_depthmap/` PIVOT poses; planning logs |
| `run_protocol.sh ... evaluate` | Planned run, live renderer, fixed reference working copy | `rendering/images/*.png`, intrinsics/ground-truth ledgers, COLMAP registrations, `pose_errors.txt`, `registered_poses_ue.txt`, summary and analysis |
| `run_protocol.sh ... analyze` | Existing query ledgers and pose-error files | Refreshed `query_summary.csv` and `analysis_outputs/`; no new rendering or registration |
| `prepare_run.py` (optional) | Fresh run path and custom route/method/query selections | Configs, landmark subset and reference copy; use before the runner for a custom experiment ([section 8](#8-select-trajectories-baselines-and-query-counts)) |

```bash
# Example: plan first, evaluate later, then regenerate plots.
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" "$protocol" "$run" plan
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" "$protocol" "$run" evaluate
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" "$protocol" "$run" analyze
```

That three-command example is an **alternative to `all` for a fresh run**. Do not run `plan` again on the completed run above. `evaluate` reruns rendering/registration; `analyze` reuses saved errors. In a new terminal, source `warehouse.env`, set `runner`, and restore the saved values of `dataset`, `protocol`, and `run`.

**Look here first:** `$run/query_summary.csv` for valid/total registrations, failure rate and mean errors; method folders' `pose_errors.txt` for every query (including `nan` failures); `rendering/images/` for RGBs; `$run/logs/` for stage failures. Translation errors are metres, rotation errors are degrees. The full comparison is configured but remains unrun. Historical parameter/route/initialization equivalence is discussed in [HISTORICAL_COMMAND_REVIEW.md](HISTORICAL_COMMAND_REVIEW.md).

## Contents

- [Quick reference: commands and inputs/outputs](#quick-reference-the-commands-you-actually-run)

1. [What runs where and what has been verified](#1-what-runs-where-and-what-has-been-verified)
2. [Directories, environments and versions](#2-directories-environments-and-versions)
3. [Datasets, calibration and fixed references](#3-datasets-calibration-and-fixed-references)
4. [Start the renderer and ROS](#4-start-the-renderer-and-ros)
5. [Repeat the complete smoke test](#5-repeat-the-complete-smoke-test)
6. [Run the full comparison](#6-run-the-full-comparison)
7. [Run individual stages](#7-run-individual-stages)
8. [Select trajectories, baselines and query counts](#8-select-trajectories-baselines-and-query-counts)
9. [Render, register and evaluate separately](#9-render-register-and-evaluate-separately)
10. [Read and validate the results](#10-read-and-validate-the-results)
11. [Coordinate conventions and comparison rules](#11-coordinate-conventions-and-comparison-rules)
12. [Optional host rendering](#12-optional-host-rendering)
13. [Troubleshooting and restarting](#13-troubleshooting-and-restarting)
14. [Rebuild executables and preserve provenance](#14-rebuild-executables-and-preserve-provenance)

## 1. What runs where and what has been verified

All stages of the acceptance test ran inside this VM. Host rendering is optional and has not been tested across the host/guest boundary.

| Stage | Inputs | Outputs | Runtime |
|---|---|---|---|
| FIF translation planning | Waypoints, polynomial settings, common Voxblox ESDF | Sampled xyz-only camera trajectory | ROS Melodic/C++ in VM |
| FIF baseline planning | Waypoints, ESDF, matching FIF layer or point cloud, selected objective | Independently planned pose trajectories | ROS Melodic/C++ in VM |
| PIVOT pointing | Fixed xyz-only trajectory, exact planner landmarks, visibility depth map, optimizer parameters | Same sampled translations with optimized camera rotations | Standalone C++ in VM |
| Rendering | Method-specific query poses, original packaged warehouse, reference calibration | RGB PNGs, ground-truth poses, camera intrinsics | UE 4.20.3 + UnrealCV in VM |
| Localization | Rendered RGBs, matching fixed COLMAP model/database | Estimated query poses and unregistered queries | CPU COLMAP in VM |
| Evaluation | Ground-truth and estimated poses for every requested query | Metre/degree errors, failure counts, tables and figures | Python 3 in VM |

The verified `r1_a30` smoke used `warehouse_mid`, 100 planned samples, and five rendered queries per method:

| Method | Registered / requested | Failed | Mean translation error of registered queries | Mean rotation error of registered queries |
|---|---:|---:|---:|---:|
| No Info | 2 / 5 | 3 (60%) | 0.0534084 m | 0.303451° |
| PIVOT | 2 / 5 | 3 (60%) | 0.0510380 m | 0.235496° |

These are a small acceptance test, with new VM timings. The full comparison has not been executed. Both datasets' assets and map loading were checked, and offline registration using archived reference images was exercised for both datasets.

Inspect the completed acceptance run without modifying it:

```bash
source ~/fov_ws/warehouse.env
verified_run=$(cat "$FIF_ASSETS/smoke-run-path.txt")
cat "$verified_run/query_summary.csv"
ls "$verified_run/logs"
```

One relevant distinction about Voxblox: **the ROS planners have working Voxblox support and load the released ESDF**. The standalone PIVOT executable was built with the FIF depth-map reader; its build reports that optional Voxblox ESDF ray filtering is disabled. This protocol deliberately uses `depthmap` visibility in PIVOT and ESDF collision checking in the planner. That optional standalone ray-filter capability is not needed for this protocol.

## 2. Directories, environments and versions

| Path | Purpose |
|---|---|
| `~/fov_ws/my_FIF-perception-aware-planning` | Authoritative FIF fork checkout used by experiments |
| `~/fov_ws/My_FoV_Optimization` | Authoritative PIVOT checkout |
| `~/fov/FIF_ws` | ROS catkin build/devel/log workspace |
| `~/fov/FIF_ws/src/rpg_information_field` | Symlink to the authoritative FIF checkout |
| `~/fov_ws/warehouse-py3` | Python 3.6 virtual environment; no Conda environment was created |
| `~/fov_ws/tools/bionic-root` | Locally staged signed Ubuntu/ROS packages |
| `~/fov_ws/tools/warehouse-bionic` | `proot` launcher exposing those packages to commands |
| `~/fov_ws/Manifold_cpp-release/manifold_test_trajectory` | Built PIVOT executable |
| `~/fov_ws/colmap-3.7-install/bin/colmap` | Compatible CPU COLMAP executable |
| `~/fov_ws/warehouse_assets` | Original archives, extracted assets, versions, shared logs |
| `~/fov_ws/runs` | New run directories on guest native Linux filesystem |
| `~/Downloads/my_FIF-perception-aware-planning-main/warehouse_rebuild` | This runbook, wrappers, checks and source patches |

`~/fov_ws/warehouse.env` exports `FIF_REPO`, `PIVOT_REPO`, `FIF_CATKIN`, `FIF_ASSETS`, `FIF_PY3`, `FIF_HANDOFF`, `FOV_MANIFOLD_BIN`, CPU COLMAP selection and plotting settings. Source it in every new terminal. It does not start ROS or activate Python.

For a ROS shell with Python 2 tools:

```bash
source ~/fov_ws/warehouse.env
~/fov_ws/tools/warehouse-bionic bash --noprofile --norc
source /opt/ros/melodic/setup.bash
source "$FIF_CATKIN/devel/setup.bash"
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
```

For Python 3 rendering/evaluation or PIVOT commands, activate the virtual environment **after** sourcing ROS when both are needed:

```bash
source "$FIF_PY3/bin/activate"
python --version
command -v colmap
```

Use `deactivate` before ROS package-management/build commands that expect Python 2. The compiled ROS nodes continue to use their configured interpreter/libraries. The main `run_protocol.sh` wrapper handles the environment order for experiment runs.

This package tree was staged without a system-wide sudo installation. A normal guest terminal cannot assume `/opt/ros/melodic` exists outside `warehouse-bionic`. The renderer runs directly on the desktop and does not need the launcher.

Working versions: GCC 7.5, CMake 3.22.6, ROS Melodic/roslaunch 1.14.13, catkin_tools 0.6.1, Eigen 3.3.4, Ceres 1.14.0, SuiteSparse 5.1.2, glog 0.3.5, gflags 2.2.1, Protobuf 3.0, OpenCV 3.2 and ROS OMPL 1.4.2. The COLMAP source is the upstream 3.7 tag at `ea40ef9aecf98eec7e14bd6eeedd2a5381c6b46b`; its executable identifies itself as 3.8. GPU SIFT is disabled. The renderer is the supplied Isaac 2019-era packaged application, UE 4.20.3.

Exact dependency/source records:

```bash
cat "$FIF_ASSETS/build-versions.txt"
cat "$FIF_CATKIN/dependencies-locked.yaml"
cat "$FIF_ASSETS/logs/python3-versions.txt"
```

## 3. Datasets, calibration and fixed references

Use underscore dataset IDs in commands. The paper's `r1-a30` corresponds to `r1_a30`.

| Dataset ID | Planner landmarks | PIVOT target half-angle | Matching reference directory |
|---|---:|---:|---|
| `r1_a30` | 1,445 | 30° | `act_map_exp/exp_data/warehouse_base_model_r1_a30` |
| `r2_a20` | 3,470 | 20° | `act_map_exp/exp_data/warehouse_base_model_r2_a20` |

Both datasets use the same original warehouse and the common `warehouse_voxblox/tsdf_esdf_max10.vxblx`. Each has its own landmark/view-direction files, matching FIF layers and fixed reference model/database. Each reference contains 444 registered images. The references contain 1,462 and 3,504 points respectively; the planner's 1,445/3,470 landmarks were verified as exact coordinate subsets. Run preparation preserves reference point IDs when constructing PIVOT's subset file.

Key inputs, relative to `$FIF_REPO/act_map_exp/exp_data`:

```text
warehouse_depth_and_landmarks/
  depthmap.proto
  warehouse_points3D_r1_a30.txt
  warehouse_points3D_r2_a20.txt
  warehouse_view_dirs_r1_a30.txt
  warehouse_view_dirs_r2_a20.txt
warehouse_voxblox/tsdf_esdf_max10.vxblx
warehouse_FIF/{gp_info,gp_trace,quad_info,quad_trace}_{r1_a30,r2_a20}/
warehouse_base_model_{r1_a30,r2_a20}/
  database.db
  images/
  sparse/0/{cameras,images,points3D}.bin
```

`depthmap.proto` here is the released serialized visibility map used at runtime. The corresponding Protobuf schema sources live in the source tree. FIF layer directories contain occupancy and method-specific serialized layers.

For both released reference cameras: `PINHOLE`, 640×480, `fx=fy=320`, `cx=320`, `cy=240`; horizontal FoV is 90°. **The 30°/20° planner/PIVOT half-angles do not replace the renderer's 90° horizontal FoV.** The preparation tool reads each reference calibration and generates `camera.env` and render arguments accordingly.

The archives and SHA-256 values are:

| Archive | SHA-256 |
|---|---|
| `warehouse_bin.zip` | `2b39e3421f045db15b3afb6820be5f4b3bd832b0ab599f05caebd92c973857a2` |
| `FIF_warehouse_data.tar.gz` | `a8849a14e48a3b62a1913f786387aa8afa3cb7ce19a042d61869519d7c128cfb` |
| `warehouse_base_colmap_models.tar.gz` | `876bc79319c38623fd6208654603375fbd0c62026dbd28f1e2cb43182453375b` |

Verify existing archives and wiring; these commands read/reuse the restored inputs:

```bash
source ~/fov_ws/warehouse.env
sha256sum -c "$FIF_ASSETS/SHA256SUMS"
bash "$FIF_HANDOFF/restore_assets.sh" all
readlink -f "$FIF_REPO/act_map_exp/exp_data/warehouse_voxblox"
```

The source URLs are `https://download.ifi.uzh.ch/rpg/web/datasets/FIF/` followed by the archive filename. Layout listings, original archive tests and extraction markers are under `$FIF_ASSETS`. Run preparation copies the reference into each run because registration writes databases, temporary files and output models beside it. Keep the original extracted references intact.

## 4. Start the renderer and ROS

Use separate terminals for the following long-running processes. Start one instance of each. Before starting duplicates, check existing processes with `pgrep -af 'IsaacSimProject|rosmaster|quad_traj_opt'`.

### Terminal A: original warehouse renderer

Use a terminal opened in the VM desktop session:

```bash
source ~/fov_ws/warehouse.env
source "$FIF_ASSETS/renderer.env"
cd "$FIF_RENDERER"
grep -E '^(Port|Width|Height|FOV)=' IsaacSimProject/Binaries/Linux/unrealcv.ini
LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=4.3 MESA_GLSL_VERSION_OVERRIDE=430 \
  ./IsaacSimProject.sh -WINDOWED -opengl4 -stdout -FullStdOutLogOutput \
  2>&1 | tee "$FIF_ASSETS/logs/renderer-desktop-$(date -u +%Y%m%dT%H%M%SZ).log"
```

Expected ini: port 9000, 640×480, FoV 90. Wait until the warehouse scene has loaded. This VM uses Mesa `llvmpipe` CPU rendering. The default launch failed its OpenGL 4.3 check; the settings above were validated with actual RGB/depth captures and localization. Do not install the historical NVIDIA/CUDA stack for the VirtualBox graphics device.

If launching from a tool terminal that has no inherited desktop credentials, the verified session used `DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority` before the renderer command. That authority path is session-dependent; use the current desktop's values after a reboot/login change.

### Terminal B: ROS master

```bash
source ~/fov_ws/warehouse.env
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
~/fov_ws/tools/warehouse-bionic bash -c '
  source /opt/ros/melodic/setup.bash
  exec roscore
'
```

### Terminal C: planning nodes

The following starts all four planner servers, which covers every baseline:

```bash
source ~/fov_ws/warehouse.env
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
~/fov_ws/tools/warehouse-bionic bash -c '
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

For only the stock smoke test, GPInfo alone is sufficient. In that case replace the four launch lines and `wait` with `exec bash launch_quad_opt_gp_info_warehouse.sh`.

To check ROS, enter the ROS shell from section 2 and run:

```bash
rosnode list
rosservice list | rg 'quad_traj_opt.*(load_esdf_map|load_act_map_layers|plan)'
```

Full-mode node names are `/quad_traj_opt_gp_info`, `/quad_traj_opt_gp_trace`, `/quad_traj_opt_quadratic_info`, `/quad_traj_opt_quadratic_trace`. `run_protocol.sh` loads the selected dataset before planning. To load explicitly from the ROS shell:

```bash
bash "$FIF_HANDOFF/load_map.sh" r1_a30 full
# Alternatively, load r2_a20 on the same nodes:
bash "$FIF_HANDOFF/load_map.sh" r2_a20 full
```

`smoke` as the second argument loads only GPInfo. The loader loads the common ESDF, clears old FIF layers, then loads matching new layers. Run datasets sequentially so another experiment does not change the maps during planning. Use one render/evaluation process at a time because UnrealCV camera state is shared.

## 5. Repeat the complete smoke test

After starting terminals A–C, use terminal D:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-smoke-$(date -u +%Y%m%dT%H%M%SZ)"
printf '%s\n' "$run"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" all
cat "$run/query_summary.csv"
```

Inputs: released r1 assets and reference, `warehouse_mid_xyz_only.yaml`, No Info settings, prepared PIVOT parameters. Outputs: a fresh run tree with trajectory, both methods' five query RGBs, fixed-model registrations, pose errors and analysis.

The smoke workflow copies the xyz-only No Info result into the baseline tree, then applies PIVOT to the original xyz-only result. That gives No Info and PIVOT the same sampled translations. It does not independently replan the smoke No Info trajectory.

The short trajectory is ten seconds, sampled at 0.1 s for 100 stored poses. Five query rows are selected evenly across the stored sequence: indices 0, 24, 49, 74, 99. The renderer numbers the selected images consecutively; image index alone is not the original trajectory sample index. Inspect `rendering/render_poses_subset.txt` and the ground-truth ledger for the correspondence.

For an r2 smoke change both dataset arguments and the output name:

```bash
run="$HOME/fov_ws/runs/r2_a20-smoke-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r2_a20 smoke "$run" all
```

The r2 smoke command is provided for your next run; the completed end-to-end acceptance test was r1.

## 6. Run the full comparison

Start all four nodes. Full mode selects seven polynomial trajectories and seven FIF baselines, then adds PIVOT on the xyz-only translation for each trajectory.

| Baseline ID in files/configs | Paper/display name | Planner node |
|---|---|---|
| `none` | No Info | `gp_info` |
| `pc_det` | PC-D | `gp_info`, direct point-cloud information |
| `pc_trace` | PC-T | `gp_info`, direct point-cloud information |
| `gp_det` | GP-D | `gp_info` |
| `gp_trace` | GP-T | `gp_trace` |
| `quad_det` | Quad-D | `quadratic_info` |
| `quad_trace` | Quad-T | `quadratic_trace` |
| optimized xyz-only `none` | PIVOT, sometimes labelled Ours/`optimized_path_yaw` in analysis | Standalone optimizer |

Trajectory IDs: `warehouse_top`, `warehouse_diagonal`, `warehouse_bottom`, `warehouse_left`, `warehouse_right`, `warehouse_mid`, `warehouse_side`.

Run one dataset:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-full-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 full "$run" all
```

Run both sequentially:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
for dataset in r1_a30 r2_a20; do
  run="$HOME/fov_ws/runs/${dataset}-full-$(date -u +%Y%m%dT%H%M%SZ)"
  "$runner" bash "$FIF_HANDOFF/run_protocol.sh" "$dataset" full "$run" all || break
done
```

Full mode requests up to 100 query poses per method/trajectory: 7 × 8 × 100 = 5,600 queries per dataset when every trajectory has at least 100 stored poses, or 11,200 across both datasets. The checker requires the configured count; it does not silently accept short or missing query sets. At the configured two-second settling delay alone, 5,600 queries take at least about 3.1 hours per dataset, with rendering, feature matching and planning adding time. This is an arithmetic lower bound, not a measured full-run duration.

Full FIF baselines optimize their own objectives and may produce different translations. PIVOT preserves the xyz-only translation; comparing its translations to every independently planned FIF path is not a required equality check.

## 7. Run individual stages

The wrapper syntax is:

```text
run_protocol.sh DATASET smoke|full RUN_DIRECTORY plan|evaluate|analyze|all
```

| Mode | Work performed | Required processes | Existing inputs |
|---|---|---|---|
| `plan` | Prepare run if new; load maps; plan xyz and baselines; optimize PIVOT | ROS master and relevant nodes | Source assets |
| `evaluate` | Render baselines and PIVOT; register; compute pose errors; check; analyze | Renderer | Prepared run and planned poses |
| `analyze` | Validate stored query/error accounting; regenerate summaries and plots | None of the long-running servers | Existing rendering ledgers, registrations and pose-error files |
| `all` | `plan` then `evaluate` | ROS and renderer | Source assets |

The wrapper always sources the ROS/catkin environments; their files must remain installed even for offline stages.

Run planning now and evaluation later, keeping the same absolute run path:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-staged-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" plan
printf '%s\n' "$run"
# After starting the renderer, in this terminal:
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" evaluate
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" analyze
```

In another terminal, set `run` to the printed absolute path rather than generating a new timestamp. `evaluate` re-renders and re-registers both methods; it is not an automatic resume of only unfinished images. `plan` is not a checkpoint-resume command. Use a fresh output directory for a new attempt or parameter change. Keep archived results untouched.

### Inspect the underlying planning and pointing commands

Enter the combined ROS/Python 3 shell from section 2, then select an existing prepared run:

```bash
run=/absolute/path/to/your/prepared/run
dataset=r1_a30
source "$run/camera.env"
cd "$FIF_REPO"
```

The primitive xyz-planning command is:

```bash
python3 act_map_exp/scripts/run_planner_exp.py "$run/plan_xyz.yaml" \
  --top_outdir "$run/traj_opt_xyz" --mode plan --fail_on_error --show_subprocess
```

For full/custom mode, independently plan selected FIF baselines:

```bash
python3 act_map_exp/scripts/run_planner_exp.py "$run/plan_variants.yaml" \
  --top_outdir "$run/traj_opt" --mode plan --fail_on_error --show_subprocess
```

The baseline options come from `act_map_exp/params/quad_traj_opt/warehouse/variations/*.yaml`. The xyz catalogue files end in `_xyz_only.yaml`; the independently planned baseline catalogue files end in `_base.yaml`. `run_planner_exp.py` sets run-specific output paths, overriding the historical absolute save directory embedded in some catalogue files. Final resolved planner YAMLs are saved beside each planned trajectory.

PIVOT pointing, using the prepared parameters and exact landmark subset:

```bash
export FOV_OPT_OCCLUSION_BACKEND=depthmap
export FOV_OPT_VISIBILITY_DEPTHMAP_PATH="$FIF_REPO/act_map_exp/exp_data/warehouse_depth_and_landmarks/depthmap.proto"
read -r -a trajectories <<< "$FIF_TRAJS"
bash fov_opt/optimize_trajopt.sh --map "$dataset" --without-occlusion \
  --trace-root "$run/traj_opt_xyz" \
  --points3d "$run/pivot_landmarks/points3D.txt" \
  --output-dir-name optimized_depthmap --config "$run/pivot_params.yaml" \
  --print-params "${trajectories[@]}"
```

Here `--without-occlusion` disables the wrapper's **additional ESDF ray filter**. The explicitly selected `depthmap` prefilter remains active. Common ESDF collision checking already happened during translation planning. Do not infer the active prefilter from the output folder's name; inspect `optimization_timing.csv` and `optimization_run_manifest.json`.

The supplied run parameters use `max_iteration=30`, `fov_schedule=30` or `20`, and raw `trajectory_jacobian_step=0.2`, which the implementation records as effective smoothness λ = 0.1. Other values are copied from the fork's best-parameter YAML. Review the complete `pivot_params.yaml` rather than relying on defaults. A new parameter experiment should use a fresh prepared run; preserve its config and manifest.

`points3D.txt` must retain that exact basename: the optimizer uses it to recognize COLMAP-format rows. Renaming the selected COLMAP file to an arbitrary `.txt` can cause its ID column to be interpreted as a coordinate.

## 8. Select trajectories, baselines and query counts

`prepare_run.py` accepts optional `--trajectories`, `--variations`, and `--queries`. Prepare a fresh run explicitly, then use the normal wrapper. Use protocol `full` whenever FIF baselines must be independently planned. `smoke` permits only `none` and copies the xyz-only result as its baseline.

Example: one trajectory, No Info plus GP-D, ten queries each, plus PIVOT:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-mid-none-gpd-q10-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" "$FIF_PY3/bin/python3" "$FIF_HANDOFF/prepare_run.py" \
  "$FIF_REPO" "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_r1_a30" \
  "$run" r1_a30 full \
  --trajectories warehouse_mid --variations none gp_det --queries 10
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 full "$run" all
```

The full-mode wrapper loads all four nodes even for this small selection; start all four with the documented command. The results checker reads the selected methods from the run config.

For two trajectories and all seven FIF baselines, omit `--variations`:

```bash
run="$HOME/fov_ws/runs/r2_a20-mid-top-q100-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" "$FIF_PY3/bin/python3" "$FIF_HANDOFF/prepare_run.py" \
  "$FIF_REPO" "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_r2_a20" \
  "$run" r2_a20 full \
  --trajectories warehouse_mid warehouse_top --queries 100
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r2_a20 full "$run" all
```

To compare just No Info and PIVOT with 100 queries, prepare protocol `smoke` with `--queries 100`, then run the wrapper with `smoke`. This retains the smoke's identical baseline translation construction. To evaluate GP-D/T only, use `full --variations gp_det gp_trace`; PIVOT is still produced separately by the main wrapper.

Selections are written consistently to `plan_xyz.yaml`, `plan_variants.yaml`, `trajopt_pipeline.yaml`, and `camera.env`. Do not edit only one of these files and expect the other stages to follow it. The prepare tool refuses an existing run directory and validates dataset IDs, catalogue IDs, duplicate selections, positive query counts, reference calibration and landmark correspondence before proceeding with planning. A requested count greater than available poses will fail the final exact-count check; choose a count supported by every selected trajectory.

To change PIVOT parameters, edit `$run/pivot_params.yaml` after preparation and before `plan`/`all`. To change waypoints/duration/collision settings, prepare a new run, copy the selected `_xyz_only.yaml` and `_base.yaml` into a run-local directory, and update the corresponding `base` keys in `plan_xyz.yaml` and `plan_variants.yaml` to those copies. Keep the intended start/end conditions consistent for the comparison. Record these as custom experiments rather than paper defaults.

## 9. Render, register and evaluate separately

The usual command `run_protocol.sh ... evaluate` performs all three steps. For diagnosis or running just one family, enter the combined shell, set `run`, and run:

```bash
cd "$FIF_REPO"
bash fov_opt/register_trajopt.sh --variants --pipeline-cfg "$run/trajopt_pipeline.yaml"
bash fov_opt/register_trajopt.sh --optimized --pipeline-cfg "$run/trajopt_pipeline.yaml"
```

`--variants` follows `register_variants` in the run YAML. `--optimized` follows `register_optimized` and reads PIVOT poses under `optimized_depthmap`. Both commands normally render, register and compute errors. They generate resolved defaults/catalogue YAMLs in `$run/generated`.

For finer control after those generated files exist, invoke `run_planner_exp.py` directly. Use `--mode reg` to render + register + evaluate, `--mode eval` to recompute pose errors only. To reuse existing RGBs but rerun registration, omit `--mode` and use the individual skip flags:

```bash
source "$run/camera.env"
python3 act_map_exp/scripts/run_planner_exp.py "$run/generated/warehouse_variants.yaml" \
  --defaults_yaml "$run/generated/defaults_variants.yaml" \
  --skip_plan --skip_render --max_reg_images "$FIF_QUERIES" \
  --fail_on_error --show_subprocess
```

For PIVOT substitute `warehouse_optimized.yaml` and `defaults_optimized.yaml`. These generated files record the most recent wrapper selection; inspect them before reusing them. Do not add `--mode reg` to the command above: `--mode` overrides the individual skip flags and would render again.

### Direct single-method primitives

For a fresh, non-archived method output in the combined shell:

```bash
source "$run/camera.env"
scripts="$FIF_REPO/act_map_exp/colmap_scripts"
method="$run/traj_opt/warehouse_mid/warehouse_mid_none"
```

Render all poses from that method's UE pose file:

```bash
python3 "$scripts/my_render_ue.py" "$method/stamped_Twc_ue.txt" \
  --save_dir "$method/rendering" --width "$FIF_WIDTH" --height "$FIF_HEIGHT" \
  --fov "$FIF_HFOV" --sleep 2
```

This primitive renders **all rows**; it does not apply the wrapper's query-count selection. To preserve a prior subset, use the existing `rendering/render_poses_subset.txt` as the input pose file. Prefer the wrappers to create a new evenly spaced subset consistently.

Generate relative query paths, register to the run's working reference copy, and compute errors:

```bash
python3 "$scripts/generate_img_rel_path.py" \
  --base_dir "$run/reference/images" --img_dir "$method/rendering/images" \
  --img_nm_to_cam_list "$method/rendering/img_nm_to_colmap_cam.txt"
python3 "$scripts/register_images_to_model.py" "$run/reference" \
  --reg_name manual_warehouse_mid_none --upref_no_time \
  --reg_list_fn "$method/rendering/images/rel_img_path.txt" \
  --img_nm_to_colmap_cam_list "$method/rendering/images/rel_img_nm_to_cam_list.txt" \
  --min_num_inliers 10
python3 "$scripts/calculate_pose_errors.py" \
  --reg_model_dir "$run/reference/manual_warehouse_mid_none_sparse" \
  --reg_img_name_to_colmap_Tcw "$method/rendering/img_name_to_colmap_Tcw.txt" \
  --reg_img_dir "$method/rendering/images" --output_path "$method" \
  --acc_trans_thresh 0.5 --acc_rot_thresh 10
```

Inputs are RGB images and supplied intrinsics; the ground-truth pose ledger is used for evaluation, not as a query pose prior. Default matching pairs each query against the reference images, followed by `image_registrator`. The scripts use the supported COLMAP options discovered from its help. They do not invoke global bundle adjustment of the reference. Original reference pose invariance was explicitly checked in the acceptance run.

The `manual_...` registration writes its own copied database and output model into `run/reference`. Reusing a registration name replaces its generated artifacts. Preserve results in a separate run before changing an experiment.

## 10. Read and validate the results

Typical output tree:

```text
RUN/
  camera.env                       # calibration, query count, trajectory list
  trajopt_pipeline.yaml             # dataset, paths, registration/analysis selections
  plan_xyz.yaml                     # xyz planner catalogue selection
  plan_variants.yaml                # independently planned FIF selection
  pivot_params.yaml                 # resolved PIVOT settings
  pivot_landmarks/points3D.txt       # exact dataset landmark subset with COLMAP IDs
  reference/                       # per-run working reference copy and reg outputs
  generated/                       # resolved registration/analysis YAMLs
  logs/                            # stage logs, map load, PIVOT backend assertion
  traj_opt/TRAJ/TRAJ_METHOD/
    stamped_Twc.txt                 # timestamp plus row-major camera-to-world matrix
    stamped_Twc_ue.txt              # renderer input, metres and UE Euler degrees
    ceres_summary.yaml             # baseline planner timings/solver summary
    rendering/images/*.png         # actual query RGBs
    rendering/img_nm_to_colmap_cam.txt
    rendering/img_name_to_colmap_Tcw.txt
    rendering/render_poses_subset.txt  # present when subsampling was needed
    pose_errors.txt
    registered_poses_ue.txt
  traj_opt_xyz/TRAJ/TRAJ_none/
    stamped_Twc.txt                 # PIVOT input with fixed translations
    optimized_depthmap/
      stamped_Twc.txt               # PIVOT output
      stamped_Twc_ue.txt
      optimization_run_manifest.json
      optimization_timing.csv
      optimization_time_sec.txt
      rendering/images/*.png
      pose_errors.txt
      registered_poses_ue.txt
  query_summary.csv
  analysis_outputs/{finite,original,penalized}/
```

`pose_errors.txt` has five columns on data rows: image name, translation error in metres, rotation error in degrees, cumulative missing-query count, cumulative valid-query count. The header describes its first three columns. `nan nan` is an unregistered query. `registered_poses_ue.txt` contains only successful estimates; use the error ledger to recover failures and total query count.

`query_summary.csv` is the direct acceptance summary: one row per trajectory/method, with valid, total, failed, failure rate, and finite-registration mean TE/RE. It counts every requested query once. The mean error is conditional on registration and must be reported alongside failure rate.

Translation error is the distance between camera centres in metres. Rotation error is the rotation-angle difference in degrees. Default diagnostic accuracy thresholds are 0.5 m and 10°; registration success and meeting an accuracy threshold are separate quantities. Analysis plot limits/penalties do not change the raw failed-query count. Inspect the configs and `pose_metrics.json` before interpreting thresholded plots.

Validate an existing run, without rendering or planning, in the combined shell:

```bash
source "$run/camera.env"
read -r -a trajectories <<< "$FIF_TRAJS"
python3 "$FIF_HANDOFF/check_results.py" "$run" "$FIF_QUERIES" "${trajectories[@]}"
cat "$run/query_summary.csv"
```

This checks pose order, fixed PIVOT translation/timestamp agreement to a 1e-5 absolute tolerance, UE translation consistency, exact unique query counts, ordered ledger/error names, and agreement between finite error rows and registered estimates. The verified native translation discrepancy was at most 1.9 µm from numeric serialization.

For every selected trajectory, check the recorded backend:

```bash
cat "$run/logs/backends.log"
cat "$run/traj_opt_xyz/warehouse_mid/warehouse_mid_none/optimized_depthmap/optimization_run_manifest.json"
```

The wrapper asserts `prefilter_backend=depthmap` in timing rows and stops if it is missing. Merely exporting the variable without checking the recorded backend is insufficient.

For existing pose errors, regenerate figures/tables with:

```bash
bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$run" analyze
```

Use the run's actual dataset and protocol. Products include `registration_stats.csv`, `registration_failure_by_config.csv`, `overall_error_stats.csv`, `localization_recall.csv`, timing tables and PNGs under `analysis_outputs`. The fork uses `optimized_path_yaw` as an internal analysis label for the merged PIVOT result even when its physical folder is `optimized_depthmap`. Publication-specific figure availability depends on the fork's analysis path/mode recognition; inspect actual files rather than assuming a figure exists.

### Known-view RGB/depth validation

Before a new graphics setup or host-rendered experiment, prepare a new run and probe the renderer:

```bash
python3 "$FIF_HANDOFF/probe_renderer.py" "$FIF_REPO" "$run" \
  2>&1 | tee "$run/logs/renderer-probe.log"
```

Run this in the combined shell. It selects two well-observed reference viewpoints separated by more than 0.5 m, validates pose round trips/readback, checks FoV and 640×480 image size, requires changed decoded RGB and finite positive depth, and saves `renderer_probe/{00000,00001}.{png,npy}`, `status.txt` and `stamped_Twc_ue.txt`. It refuses an existing `renderer_probe` folder; preserve that folder and use a fresh prepared run to repeat it. The probe itself captures/validates views; registration is a separate step.

The completed probe and its known-pose registration are under `$(cat "$FIF_ASSETS/initial-smoke-run-path.txt")/renderer_probe`. The two real probe views registered successfully. The final acceptance run is separate and uses the consistent two-second settling delay.

## 11. Coordinate conventions and comparison rules

1. Native trajectory `stamped_Twc.txt`: each row is timestamp followed by a row-major 4×4 `Twc`, mapping camera coordinates into world coordinates. World distances are metres. With a timestamp at column 0, camera-centre XYZ are columns 4, 8 and 12.
2. UE input `stamped_Twc_ue.txt`: row label, `x y z pitch yaw roll`; positions in this **file** are metres and angles are degrees. The renderer script multiplies positions by 100 for UnrealCV, whose world locations are centimetres. Do not multiply the file by 100 yourself.
3. The PIVOT UE exporter may label rows by index rather than native timestamp. Preserve row order; check native Twc timestamps when validating equality.
4. Unreal uses different axes/handedness from the standard optical camera. Use the patched `standardTwcToUEPose` and `ue_to_colmap_pose` conversion functions; do not reinterpret the standard translation/orientation as raw UE coordinates.
5. COLMAP poses are world-to-camera `Tcw`. Compute `Twc = inverse(Tcw)` before comparing camera centres/rotations. COLMAP translation `t` is not the camera centre; the centre is `-R.T @ t`. COLMAP quaternion order is `qw qx qy qz`.
6. Keep each dataset's planner landmarks, FIF layers and reference paired. PIVOT uses the exact selected planner landmarks; registration uses the full corresponding fixed reference.
7. Render all methods in the identical original warehouse with reference-matching calibration. No Info/PIVOT share the same xyz samples in the smoke construction; full FIF baselines retain their own planned paths.
8. A black image or unregistered query is not a reason to remove a requested query. The renderer has one uniform-image retry at the same pose; that remains one requested query. A persistent bad view remains in the ledger and its failed registration remains a failure.

## 12. Optional host rendering

No host-side installation is required to repeat the verified VM smoke. CPU rendering may motivate moving the **original packaged Linux warehouse application** to a compatible Linux host. This fallback has not been validated here; a modern Isaac Sim/UE5 scene is a different rendering stack.

On the host: run the identical `warehouse_bin/LinuxNoEditor/IsaacSimProject.sh -WINDOWED`, inspect the same `unrealcv.ini`, and make its port 9000 reachable from the VM. Determine the actual host address reachable from your chosen VirtualBox networking mode. Do not assume `localhost` refers to the host.

In the guest evaluation terminal, before starting the wrapper:

```bash
source ~/fov_ws/warehouse.env
export UNREALCV_HOST=HOST_ADDRESS_REACHABLE_FROM_GUEST
export UNREALCV_PORT=9000
```

Replace that placeholder with the real address. The renderer client and probe read these variables. Enter the combined shell, prepare a fresh probe run, and run `probe_renderer.py` as in section 10 before localization. This client requests PNG/depth bytes across UnrealCV and saves them in the guest; no shared render-output folder is required. Verify changed RGB, valid depth, reference calibration and a known-pose localization before treating host rendering as working. Keep ROS, PIVOT, reference databases, registration and evaluation in the guest if desired. Save host graphics/driver details and distinguish host-rendered timings from VM results.

Return to VM rendering with:

```bash
unset UNREALCV_HOST UNREALCV_PORT
```

## 13. Troubleshooting and restarting

| Symptom | Check / action |
|---|---|
| `/opt/ros/melodic/setup.bash` missing | Enter `~/fov_ws/tools/warehouse-bionic` first. This rebuild staged ROS locally. |
| Planner service waits indefinitely | Check `rosnode list`, node-specific log, ROS master environment and correct node launch. Full wrapper loads all four nodes. |
| Stale dataset on nodes | Reload the desired dataset; run planning jobs sequentially. |
| ESDF/TSDF type warning | The released file contains multiple layer types. Logs can show an attempted TSDF read encountering ESDF. Check the full load and actual ESDF trajectory costs; the acceptance path was collision-checked. |
| `Voxblox not found` in standalone PIVOT build | Optional PIVOT ESDF ray filtering is disabled; required depthmap backend is separately compiled and verified. ROS planner Voxblox is available. |
| Ceres missing `update_state_every_iteration` | Use the built Ceres 1.14 and its **lib64** CMake directory. See section 14. |
| `OpenGL 4.3 not supported by driver` | Use the verified Mesa environment and `-opengl4` launch in section 4. |
| Renderer cannot open display | Launch from the logged-in desktop terminal; check `DISPLAY` and `XAUTHORITY`. |
| UnrealCV connection hangs/fails | Check renderer scene/log, endpoint and duplicate clients. Restart the renderer if its old UnrealCV listener is stuck. Avoid bare connect/close socket probes: an earlier one left this packaged server in a bad connection state. Use the real client probe. |
| UnrealCV rejects pose URI | The patched script sends fixed-decimal values; old server rejected scientific notation in camera angles. Use the patched checkout. |
| Black or identical images | Allow loading/settling, inspect saved PNGs and rerun a fresh probe. Both methods use a two-second settle and the same uniform-image retry. Preserve the original failed attempt. |
| Wrong size/FoV/intrinsics | Inspect shipped ini, `camera.env`, per-image camera ledger and actual saved PNG dimensions; use matching reference calibration. |
| COLMAP unknown flags / incompatible DB | Use `$HOME/fov_ws/colmap-3.7-install/bin/colmap` through the staged runtime. Bionic's older packaged CLI/database schema was incompatible with these released models. |
| COLMAP SIFT requests GPU/display | Check `FIF_COLMAP_CPU=1`; the selected build is CPU-only. |
| Missing method/short count at final check | Compare run selection with actual trajectory and query files. Do not reduce the denominator after a failed query. |
| Analysis TeX error | The patched plotting scripts use TeX only when the needed tools are available. Activate the documented Python environment and use the patched checkout. |

First logs to inspect: `$run/logs/maps.log`, `plan-xyz.log`, `plan-variants.log` (full), `pivot.log`, `backends.log`, `register-baselines.log`, `register-pivot.log`, and `analyze.log`. Shared service/build logs are under `$FIF_ASSETS/logs`. A nonzero command exit or incomplete stage log is a failed stage, even if older output files exist.

After a reboot, restart the renderer, ROS master and planner nodes, source `warehouse.env`, then use the saved absolute run path for `evaluate` or `analyze`. To regenerate planning, start a fresh run. Stop foreground processes with Ctrl-C in their own terminals; for the multi-node launcher ensure the four background planner children have exited before restarting. Use `pgrep -af` to identify this workspace's processes; avoid killing unrelated ROS work.

## 14. Rebuild executables and preserve provenance

These commands rebuild from the existing source/dependency trees in this VM. They are not a from-empty-OS provisioning script. Preserve `tools/bionic-root`, the virtual environment, source trees and verified archives if moving this environment; a different machine needs those dependencies restored with matching versions.

The initial source pins are:

```text
https://github.com/cikufa/my_FIF-perception-aware-planning
6b586f059c7b19ca3d16d2f00fb366bd0ccaa32d
https://github.com/cikufa/My_FoV_Optimization
f4f8f0844d2c0116f3f589b8b1987f94765f1588
Voxblox c8066b04075d2fee509de295346b1c0b788c4f38
```

The working checkouts also contain reconstruction fixes captured in [workspace.patch](workspace.patch) and [pivot-cmake.patch](pivot-cmake.patch); a pristine checkout at the pin alone lacks these fixes. Historical absolute paths, COLMAP version handling, pose conversion, missing source guards, Ceres compatibility and visibility-reader linkage were addressed. The downloaded original source ZIP/extracted input was preserved. Upstream documentation sources are [FIF](https://github.com/uzh-rpg/rpg_information_field), [COLMAP helpers](https://github.com/uzh-rpg/colmap_utils), [FIF paper](https://arxiv.org/pdf/2008.03324), and [PIVOT paper](https://arxiv.org/pdf/2609.19510).

### Rebuild FIF and unrealcv_bridge

Enter the launcher from a fresh terminal, source ROS, and select the installed newer CMake without activating Python 3:

```bash
source ~/fov_ws/warehouse.env
~/fov_ws/tools/warehouse-bionic bash --noprofile --norc
source /opt/ros/melodic/setup.bash
export PATH="$FIF_PY3/lib/python3.6/site-packages/cmake/data/bin:$PATH"
cd "$FIF_CATKIN"
touch src/minkindr/minkindr_python/CATKIN_IGNORE
catkin config --extend /opt/ros/melodic --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python2 \
  -DCATKIN_ENABLE_TESTING=ON \
  -DCeres_DIR="$HOME/fov_ws/tools/ceres-install/lib64/cmake/Ceres"
catkin build act_map_exp unrealcv_bridge -j 8 -p 4
```

`CATKIN_ENABLE_TESTING=ON` is required by the checked-out `eigen_checks` CMake logic. This build setting alone is not a claim that the complete upstream test suite was run. Exact imported dependency revisions are in `dependencies-locked.yaml`; preserve that file rather than importing current branch heads.

### Rebuild PIVOT in a fresh directory

In the launcher with Python 3 activated, without sourcing catkin's devel space (this matches the verified standalone depthmap build):

```bash
source ~/fov_ws/warehouse.env
~/fov_ws/tools/warehouse-bionic bash --noprofile --norc
source "$FIF_PY3/bin/activate"
build="$HOME/fov_ws/Manifold_cpp-release-$(date -u +%Y%m%dT%H%M%SZ)"
cmake -S "$PIVOT_REPO/Manifold_cpp" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --target manifold_test_trajectory -j 8
export FOV_MANIFOLD_BIN="$build/manifold_test_trajectory"
```

CMake must report `Building the FIF source depth-map reader`. The compile definition is `FOV_HAVE_ACT_MAP_DEPTHMAP=1`; actual depthmap loading is then verified by running the pointing stage and checking its metadata. The optional `Voxblox not found` message has the meaning explained above. If adopting the new executable permanently, update the `FOV_MANIFOLD_BIN` line in `warehouse.env`; that file is sourced by every main wrapper and otherwise restores the old executable path.

### Rebuild compatible COLMAP

Inside the launcher with Python 3 activated, use the retained source and its recorded build configuration:

```bash
cmake -S "$HOME/fov_ws/colmap-3.7-source" -B "$HOME/fov_ws/colmap-3.7-build" \
  -DCMAKE_BUILD_TYPE=Release -DCUDA_ENABLED=OFF -DCGAL_ENABLED=OFF \
  -DGUI_ENABLED=OFF -DTESTS_ENABLED=OFF -DOPENGL_ENABLED=OFF \
  -DCMAKE_INSTALL_PREFIX="$HOME/fov_ws/colmap-3.7-install"
cmake --build "$HOME/fov_ws/colmap-3.7-build" -j 8
cmake --install "$HOME/fov_ws/colmap-3.7-build"
colmap image_registrator -h
colmap feature_extractor -h
```

### Capture provenance for every new experiment

Before execution, with `run` pointing to a prepared new run:

```bash
mkdir -p "$run/provenance"
git -C "$FIF_REPO" rev-parse HEAD > "$run/provenance/fif-revision.txt"
git -C "$FIF_REPO" diff > "$run/provenance/fif-working.patch"
git -C "$PIVOT_REPO" rev-parse HEAD > "$run/provenance/pivot-revision.txt"
git -C "$PIVOT_REPO" diff > "$run/provenance/pivot-working.patch"
cp "$FIF_CATKIN/dependencies-locked.yaml" "$run/provenance/"
cp "$FIF_ASSETS/SHA256SUMS" "$run/provenance/"
cp "$FIF_ASSETS/build-versions.txt" "$run/provenance/"
cp "$FIF_HANDOFF"/{run_protocol.sh,prepare_run.py,load_map.sh,check_results.py,probe_renderer.py,RUNBOOK.md} "$run/provenance/"
python3 -m pip freeze > "$run/provenance/python3-freeze.txt"
sha256sum "$FOV_MANIFOLD_BIN" > "$run/provenance/pivot-binary.sha256"
```

Use the combined shell so `git`, runtime libraries and Python resolve consistently. `git diff` captures tracked source changes; separately archive any custom untracked input files. Keep the run-local configs, logs, query frames, pose errors and reference registration outputs together. Renaming/moving a run can invalidate absolute paths embedded in its YAMLs and manifests; retain its original location when rerunning stages.

Documentation/helper validation for this handoff is recorded in [RUNBOOK_VALIDATION.txt](RUNBOOK_VALIDATION.txt). It covers configuration preparation for both datasets, real saved smoke-result checking, and custom query-count accounting. It does not represent a newly executed full localization comparison.
