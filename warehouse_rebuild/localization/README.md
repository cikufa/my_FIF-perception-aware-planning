# PIVOT, ActLoc and FIF in the warehouse

[Open the viewer on the VM](http://127.0.0.1:8501) · [Results by map](../actloc/matrix/results/README.md) · [Run snapshot](run.json) · [Fairness decisions](#10-fairness-decisions) · [Reproduce the run](#11-reproduce-the-run)

**What happens to localization when we change where the camera looks?** For PIVOT and ActLoc we hold the camera center and time fixed, let each method choose an orientation, render that view and try to recover the pose from the image. For FIF we also let the trajectory change. These answer two different questions.

| Comparison | What stays fixed | What changes | Coverage |
|---|---|---|---|
| **Pointing on a given path** | Camera centers, timestamps, map and localizer within a condition | PIVOT Depth, PIVOT No Depth, ActLoc Multi, ActLoc Single | 7 routes × 2 maps × 2 feature pipelines × 4 policies × 100 frames = **11,200 queries** |
| **Whole trajectories** | Mid route task, R1, timestamps, calibration and localizer within a condition | FIF GP-D and GP-D + pitch can change position and attitude | 2 paths × 2 localizers × 100 frames = **400 additional queries** |

**Headline result.** With SuperPoint, PIVOT Depth passed 1,296 of 1,400 requests (92.6%) and ActLoc Multi passed 1,014 (72.4%). The image recovery policy matters. Their original rates were 79.4% and 71.4%. [Section 7](#7-rendering-and-image-recovery) explains exactly which images changed. [Section 9](#9-results-and-sanity-checks) shows the paired checks and where ActLoc won.

This guide describes the files committed at `13ac338` on `actloc`. It distinguishes released assets, computations performed here and proposals for a future evaluation. It covers one simulated scene. None of the seven routes is a held-out test for decisions made after inspecting this run.

## Guide

| To check | Read |
|---|---|
| Inputs, hardware, software, outputs | [1. Execution map](#1-execution-map) · [2. Data and environment](#2-data-and-environment) |
| What each planner knows | [3. Reference maps](#3-reference-maps) · [4. Camera paths](#4-camera-paths) · [5. PIVOT and ActLoc](#5-pivot-and-actloc) · [6. FIF](#6-fif) |
| What counts as a win | [7. Rendering](#7-rendering-and-image-recovery) · [8. Registration and scoring](#8-registration-and-scoring) · [9. Results](#9-results-and-sanity-checks) |
| What to change before publication | [10. Fairness decisions](#10-fairness-decisions) · [11. Reproduction](#11-reproduce-the-run) · [12. File index](#12-file-index) |

## 1. Execution map

The diagrams show data dependencies. A solid arrow passes data to the next computation. The dashed arrow carries the held-out answer to the scorer.

```mermaid
flowchart TD
    A["444 mapping views"] --> M["SIFT or SuperPoint map"]
    W["Route and ESDF"] --> C["100 shared centers"]
    C --> P["PIVOT with or without depth"]
    C --> L["ActLoc"]
    M --> P
    M --> L
    W -->|"Mid and R1 field"| F["Two FIF paths"]
    P --> T["Camera poses over time"]
    L --> T
    F --> T
    T --> U["Render and check RGB"]
    U --> E["Estimate each pose"]
    M -->|"Frozen reference"| E
    T -.->|"Commanded pose"| B["Measure pose error"]
    E --> B
    B --> V["Tables and viewer"]
    classDef policy fill:#e0f2f1,stroke:#00796f,color:#163c40
    class P,L,F policy
```

**Keep three kinds of geometry separate.**

| Object | What question does it answer? | Who uses it? |
|---|---|---|
| Euclidean signed distance field (ESDF) | How far is the vehicle from an obstacle? | The shared position planner and the two joint FIF planners |
| Spherical depth map | Which landmarks are behind surfaces at this location? | PIVOT Depth. The GP server also loads visibility resources. Its planning cost queries an existing information field. |
| Sparse structure from motion (SfM) model | Which 3D landmarks and image observations can support localization? | PIVOT and ActLoc receive the designated planner list. The localizer uses the full reference. FIF planning uses a previously built SIFT-based field. |

A query is one requested pose estimate. Processing the same FIF image with two localizers creates two queries. Original and recaptured versions describe the **same requests**, so they never double the sample size.

## 2. Data and environment

### Where the scene came from

The [UZH RPG Fisher Information Field release](https://github.com/uzh-rpg/rpg_information_field) supplies the synthetic NVIDIA Isaac warehouse, map layers and registered images. [restore_assets.sh](../restore_assets.sh) documents the download and layout checks. The [archive hashes](../environment/SHA256SUMS) identify the exact three files. Paths below start at `act_map_exp/exp_data/` unless otherwise stated.

| Released input | Local content | Use in this evaluation |
|---|---|---|
| [warehouse_bin.zip](https://download.ifi.uzh.ch/rpg/web/datasets/FIF/warehouse_bin.zip) | Packaged `IsaacSimProject` under `$FIF_ASSETS/unpacked-verified/renderer` | Render new query RGB in the same virtual warehouse via UnrealCV |
| [warehouse_base_colmap_models.tar.gz](https://download.ifi.uzh.ch/rpg/web/datasets/FIF/warehouse_base_colmap_models.tar.gz) | `warehouse_base_model_{r1_a30,r2_a20}/` with `images/`, `database.db` and `sparse/0/` | Frozen SIFT references. The same mapping RGB and cameras seed SuperPoint. |
| [FIF_warehouse_data.tar.gz](https://download.ifi.uzh.ch/rpg/web/datasets/FIF/FIF_warehouse_data.tar.gz) | `warehouse_depth_and_landmarks/`, `warehouse_voxblox/`, `warehouse_FIF/`, `warehouse_cam/` | Planner point lists, depth, ESDF, occupancy and information layers, calibration |

The [upstream mapping procedure](../../act_map_exp/mapping_with_UE.md) describes a simulator scan for Voxblox, a recorded mapping trajectory for known-pose SfM and a separate depth scan. We reused those assets. We rebuilt the **SuperPoint** maps and generated the query views here. An exact historical SIFT extraction command, the original map-building machine and the original field-generation seeds cannot be recovered from these archives.

<details>
<summary>What the stored files mean and how to check identity</summary>

- `cameras.bin` stores the pinhole model and intrinsics. `images.bin` associates image IDs and filenames with poses and 2D observations. `points3D.bin` stores landmark IDs, metric xyz, RGB, reprojection error and tracks linking observations. The SIFT SQLite database supplies reference keypoints and descriptors. A track links a matched reference keypoint to a 3D point.
- `warehouse_points3D_{dataset}.txt` is the released SIFT planner subset. [prepare_run.py](../prepare_run.py) checks the coordinate multiset and writes the corresponding COLMAP rows, retaining IDs, into `pivot_landmarks/points3D.txt`. The released `warehouse_view_dirs_*.txt` files do not enter the PIVOT objective in this run.
- `tsdf_esdf_max10.vxblx` supplies collision distances. `depthmap.proto` stores direction-dependent depth at sampled spatial voxels. `gp_info_r1_a30/{occ_layer.protobuf,gp_info_layer.protobuf}` supplies the FIF supplement. The GP field is a saved spatial representation of pose information, distinct from the depth map.
- We checked image hashes **by filename**, all camera intrinsics and reference poses. R2 SIFT swaps the numeric IDs of `00181.png` and `00196.png` relative to R1. Both SuperPoint reconstructions use R1's ID convention. Numeric feature and point IDs are local to their models.
- [run.json](run.json) records file fingerprints, the reference-image digest recipe, software versions, map counts, route settings and measured motion. The image digest covers the 444 input files. Hashes identify this run. New triangulation and serialization can change binary hashes even with equivalent geometry.

</details>

### Where computation happened

Everything from the warehouse planning runs through rendering, registration and reporting ran in the **Ubuntu 18.04.6 x86-64 VirtualBox guest**. It reports an Intel Core i9-14900K, 30 logical CPUs, about 31.4 GiB RAM and kernel `5.4.0-150-generic`. These are guest-visible resources. Physical core allocation, clock stability and host contention were not controlled. The experiment used CPUs throughout, including software rendering.

| Stage | Runtime actually used | Things that affect replication |
|---|---|---|
| Position and FIF planning | ROS Melodic, catkin, GCC 7.5, Ceres 1.14.0, Eigen 3.3.4, Voxblox | Bionic libraries via `~/fov_ws/tools/warehouse-bionic`. The GPInfo server loads the ESDF and the R1 layers. |
| PIVOT | Standalone Release C++ binary `$FOV_MANIFOLD_BIN` | Sibling checkout `~/fov_ws/My_FoV_Optimization` at `f2e154b`, based on `f4f8f08`. [Build patch](../pivot-cmake.patch) enables the depth-map reader. |
| Renderer and SIFT | UE 4.20.3, UnrealCV, Python 3.6.9 in `$FIF_PY3`, standalone COLMAP `ea40ef9` | Mesa 20.0.8 llvmpipe, LLVM 10, software OpenGL 4.3. COLMAP 3.7 tag reports 3.8, built without CUDA. |
| ActLoc and SuperPoint | `.actloc/venv`, Python 3.10.18, PyTorch 2.6.0+cpu, PyCOLMAP 0.6.1, NumPy 2.2.6, SciPy 1.15.3 | FP32 inference. [CPU attention adapter](../actloc/cpu_attention.py) uses PyTorch scaled dot-product attention for the two FlashAttention imports. |
| Viewer | `.actloc/viewer_env`, Python 3.10.18, Streamlit 1.45.1, Plotly 5.24.1 | Reads recorded poses and scores. [Viewer versions](../viewer/requirements.txt) are separate from the evaluation environment. |

<details>
<summary>Revisions, worker settings and timing boundaries</summary>

- Use the [environment variables](../environment/warehouse.env), [base build versions](../environment/build-versions.txt), [catkin lockfile](../environment/dependencies-locked.yaml) and [rebuild runbook](../RUNBOOK.md). The base FIF revision was `6b586f0`. The pitch extension and matrix scripts live in this fork. The base lockfile alone does not include those changes.
- The [ActLoc setup](../actloc/setup.sh) verifies [release 8614dc4](https://github.com/cvg/ActLoc/tree/8614dc4a9c470736871d24cf92dde8f8e7f45cf9) and its binary checkpoint. The [matrix setup](../actloc/matrix/setup.sh) pins [hloc 3bdf494](https://github.com/cvg/Hierarchical-Localization/tree/3bdf494c852f157db57a1cf2039a6c826d52e702) and verifies `superpoint_v1.pth`. The reference cache was first extracted at `c13273b` with the same extraction code and model submodule. No warehouse training ran.
- Worker defaults were `OPENBLAS_NUM_THREADS=1` and `OMP_NUM_THREADS=3`, with three Torch threads for inference, five requested for map preparation and six for triangulation. The [SIFT wrapper](../actloc/matrix/bin/colmap) requests six extraction threads and defaults to sixteen matching threads. The [renderer launch](../actloc/matrix/renderer.sh) defaults to three llvmpipe threads per worker. Multiple workers could overlap. Actual CPU occupancy was not measured.
- PIVOT's `optimization_timing.csv` separates the core loop and visibility prefilter. A persistent worker can amortize loading depth. ActLoc's `actloc.json` separates loading from input preparation, inference and selection. FIF uses Ceres summaries and previously computed fields. None of these timers covers identical work. Report offline map building, cold start, warm per-path planning, rendering and localization separately in a timing study. The ActLoc paper used an RTX 4090. These CPU runs establish no GPU latency claim.

</details>

## 3. Reference maps

**Reference images** are the old views used to make a map. **Query images** are the new views chosen by a planner. Mapping can use known reference poses. A query's true pose can drive the simulator and score the estimate. It cannot choose references, provide a localization prior or refine the map.

```mermaid
flowchart TD
    R["Same 444 registered RGB images and poses"] --> S["Read released SIFT database and sparse models"]
    R --> H["Extract SuperPoint once with hloc"]
    H --> P["Select nearby mapping cameras and verify matches"]
    P --> T["Triangulate twice at fixed camera poses"]
    S --> S1["Match released planner xyz to COLMAP IDs"]
    T --> H1["Keep every triangulated point"]
    S1 --> L["Shared planner list within each condition"]
    H1 --> L
    S --> B["Full frozen reference for localization"]
    T --> B
    L --> V["PIVOT uses xyz and optional depth"]
    L --> A["ActLoc uses xyz, RGB, errors and mapping poses"]
```

### Map sizes and filters

R1 (`r1_a30`) uses a 1 px maximum reprojection error and 30° minimum triangulation angle. R2 (`r2_a20`) uses 2 px and 20°. The angle here measures separation of observing rays during reconstruction. **The optimizer cone and the physical camera FoV are different quantities** even when two numbers happen to coincide.

| Pipeline | Full 3D points | Track observations | Mean error (px) | Shared planner points | After ActLoc error filter | Empty crops / 700 |
|---|---:|---:|---:|---:|---:|---:|
| SIFT R1 | 1,462 | 11,411 | 0.286 | 1,445 | 1,315 | 139 |
| SIFT R2 | 3,504 | 28,156 | 0.374 | 3,470 | 2,583 | 106 |
| SuperPoint R1 | 5,924 | 46,357 | 0.441 | 5,924 | 3,687 | 24 |
| SuperPoint R2 | 16,772 | 132,109 | 0.751 | 16,772 | 3,757 | 9 |

Full-model statistics come from the four saved reconstructions. The last three columns describe **planning**. An ActLoc crop at a sample is the box of nearby points remaining after its error filter. The same 700 locations apply to both ActLoc variants. See [map measurements](run.json) and [per-route counts](../actloc/matrix/planning.csv).

**SIFT path.** We copied the released references, retaining keypoints, descriptors, tracks and poses. We used the designated smaller landmark lists for both planners and the full models for registration. R1 has 434 cameras with at least one associated landmark out of 444. Its SIFT matcher still attempts all 444. All other models have observations in all 444.

**SuperPoint path.** We ran the following [map builder](../actloc/matrix/maps.py) once for the two map settings.

1. Load the R1 camera and image identities. Read the corresponding 640 × 480 reference PNGs. Extract hloc `superpoint_aachen` in grayscale, FP32, max dimension 1,024 with no upscaling. Use nonmaximum suppression radius 3 px, score threshold 0.005, border 4 px and at most 4,096 keypoints per image. The HDF5 cache holds 575,410 reference keypoints and 256-dimensional descriptors.
2. For each mapping camera, consider cameras more than 1 cm away with optical axes less than 100° apart. Take up to 60 nearest by center distance. Deduplicate into 15,666 unordered pairs. This restriction applies to **mapping only**.
3. Keep mutual nearest neighbors with descriptor distance ≤ 0.7. For unit descriptors, squared distance is `2 × (1 − dot product)`. Add 0.5 px for COLMAP's pixel convention, normalize coordinates with the intrinsics, and verify epipolar errors in both directions using known relative poses. The threshold is four times the recorded 2 px keypoint uncertainty, converted to camera coordinates.
4. Write matches and verified pairs to `superpoint.db`. Start each reconstruction from the reference cameras, clear the old points, and triangulate with PyCOLMAP under the R1 or R2 filters. Keep intrinsics fixed. Check every name and extrinsic against the source model to `1e-8` and verify that landmark colors vary.
5. Export each sparse model and copy its complete `points3D.txt` for planning. Both planners run again on these landmarks. Only the supplemental FIF paths are reused between front ends.

**Why this matters.** SuperPoint changes the map, its density, the planning inputs and the localizer. R2 has nearly three times the SuperPoint landmarks of R1, yet ActLoc's error cutoff leaves almost the same count. A SIFT versus SuperPoint difference measures the whole pipeline. A claim about the extractor alone would need a separate controlled experiment.

## 4. Camera paths

[prepare.sh](../actloc/matrix/prepare.sh) stages both SIFT copies and runs the position planner once on R1. The mode name `smoke` selects the position-only branch. The explicit seven routes and `--queries 100` override the short pilot settings. Each route's source file is copied for every feature and map condition. [jobs.py](../actloc/matrix/jobs.py) checks it byte for byte against the source.

| Route | Body start (x, y) m | Body goal (x, y) m | Median camera step | Largest camera step |
|---|---|---|---:|---:|
| Mid | (−4, 16) | (−10, 50) | 0.329 m | 0.765 m |
| Top | (0, 56) | (−22, 53) | 0.205 m | 0.499 m |
| Diagonal | (0, 53) | (−16.5, 16.5) | 0.380 m | 0.887 m |
| Bottom | (0, 53) | (0.5, 21) | 0.305 m | 0.709 m |
| Left | (−4, 16) | (−20, 50) | 0.356 m | 0.832 m |
| Right | (−4, 16) | (0, 50) | 0.389 m | 0.756 m |
| Side | (0, 20) | (−20, 20) | 0.190 m | 0.443 m |

Both endpoint waypoints specify z = 2 m and yaw = 0°. The table shows the **body task** and distances between **camera samples** from [the saved paths](../actloc/matrix/plans.npz). The last saved sample is at 9.9 s. A 10 s endpoint is a boundary condition, so it need not be the last rendered pose.

1. [Load](../load_map.sh) the Voxblox ESDF and GPInfo layers into the [warehouse ROS node](../../act_map_exp/launch/quad_traj_opt_warehouse_gp.launch). The common path has **zero information cost**. Loading the GP layer does not let it steer this path.
2. Solve translation using the [route YAMLs](../../act_map_exp/params/quad_traj_opt/warehouse/) named `warehouse_*_xyz_only.yaml`. Ceres optimizes five polynomial segments over 10 s with a position snap weight of 0.01 and ESDF cost weight of 20,000. Yaw retains its waypoint initialization. The distance penalty uses a 0.5 m vehicle radius and 1.5 m margin. This is a sampled soft cost, with no guarantee of continuous clearance.
3. Form body attitude from acceleration and yaw. Compose the [camera mount](../../act_map_exp/params/quad_traj_opt/warehouse/warehouse_mid_xyz_only.yaml) using `T_wc = T_wb × T_bc`. In body coordinates the camera is offset by (0, 0.3, 0) m. Its right, down and forward axes are +X, −Z and +Y. For example, Mid starts with body (−4, 16, 2) and camera (−4, 16.3, 2).
4. Export 100 camera poses at 0.1 s intervals. Replace only orientation in the four fixed-center policies. Check time and center components against the common trace with absolute tolerance `1e-5`. The minimum distance between any of the 700 common camera centers and any reference center was about 0.172 m. They still observe the same scene from nearby viewpoints.

<details>
<summary>Solver, collision sampling and coordinate conventions</summary>

- The [polynomial solver](../../act_map_exp/include/act_map_exp/quad_traj_opt.h) uses 10 coefficients per position axis and six for yaw or pitch. It penalizes snap of position and angular acceleration. The [implementation](../../act_map_exp/include/act_map_exp/quad_traj_opt_impl.h) samples integral costs every 0.1 s just inside segment bounds, skips negligible speeds and weights potentials by speed and time. These samples differ from the exported query times.
- Ceres uses L-BFGS, 100 iterations maximum, function tolerance `1e-6` and parameter tolerance `1e-8`. The recorded Bottom and Diagonal position fits each have 101 solver entries including initialization. Do not assume every fit converged. The same resulting path went to all four methods. [Base parameters](../../act_map_exp/params/quad_traj_opt/quad_opt_base_params.yaml) and [measured solver counts](run.json) are available.
- `T_wc` maps camera coordinates into world coordinates. The first three entries of its last column give the camera center. The third rotation column is its viewing direction. `T_cw` is the inverse. `stamped_Twc.txt` contains time followed by a row-major 4 × 4 matrix. `stamped_Twc_ue.txt` contains sample index, xyz in meters and Unreal pitch, yaw and roll in degrees. The [converter](../../act_map_exp/colmap_scripts/my_render_ue.py) changes the optical axes and reflects world Y for Unreal. The [pose check](../actloc/compare.py) transforms the result back.

</details>

## 5. PIVOT and ActLoc

[plan.sh](../actloc/matrix/plan.sh) runs all four variants on each map. The centers match. The information available to the planners and their freedom to move differ.

| | PIVOT | ActLoc |
|---|---|---|
| Evidence at a center | 3D directions and distances, optionally depth | Cropped 3D positions, RGB and all reference camera poses |
| Selection | Iterative optimization over a whole path | A learned score for each grid cell, followed by a greedy choice |
| Feasible pointing | Continuous 3D rotations, with fixed initial and final views | 6 elevations × 18 azimuths, roll fixed by the convention |
| Neighbor information | Previous **and next** optical axes | Previous selected cell in Multi, independent maxima in Single |
| Output | 100 poses and, for Depth, surviving landmark indices | 100 poses, score maps, selected cells, point counts and fallback flags |

### PIVOT

1. **Initialize along the path.** At each center, project the displacement to the next center onto the horizontal plane and normalize it. Use the preceding segment at the end. For negligible horizontal displacement, reuse the previous direction, seeded with +X. Start level with the optical axis along that heading. Warm starts are off.
2. **Choose the landmark list at that position.** Depth uses the occlusion procedure below. No Depth skips that procedure and uses all valid planner points. Both omit feature direction and uncertainty weighting.
3. **Score visibility.** For each retained point, form the unit vector from the actual camera center to the point. Its dot product `u` with the optical axis is the cosine of the off-axis angle. A sigmoid gives the highest scores to landmarks inside a cone. A distance weight favors nearer points. The cone half-angle is 30° on R1 and 20° on R2 in both pipelines. The rendered camera always has a 90° horizontal FoV.
4. **Optimize the interior 98 rotations.** Combine the visibility gradient with a term favoring alignment with the two neighboring optical axes. Use 30 iterations of adaptive rotation updates on SO(3). Samples 0 and 99 keep their path-aligned initialization. All 100 are scored. The optimizer can accumulate roll through 3D rotations. Its objective scores the optical axis and has no independent roll target.
5. **Export** `stamped_Twc.txt`, Unreal poses, the loaded point list, timing, run manifest and optional visibility cache. The localizer never sees this cache.

```mermaid
flowchart TD
    P["Camera center and planner landmarks"] --> B{"PIVOT Depth?"}
    B -->|"No"| N["Keep all valid points"]
    B -->|"Yes"| D{"Depth voxel exists?"}
    D -->|"No"| R["Use distance range only"]
    D -->|"Yes"| S["Compare each range to nearby depth rays"]
    S --> Z["Keep the nearest survivor in each angular bin"]
    Z --> C["Cache point indices at this center"]
    C --> V["Apply soft cone and distance weights"]
    R --> V
    N --> V
    V --> O["Update orientation with neighbor continuity"]
```

<details>
<summary>Occlusion test, defaults and the apparently conflicting launch flag</summary>

The [shell wrapper](../../fov_opt/optimize_trajopt.sh) interprets `--without-occlusion` as disabling the **ESDF ray** backend. [plan.sh](../actloc/matrix/plan.sh) independently sets `FOV_OPT_OCCLUSION_BACKEND=depthmap` and the path to `depthmap.proto`, or `none` with no path. We verified `prefilter_backend` in all 56 PIVOT timing files. Collision checking during position planning remains enabled in both cases.

- The [visibility checker](../../act_map/src/visibility_checker.cpp) looks up a depth voxel by camera position. The released layer uses 1 m voxels and 2° angular samples. With no voxel, the configured fallback tests positive distance with no finite upper bound.
- For a valid voxel, use **the voxel origin stored for the depth sample** to form the vector to each point. [Depth lookup](../../act_map/include/act_map/depth_voxel.h) averages finite depth samples in the clipped 3 × 3 angular neighborhood. If none is finite, it returns the central entry.
- [DepthVoxel](../../act_map/src/depth_voxel.cpp) rejects points farther than that depth plus 0.01 m, applies the configured distance bounds, then keeps only the closest remaining point in each angular bin. No point viewing-direction list is supplied. This pass depends on position, so the list is cached across rotation updates. It approximates occlusion and can also thin dense groups of landmarks.
- Median survivors per camera were 183 and 450 for SIFT R1 and R2, and 851 and 1,869 for SuperPoint R1 and R2. `occlusion_visible_indices.txt` holds **indices into the loaded point list**. They are different from COLMAP landmark IDs. The subsequent soft cone is a separate operation.

</details>

<details>
<summary>Exact PIVOT objective and numerical settings</summary>

The [PIVOT paper, §V-C](https://arxiv.org/abs/2609.19510) motivates the experiment. For the executable, follow [optimize.sh](../../fov_opt/optimize.sh) to the sibling repository's `Manifold_cpp/trajectory_test.cpp` and `trajectory_optimization_on_manifold/trajectory_optimizer_copy.h`. The latter is the active header. Look for `BuildPathYaw`, `calculate_FOV_jacobian_for_pose`, `calculate_view_continuity_body_jacobian` and `optimize`.

- Each valid point contributes the gradient of `sigmoid(ks × (u − cos α))` weighted by `1 − (d − d_min) / max(1e−6, d_max − d_min)`. Distances are recomputed over the valid set per pose. The implementation normalizes the visibility gradient by `5 / (π × point count)`. With an empty set the visibility gradient is zero.
- The continuity objective sums dot products of successive viewing directions. Its effective gradient coefficient is `0.2 × 0.5 = 0.1`. The rotation update maps the body increment into the world frame and left-multiplies its exponential. This is an offline trajectory optimization with access to future views.
- The [inherited Optuna file](../../fov_opt/optuna/optuna_best_params.yaml) supplies `ks = 40.93328581559948`, `base_step_scale = 2.6592784791660717`, `min_step_deg = 1.883325430679841`, `max_step_deg = 3.7571113087300274` and `step_norm_mode = points`. The recorded `ks_transition_deg = 15.9` only drives dynamic sharpness when `ks_from_visibility` is enabled. That switch was off.
- [Preparation](../prepare_run.py) sets `max_iteration = 30`, `trajectory_jacobian_step = 0.2` and one fixed cone per map. It replaces the inherited multi-stage cone schedule. The lower step bound decays to zero and the upper bound to half its initial value. The adaptive multiplier starts at 1 and is bounded to 0.1–10. Heavy upper clipping shrinks it by 0.70, heavy lower clipping grows it by 1.15 and little clipping grows it by 1.05. These limits govern **optimizer iterations**. They impose no physical turn-rate constraint between frames.

</details>

### ActLoc

**What SuperPoint means here.** The [ActLoc paper, §§3.3–3.5 and Appendix A](https://proceedings.mlr.press/v305/li25b.html) describes constructing training maps with SuperPoint and hloc, then deriving per-view supervision through hloc and COLMAP localization. The released network consumes landmark and camera features. The 256-dimensional SuperPoint descriptors stay in the matching pipeline. That is why PIVOT can use the same SuperPoint-derived xyz without changing its optimizer.

1. **Load the released model.** Use the binary checkpoint trained from HM3D interiors, with 90 single-floor scenes for training and validation and ten reserved for testing. We used it directly in the warehouse. The public inference release does not supply the full training pipeline. No domain adaptation or retraining took place.
2. **Prepare the same starting landmarks.** [plan.py](../actloc/plan.py) joins the planner IDs back to the full SfM model, checks xyz, then calls the [released preprocessing](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/actloc_core/processing.py). Keep reprojection error strictly below 0.5 px. Subtract the query center while preserving the world axes. Keep points within ±4 m in x and y and ±2 m in z, including the boundaries.
3. **Encode two input streams.** Each landmark provides relative xyz and RGB divided by 255. Each of the 444 mapping cameras provides its relative center and canonical scalar-first world-to-camera quaternion. Camera tokens remain available outside the point crop. Neither a query RGB image nor a PIVOT direction is an input.
4. **Predict one LocMap per usable center.** The [model](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/models/model.py) embeds each stream at width 256, applies six self-attention layers with eight heads per stream, then four bidirectional cross-attention layers. Masked means, concatenation and classification produce two logits for each of 108 directions. Apply a softmax over the two classes per cell and keep class zero. Scores across directions need not sum to one.
5. **Choose an orientation.** In the [released planner](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/planning.py), row and column are zero-based. In warehouse world coordinates elevation is `(3 − row) × 20°` and azimuth is `(column − 9) × 20°`. Cell (3, 9) looks along +X. Transpose the returned world-to-camera rotation for `T_wc` and preserve the source center in double precision.
6. **Handle empty crops.** The release raises an error. Our wrapper holds the last cell, using +X for a leading gap. The next valid prediction uses the held direction as its prior. An entirely empty route would stop planning. Missing score grids stay NaN. Held views are rendered and count in the main denominator. Both variants use this rule.

| Viewer name | Selection rule |
|---|---|
| **ActLoc Multi** | Choose the highest score initially. Then maximize `score − 0.02 × (abs(Δrow) + min(abs(Δcol), 18 − abs(Δcol)))`. The yaw index wraps. |
| **ActLoc Single** | Set λ to zero for independent maxima on valid crops. Same binary network, same maps and same hold rule. |

**Two naming and replication traps.** Here Multi means a multi-view selection rule. The paper's Appendix B.2 also describes a separate multiclass model, which we did not run. Equation 2 describes a mixed cost with a Mahalanobis term. The release implements a wrapped grid distance and a reward maximization. We used that code and its default λ. The paper tunes λ and samples OMPL paths every 20 cm in sparsified HM3D scenes. Our spacing, scene, camera protocol, localizer and CPU execution differ. This is a transfer evaluation of the released policy.

**Camera transfer also matters.** The [released mesh capture example](https://github.com/cvg/ActLoc/blob/8614dc4a9c470736871d24cf92dde8f8e7f45cf9/capture_predicted_views.py) uses 320 × 320 with focal length 277 px. The warehouse uses 640 × 480 with focal length 320 px for every policy. ActLoc receives no query-intrinsics token. The example alone does not establish the exact camera used for every training label.

## 6. FIF

The [Fisher Information Field paper](https://arxiv.org/abs/2008.03324) motivates estimating pose information from expected landmark observations. The field lets a planner query an approximation of the Fisher information at a pose without matching a rendered image during optimization. **GP-D** uses a Gaussian-process approximation of visibility and a determinant-based information score.

1. Use the R1 SIFT-based GPInfo and occupancy layers, the common ESDF, the Mid task and the same 10 s horizon. The [launch file](../../act_map_exp/launch/quad_traj_opt_warehouse_gp.launch) selects `fov45_fs70_lm1000_k15`. The [GP-D variation](../../act_map_exp/params/quad_traj_opt/warehouse/variations/gp_det.yaml) selects `det`. `calculate_info_from_pc=false` routes information queries to the saved field.
2. At each integral sample, derive the body pose, compose the camera mount, and evaluate the field at the camera pose. Convert the [stabilized log determinant](../../act_map/src/info_utils.cpp) to an [information penalty](../../act_map/src/information_potential.cpp). It falls quadratically to zero at the information threshold for nonnegative inputs. The solver weights the penalty by speed and sample duration. It can skip failed field queries. The final sampled information logs contained 99 finite entries for each path.
3. Optimize translation and attitude jointly. Both use position snap weight 0.01, yaw acceleration 2, ESDF 20,000 and information 2. The pitch variant adds camera pitch acceleration weight 2. Both reached the 100-iteration cap. We retained the resulting trajectories. Convergence is unconfirmed.
4. [fif.py](../actloc/matrix/fif.py) imports the two [validated plans](../PITCH_VALIDATION.md) from the run identified by `$FIF_ASSETS/pitch-validation-run-path.txt`. Render each once and give its same 100 images to both localizers. The SuperPoint result tests those frozen SIFT-planned poses. No SuperPoint GP field was built.

| Recorded path | Degrees of freedom | Maximum distance from shared path |
|---|---|---:|
| FIF GP-D | Joint body xyz and yaw. Body tilt follows acceleration. Fixed camera mount. | 3.44 m |
| FIF GP-D + pitch | Same variables plus a [quintic camera pitch trajectory](../POLYNOMIAL_PITCH.md). Compose `T_wb × T_bc × R_x(pitch)`. Pitch ranged from −27.26° to +34.24°. | 1.92 m |

The pitch extension is local to this fork. Neither version enforces a hardware gimbal envelope. Even a shared timestamp can correspond to very different visible geometry. Only these two FIF variants have scored rows in this supplement. Other PC, GP, quadratic and no-information baselines in the general warehouse scripts are outside this run.

<details>
<summary>Why recomputing a GP-D trajectory can change the result</summary>

The [information potential](../../act_map/include/act_map/information_potential.h) estimates its threshold using simulated observations. The [warehouse parameters](../../act_map_exp/params/quad_traj_opt/quad_opt_base_params.yaml) request 50 groups of 200 random landmarks at depths of 0.3–1 m. The [remaining defaults](../../act_map_ros/src/params_reader.cpp) specify 90° FoV, 1 px noise and cost 100 at zero information. These are calibration samples for the penalty, separate from the released SfM points. The code seeds a generator from `std::random_device`. To compare new field variants, record the resulting thresholds and seed the generator explicitly. For the reported measurements use the archived camera transforms.

</details>

## 7. Rendering and image recovery

Each planned pose is an independent still image. There is no flight controller tracking the planned rotations, video motion blur model, odometry prior or feedback from the previous localization.

1. [Workers](../actloc/matrix/render.py) start isolated UnrealCV ports with shared scene content and private writable state. The [known-view probe](../probe_renderer.py) checks the renderer before queries. This run used the guest desktop and later a private Xorg dummy display after the desktop server stalled.
2. [my_render_ue.py](../../act_map_exp/colmap_scripts/my_render_ue.py) sends location in centimeters and rotation rounded to 0.01°. The camera is `PINHOLE 640 480 320 320 320 240`, meaning 640 × 480, focal lengths 320 px and principal point (320, 240). Horizontal FoV is 90° and vertical FoV is about 73.74°.
3. Wait two seconds of wall time, request a lit PNG and check its dimensions. If every channel is spatially constant, wait and retry once at the same pose. If it remains uniform, keep the request in **Original**. Files are numbered `00000.png` through `00099.png`.
4. Write the intrinsic list and the ground-truth `T_cw` from the rounded command. [Validation](../actloc/matrix/jobs.py) checks filenames, nonempty files, calibration and all 100 commanded poses. The original ground truth describes commanded poses. Replacement captures also check simulator pose readback.
5. Two R1 SIFT Mid batches, PIVOT Depth and ActLoc Multi, reused earlier full-length captures and registrations after a byte comparison of commands and a new audit. The five-image smoke test contributes no scores.

### Why there are two versions

The renderer sometimes returned a solid black image even after retrying. At one unchanged pose the renderer produced a valid image, a black image, then a valid image. This failure was uneven across methods. For example, SuperPoint PIVOT Depth had 186 affected queries and ActLoc Multi had 16.

```mermaid
flowchart TD
    A["Original PNG after normal retry"] --> B["Keep original image, pose and score"]
    A --> C{"All three RGB channels constant?"}
    C -->|"No"| D["Reuse identical image and score"]
    C -->|"Yes"| E["Repeat the same pose and check readback"]
    E --> F{"Nonuniform RGB?"}
    F -->|"No"| E
    F -->|"Yes"| G["Save first usable PNG and rerun localization"]
    D --> H["Recaptured ledger"]
    G --> H
    B --> I["Audit both versions"]
    H --> I
```

- [Detection](../actloc/matrix/recover.py) uses RGB ranges alone. A textured image stays even when localization fails badly. The test cannot detect stale but textured frames or other subtle rendering errors.
- [Recapture](../actloc/matrix/recapture.py) checks horizontal FoV, position within 0.1 cm and wrapped angles within 0.01°. Retries can move away and return, or restart the renderer. We keep the first nonuniform result at the same requested pose. After a VM restart left 73 replacement images empty on Side, we restored those captures and reran the affected registrations.
- [Rescoring](../actloc/matrix/rescore.py) runs SIFT on the affected subset and restores original indices. SuperPoint fills only missing estimates. [Final verification](../actloc/matrix/finalize.py) compares calibration and ground-truth files, validates unchanged images and scores, and records both PNG hashes for every replacement.
- **1,284 of 11,200** fixed-center images and **17 of 200** distinct FIF images were affected. Each FIF image is evaluated twice, giving **1,318 of 11,600** affected queries. [The change ledger](../actloc/matrix/results/capture_quality.csv) identifies every one. Both versions keep every requested sample.

## 8. Registration and scoring

The task is image-based absolute pose estimation against a **fixed metric map**. Within each map and front end every method uses the same registration code. There is no query-to-query matching, query-pose retrieval, local tracking or reference pose update.

| Step | SIFT | SuperPoint |
|---|---|---|
| Reference | Copy released database, images and sparse model | Load fixed PyCOLMAP model and cached reference descriptors |
| Query | COLMAP CPU SIFT | Same grayscale SuperPoint model and settings as mapping |
| Search | Pair every query with all 444 references | Check every reference with mapped points, 444 here |
| Match | Ratio and distance tests, cross-check, pairwise geometric verification | Mutual nearest descriptors within 0.7, then keep mapped observations |
| Pose | COLMAP `image_registrator` | hloc `QueryLocalizer` calling PyCOLMAP absolute pose estimation |
| Acceptance | Fixed intrinsics, 12 px absolute-pose error setting and ≥10 inliers plus native checks | Fixed intrinsics, 12 px RANSAC and ≥10 inliers plus native checks |

Both branches associate a query pixel with a 3D landmark through the matching reference keypoint's track. A perspective-n-point solver (PnP) estimates camera pose from these 2D–3D pairs. RANSAC tests pose hypotheses against the matches and counts consistent pairs. Repeated warehouse textures can support an incorrect hypothesis.

<details>
<summary>SIFT extraction, matching and solver parameters</summary>

[Evaluation](../actloc/matrix/evaluate.py) generates a relative image list, then calls [register_images_to_model.py](../../act_map_exp/colmap_scripts/register_images_to_model.py) and [COLMAP helpers](../../act_map_exp/colmap_scripts/utils/colmap_utils.py). Each batch uses a working copy of the database. The base stays fixed. The wrapper assigns the supplied PINHOLE parameters to each query and disables focal-length and extra-parameter refinement.

- Query SIFT defaults at the pinned binary include max image size 3,200, max 8,192 features, first octave −1, four octaves, three levels per octave, peak threshold 0.006667, edge threshold 10 and up to two orientations. Affine shape, upright mode and domain-size pooling are disabled.
- `matches_importer --match_type pairs` uses ratio 0.8, distance 0.7, cross-check on, max 32,768 matches, geometric error 4 px, confidence 0.999, max 10,000 trials, minimum inlier ratio 0.25 and 15 inliers for a verified pair. Guided matching is off.
- The absolute pose stage has a separate minimum of **10** inliers, overriding the binary default of 30. The native minimum inlier ratio is 0.25. The [registration check](../actloc/compare.py) verifies that the 444 reference poses were preserved. The legacy pose-error script's 0.5 m and 10° diagnostic does not define the primary pass rate.

</details>

<details>
<summary>SuperPoint matching, sampling and solver parameters</summary>

[localize.py](../actloc/matrix/localize.py) converts query pixels to grayscale in [0, 1]. The default hloc sampling convention is used. Keypoints get the COLMAP +0.5 px offset. Reference keypoints are checked against the fixed model.

- Mapped reference descriptors choose their nearest query. A proposed pair must still win in the reverse search against **all** descriptors in that image, including unmapped competitors. The [parity test](../actloc/matrix/test_matrix.py) checks this optimization.
- Deduplicate identical `(query keypoint index, 3D point ID)` pairs. One query keypoint can still correspond to several different landmarks across images. The inlier count therefore need not count distinct query pixels. There is no extra SIFT-style pair verification for these query matches.
- With at least ten correspondences, [hloc](https://github.com/cvg/Hierarchical-Localization/blob/3bdf494c852f157db57a1cf2039a6c826d52e702/hloc/localize_sfm.py) passes indexed 2D pixels and 3D coordinates to PyCOLMAP. Besides the explicit error limit, the 0.6.1 defaults include estimated inlier ratio 0.01 for RANSAC sampling, confidence 0.9999, 1,000 to 100,000 trials and up to 100 refinement iterations. The 0.01 sampling assumption differs from an acceptance filter. Focal and extra-parameter refinement are off.
- Save the number of keypoints, unique correspondence pairs, inliers and the inverse of the returned world-to-camera pose. The paper does not fully specify a matching recipe. This is our documented warehouse implementation.

</details>

### Exactly what counts

[compare.py](../actloc/compare.py) and [report.py](../actloc/matrix/report.py) compute the scores. [audit.py](../actloc/matrix/audit.py) independently reconstructs estimates from the Unreal pose ledger and compares the recomputed errors to the saved rows with absolute tolerance `1e-6` and relative tolerance `1e-9`.

| Quantity | Definition |
|---|---|
| Ground truth | COLMAP world-to-camera quaternion `qw qx qy qz` and translation `t` from the rounded commanded pose. Camera center `C = −R_cwᵀ t`. |
| Translation | Euclidean distance between estimated and true camera centers in meters |
| Rotation | Angle in degrees of `R_cw,true × R_wc,estimated`, including roll |
| Miss | No pose. Both errors are NaN. The request remains in the denominator. |
| Outside | Pose returned, but one or both errors reach or exceed the chosen limits |
| Pass | Both errors finite and strictly below their limits. Rate equals passes divided by all requests in the stated subset. |
| Thresholds | 0.1 m / 1°, 0.25 m / 2°, 0.5 m / 5°, **5 m / 10°**. The last follows the [ActLoc trajectory evaluation, §4.2](https://proceedings.mlr.press/v305/li25b.html). |
| Error summaries | Registered means include every finite outlier. Successful-only means condition on the 5 m / 10° pass. The separate fractions over 1 m or over 10° count finite violations divided by all requests. |
| Pairing | Join by feature, map, route and sample. Compare only complete groups. Use the same mask on both methods. For FIF join by time and show center separation. |

One map × one feature pipeline × one method gives **700** queries. Pooling the two maps gives **1,400**. Both maps revisit the same physical routes. [Pooled rows](../actloc/matrix/results/pooled.csv) also show nonempty crops, empty crops, all four registered with a nonempty crop, and both primary methods registered with a nonempty crop. Those conditional subsets can answer diagnostic questions but remove failures.

## 9. Results and sanity checks

These are **Recaptured** results at 5 m / 10°, with misses included. Each map cell in the first table has 700 requests. [Full tables](../actloc/matrix/results/README.md) include the original version, stricter thresholds, counts and paired disagreements.

| Fixed-center policy | SuperPoint R1 | SuperPoint R2 | SIFT R1 | SIFT R2 |
|---|---:|---:|---:|---:|
| PIVOT Depth | 91.6% | 93.6% | 61.1% | 79.6% |
| PIVOT No Depth | 89.7% | 91.7% | 60.0% | 76.6% |
| ActLoc Multi | 74.9% | 70.0% | 45.4% | 59.3% |
| ActLoc Single | 71.4% | 71.9% | 42.4% | 63.6% |

**Three ways to challenge the headline.**

1. **Remove every pair touched by a recapture.** Comparing PIVOT Depth with ActLoc Multi on the same originally usable SuperPoint pairs gives 90.6% vs 73.0% on R1 (629 pairs) and 92.5% vs 70.8% on R2 (572 pairs). The gap persists. The chosen subset can still favor particular viewpoints.
2. **Remove empty ActLoc crops.** On the remaining 1,367 SuperPoint locations, PIVOT Depth passed 1,263 and ActLoc Multi passed 988. Separately, removing PIVOT's depth filter gives 1,270 passes out of all 1,400. At 0.1 m / 1°, No Depth passed 1,214 versus 1,203 with depth. The preferred variant depends on the mission tolerance.
3. **Look at individual routes.** ActLoc Multi beat PIVOT Depth on SuperPoint R1 Side (88% vs 83%) and Top (68% vs 66%). PIVOT Depth led on the other 12 map–route combinations. On SIFT, ActLoc Multi led on R1 Right, R1 Top and R2 Top.

**Registration can be misleading.** The corrected SuperPoint runs returned 5,600 poses. Only 4,583 passed. On R1 Bottom, ActLoc Multi frame 40 had 21 inliers and roughly 2.66 × 10¹⁴ m translation error. This extreme estimate is preserved as a failure. Use success, missed and outside counts, medians and tail plots together. A mean alone is unstable here.

**The historical PIVOT numbers also differ.** On SIFT, PIVOT Depth missed 272/700 (38.9%) on R1 and 120/700 (17.1%) on R2 after recapture. [PIVOT Table I](https://arxiv.org/abs/2609.19510) reports 29.6% and 2.4% registration failure. This comparison counts only missing poses. Route selection, old tuning and initialization, reference processing, renderer and localizer versions are possible sources. We have not isolated a cause. See the [historical command review](../HISTORICAL_COMMAND_REVIEW.md).

### What a camera would have to do

Each row contains 2,772 successive optical-axis changes, calculated within 28 trajectories of 100 poses each. The angle is `acos(clamp(dot(vₜ, vₜ₊₁), −1, 1))` for unit forward vectors. A pure roll contributes zero to this diagnostic. [run.json](run.json) also gives full rotation changes.

| Policy | Mean step | 95th percentile | Largest step |
|---|---:|---:|---:|
| PIVOT Depth | 3.56° | 15.71° | 83.01° |
| PIVOT No Depth | 2.45° | 10.86° | 85.25° |
| ActLoc Multi | 5.68° | 43.96° | 180° |
| ActLoc Single | 11.52° | 80.61° | 180° |

The 0.1 s sample clock and 2 s render settling time answer different questions. The first determines required motion. The second lets a simulator return a still image. Passing a query provides no evidence that a gimbal could make the intervening turn.

### Where FIF fits

On **Mid / R1 only**, each rate is out of 100 and includes failures. All six can be viewed together. The rows below compare the total outcome at equal times.

| Method | SuperPoint | SIFT |
|---|---:|---:|
| PIVOT Depth | 100% | 57% |
| PIVOT No Depth | 100% | 55% |
| ActLoc Multi | 72% | 51% |
| ActLoc Single | 63% | 47% |
| FIF GP-D | 80% | 56% |
| FIF GP-D + pitch | 93% | 47% |

[Open the viewer](http://127.0.0.1:8501) at **Mid → R1 → SuperPoint → frame 24**. PIVOT and ActLoc both pass. GP-D returns a pose about 43 m away. Switch to Original to see the capture failure at that timestamp. The [screenshot](../viewer/inspector.png) shows the replacement. Try **Methods disagree** to step through counterexamples and **Head-to-head** for the paired count.

## 10. Fairness decisions

**The first decision is the claim.** My recommendation is to publish two separate comparisons. The primary one should ask which method points better from identical centers under a common camera budget. The secondary one should ask which complete planner delivers better localization while completing the same task. The current results are a useful native-policy baseline for designing those tests.

```mermaid
flowchart TD
    A{"What do we want to compare?"}
    A -->|"Scoring a view"| B["Identical centers and candidate grid"]
    A -->|"Choosing a sequence"| C["Identical centers, motion limits and lookahead"]
    A -->|"Completing a route"| D["Common task and dynamics, independent paths"]
    B --> E["Rank directions with each score"]
    C --> F["Evaluate physically reachable orientations"]
    D --> G["Include native FIF and track route costs"]
    E --> H["Frozen evaluator and held-out test routes"]
    F --> H
    G --> H
```

### Decisions to settle before the next run

The right column proposes controls. These experiments remain open.

| Decision | Why it changes the interpretation | Recommended control |
|---|---|---|
| **1. Which methods belong in the same table?** | FIF moves the camera center. A different view can come from changing position or orientation. | Keep native GP-D and GP-D + pitch in the trajectory table. For the pointing table, add a clearly labeled FIF adaptation that queries the field at the same camera centers and directions. |
| **2. Which motions are reachable?** | ActLoc has a roll-free 20° grid. PIVOT has continuous rotations and fixed endpoint directions. Joint FIF has body and mount constraints. | Start with the same 108 directions, equal start and end rules and no roll. Separately evaluate native orientations with the same measured pitch, roll, angular speed and acceleration limits. Apply limits before rendering. |
| **3. How much future path is available?** | PIVOT uses both neighbors, ActLoc Multi is greedy and FIF jointly optimizes a full trajectory. | For a score comparison, use one shared sequence selector and motion penalty on each method's standardized scores. For online claims, give every policy the same lookahead and computation deadline. Keep native selectors as a separate ablation. |
| **4. Which features and map evidence are available?** | Depth favors visibility filtering. ActLoc additionally sees RGB and mapping poses. Its strict crop changes effective coverage. | Use shared SuperPoint as the primary transfer condition and SIFT as the historical condition. Show PIVOT with and without depth. Also test the same starting error-filtered list and matched spatial density. Preserve ActLoc's native preprocessing in the main result. |
| **5. Which camera and map changes are coupled?** | R1 and R2 change triangulation filters, density and PIVOT's cone together. The rendered FoV stays fixed. | Cross both cone sizes with both maps. Hold rendered calibration constant. For a SuperPoint joint-planning comparison, regenerate the GP field from the same SuperPoint reference and verify its coverage. |
| **6. How should the localizer be standardized?** | SIFT and SuperPoint differ in matching, geometric verification, correspondence multiplicity and solver behavior. SuperPoint can return implausible poses. | Freeze one evaluator per condition for all methods. Before testing, validate duplicate handling, inlier support, spatial spread and solver degeneracy on separate data. Report unfiltered estimates too. Use one common matcher and PnP implementation for any extractor-only claim. |
| **7. What sampling and fallback rules apply?** | ActLoc's motion penalty is per step. Holding on an empty crop can hide coverage problems. | Repeat with 20 cm arc-length spacing for all policies. Keep timed samples for physical motion tests. Predeclare a common initial orientation and an empty-input rule. Publish all requests, coverage and matched nonempty subsets. |
| **8. How much tuning and scene transfer are allowed?** | PIVOT inherited Optuna parameters. ActLoc used a default λ and an indoor HM3D checkpoint. The original tuning split is uncertain. | Freeze this run as exploratory. Use equal search budgets on separate validation routes, then lock all parameters before new routes or scenes. Separate zero-shot and adapted models. Repeat stochastic components with logged seeds. |
| **9. What counts as success?** | 5 m / 10° is permissive for many robots. The method ranking can change at tighter limits. Neighboring frames are correlated. | Choose the primary tolerance from the task before testing. Retain all four thresholds, missing and incorrect poses, paired wins, per-route differences and route-level uncertainty. Add independent scenes before claiming generality. |
| **10. How should capture failures be treated?** | Uniform-frame rates differed substantially between policies. | Predefine quality checks and a retry budget, interleave methods, record each attempt and compare with original and mutually usable pairs. Validate a subset on a hardware renderer. Never retry based on pose error. |
| **11. What counts as runtime and planning success?** | Different hardware paths, preparation costs and unconverged optimizations confound speed and quality. | Fix hardware, concurrency, warm-up, seeds and repetition count. Separate map build, loading, planning and localization. Report convergence, path length, clearance, tracking error, maneuver cost and task completion alongside pose accuracy. |

**Suggested order.** First run a common-grid comparison at the saved centers with the same start rule and sequence selector. This isolates how well each method ranks views. Then apply the target camera's measured motion limits to the native selectors. Finally extend joint FIF to all routes and both maps with matched fields. New test scenes and frozen settings are essential for a generalization claim.

## 11. Reproduce the run

### Inspect the saved results without a simulator

From the repository root, use the [viewer setup](../viewer/README.md) once on a fresh checkout with `uv` available. The development VM already has this environment. If the server is active, [open it](http://127.0.0.1:8501).

```bash
bash warehouse_rebuild/viewer/setup.sh
.actloc/viewer_env/bin/python warehouse_rebuild/viewer/test_viewer.py -v
bash warehouse_rebuild/viewer/run.sh
```

The server listens on VM loopback. A checkout without the live matrix uses seven tracked preview ZIPs, plans, scores and estimates. To exercise this mode on the VM, set `PIVOT_MATRIX` to a nonexistent directory and `VIEWER_PORT` to a free port. The 320 × 240 previews are for inspection. All feature extraction used the 640 × 480 inputs.

<details>
<summary>Recompute the two headline comparisons from Git with standard Python</summary>

Run this at the repository root. The script counts each finite or missing request exactly once. A missing error is stored as `nan`, which fails the threshold check.

```bash
python3 - <<'PY'
import csv
from pathlib import Path
results = Path("warehouse_rebuild/actloc/matrix/results")
for name, folder in [("Original", results / "original"), ("Recaptured", results)]:
    with (folder / "queries.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 11200
    for feature in ("superpoint", "sift"):
        for policy in ("optimized_depthmap", "optimized_none", "actloc", "actloc_single"):
            q = [r for r in rows if r["features"] == feature and r["method"] == policy]
            assert len({(r["dataset"], r["route"], r["sample"]) for r in q}) == len(q) == 1400
            n = sum(float(r["translation_m"]) < 5 and float(r["rotation_deg"]) < 10 for r in q)
            print(name, feature, policy, n, len(q), f"{n / len(q):.1%}")
PY
```

</details>

### Rerun the simulation on the warehouse VM

The [base runbook](../RUNBOOK.md) explains building both repositories and restoring the maps. For a new VM, complete that setup first. Use the [matrix instructions](../actloc/matrix/README.md) for this comparison. The generic warehouse `full` protocol selects other methods.

**1. Start the ROS master and GPInfo server** using [the runbook terminals B and C](../RUNBOOK.md#4-start-the-renderer-and-ros). Leave a working X display available. The matrix starts its own renderers, so the standalone desktop renderer is optional. Use a new output root. The working directory of the recorded run occupies about 28 GiB including temporary files, in addition to installed assets.

```bash
source ~/fov_ws/warehouse.env
cd "$FIF_REPO"
tools="$FIF_HANDOFF/actloc/matrix"
root="$FIF_REPO/act_map_exp/trace_actloc/matrix-$(date -u +%Y%m%dT%H%M%SZ)"
sha256sum -c "$FIF_HANDOFF/environment/SHA256SUMS"
bash "$tools/setup.sh"
.actloc/venv/bin/python "$FIF_HANDOFF/actloc/test_baseline.py" -v
bash "$tools/prepare.sh" "$root"
```

**2. Capture and register.** These are background systemd user services with shared queues. Use one matrix at a time because unit names and renderer ports are shared. A new run renders all plans. It does not import the pilot results automatically.

```bash
bash "$tools/start.sh" "$root" 'render 9012' 'render 9013' 'render 9014' 'render 9015' \
  'evaluate sift' 'evaluate superpoint' 'report --watch'
cat "$root/report/status.json"
systemctl --user list-units 'actloc-*'
```

Wait for 112 scored batches and 28 complete groups. To resume, restore the same `root` variable and repeat the start command. Keep the existing plans. Inspect `$root/logs/` after a crash and check files for truncation before trusting completion markers.

**3. Add the separate FIF runs and recapture pass.** The first command requires the archived pitch-validation plans on this VM. Verify `$FIF_ASSETS/pitch-validation-run-path.txt` and the two `planned/` subdirectories described in [fif.py](../actloc/matrix/fif.py). The [pitch instructions](../POLYNOMIAL_PITCH.md) explain the joint modes for generating new plans. Without the archived plans, omit the FIF command and label the run as fixed-center only.

```bash
bash "$tools/worker.sh" "$root" fif 9016
bash "$tools/start.sh" "$root" 'recover scan' 'recover capture 9017' 'recover capture 9018' 'rescore'
systemctl --user list-units 'actloc-*'
```

**4. Finalize after the recovery workers finish.** The finalizer rechecks both versions and writes the audit. The last command opens the new run on an alternate port.

```bash
bash "$tools/worker.sh" "$root" finalize
cat "$root/recovery/report/complete.json"
PIVOT_MATRIX="$root" VIEWER_PORT=8502 bash "$FIF_HANDOFF/viewer/run.sh"
```

For the recorded run, the final audit covered 116 batches and 11,600 requests. It verified 8,299 returned poses in Original and 9,404 in Recaptured, including FIF. The number of black frames, numerical estimates and solver iterations can vary on a repeat. Do not use those counts as targets for stopping or retrying.

## 12. File index

On the VM, `M = $FIF_REPO/act_map_exp/trace_actloc/matrix`. A typical batch is `$M/superpoint_r1_a30/traj_opt_xyz/warehouse_mid/warehouse_mid_none/actloc/`. The parent `warehouse_mid_none` denotes the common position-only plan. The final directory chooses the pointing policy.

| What to inspect | File or folder |
|---|---|
| Common inputs and orientation sequence | [planning.csv](../actloc/matrix/planning.csv), [plans.npz](../actloc/matrix/plans.npz), `stamped_Twc.txt` and `stamped_Twc_ue.txt` in the VM batch |
| PIVOT settings and visibility | `pivot_params.yaml` in the run, `optimization_run_manifest.json`, `optimization_timing.csv` and `occlusion_visible_indices.txt` in the batch |
| ActLoc decisions | `actloc.json`, `decisions.csv` and `locmaps.npz`. The tracked plan archive stores Multi scores and crop counts, plus both variants' chosen cells. |
| Image inputs and known answers | `rendering/images/`, `rendering/img_nm_to_colmap_cam.txt` and `rendering/img_name_to_colmap_Tcw.txt`. [Portable preview packs](../actloc/matrix/results/previews/) are tracked. |
| Individual estimates | `registered_poses_ue.txt`, `pose_errors.txt`, `checked.json` and [localizations.npz](../actloc/matrix/results/localizations.npz). SuperPoint also has `estimates/NNNNN.json`. |
| Per-sample and aggregate metrics | [queries.csv](../actloc/matrix/results/queries.csv), [metrics.csv](../actloc/matrix/results/metrics.csv), [pooled.csv](../actloc/matrix/results/pooled.csv) |
| FIF supplement | `$M/fif/`, [fif_queries.csv](../actloc/matrix/results/fif_queries.csv), [fif_metrics.csv](../actloc/matrix/results/fif_metrics.csv), [fif_localizations.npz](../actloc/matrix/results/fif_localizations.npz) |
| Original versus recaptured | VM `$M/report/` and `$M/recovery/report/` correspond to Git [original/](../actloc/matrix/results/original/) and [results/](../actloc/matrix/results/). [Replacement hashes](../actloc/matrix/results/capture_quality.csv), [main audit](../actloc/matrix/results/audit.csv), [FIF audit](../actloc/matrix/results/fif_audit.csv), [completion record](../actloc/matrix/results/complete.json). |

**Archive keys.** Start with `superpoint_r1_a30-warehouse_mid-actloc`. In `plans.npz` that key contains a 100 × 17 trace. Suffixes `-scores`, `-counts` and `-cells` give the 100 × 6 × 18 grid, per-frame counts and selected row/column. In `localizations.npz` use `-Twc` for 100 estimated 3 × 4 transforms, `-ground-truth-Tcw` for quaternion and translation, and `-support` for SuperPoint keypoints, correspondence pairs and inliers. Missed estimates are NaN. [landmarks.npz](../actloc/matrix/results/landmarks.npz) contains planner xyz by feature and map for visualization.
