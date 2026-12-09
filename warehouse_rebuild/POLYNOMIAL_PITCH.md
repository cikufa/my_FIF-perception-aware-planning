# Polynomial planning with independent camera pitch

The reconstruction is preserved locally on `revbuild` in both repositories. FIF pitch development is on `poly-yaw-pitch`; PIVOT stays on `revbuild`. No branch has been pushed.

## Model and configuration

The original planner derives body roll/pitch from acceleration and optimizes body xyz/yaw. This extension adds an independent quintic camera-pitch polynomial, rotating about the optical right axis at the camera centre. Positive pitch raises the optical axis. Camera pitch is in radians internally and in the diagnostic output; waypoint angles are degrees.

```
Twc(t) = Twb(xyz(t), acceleration(t), yaw(t)) * Tbc * Rx(camera_pitch(t))
```

The final Rx rotates orientation only; the camera centre remains `twb + Rwb * tbc`. Body attitude is still recovered from acceleration/yaw. This models a tilting camera rather than an independently pitch-controlled quadrotor body. Pitch has no additional roll variable or hardware angle/rate limits in this implementation.

- `ceres_opt_type: JointYawPitch`: optimize xyz, body yaw and camera pitch together.
- Existing `Joint`: retain xyz/yaw optimization with fixed camera pitch.
- Existing four-column waypoints `[x, y, z, yaw_deg]` use zero initial/fixed waypoint camera pitch.
- Five-column waypoints `[x, y, z, yaw_deg, camera_pitch_deg]` specify camera pitch at each supplied waypoint.
- Add `PitchDynamic` to `ceres_cost` to penalize integrated squared pitch acceleration, matching the yaw smoothness model. The provided example uses weight 2.0, matching `YawDynamic`.
- Pitch waypoint values and endpoint derivative constraints follow the existing yaw polynomial rules. Intermediate free polynomial constraints are optimized.
- `YawPitch` optimizes yaw/pitch while keeping the initial linear position polynomial fixed. It does not import a saved xyz path, and the nonzero camera lever arm means yaw can still move camera centres. It is not the previously planned matched-position protocol.

A complete example is `act_map_exp/params/quad_traj_opt/warehouse/warehouse_mid_yaw_pitch.yaml`. The information objective, its gradients, saved `Twc`, visible-point diagnostics, RViz and playback all use the pitched camera pose. The original `stamped_Twb.txt` remains the physical body pose.

## Build after changing branches

```bash
source ~/fov_ws/warehouse.env
~/fov_ws/tools/warehouse-bionic bash --noprofile --norc
source /opt/ros/melodic/setup.bash
export PATH="$FIF_PY3/lib/python3.6/site-packages/cmake/data/bin:$PATH"
cd "$FIF_CATKIN"
catkin build act_map_exp --no-deps -j 6
```

Restart planner nodes after building so they use the new executable. Switching a Git branch does not switch an already built binary; rebuild on the selected branch before running it.

## Run a selected comparison with pitch enabled

Start the original renderer, ROS master and four planner servers as in [RUNBOOK.md](RUNBOOK.md). From a fresh experiment terminal:

```bash
source ~/fov_ws/warehouse.env
runner="$HOME/fov_ws/tools/warehouse-bionic"
run="$HOME/fov_ws/runs/r1_a30-mid-yaw-pitch-$(date -u +%Y%m%dT%H%M%SZ)"
"$runner" "$FIF_PY3/bin/python3" "$FIF_REPO/warehouse_rebuild/prepare_run.py" \
  "$FIF_REPO" "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_r1_a30" \
  "$run" r1_a30 full --camera-pitch \
  --trajectories warehouse_mid --variations none gp_det --queries 100
"$runner" bash "$FIF_REPO/warehouse_rebuild/run_protocol.sh" r1_a30 full "$run" all
```

`--camera-pitch` copies selected baseline configs into `RUN/planner_inputs/`, sets `JointYawPitch`, adds `PitchDynamic` with the corresponding yaw weight, and selects those copies in `plan_variants.yaml`. It requires protocol `full`, because the stock smoke protocol copies the xyz-only result instead of independently planning a baseline. Omit selection flags for all configured routes/baselines; use `r2_a20` and its matching reference for the other dataset. Omitting `--camera-pitch` retains legacy planning.

Inputs are the same warehouse ESDF/FIF layers and planner waypoints. Outputs follow the existing run tree, with the additional file `stamped_camera_pitch_rad.txt` in each planned method directory and `optimized_camera_pitch: true` in `ceres_summary.yaml` for the new joint mode. `stamped_Twc.txt` and `stamped_Twc_ue.txt` include the actual pitch rotation and remain the renderer inputs.

This command enables joint planning for the whole-pipeline comparison. It does not establish the proposed controlled comparison: joint optimization changes translations, and PIVOT still receives the separate xyz-only path. Matching paths, query positions, filters and feasible pointing remains a separate experiment protocol. Soft PC-T/PC-D and the 2-degree reference have not been implemented by this change.

## Validation

The new `test_quad_traj_opt_pitch` checks camera-centre invariance, positive pitch direction, the rotation Jacobian, full parameter packing/cost-only evaluation, all-parameter finite differences for polynomial smoothness, and full-objective pitch finite differences with the released quadratic warehouse field. It requires a running ROS master and the restored warehouse assets. Existing rotation and polynomial helper tests cover the original model.

```bash
# Inside the ROS shell from the build commands:
catkin build act_map_exp --no-deps -j 4 --make-args \
  test_quad_traj_opt_pitch test_exp_utils test_poly_traj_helper
source "$FIF_CATKIN/devel/setup.bash"
"$FIF_CATKIN/devel/lib/act_map_exp/test_quad_traj_opt_pitch"
"$FIF_CATKIN/devel/lib/act_map_exp/test_exp_utils"
"$FIF_CATKIN/devel/lib/act_map_exp/test_poly_traj_helper"
```

Validation logs are in `~/fov_ws/warehouse_assets/logs/polynomial-*.log`. `~/fov_ws/warehouse_assets/pitch-validation-run-path.txt` records a separate planning test with legacy Joint and JointYawPitch on the r1_a30 warehouse using GP-D. It does not contain a new rendering/localization comparison. Both runs reached their 100-iteration budget, so their outputs verify the implementation without establishing optimizer convergence or comparative localization performance.

The released FIF field evaluator computes position gradients using a coarse 0.1-voxel finite-difference stencil. In the validation fixture its existing xyz/yaw derivatives differ from tiny-step numerical derivatives (maximum scaled discrepancy about 0.74); the new pitch derivative is checked separately (maximum scaled discrepancy about 0.00079, tolerance 0.002) because pitch does not move the camera centre. The original spatial-gradient behavior is retained, and this test does not claim it was made exact.

The field rotation gradient also uses a 1-degree finite-difference stencil; this sets the warehouse-gradient test tolerance. The camera rotation Jacobian itself is checked at 1e-8 absolute tolerance.

Recorded test results and planning outputs: [PITCH_VALIDATION.md](PITCH_VALIDATION.md).
