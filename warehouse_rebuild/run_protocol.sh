#!/usr/bin/env bash
set -eo pipefail
dataset="${1:?Usage: run_protocol.sh DATASET smoke|full RUN_DIR [xyz|plan|evaluate|analyze|all]}"
protocol="${2:?Select smoke or full}"
run="${3:?Provide a fresh output directory or the current prepared run}"
stage="${4:-all}"
case "$stage" in xyz|plan|evaluate|analyze|all) ;; *) exit 2 ;; esac
source "$HOME/fov_ws/warehouse.env"
source /opt/ros/melodic/setup.bash
source "$FIF_CATKIN/devel/setup.bash"
source "$FIF_PY3/bin/activate"
export ROS_HOME="$FIF_ASSETS/ros-home"
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
cd "$FIF_REPO"

if [[ "$stage" == xyz || "$stage" == plan || "$stage" == all ]]; then
  reference="$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_$dataset"
  if [[ ! -f "$run/trajopt_pipeline.yaml" ]]; then
    python3 "$FIF_HANDOFF/prepare_run.py" "$FIF_REPO" "$reference" "$run" "$dataset" "$protocol"
  fi
fi
source "$run/camera.env"
read -r -a trajectories <<< "$FIF_TRAJS"
printf 'Run directory %s\n' "$run"

if [[ "$stage" == xyz || "$stage" == plan || "$stage" == all ]]; then
  bash "$FIF_HANDOFF/load_map.sh" "$dataset" "$protocol" 2>&1 | tee "$run/logs/maps.log"
  python3 act_map_exp/scripts/run_planner_exp.py "$run/plan_xyz.yaml" \
    --top_outdir "$run/traj_opt_xyz" --mode plan --fail_on_error --show_subprocess \
    2>&1 | tee "$run/logs/plan-xyz.log"
  if [[ "$stage" == xyz ]]; then exit 0; fi
  if [[ "$protocol" == smoke ]]; then
    test ! -e "$run/traj_opt"
    cp -a "$run/traj_opt_xyz" "$run/traj_opt"
  else
    python3 act_map_exp/scripts/run_planner_exp.py "$run/plan_variants.yaml" \
      --top_outdir "$run/traj_opt" --mode plan --fail_on_error --show_subprocess \
      2>&1 | tee "$run/logs/plan-variants.log"
  fi
  export FOV_OPT_OCCLUSION_BACKEND=depthmap
  export FOV_OPT_VISIBILITY_DEPTHMAP_PATH="$FIF_REPO/act_map_exp/exp_data/warehouse_depth_and_landmarks/depthmap.proto"
  bash fov_opt/optimize_trajopt.sh --map "$dataset" --without-occlusion \
    --trace-root "$run/traj_opt_xyz" --points3d "$run/pivot_landmarks/points3D.txt" \
    --output-dir-name optimized_depthmap --config "$run/pivot_params.yaml" --print-params \
    "${trajectories[@]}" 2>&1 | tee "$run/logs/pivot.log"
  python3 - "$run" "${trajectories[@]}" <<'PY' | tee "$run/logs/backends.log"
import csv
import sys
from pathlib import Path
run = Path(sys.argv[1])
for trajectory in sys.argv[2:]:
    timing = run / "traj_opt_xyz" / trajectory / (trajectory + "_none") / "optimized_depthmap/optimization_timing.csv"
    with timing.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows or any(row["prefilter_backend"] != "depthmap" for row in rows):
        raise SystemExit("Depth-map prefilter missing: " + str(timing))
    print("{} depthmap {}".format(trajectory, timing))
PY
fi

if [[ "$stage" == evaluate || "$stage" == all ]]; then
  bash fov_opt/register_trajopt.sh --variants --pipeline-cfg "$run/trajopt_pipeline.yaml" \
    2>&1 | tee "$run/logs/register-baselines.log"
  bash fov_opt/register_trajopt.sh --optimized --pipeline-cfg "$run/trajopt_pipeline.yaml" \
    2>&1 | tee "$run/logs/register-pivot.log"
fi

if [[ "$stage" == evaluate || "$stage" == analyze || "$stage" == all ]]; then
  python3 "$FIF_HANDOFF/check_results.py" "$run" "$FIF_QUERIES" "${trajectories[@]}"
  cat "$run/query_summary.csv"
  bash fov_opt/analyze_trajopt.sh --pipeline-cfg "$run/trajopt_pipeline.yaml" \
    2>&1 | tee "$run/logs/analyze.log"
fi
