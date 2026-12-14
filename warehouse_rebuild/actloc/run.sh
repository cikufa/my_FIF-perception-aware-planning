#!/usr/bin/env bash
# Add ActLoc to an existing xyz/PIVOT run. Run in a normal VM shell, outside ROS.
set -eo pipefail
run="$(realpath "${1:?Usage: run.sh RUN [plan|evaluate|analyze|all] [plan.py options]}")"
stage="${2:-all}"
shift "$(( $# < 2 ? $# : 2 ))"
case "$stage" in plan|evaluate|analyze|all) ;; *) exit 2 ;; esac
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
# Limit BLAS worker creation alongside PyTorch, the software renderer and COLMAP.
export OPENBLAS_NUM_THREADS=1 PYTHONFAULTHANDLER=1
source "$run/camera.env"
dir="$FIF_HANDOFF/actloc"
python="${ACTLOC_PYTHON:-$FIF_REPO/.actloc/venv/bin/python}"
method="${ACTLOC_NAME:-actloc}"
[[ "$method" =~ ^actloc[a-zA-Z0-9_]*$ ]] || { echo "Invalid ACTLOC_NAME" >&2; exit 2; }
if [[ "$stage" == plan || "$stage" == all ]]; then
  "$python" "$dir/plan.py" "$run" "$@" --name "$method" | tee "$run/logs/plan-$method.log"
elif (( $# )); then
  echo "Additional flags only apply to plan or all" >&2
  exit 2
fi
if [[ "$stage" != analyze ]]; then
  "$python" "$dir/compare.py" "$run" --name "$method" --poses-only
fi

register_method() {
  local subdir="$1" route folder model config
  local pending=()
  for route in $FIF_TRAJS; do
    folder="$run/traj_opt_xyz/$route/${route}_none/$subdir"
    model="$run/reference/${route}_${subdir}_path_yaw_sparse"
    # If scoring was interrupted after COLMAP finished, keep the original captures.
    if [[ -s "$model/images.bin" && ! -e "$folder/pose_errors.txt" ]]; then
      "$FIF_PY3/bin/python" act_map_exp/colmap_scripts/calculate_pose_errors.py \
        --reg_model_dir "$model" --reg_img_dir "$folder/rendering/images" \
        --reg_img_name_to_colmap_Tcw "$folder/rendering/img_name_to_colmap_Tcw.txt" \
        --output_path "$folder" --acc_trans_thresh 0.5 --acc_rot_thresh 10
    fi
    if [[ -s "$folder/pose_errors.txt" && -f "$folder/registered_poses_ue.txt" ]]; then
      continue
    fi
    if [[ -e "$folder/rendering" || -e "$folder/pose_errors.txt" ]]; then
      echo "Incomplete registration under $folder. Preserve the captures and use a fresh run." >&2
      exit 1
    fi
    pending+=("$route")
  done
  if (( ${#pending[@]} == 0 )); then return; fi
  config="$run/logs/register-$subdir.yaml"
  "$python" - "$run/trajopt_pipeline.yaml" "$config" "${pending[@]}" <<'PY'
from pathlib import Path
import sys
import yaml

cfg = yaml.safe_load(Path(sys.argv[1]).read_text())
cfg["register_optimized"]["trajectories"] = sys.argv[3:]
Path(sys.argv[2]).write_text(yaml.safe_dump(cfg))
PY
  "$HOME/fov_ws/tools/warehouse-bionic" bash -ec '
    source /opt/ros/melodic/setup.bash
    source "$FIF_CATKIN/devel/setup.bash"
    source "$FIF_PY3/bin/activate"
    bash fov_opt/register_trajopt.sh --optimized --pipeline-cfg "$1" \
      --optimized-subdir "$2" --verbose
  ' -- "$config" "$subdir" 2>&1 | tee -a "$run/logs/register-$subdir.log"
}

if [[ "$stage" == evaluate || "$stage" == all ]]; then
  # Existing, complete PIVOT registrations can be shared across ActLoc variants.
  pivot="$("$python" -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["optimized_subdir"])' "$run/trajopt_pipeline.yaml")"
  register_method "$pivot"
  register_method "$method"
fi

if [[ "$stage" != plan ]]; then
  "$python" "$dir/compare.py" "$run" --name "$method"
  cat "$run/${method}_summary.csv"
fi
