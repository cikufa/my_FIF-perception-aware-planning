#!/bin/bash
# Run outside ROS once r1's xyz paths and the selected feature map exist.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3
root="$(realpath "${1:?Pass the matrix directory}")"
run="$root/${2:?Pass a run name}"
ds="${2#*_}"
source "$run/camera.env"
read -ra routes <<< "$FIF_TRAJS"
mkdir -p "$run/logs"
if [[ ! -d "$run/traj_opt_xyz" ]]; then
  cp -a "$root/sift_r1_a30/traj_opt" "$run/traj_opt_xyz"
fi
for backend in none depthmap; do
  name="optimized_$backend"
  pending=()
  for route in "${routes[@]}"; do
    dir="$run/traj_opt_xyz/$route/${route}_none/$name"
    if [[ ! -s "$dir/optimization_timing.csv" ]]; then pending+=("$route"); fi
  done
  if ((${#pending[@]})); then
    export FOV_OPT_OCCLUSION_BACKEND="$backend"
    unset FOV_OPT_VISIBILITY_DEPTHMAP_PATH
    if [[ "$backend" == depthmap ]]; then
      export FOV_OPT_VISIBILITY_DEPTHMAP_PATH="$FIF_REPO/act_map_exp/exp_data/warehouse_depth_and_landmarks/depthmap.proto"
    fi
    "$HOME/fov_ws/tools/warehouse-bionic" bash -c '
      source "$FIF_PY3/bin/activate"
      exec bash fov_opt/optimize_trajopt.sh "$@"
    ' -- --map "$ds" --without-occlusion --trace-root "$run/traj_opt_xyz" \
      --points3d "$run/pivot_landmarks/points3D.txt" --output-dir-name "$name" \
      --config "$run/pivot_params.yaml" --print-params "${pending[@]}" >"$run/logs/$name.log" 2>&1
  fi
  for route in "${routes[@]}"; do
    dir="$run/traj_opt_xyz/$route/${route}_none/$name"
    grep -q ",$backend$" "$dir/optimization_timing.csv"
    test "$(wc -l < "$dir/stamped_Twc.txt")" = 100
  done
  echo "$run $name verified"
done
for variant in actloc actloc_single; do
  penalty=0.02
  if [[ "$variant" == actloc_single ]]; then penalty=0; fi
  "$FIF_REPO/.actloc/venv/bin/python" "$FIF_HANDOFF/actloc/plan.py" "$run" \
    --name "$variant" --threads 3 --lambda "$penalty" --resume > "$run/logs/$variant.log" 2>&1
  echo "$run $variant planned"
done
