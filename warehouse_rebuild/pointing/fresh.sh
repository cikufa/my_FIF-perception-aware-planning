#!/usr/bin/env bash
# Requires the warehouse ROS master and GPInfo node, plus the saved map assets.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
root="$(realpath -m "${1:?Pass a fresh matrix directory}")"
xyz="${root}-translation"
if [[ -e "$root" || -e "$xyz" ]]; then
  echo "Choose a new output path for planning" >&2
  exit 1
fi
cd "$FIF_REPO"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3
runner="$HOME/fov_ws/tools/warehouse-bionic"
"$runner" "$FIF_PY3/bin/python" "$FIF_HANDOFF/prepare_run.py" "$FIF_REPO" \
  "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_r1_a30" "$xyz" r1_a30 smoke \
  --trajectories warehouse_mid warehouse_top warehouse_diagonal warehouse_bottom \
    warehouse_left warehouse_right warehouse_side --queries 100
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$xyz" xyz
exec .actloc/venv/bin/python warehouse_rebuild/pointing/run.py "$root" --xyz "$xyz/traj_opt_xyz"
