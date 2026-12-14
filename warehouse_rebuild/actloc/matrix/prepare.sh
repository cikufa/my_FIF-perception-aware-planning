#!/bin/bash
# Requires the warehouse ROS master and GPInfo server for the initial xyz plan.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3
base="$FIF_HANDOFF/actloc/matrix"
runner="$HOME/fov_ws/tools/warehouse-bionic"
root="$(realpath -m "${1:?Choose a fresh output directory}")"
mkdir "$root"
mkdir "$root/logs"
for ds in r1_a30 r2_a20; do
  "$runner" "$FIF_PY3/bin/python" "$FIF_HANDOFF/prepare_run.py" "$FIF_REPO" \
    "$FIF_REPO/act_map_exp/exp_data/warehouse_base_model_$ds" "$root/sift_$ds" "$ds" smoke \
    --trajectories warehouse_mid warehouse_top warehouse_diagonal warehouse_bottom \
      warehouse_left warehouse_right warehouse_side --queries 100
done
"$runner" bash "$FIF_HANDOFF/run_protocol.sh" r1_a30 smoke "$root/sift_r1_a30" plan >"$root/logs/plan.log" 2>&1
export PYTHONPATH="$FIF_REPO/.actloc/hloc"
OMP_NUM_THREADS=5 "$FIF_REPO/.actloc/venv/bin/python" -u "$base/maps.py" "$root" >"$root/logs/maps-sp.log" 2>&1
for run in sift_r1_a30 sift_r2_a20 superpoint_r1_a30 superpoint_r2_a20; do
  bash "$base/plan.sh" "$root" "$run"
done
"$FIF_REPO/.actloc/venv/bin/python" "$base/report.py" "$root"
