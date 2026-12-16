#!/usr/bin/env bash
set -euo pipefail
dataset="${1:?Usage: load_map.sh r1_a30|r2_a20 [smoke|full|selected NODE ...]}"
protocol="${2:-smoke}"
case "$dataset" in r1_a30|r2_a20) ;; *) exit 2 ;; esac
case "$protocol" in
  smoke) nodes=(gp_info) ;;
  full) nodes=(gp_info gp_trace quadratic_info quadratic_trace) ;;
  selected)
    shift 2
    (( $# > 0 )) || exit 2
    nodes=("$@")
    for node in "${nodes[@]}"; do
      case "$node" in gp_info|gp_trace|quadratic_info|quadratic_trace) ;; *) exit 2 ;; esac
    done
    ;;
  *) exit 2 ;;
esac
exp="$(rospack find act_map_exp)/exp_data"
esdf="$exp/warehouse_voxblox/tsdf_esdf_max10.vxblx"
for node in "${nodes[@]}"; do
  ns="/quad_traj_opt_$node"
  type="${node/#quadratic/quad}"
  rosservice call --wait "$ns/load_esdf_map" "file_path: '$esdf'"
  rosservice call --wait "$ns/clear_act_map_layers"
  rosservice call --wait "$ns/load_act_map_layers" "file_path: '$exp/warehouse_FIF/${type}_$dataset'"
  printf 'Loaded %s and %s on %s\n' "$esdf" "${type}_$dataset" "$ns"
done
