#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd "${script_dir}/../.." && pwd)"
workspace_root="$(cd "${root_dir}/.." && pwd)"

manifold_bin="${FOV_MANIFOLD_BIN:-${workspace_root}/My_FoV_Optimization/Manifold_cpp/build/manifold_test_trajectory}"
default_trace_root="${root_dir}/act_map_exp/trace/traj_opt_r2_a20/traj_opt_xyz"
trace_root="${FOV_TRACE_ROOT:-${default_trace_root}}"
default_points3d_r2="${root_dir}/act_map_exp/exp_data/warehouse_base_model_r2_a20/sparse/0/points3D.txt"
default_points3d_r1="${root_dir}/act_map_exp/exp_data/warehouse_base_model_r1_a30/sparse/0/points3D.txt"
default_points3d_legacy="${root_dir}/act_map_exp/localization/warehouse_base/sparse/0/points3D.txt"
points3d="${FOV_POINTS3D:-${default_points3d_r2}}"
output_dir_name="${FOV_OPT_OUTPUT_DIR_NAME:-optimized}"

if [[ ! -x "${manifold_bin}" ]]; then
  echo "Missing manifold binary: ${manifold_bin}" >&2
  exit 1
fi

if [[ ! -f "${points3d}" ]]; then
  echo "Missing points3D.txt: ${points3d}" >&2
  exit 1
fi

persistent_depthmap_worker=false
depthmap_path="${FOV_OPT_VISIBILITY_DEPTHMAP_PATH:-${FOV_OPT_DEPTHMAP_PATH:-}}"
if [[ "${FOV_OPT_OCCLUSION_BACKEND:-}" == "depthmap" && -n "${depthmap_path}" ]]; then
  persistent_depthmap_worker=true
fi

worker_read_fd=""
worker_write_fd=""
worker_pid=""

run_with_timing() {
  local out_dir="$1"
  shift
  local runtime_file="${out_dir}/optimization_time_sec.txt"
  python3 - "${out_dir}" "${runtime_file}" "$@" <<'PY'
import os
import json
import subprocess
import sys
import time

out_dir = sys.argv[1]
runtime_file = sys.argv[2]
cmd = sys.argv[3:]

manifest_keys = [
    "FOV_OPT_MAX_ITERATION",
    "FOV_OPT_KS",
    "FOV_OPT_KS_TRANSITION_DEG",
    "FOV_OPT_BASE_STEP_SCALE",
    "FOV_OPT_MIN_STEP_DEG",
    "FOV_OPT_MAX_STEP_DEG",
    "FOV_OPT_STEP_NORM_MODE",
    "FOV_OPT_TRAJECTORY_JACOBIAN_STEP",
    "FOV_OPT_FOV_SCHEDULE",
    "FOV_OPT_OCCLUSION_BACKEND",
    "FOV_OPT_VISIBILITY_DEPTHMAP_PATH",
    "FOV_OPT_DEPTHMAP_PATH",
    "FOV_OPT_VISMAP_MIN_DIST",
    "FOV_OPT_VISMAP_MAX_DIST",
    "FOV_OPT_DEPTHMAP_MIN_DIST",
    "FOV_OPT_DEPTHMAP_MAX_DIST",
    "FOV_OPT_ESDF_PATH",
    "FOV_OPT_ESDF_THRESHOLD",
    "FOV_OPT_ESDF_USE_INTERP",
    "FOV_OPT_ESDF_RAY_STEP_SCALE",
    "FOV_OPT_ESDF_RAY_MIN_STEP",
    "FOV_OPT_ESDF_RAY_MAX_STEP",
    "FOV_OPT_ESDF_ENDPOINT_MARGIN",
    "FOV_OPT_ESDF_UNKNOWN_IS_OCCLUDED",
    "FOV_OPT_WARM_START",
    "FOV_OPT_WARM_START_FILE",
]
raw_weight = os.environ.get("FOV_OPT_TRAJECTORY_JACOBIAN_STEP", "0.5")
try:
    effective_lambda = 0.5 * float(raw_weight)
except ValueError:
    effective_lambda = None
manifest = {
    "command": cmd,
    "environment": {key: os.environ[key] for key in manifest_keys if key in os.environ},
    "effective_smoothness_lambda": effective_lambda,
}
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, "optimization_run_manifest.json"), "w") as f:
    json.dump(manifest, f, indent=2, sort_keys=True)
    f.write("\n")

start = time.time()
proc = subprocess.Popen(cmd)
ret = proc.wait()
elapsed = time.time() - start

os.makedirs(out_dir, exist_ok=True)
with open(runtime_file, "w") as f:
    f.write("{:.6f}\n".format(elapsed))

sys.exit(ret)
PY
}

start_persistent_depthmap_worker() {
  if [[ "${persistent_depthmap_worker}" != "true" ]]; then
    return 0
  fi
  coproc FOVOPT_DEPTHMAP_WORKER { "${manifold_bin}" --server; }
  worker_read_fd="${FOVOPT_DEPTHMAP_WORKER[0]}"
  worker_write_fd="${FOVOPT_DEPTHMAP_WORKER[1]}"
  worker_pid="${FOVOPT_DEPTHMAP_WORKER_PID}"

  local ready_line=""
  if ! IFS= read -r ready_line <&"${worker_read_fd}"; then
    echo "Failed to start persistent depthmap worker." >&2
    return 1
  fi
  if [[ "${ready_line}" != "READY" ]]; then
    echo "Persistent depthmap worker init failed: ${ready_line}" >&2
    return 1
  fi
}

stop_persistent_depthmap_worker() {
  if [[ -n "${worker_write_fd}" ]]; then
    printf 'EXIT\n' >&"${worker_write_fd}" || true
  fi
  if [[ -n "${worker_read_fd}" ]]; then
    local _unused=""
    IFS= read -r _unused <&"${worker_read_fd}" || true
  fi
  if [[ -n "${worker_write_fd}" ]]; then
    eval "exec ${worker_write_fd}>&-" || true
  fi
  if [[ -n "${worker_read_fd}" ]]; then
    eval "exec ${worker_read_fd}<&-" || true
  fi
  if [[ -n "${worker_pid}" ]]; then
    wait "${worker_pid}" 2>/dev/null || true
  fi
}

run_with_persistent_worker_timing() {
  local out_dir="$1"
  local input_dir="$2"
  local points3d="$3"
  local warm_start_flag="${4:-0}"
  local warm_start_file="${5:-}"
  local runtime_file="${out_dir}/optimization_time_sec.txt"

  local start_ns
  start_ns="$(date +%s%N)"
  printf 'JOB\t%s\t%s\t1\t%s\t%s\t%s\n' \
    "${input_dir}" "${out_dir}" "${points3d}" "${warm_start_flag}" "${warm_start_file}" \
    >&"${worker_write_fd}"

  local tag=""
  local result_code=""
  local measured_ms=""
  if ! IFS=$'\t' read -r tag result_code measured_ms <&"${worker_read_fd}"; then
    echo "Persistent depthmap worker stopped unexpectedly." >&2
    return 1
  fi
  local end_ns
  end_ns="$(date +%s%N)"

  if [[ "${tag}" != "RESULT" || "${result_code}" != "0" ]]; then
    echo "Persistent depthmap worker failed for ${input_dir}: ${tag} ${result_code} ${measured_ms}" >&2
    return 1
  fi

  python3 - "${out_dir}" "${runtime_file}" "${start_ns}" "${end_ns}" \
    "${input_dir}" "${points3d}" "${warm_start_flag}" "${warm_start_file}" <<'PY'
import json
import os
import sys

out_dir = sys.argv[1]
runtime_file = sys.argv[2]
start_ns = int(sys.argv[3])
end_ns = int(sys.argv[4])
input_dir = sys.argv[5]
points3d = sys.argv[6]
warm_start_flag = sys.argv[7]
warm_start_file = sys.argv[8]
elapsed = (end_ns - start_ns) / 1e9

with open(runtime_file, "w") as f:
    f.write("{:.6f}\n".format(elapsed))

manifest_keys = [
    "FOV_OPT_MAX_ITERATION",
    "FOV_OPT_KS",
    "FOV_OPT_KS_TRANSITION_DEG",
    "FOV_OPT_BASE_STEP_SCALE",
    "FOV_OPT_MIN_STEP_DEG",
    "FOV_OPT_MAX_STEP_DEG",
    "FOV_OPT_STEP_NORM_MODE",
    "FOV_OPT_TRAJECTORY_JACOBIAN_STEP",
    "FOV_OPT_FOV_SCHEDULE",
    "FOV_OPT_OCCLUSION_BACKEND",
    "FOV_OPT_VISIBILITY_DEPTHMAP_PATH",
    "FOV_OPT_DEPTHMAP_PATH",
    "FOV_OPT_VISMAP_MIN_DIST",
    "FOV_OPT_VISMAP_MAX_DIST",
    "FOV_OPT_DEPTHMAP_MIN_DIST",
    "FOV_OPT_DEPTHMAP_MAX_DIST",
    "FOV_OPT_ESDF_PATH",
    "FOV_OPT_ESDF_THRESHOLD",
    "FOV_OPT_ESDF_USE_INTERP",
    "FOV_OPT_ESDF_RAY_STEP_SCALE",
    "FOV_OPT_ESDF_RAY_MIN_STEP",
    "FOV_OPT_ESDF_RAY_MAX_STEP",
    "FOV_OPT_ESDF_ENDPOINT_MARGIN",
    "FOV_OPT_ESDF_UNKNOWN_IS_OCCLUDED",
    "FOV_OPT_WARM_START",
    "FOV_OPT_WARM_START_FILE",
]
raw_weight = os.environ.get("FOV_OPT_TRAJECTORY_JACOBIAN_STEP", "0.5")
try:
    effective_lambda = 0.5 * float(raw_weight)
except ValueError:
    effective_lambda = None
manifest = {
    "command": {
        "mode": "persistent_depthmap_worker",
        "input_dir": input_dir,
        "points3d": points3d,
        "warm_start": warm_start_flag,
        "warm_start_file": warm_start_file,
    },
    "environment": {
        key: os.environ[key] for key in manifest_keys if key in os.environ
    },
    "effective_smoothness_lambda": effective_lambda,
}
with open(os.path.join(out_dir, "optimization_run_manifest.json"), "w") as f:
    json.dump(manifest, f, indent=2, sort_keys=True)
    f.write("\n")
PY
}

run_along_path_opt() {
  local input_dir="$1"
  local output_dir="$2"
  local points3d="$3"
  local along_path_input="${input_dir}/along_path/stamped_Twc.txt"
  if [[ ! -f "${along_path_input}" ]]; then
    along_path_input="${input_dir}/along_path/stamped_Twc_path_yaw.txt"
  fi
  if [[ -f "${along_path_input}" && -z "${FOV_OPT_WARM_START:-}" && -z "${FOV_OPT_WARM_START_FILE:-}" ]]; then
    if [[ "${persistent_depthmap_worker}" == "true" ]]; then
      run_with_persistent_worker_timing "${output_dir}" "${input_dir}" "${points3d}" "1" "${along_path_input}"
    else
      FOV_OPT_WARM_START=1 FOV_OPT_WARM_START_FILE="${along_path_input}" \
        run_with_timing "${output_dir}" "${manifold_bin}" "${input_dir}" "${output_dir}" 1 "${points3d}"
    fi
  else
    if [[ "${persistent_depthmap_worker}" == "true" ]]; then
      local warm_start_flag="0"
      local warm_start_file=""
      if [[ -n "${FOV_OPT_WARM_START:-}" && "${FOV_OPT_WARM_START}" != "0" ]]; then
        warm_start_flag="1"
        warm_start_file="${FOV_OPT_WARM_START_FILE:-}"
      fi
      run_with_persistent_worker_timing "${output_dir}" "${input_dir}" "${points3d}" \
        "${warm_start_flag}" "${warm_start_file}"
    else
      run_with_timing "${output_dir}" "${manifold_bin}" "${input_dir}" "${output_dir}" 1 "${points3d}"
    fi
  fi
}

cleanup_quiver_metrics() {
  local output_dir="$1"
  if [[ "${FOV_OPT_KEEP_METRICS:-0}" == "1" ]]; then
    return
  fi
  rm -f "${output_dir}"/quivers*_metrics.txt 2>/dev/null || true
}

mode="along"
views=()
dataset=""
trace_root_override=""
points3d_override=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --along-path)
      mode="along"
      shift
      ;;
    --normal|--both)
      echo "Error: only optimized is supported now (use --along-path or no mode)." >&2
      exit 2
      ;;
    --dataset)
      dataset="$2"
      shift 2
      ;;
    --trace-root|--trace_root)
      trace_root_override="$2"
      shift 2
      ;;
    --points3d|--points3d-file|--points3d_file)
      points3d_override="$2"
      shift 2
      ;;
    --help|-h)
      echo "Usage: $0 [--along-path] [view1 view2 ...]" >&2
      echo "Default views: all subdirs in the trace root that contain <view>_none." >&2
      echo "Options:" >&2
      echo "  --dataset r2_a20|r1_a30" >&2
      echo "  --trace-root PATH" >&2
      echo "  --points3d PATH" >&2
      echo "Env: FOV_OPT_OUTPUT_DIR_NAME (default: optimized)" >&2
      exit 0
      ;;
    *)
      views+=("$1")
      shift
      ;;
  esac
done
if [[ -n "${dataset}" ]]; then
  case "${dataset}" in
    r2_a20)
      trace_root="${root_dir}/act_map_exp/trace/traj_opt_r2_a20/traj_opt_xyz"
      points3d="${default_points3d_r2}"
      ;;
    r1_a30)
      trace_root="${root_dir}/act_map_exp/trace/traj_opt_r1_a30/traj_opt_xyz"
      points3d="${default_points3d_r1}"
      ;;
    *)
      echo "Unknown dataset: ${dataset} (expected r2_a20 or r1_a30)" >&2
      exit 2
      ;;
  esac
fi
if [[ -n "${trace_root_override}" ]]; then
  trace_root="${trace_root_override}"
fi
if [[ -n "${points3d_override}" ]]; then
  points3d="${points3d_override}"
fi
if [[ ! -f "${points3d}" && -f "${default_points3d_legacy}" ]]; then
  points3d="${default_points3d_legacy}"
fi
if [[ ${#views[@]} -eq 0 ]]; then
  if [[ ! -d "${trace_root}" ]]; then
    echo "Missing trace root: ${trace_root}" >&2
    exit 1
  fi
  mapfile -t views < <(find "${trace_root}" -mindepth 1 -maxdepth 1 -type d -printf '%f\n' | sort)
  if [[ ${#views[@]} -eq 0 ]]; then
    echo "No view directories found under ${trace_root}" >&2
    exit 1
  fi
  filtered=()
  for view in "${views[@]}"; do
    if [[ -d "${trace_root}/${view}/${view}_none" ]]; then
      filtered+=("${view}")
    fi
  done
  views=("${filtered[@]}")
  if [[ ${#views[@]} -eq 0 ]]; then
    echo "No <view>_none inputs found under ${trace_root}" >&2
    exit 1
  fi
fi

if [[ "${persistent_depthmap_worker}" == "true" ]]; then
  start_persistent_depthmap_worker
  trap stop_persistent_depthmap_worker EXIT
fi

for view in "${views[@]}"; do
  input_dir="${trace_root}/${view}/${view}_none"
  output_dir_path_yaw="${input_dir}/${output_dir_name}"
  if [[ ! -d "${input_dir}" ]]; then
    echo "Missing input dir: ${input_dir}" >&2
    continue
  fi
  case "${mode}" in
    along)
      mkdir -p "${output_dir_path_yaw}"
      run_along_path_opt "${input_dir}" "${output_dir_path_yaw}" "${points3d}"
      cleanup_quiver_metrics "${output_dir_path_yaw}"
      ;;
  esac
done
