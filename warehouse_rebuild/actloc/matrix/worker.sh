#!/bin/bash
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=3
export PYTHONPATH="$FIF_REPO/.actloc/hloc"
root="$(realpath "$1")"
role="$2"
shift 2
exec "$FIF_REPO/.actloc/venv/bin/python" -u "$FIF_HANDOFF/actloc/matrix/$role.py" "$root" "$@" >> "$root/logs/$role$*.log" 2>&1
