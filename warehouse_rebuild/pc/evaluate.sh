#!/usr/bin/env bash
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
cd "$FIF_REPO"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 SIFT_THREADS="${SIFT_THREADS:-4}"
export PYTHONPATH="$FIF_REPO/.actloc/hloc"
exec "$FIF_REPO/.actloc/venv/bin/python" -u "$FIF_HANDOFF/pc/evaluate.py" "$@"
