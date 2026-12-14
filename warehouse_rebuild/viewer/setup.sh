#!/bin/bash
# Isolate Streamlit from ROS, the localizer and their NumPy requirements.
set -euo pipefail
cd "$(dirname "$0")/../.."
export PATH="$PWD/.actloc/bin:$PATH"
export UV_PYTHON_INSTALL_DIR="$PWD/.actloc/python" UV_LINK_MODE=copy
export UV_CONCURRENT_INSTALLS=1 RAYON_NUM_THREADS=2
command -v uv >/dev/null || { echo "Install uv to create the viewer environment." >&2; exit 1; }
if [[ ! -x .actloc/viewer_env/bin/python ]]; then
  uv venv --python 3.10 --managed-python .actloc/viewer_env
fi
uv pip install --only-binary :all: --python .actloc/viewer_env/bin/python -r warehouse_rebuild/viewer/requirements.txt
