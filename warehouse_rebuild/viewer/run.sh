#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
export STREAMLIT_BROWSER_GATHER_USAGE_STATS=false OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p warehouse_rebuild/viewer/static
exec "${VIEWER_PYTHON:-$PWD/.actloc/viewer_env/bin/python}" -m streamlit run warehouse_rebuild/viewer/app.py \
 --server.address 127.0.0.1 --server.port "${VIEWER_PORT:-8501}" --server.headless true \
 --server.fileWatcherType none --server.enableStaticServing true --theme.base light --theme.primaryColor '#00796f' \
 --theme.textColor '#183347' --theme.backgroundColor '#f5f8fa' --theme.secondaryBackgroundColor '#eef3f6'
