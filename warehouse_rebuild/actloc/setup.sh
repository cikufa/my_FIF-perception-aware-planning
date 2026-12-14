#!/usr/bin/env bash
# Run outside ROS. Requires git and uv. All model files live in the ignored .actloc/.
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)/.actloc"
rev=8614dc4a9c470736871d24cf92dde8f8e7f45cf9
mkdir -p "$root"
if [[ ! -d "$root/ActLoc" ]]; then
  git clone https://github.com/cvg/ActLoc.git "$root/ActLoc"
  git -C "$root/ActLoc" checkout --detach "$rev"
fi
test "$(git -C "$root/ActLoc" rev-parse HEAD)" = "$rev"
echo "326783de90ff8502001d99013bdd9b766e66859e73c0ddf0201d68061ccac6f4  $root/ActLoc/checkpoints/trained_actloc.pth" | sha256sum -c -
export UV_PYTHON_INSTALL_DIR="$root/python"
if [[ -x "$root/bin/uv" ]]; then
  export PATH="$root/bin:$PATH"
fi
command -v uv >/dev/null || { echo 'Install uv to create the isolated CPU environment.' >&2; exit 1; }
if [[ ! -x "$root/venv/bin/python" ]]; then
  uv venv --python 3.10 --managed-python "$root/venv"
fi
uv pip install --python "$root/venv/bin/python" numpy==2.2.6 scipy==1.15.3 PyYAML==6.0.2
uv pip install --python "$root/venv/bin/python" 'torch==2.6.0+cpu' --index https://download.pytorch.org/whl/cpu
