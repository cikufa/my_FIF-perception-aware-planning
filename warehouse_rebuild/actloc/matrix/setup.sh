#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../../.."
bash warehouse_rebuild/actloc/setup.sh
rev=3bdf494c852f157db57a1cf2039a6c826d52e702
if [[ ! -d .actloc/hloc ]]; then
  git clone https://github.com/cvg/Hierarchical-Localization.git .actloc/hloc
  git -C .actloc/hloc checkout --detach "$rev"
fi
test "$(git -C .actloc/hloc rev-parse HEAD)" = "$rev"
git -C .actloc/hloc submodule update --init -- third_party/SuperGluePretrainedNetwork
git -C .actloc/hloc diff --quiet HEAD -- hloc third_party/SuperGluePretrainedNetwork
echo "52b6708629640ca883673b5d5c097c4ddad37d8048b33f09c8ca0d69db12c40e  .actloc/hloc/third_party/SuperGluePretrainedNetwork/models/weights/superpoint_v1.pth" | sha256sum -c -
export PATH="$PWD/.actloc/bin:$PATH" PYTHONPATH="$PWD/.actloc/hloc"
uv pip install --python .actloc/venv/bin/python --only-binary :all: \
  pycolmap==0.6.1 h5py==3.12.1 tqdm==4.70.1 pillow==12.3.0 \
  opencv-python-headless==4.11.0.86 packaging==26.4
.actloc/venv/bin/python warehouse_rebuild/actloc/matrix/test_matrix.py -v
