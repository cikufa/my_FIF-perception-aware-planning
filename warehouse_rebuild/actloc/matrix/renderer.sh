#!/bin/bash
# Private UnrealCV port and writable state. Share the packaged read-only content.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
source "$FIF_ASSETS/renderer.env"
port="${2:?UnrealCV port}"
work="$(realpath "$1")/renderers/$port"
mkdir -p "$work/IsaacSimProject/Binaries/Linux"
cd "$work"
if [[ ! -e Engine ]]; then
  ln -s "$FIF_RENDERER/Engine" Engine
  ln -s "$FIF_RENDERER"/IsaacSimProject/{Content,Plugins} IsaacSimProject/
  cp -a "$FIF_RENDERER/IsaacSimProject/Saved/Config" IsaacSimProject/SavedConfig
  mkdir -p IsaacSimProject/Saved
  mv IsaacSimProject/SavedConfig IsaacSimProject/Saved/Config
  cp "$FIF_RENDERER/IsaacSimProject/Binaries/Linux/IsaacSimProject" IsaacSimProject/Binaries/Linux/
fi
sed "s/^Port=.*/Port=$port/" "$FIF_ASSETS/unrealcv.shipped.ini" > IsaacSimProject/Binaries/Linux/unrealcv.ini
export DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
export LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=4.3 MESA_GLSL_VERSION_OVERRIDE=430 LP_NUM_THREADS="${RENDER_THREADS:-3}"
ulimit -c 0
exec ./IsaacSimProject/Binaries/Linux/IsaacSimProject IsaacSimProject -WINDOWED -opengl4 -stdout -FullStdOutLogOutput
