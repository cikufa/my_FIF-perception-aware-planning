#!/bin/bash
# Launch/rejoin the queue independently of the terminal session.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
root="$(realpath "$1")"
shift
for worker in "$@"; do
  name="actloc-${worker// /-}"
  if ! systemctl --user is-active --quiet "$name"; then
    systemd-run --user --unit="$name" -p Restart=on-failure -p RestartSec=20s \
      /bin/bash "$FIF_HANDOFF/actloc/matrix/worker.sh" "$root" $worker
  fi
done
