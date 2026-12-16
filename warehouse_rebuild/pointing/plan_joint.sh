#!/usr/bin/env bash
# Run through warehouse-bionic with the requested warehouse ROS servers running.
set -eo pipefail
source "$HOME/fov_ws/warehouse.env"
source /opt/ros/melodic/setup.bash
source "$FIF_CATKIN/devel/setup.bash"
source "$FIF_PY3/bin/activate"
export ROS_HOME="$FIF_ASSETS/ros-home" ROS_MASTER_URI=http://127.0.0.1:11311 ROS_HOSTNAME=localhost
cd "$FIF_REPO"
# The optional node list selects only servers required by this batch.
if (( $# > 2 )); then
    bash "$FIF_HANDOFF/load_map.sh" "$1" selected "${@:3}"
else
    bash "$FIF_HANDOFF/load_map.sh" "$1" smoke
fi
exec python3 act_map_exp/scripts/run_planner_exp.py "$2/plan_variants.yaml" \
    --top_outdir "$2/planned" --mode plan --fail_on_error --show_subprocess
