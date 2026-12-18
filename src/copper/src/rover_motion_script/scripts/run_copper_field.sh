#!/usr/bin/env bash
# Run in the foreground on the Orange Pi. The ROS graph is supplied by bringup.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/copper_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=78 PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
mkdir -p "$HOME/copper_ws/log/field"
exec 9>"$HOME/copper_ws/log/field/mission.lock"
flock -n 9 || { echo 'Полевая миссия уже открыта в другом терминале.' >&2; exit 1; }
log=$(mktemp "$HOME/copper_ws/log/field/$(date +%Y%m%d-%H%M%S)-XXXXXX.log")
echo "Журнал заезда: $log"
ros2 run rover_motion_script copper_field.py "$@" 2>&1 | tee "$log"
