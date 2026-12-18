#!/usr/bin/env bash
set -euo pipefail

speed="${1:-0.10}"
duration="${2:-5.0}"
gap="${3:-0.40}"

case "$speed" in
  ''|*[!0-9.\-]*) echo "Скорость должна быть числом от 0 до 0.20 м/с" >&2; exit 2 ;;
esac

echo "SSH → Orange Pi, боковая скорость ${speed} м/с, ${duration} с, зазор ${gap} м"
/tmp/frob-check-ssh "export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; source /opt/ros/jazzy/setup.bash; source ~/copper_ws/install/setup.bash; exec ros2 launch frob_base wall.launch.py enabled:=true target_distance:=$gap right_speed:=$speed duration:=$duration"
