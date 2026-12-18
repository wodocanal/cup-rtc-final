#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/copper_ws/install/setup.bash"
export ROS_DOMAIN_ID=78
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Replace the old ID-only reader with the fresh centre-aware reader.
old_pid="$(pgrep -f '/tmp/frob-marker-reader.py' || true)"
if [[ -n "$old_pid" ]]; then kill $old_pid; fi
reader_pid="$(pgrep -f '/copper_camera_reader.py' || true)"
if [[ -n "$reader_pid" ]]; then kill $reader_pid; fi
ros2 run frob_base copper_camera_reader.py >/tmp/copper-camera-reader.log 2>&1 &
camera_pid=$!
trap 'kill "$camera_pid" 2>/dev/null || true' EXIT INT TERM
sleep 0.6
if [[ "${COPPER_ARMED:-0}" != "1" ]]; then
  echo "Запуск заблокирован. Запустите через локальный скрипт после проверки положения ровера."
  exit 2
fi
mission_args=(--ros-args -p target_ids:='[1, 2]' -p lateral_speed:=0.24)
if [[ "${COPPER_DRY_RUN:-0}" == "1" ]]; then
  mission_args+=(-p dry_run:=true)
fi
exec ros2 run frob_base copper_mission_physical.py "${mission_args[@]}"
