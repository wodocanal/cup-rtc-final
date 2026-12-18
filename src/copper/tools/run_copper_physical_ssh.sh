#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
log_dir="$workspace/logs"
mkdir -p "$log_dir"
log_file="$log_dir/copper-physical-$(date +%Y%m%d-%H%M%S).log"

if [[ ! -x /tmp/frob-check-ssh ]]; then
  echo "Не найден /tmp/frob-check-ssh с настройками SSH к Orange Pi" >&2
  exit 1
fi

echo "Лог: $log_file"
read -r -p "Ровер в центре клетки и выровнен по проходу? Введите START для запуска: " arm
if [[ "$arm" != "START" ]]; then
  echo "Запуск отменён, ровер не двигался."
  exit 0
fi
echo "Подключение к Orange Pi. Для остановки нажмите Ctrl-C."

# The helper contains the already configured host, user and authentication.
# The remote wrapper starts the camera reader and the physical mission.
dry_run="${COPPER_DRY_RUN:-0}"
/tmp/frob-check-ssh "export COPPER_ARMED=1 COPPER_DRY_RUN=$dry_run; source /opt/ros/jazzy/setup.bash; source ~/copper_ws/install/setup.bash; exec ros2 run frob_base run_copper_physical.sh" \
  2>&1 | tee "$log_file"
