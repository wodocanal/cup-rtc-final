# FROB Copper · Электролиз меди

Здесь собраны исходники с ноутбука команды на 4 декабря 2026 года. В последней локальной версии [сценария](src/rover_motion_script/scripts/copper_field.py) ровер проезжает 30 см, ждёт 15 секунд и проезжает ещё 1,30 м. Затем он получает список целей с панели, возвращается на 90 см и обходит две стены по меткам ArUco. Перенос последних правок на Orange Pi перед заездом не подтверждён.

## Состав проекта

- [rover_bringup](src/rover_bringup/) запускает драйверы колёс, лидара, IMU, камеры и сервопривода. Настройки запуска на Orange Pi приведены в [конфигурации systemd](src/rover_motion_script/systemd/frob-base.service.d/20-copper-bringup.conf).
- [rover_motion_script](src/rover_motion_script/) управляет движением и нажатием кнопок. Параметр ROS 2 `target_api_url` задаёт адрес панели. Ответ должен содержать `ready=true` и массив `buttons` из 16 логических значений. Нумерация кнопок начинается с единицы.
- [frob_sim](src/frob_sim/) содержит модель полигона для Gazebo. Для навигации по собственной карте см. [инструкцию SLAM](src/rover_navigation/maps/README.md). Локальная карта площадки в репозиторий не входит.
- [frob_qr](src/frob_qr/), [kz_detector](src/kz_detector/) и [web_ui](src/web_ui/) сохранены из ранней версии. Её [общий запуск](src/frob_qr/launch/main.launch.py) относится к сценарию с QR-метками.

## Сборка и проверка без движения

Из каталога `src/copper` в Ubuntu с ROS 2 Jazzy, установленными зависимостями пакетов и системным Python выполните

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
/usr/bin/python3 -m pytest -q src/rover_motion_script/test
```

[Скрипт полевого запуска](src/rover_motion_script/scripts/run_copper_field.sh) рассчитан на рабочую область `~/copper_ws` и уже запущенные драйверы. Он управляет реальными приводами. Перед запуском проверьте свободное пространство, питание и аварийную остановку.

## Прошивки PlatformIO

- [STM32](firmware/stm32/) управляет четырьмя колёсами. Точное совпадение исходников с прошивкой на плате не проверено.
- [ESP32](firmware/winder/) управляет катушкой. Скопируйте `network.h.example` в `network.h` и задайте свои параметры Wi-Fi и пароль резервной точки доступа. Локальный файл исключён из Git.

**Осторожно.** Через 10 секунд после включения ESP32 автоматически запускает мотор на 6000 тиков энкодера. Для стендовой проверки отключите питание привода.

Команды ниже только собирают прошивки.

```bash
pio run -d firmware/stm32 -e bluepill_f103c8_uart
cp -n firmware/winder/src/network.h.example firmware/winder/src/network.h
# Заполните firmware/winder/src/network.h перед сборкой для своей сети.
pio run -d firmware/winder -e esp32dev
```
