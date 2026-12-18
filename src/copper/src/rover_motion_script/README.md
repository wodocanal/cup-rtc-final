# rover_motion_script

`rover_motion_script.py` is the single user-programmable sequence file. It
does not launch hardware. `rover_bringup` remains the always-on hardware
stack, and this node only uses its topics.

## Run

```bash
source /opt/ros/jazzy/setup.bash
source ~/copper_ws/install/setup.bash
export ROS_DOMAIN_ID=78
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 run rover_motion_script rover_motion_script.py
```

The hardware bringup must already be running. Use `dry_run:=true` to inspect
the sequence without publishing motor or servo commands.

## Edit a sequence

Change only `build_sequence()` at the bottom of the Python file. Calls are
queued and return immediately. The ROS timer executes them in order.

```python
return (robot
        .move_forward(0.50, speed_mps=0.15)
        .rotate(90.0, speed_deg_s=45.0)
        .strafe_right(0.30, speed_mps=0.10)
        .servo(0.0, settle_s=1.0)
        .servo(110.0))
```

The camera subscription remains active throughout the run. ArUco IDs and
normalized coordinates are logged only during wall scanning and short
centering returns. `cx=0` is the image center, negative is left, positive is
right.

## Установка на Orange Pi и автозапуск оборудования

На ноутбуке из корня проекта скопируйте только пакет сценария. Рабочий
`rover_bringup` с камерой уже находится в workspace на Orange Pi.

```bash
scp -r copper/src/rover_motion_script orangepi@192.168.1.97:~/copper_ws/src/
ssh orangepi@192.168.1.97
```

На Orange Pi один раз соберите пакет и установите настройку существующей
службы `frob-base.service`. В ней запускается оборудование, включая камеру,
серво и веб-панель. Сценарий движения пользователь запускает отдельно.

```bash
cd ~/copper_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rover_motion_script
source install/local_setup.bash
sudo install -D -m 0644 \
  "$(ros2 pkg prefix --share rover_motion_script)/systemd/frob-base.service.d/20-copper-bringup.conf" \
  /etc/systemd/system/frob-base.service.d/20-copper-bringup.conf
sudo systemctl daemon-reload
sudo systemctl enable frob-base.service
```

Настройка вступит в силу при следующей загрузке. Текущий ручной экземпляр
bringup может продолжить работу до этого момента. После загрузки по SSH
можно проверить состояние и поступление сообщений.

```bash
source /opt/ros/jazzy/setup.bash
source ~/copper_ws/install/local_setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
systemctl is-active frob-base.service
journalctl -u frob-base.service -b -n 25 --no-pager
ros2 topic echo --once /odom --field pose.pose.position
ros2 topic echo --once /camera/marker_centers
ros2 topic info /servo/angle
```

Ожидается `active`, сообщение с координатами, сообщение с центрами маркеров
(пустой список допустим) и один подписчик сервы. В этом же терминале
можно запускать и повторять сценарии.

## Полевой маршрут «Медь»

На Orange Pi запустите `~/run_copper_field.sh`. Консоль показывает этап, пройденные метры, ошибку угла, видимые ID и их координаты, зачёт каждого прохода и команды серве. Полный вывод сохраняется в `~/copper_ws/log/field/`. Ctrl+C останавливает миссию.

После прохождения стартовых 1,60 м сценарий автоматически получает подтверждённые цели и публикует их в `/mission/target_markers`. В консоли появляется только итоговый список вида `Целевые кнопки: [..]`. Если список не готов или сеть временно недоступна, сценарий повторяет запрос и не начинает объезд стен до получения корректных ID.

Цели также можно передать вручную из второго терминала на роботе:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 topic pub --once /mission/target_markers std_msgs/msg/Int32MultiArray '{data: [1, 6]}'
```

Список заменяется целиком. Пустой список разрешает сканирование без нажатий. До первого сообщения робот ждёт после разворота на 180°. Разовая публикация до запуска миссии может быть потеряна.

Маршрут и команды нажатия редактируются в `scripts/copper_field.py`. При сканировании контроллер держит заданную по одометрии прямую вдоль стены. После четвёртого ID на каждой стороне сканирование завершается. Стартуйте из центра клетки носом вдоль прохода. По стартовой позе миссия вычисляет доступный ход на каждой стене с запасом на поворот колёс и 4 см на торможение и погрешность одометрии. При достижении предела выводится список зачтённых ID. После третьего ID появление следующего снижает скорость до 0,08 м/с до конца стены. В центральной зоне четвёртого ID сразу подаётся нулевая команда. Отдельная проверка каналов без движения: `~/run_copper_field.sh --ros-args -p check_only:=true`.
