#!/usr/bin/env python3
"""Physical Copper field route; start only with rover facing down the aisle."""

import math
import json
import signal
import threading
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, Int32MultiArray

from field_bounds import FieldBounds
from field_markers import MarkerCrossings
from rover_motion_script import FEEDBACK_AGE, RoverMotionScript


class CopperField(RoverMotionScript):
    def __init__(self):
        super().__init__()
        self.check_only = self.declare_parameter('check_only', False).value
        if self.dry_run:
            raise ValueError('Для проверки без команд используйте -p check_only:=true')
        self.right_y_sign = self.declare_parameter('right_y_sign', -1).value
        if self.right_y_sign not in (-1, 1):
            raise ValueError('right_y_sign должен быть -1 или 1')
        self.servo_down = False
        # The deterministic approach/return route does not use ArUco.  Keep
        # diagnostics quiet until _scan() begins after that route.
        self.marker_logging_enabled = False
        self.max_wall_travel = self.declare_parameter('wall_limit_m', 0.0).value
        self.wall_limit = self.max_wall_travel
        self.bounds = None
        if not math.isfinite(self.wall_limit) or self.wall_limit < 0:
            raise ValueError('wall_limit_m должно быть неотрицательным числом в метрах')
        self.create_subscription(Int32MultiArray, '/mission/target_markers',
                                 self._targets_received, 10)
        self.target_pub = self.create_publisher(Int32MultiArray,
                                                '/mission/target_markers', 10)
        self.target_api_url = self.declare_parameter(
            'target_api_url', 'http://192.168.1.85:5051/api/selection').value
        self.target_fetch_started = False
        self.target_fetch_done = False
        self.target_fetch_next_try = 0.0
        self.target_fetch_lock = threading.Lock()
        self.initial_pose = None
        self.targets = None
        self.stage = 'проверка связи'
        self.stage_since = time.monotonic()
        self.last_report = -math.inf
        self.done = False
        self.wall = 0
        self.passes = []
        self.pressed = []
        self.tracker = None
        self.target_at_stop = None
        self.origin = None
        self.scan_speed = 0.20
        self.late_target = None
        self.press_turn_deg = 90.0
        self.camera_hfov = self.declare_parameter('camera_hfov_rad', 1.25).value
        if not 0 < self.camera_hfov < math.pi:
            raise ValueError('camera_hfov_rad должен быть между 0 и pi')
        self.approaching = set()
        self.skipped = set()
        self.motion_started = False
        self.get_logger().info('Слушаю /mission/target_markers. Проверяю /odom, камеру, '
                               '/cmd_vel и /servo/angle.')

    def _targets_received(self, msg, announce=True):
        if any(mid < 0 for mid in msg.data):
            self.get_logger().warning('Список содержит отрицательный ID. Сохраняю предыдущий.')
            return
        targets = set(msg.data)
        if targets != self.targets:
            self.targets = targets
            if announce:
                self.get_logger().info(f'Принят список целей {sorted(targets)}.')

    def _fetch_targets(self):
        """Fetch the confirmed leak locations without blocking ROS callbacks."""
        try:
            with urllib.request.urlopen(self.target_api_url, timeout=2.5) as response:
                payload = json.loads(response.read().decode('utf-8'))
            buttons = payload.get('buttons')
            if (payload.get('ready') is not True or not isinstance(buttons, list)
                    or len(buttons) != 16 or any(type(value) is not bool for value in buttons)):
                raise ValueError('список целей не подтверждён')
            targets = [index + 1 for index, value in enumerate(buttons) if value]
            if not targets or any(value < 1 or value > 16 for value in targets):
                raise ValueError('некорректные ID целей')
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f'Не удалось получить список целей, повторяю: {exc}')
            with self.target_fetch_lock:
                self.target_fetch_started = False
                self.target_fetch_next_try = time.monotonic() + 1.0
            return
        msg = Int32MultiArray(data=targets)
        self.target_pub.publish(msg)
        self._targets_received(msg, announce=False)
        with self.target_fetch_lock:
            self.target_fetch_done = True
            self.target_fetch_started = False
        self.get_logger().info(f'Целевые кнопки: {targets}')

    def _maybe_fetch_targets(self):
        if (self.target_fetch_done or self.initial_pose is None
                or self.stage != 'стартовый проезд'
                or time.monotonic() < self.target_fetch_next_try):
            return
        x0, y0, yaw0 = self.initial_pose
        distance = (self.x - x0) * math.cos(yaw0) + (self.y - y0) * math.sin(yaw0)
        if distance < 1.58:
            return
        with self.target_fetch_lock:
            if self.target_fetch_started:
                return
            self.target_fetch_started = True
        threading.Thread(target=self._fetch_targets, daemon=True).start()

    def _set_stage(self, stage):
        self.stage = stage
        self.stage_since = time.monotonic()
        self.last_report = -math.inf
        self.get_logger().info(stage)

    def _ready(self, now):
        missing = []
        if not self.odom_ready or now - self.last_odom_time > FEEDBACK_AGE:
            missing.append('/odom')
        # ArUco is needed only once the initial approach, return and turn are
        # complete.  Requiring a fresh camera frame here used to hold the
        # rover at startup and produced repeated "ArUco: none visible" lines
        # while it was doing the deterministic approach route.
        if not self.cmd_pub.get_subscription_count():
            missing.append('подписчик /cmd_vel')
        if not self.servo_pub.get_subscription_count():
            missing.append('подписчик /servo/angle')
        return missing

    def _begin(self, action, now):
        if not super()._begin(action, now):
            return False
        if action.kind == 'move':
            if self.stage == 'сканирование':
                # Keep the SAME endpoint and heading across all button detours.
                action.start_x, action.start_y, action.start_yaw = self.origin
            if self.stage == 'стартовый проезд' and action.direction_y:
                action.min_move_speed = 0.06
            direction = ('вправо' if action.direction_y != 0 else
                         'назад' if action.direction_x < 0 else 'вперёд')
            self.get_logger().info(f'Ход {direction}: {action.value:.2f} м, '
                                   f'{action.speed:.2f} м/с.')
        elif action.kind == 'rotate':
            sensor = 'IMU' if action.use_imu else '/odom'
            self.get_logger().info(f'Поворот {math.degrees(action.value):+.0f}° '
                                   f'по {sensor}, до {math.degrees(action.speed):.0f}°/с.')
        elif action.kind == 'servo':
            self.servo_down = action.value == 0
            self.get_logger().info(f'Команда серве {action.value:.0f}°, '
                                   f'выдержка {action.duration:.1f} с.')
        return True

    def _on_markers(self, msg):
        previous = self.last_marker_time
        super()._on_markers(msg)
        if self.last_marker_time == previous:
            return
        if self.stage == 'обратное центрирование':
            point = self.markers.get(self.late_target)
            if point and abs(point[0]) <= self.tracker.center_band and self.target_at_stop is None:
                self.target_at_stop = self.late_target
                self.tracker.passed.append(self.late_target)
                self._publish_twist()
                if self.current:
                    self.current.marker_stop = True
                self.get_logger().info(f'ID {self.late_target}: центр подтверждён при возврате.')
            return
        if (self.stage != 'сканирование' or self.late_target is not None
                or self.target_at_stop is not None or len(self.tracker.passed) >= 4):
            return
        other_wall = self.passes[0] if self.wall == 2 else ()
        visible = {mid: pos for mid, pos in self.markers.items() if mid not in other_wall}
        hits = self.tracker.update(visible, self.last_marker_time)
        for mid in self.tracker.first_seen:
            self.get_logger().info(f'Стена {self.wall}: впервые виден ID {mid}, cx={visible[mid][0]:+.2f}.')
        for mid in hits:
            index = self.tracker.passed.index(mid) + 1
            if index > 4:
                self._abort('В центральной зоне распознано больше четырёх ID на стене.')
                return
            target = mid in self.targets and mid not in self.pressed and mid not in self.skipped
            self.get_logger().info(f'Стена {self.wall}, {index}/4: центр пересёк ID {mid}, '
                                   + ('цель.' if target else 'вне списка целей.'))
            if target:
                if self.target_at_stop is not None:
                    self._abort('Две разные цели одновременно в центре. Проверьте кадр.')
                    return
                self.target_at_stop = mid
        candidates = [mid for mid in visible if mid in self.targets and mid not in self.pressed
                      and mid not in self.tracker.passed and mid not in self.skipped]
        self.approaching.update(candidates)
        if self.target_at_stop is None and len(self.tracker.passed) < 4:
            late = [mid for mid in candidates if visible[mid][0] < -self.tracker.center_band]
            if late:
                mid = max(late, key=lambda mid: visible[mid][0])
                if self.wall == 2 and (not self.tracker.passed or self._distance() <= 0.05):
                    cx = visible[mid][0]
                    correction = math.degrees(math.atan(-cx * math.tan(self.camera_hfov / 2)))
                    self.press_turn_deg = 90.0 + min(correction, 20.0)
                    self.target_at_stop = mid
                    self.tracker.passed.append(mid)
                    self.get_logger().info(f'Начало стены 2: ID {mid}, cx={cx:+.2f}; '
                                           f'нажатие поворотом на {self.press_turn_deg:.1f}° на месте.')
                else:
                    self.late_target = mid
                    self.get_logger().info(f'Цель {mid} за центром: торможу для возврата.')
        if self.target_at_stop is not None or self.late_target is not None or len(self.tracker.passed) >= 4:
            self._publish_twist()
            if self.current is not None:
                self.current.marker_stop = True
            stop_id = self.target_at_stop if self.target_at_stop is not None else (self.late_target if self.late_target is not None else hits[-1])
            self.get_logger().info(f'Стена {self.wall}: стоп у ID {stop_id}, команда скорости 0.')

    def _distance(self):
        x, y, yaw = self.origin
        return (self.x - x) * math.cos(yaw) + (self.y - y) * math.sin(yaw)

    def _skip_button(self, reason):
        mid = self.target_at_stop if self.target_at_stop is not None else self.late_target
        self.skipped.add(mid)
        self.approaching.discard(mid)
        self.get_logger().warning(f'Пропускаю ID {mid}: {reason}.')
        self._set_stage('возврат к сканированию')

    def _timeout(self, action):
        if (self.stage == 'стартовый проезд' and action.kind == 'move' and action.direction_y
                and self.linear_speed <= 0.025):
            c, s = math.cos(action.start_yaw), math.sin(action.start_yaw)
            dx, dy = self.x - action.start_x, self.y - action.start_y
            along = action.direction_y * (-s * dx + c * dy)
            if abs(action.value - along) > 0.02 or abs(c * dx + s * dy) > 0.02:
                super()._timeout(action)
                return
            self.get_logger().warning(f'Боковой сдвиг {along:.3f} м, перехожу к повороту.')
            self.current = None
            self.waiting_since = time.monotonic()
        elif self.stage == 'обратное центрирование':
            self.stop()
            self._skip_button('истёк повторный таймер центрирования')
        elif (self.stage.startswith('нажатие у ID') and action.kind == 'rotate'
              and self.actions and self.actions[0].kind == 'servo'):
            yaw = self._imu_unwrapped if action.use_imu else self.odom_unwrapped
            back = math.degrees(action.target_yaw - action.value - yaw)
            self.stop()
            self._skip_button('поворот к кнопке не завершён')
            if abs(back) > 1:
                self.rotate(back, 45).start()
        elif self.stage == 'финальный отъезд':
            self.stop()
            self.get_logger().warning('Финальный отъезд выполнен частично.')
        else:
            super()._timeout(action)

    def _missing_feedback(self, action, now):
        if self.stage in ('сканирование', 'обратное центрирование'):
            if now - self.last_marker_time > FEEDBACK_AGE:
                return 'камеру'
        return super()._missing_feedback(action, now)

    def _move_step(self, action, now):
        if self.stage == 'сканирование':
            slow = bool(self.approaching.intersection(self.targets).difference(self.tracker.passed))
            speed = 0.08 if self.tracker.final_slowdown else (0.10 if slow else 0.20)
            if speed != self.scan_speed:
                reason = 'четвёртый маркер' if self.tracker.final_slowdown else 'по положению цели'
                self.get_logger().info(f'Скорость {speed:.2f} м/с ({reason}).')
                self.scan_speed = speed
            action.speed = speed
        return super()._move_step(action, now)

    def _scan(self, new_wall=False):
        # Enable periodic marker diagnostics only for the wall-scanning
        # portion of the mission.  The camera callback remains active so the
        # first scan can use the latest frame immediately.
        self.marker_logging_enabled = True
        if new_wall:
            self.wall += 1
            self.origin = (self.x, self.y, self.yaw)
            self.tracker = MarkerCrossings()
            self.approaching.clear()
            if self.wall == 1:
                entry_x, _ = self.bounds.position(self.x, self.y)
                self.bounds.aisle_end = max(self.bounds.limit, entry_x)
            self.wall_limit = self.bounds.remaining(*self.origin)
            if self.max_wall_travel:
                self.wall_limit = min(self.max_wall_travel, self.wall_limit)
            if self.wall_limit <= 0.008:
                self._abort(f'Стена {self.wall}: достигнута граница доступного хода по клетке.')
                return
            self.get_logger().info(f'Стена {self.wall}. Лимит хода {self.wall_limit:.2f} м.')
        self.press_turn_deg = 90.0
        self.tracker.clear_history()
        self.target_at_stop = None
        self.late_target = None
        self.scan_speed = 0.20
        self._set_stage('сканирование')
        self.move_forward(self.wall_limit, 0.20, until=lambda _: (
            self.target_at_stop is not None or self.late_target is not None or len(self.tracker.passed) >= 4)).start()

    def _finish_wall(self):
        self.passes.append(self.tracker.passed.copy())
        self.get_logger().info(f'Стена {self.wall} завершена: {self.passes[-1]}.')
        if self.wall == 1:
            heading = self.yaw - math.pi / 2
            distance = 0.10
            end_x = self.x + distance * math.cos(heading)
            end_y = self.y + distance * math.sin(heading)
            if self.bounds.turn_clearance(end_x, end_y) <= 0:
                self._abort(f'Стоп по границе клетки: недостаточно места для перехода на {distance * 100:.0f} см.')
                return
            self._set_stage('переход на вторую стену')
            self.rotate(-90, 45).move_forward(distance, 0.20).rotate(-90, 45).start()
        else:
            self._set_stage('финальный отъезд')
            self.move_backward(0.30, 0.20).start()

    def _report(self, now):
        if now - self.last_report < 1:
            return
        self.last_report = now
        if self.stage == 'проверка связи':
            missing = self._ready(now)
            if missing:
                self.get_logger().info('Жду: ' + ', '.join(missing))
        elif self.stage == 'ожидание списка целей':
            self.get_logger().info('Стою, жду /mission/target_markers.')
        elif self.current:
            act = self.current
            if act.kind == 'move':
                if self.stage == 'сканирование':
                    detail = (f'стена {self.wall}, ход {self._distance():.2f}/{self.wall_limit:.2f} м, '
                              f'ID {self.tracker.passed}, цели {sorted(self.targets)}')
                else:
                    distance = math.hypot(self.x - act.start_x, self.y - act.start_y)
                    detail = f'ход {distance:.2f}/{act.value:.2f} м'
            elif act.kind == 'rotate':
                yaw = self._imu_unwrapped if act.use_imu else self.odom_unwrapped
                detail = f'до заданного курса {math.degrees(act.target_yaw-yaw):+.1f}°'
            elif act.kind == 'wait':
                detail = f'пауза {max(0.0, act.duration - (now - act.started_at)):.1f} с'
            else:
                detail = f'серва {act.value:.0f}°'
            self.get_logger().info(f'{self.stage}: {detail}')

    def _tick(self):
        if self.done or self.error:
            return
        now = time.monotonic()
        self._report(now)
        if self.stage == 'проверка связи':
            missing = self._ready(now)
            if missing:
                if now - self.stage_since > 12:
                    self.error = 'Нет связи: ' + ', '.join(missing)
                    self.get_logger().error(self.error)
                return
            self.get_logger().info('Связь подтверждена. Свежие кадры и одометрия получены.')
            if self.check_only:
                self.done = True
                return
            self.bounds = FieldBounds(self.x, self.y, self.yaw)
            self.initial_pose = (self.x, self.y, self.yaw)
            self.motion_started = True
            self._set_stage('стартовый проезд')
            self.move_forward(0.30, 0.30).wait(15.0).move_forward(1.30, 0.30).move_backward(0.90, 0.30)
            lateral = self.strafe_right if self.right_y_sign == -1 else self.strafe_left
            lateral(0.06, 0.15).rotate(180, 45).start()

        if self.running:
            self._maybe_fetch_targets()
            if self.wall and (self.bounds.turn_clearance(self.x, self.y) < 0 or
                              (self.wall == 2 and self.bounds.position(self.x, self.y)[0] > self.bounds.aisle_end)):
                self._abort('Стоп по границе клетки: исчерпан запас для разворота.')
                return
            super()._tick()
            return
        if self.stage == 'стартовый проезд':
            self._set_stage('ожидание списка целей')
        if self.stage == 'ожидание списка целей':
            self._publish_twist()
            if self.targets is not None:
                self._scan(new_wall=True)
        elif self.stage in ('сканирование', 'обратное центрирование'):
            self.get_logger().info(f'Стена {self.wall}: остановка подтверждена одометрией.')
            if self.target_at_stop is not None:
                self.late_target = None
                if self.target_at_stop not in self.targets:
                    if len(self.tracker.passed) == 4:
                        self._finish_wall()
                    else:
                        self._scan()
                    return
                self._set_stage(f'нажатие у ID {self.target_at_stop}')
                angle = self.press_turn_deg
                self.rotate(angle, 45).servo(0, 1.0).servo(110, 0.4).rotate(-angle, 45).start()
            elif self.stage == 'обратное центрирование':
                self._skip_button('центр не подтверждён за короткий возврат')
            elif self.late_target is not None:
                travel = self._distance()
                clearance = self.bounds.remaining(self.x, self.y, self.yaw + math.pi)
                distance = min(0.12, travel, clearance)
                if distance < 0.01:
                    self._skip_button(f'доступный откат {distance * 100:.1f} см')
                    return
                self._set_stage('обратное центрирование')
                self.move_backward(distance, 0.06, until=lambda _: self.target_at_stop is not None).start()
            elif len(self.tracker.passed) == 4:
                self._finish_wall()
            else:
                self.get_logger().warning(f'Конец прохода стены {self.wall}: '
                                          f'зачтено {len(self.tracker.passed)}/4.')
                self._finish_wall()
        elif self.stage.startswith('нажатие у ID'):
            self.get_logger().info(f'ID {self.target_at_stop}: цикл нажатия и возврата выполнен.')
            self.pressed.append(self.target_at_stop)
            if len(self.tracker.passed) == 4:
                self._finish_wall()
            else:
                self._scan()
        elif self.stage == 'возврат к сканированию':
            if len(self.tracker.passed) == 4:
                self._finish_wall()
            else:
                self._scan()
        elif self.stage == 'переход на вторую стену':
            self._scan(new_wall=True)
        elif self.stage == 'финальный отъезд':
            missing = self.targets.difference(self.pressed)
            self.get_logger().info(f'Маршрут завершён. Стены {self.passes}; '
                                   f'команда нажатия выполнена для {self.pressed}; '
                                   f'пропущены {sorted(self.skipped)}; остались цели {sorted(missing)}.')
            self.done = True


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    robot = None
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        robot = CopperField()
        while rclpy.ok() and not robot.done and not robot.error:
            rclpy.spin_once(robot, timeout_sec=0.1)
        return 1 if robot.error else 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        if robot is not None:
            if robot.motion_started and rclpy.ok():
                robot.stop()
                if robot.servo_down:
                    robot.servo_pub.publish(Float64(data=110.0))
            robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
