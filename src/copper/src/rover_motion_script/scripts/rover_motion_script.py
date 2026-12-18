#!/usr/bin/env python3
"""Sequential, non-blocking motion primitives for the FROB mecanum rover.

The file is intentionally self-contained.  A user writes a sequence at the
bottom of this file, calls ``start()``, and the ROS timer executes it without
blocking the executor.  Odometry and IMU callbacks continue to run while a
move or turn is in progress.  The camera callback continuously reports every
visible ArUco marker and its normalized position relative to the image center.

Examples are deliberately conservative.  Set ``dry_run`` to True to inspect
the sequence without publishing motor or servo commands.
"""

import math
import time
from dataclasses import dataclass
from typing import Callable, Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


FEEDBACK_AGE = 0.5
START_TIMEOUT = 5.0
SETTLE_TIME = 0.18


@dataclass
class Action:
    kind: str
    value: float = 0.0
    speed: float = 0.0
    duration: float = 0.0
    direction_x: float = 0.0
    direction_y: float = 0.0
    start_x: float = 0.0
    start_y: float = 0.0
    start_yaw: float = 0.0
    target_yaw: float = 0.0
    started_at: float = 0.0
    use_imu: bool = True
    in_tolerance_since: Optional[float] = None
    until: Optional[Callable[[dict], bool]] = None
    marker_stop: bool = False
    min_move_speed: float = 0.0
    deadline: float = 0.0
    retried: bool = False
    paused_at: Optional[float] = None


class RoverMotionScript(Node):
    """Motion API and executor.  Public motion calls only enqueue actions."""

    def __init__(self):
        super().__init__('rover_motion_script')
        self.declare_parameter('dry_run', False)
        self.declare_parameter('marker_log_period', 0.5)
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.marker_log_period = float(self.get_parameter('marker_log_period').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.servo_pub = self.create_publisher(Float64, '/servo/angle', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64, '/imu/yaw', self._on_imu_yaw,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/camera/marker_centers',
                                 self._on_markers, 10)

        self.x = self.y = self.yaw = self.odom_unwrapped = 0.0
        self.odom_ready = False
        self.imu_ready = False
        self._last_imu = None
        self._imu_unwrapped = 0.0
        self.imu_rate = self.yaw_rate = self.linear_speed = 0.0
        self.last_odom_time = 0.0
        self.last_imu_time = 0.0
        self.markers = {}
        self.last_marker_time = -math.inf
        # Generic motion scripts keep the historical diagnostic behaviour.
        # Missions with a pre-scan route can disable it explicitly while
        # camera frames continue to be accepted by _on_markers.
        self.marker_logging_enabled = True
        self.waiting_since = 0.0
        self.error = None
        self.actions = []
        self.current: Optional[Action] = None
        self.running = False
        self.finished = False
        self.create_timer(0.02, self._tick)
        if not math.isfinite(self.marker_log_period) or self.marker_log_period < 0:
            raise ValueError('marker_log_period must be finite and nonnegative')
        if self.marker_log_period:
            self.create_timer(self.marker_log_period, self._log_markers)

    # ----- User-facing, non-blocking API ---------------------------------
    def move(self, distance_m: float, speed_mps: float = 0.15,
             direction: str = 'forward', *, until=None):
        """Enqueue a straight move.  Returns immediately.

        ``direction`` is one of ``forward``, ``backward``, ``left`` or
        ``right``.  Distance is positive and speed is metres/second.
        Optional until(markers) ends the segment on a fresh matching frame.
        """
        if not all(math.isfinite(v) and v > 0 for v in (distance_m, speed_mps)):
            raise ValueError('distance_m and speed_mps must be positive')
        vectors = {'forward': (1.0, 0.0), 'backward': (-1.0, 0.0),
                   'left': (0.0, 1.0), 'right': (0.0, -1.0)}
        if until is not None and not callable(until):
            raise ValueError('until must be callable')
        try:
            vx, vy = vectors[direction.lower()]
        except KeyError as exc:
            raise ValueError(f'unknown direction: {direction}') from exc
        self.actions.append(Action('move', distance_m, speed_mps,
                                   duration=0.0, direction_x=vx,
                                   direction_y=vy, until=until))
        return self

    def move_forward(self, distance_m: float, speed_mps: float = 0.15, *, until=None):
        return self.move(distance_m, speed_mps, 'forward', until=until)

    def move_backward(self, distance_m: float, speed_mps: float = 0.15, *, until=None):
        return self.move(distance_m, speed_mps, 'backward', until=until)

    def strafe_left(self, distance_m: float, speed_mps: float = 0.12, *, until=None):
        return self.move(distance_m, speed_mps, 'left', until=until)

    def strafe_right(self, distance_m: float, speed_mps: float = 0.12, *, until=None):
        return self.move(distance_m, speed_mps, 'right', until=until)

    def rotate(self, degrees: float, speed_deg_s: float = 60.0):
        """Enqueue an IMU-closed-loop rotation and return immediately."""
        if not math.isfinite(speed_deg_s) or speed_deg_s <= 0 or not math.isfinite(degrees) or degrees == 0:
            raise ValueError('speed_deg_s must be positive and angle non-zero')
        self.actions.append(Action('rotate', math.radians(degrees),
                                   math.radians(speed_deg_s)))
        return self

    def servo(self, angle_deg: float, settle_s: float = 0.0):
        """Enqueue a servo angle command and optional non-blocking settle."""
        if not 0 <= angle_deg <= 180 or not math.isfinite(settle_s) or settle_s < 0:
            raise ValueError('servo expects degrees in [0, 180] and finite nonnegative settle_s')
        self.actions.append(Action('servo', float(angle_deg), duration=settle_s))
        return self

    def wait(self, seconds: float):
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError('seconds must not be negative')
        self.actions.append(Action('wait', duration=seconds))
        return self

    def start(self):
        """Start the queued sequence.  The call itself never blocks."""
        if not self.actions:
            raise RuntimeError('sequence is empty')
        if self.running:
            raise RuntimeError('sequence already running')
        self.error = None
        self.waiting_since = time.monotonic()
        self.running = True
        self.finished = False
        self.get_logger().info('motion sequence started')
        return self

    def stop(self):
        """Stop immediately and clear the remaining sequence."""
        self.actions.clear()
        self.current = None
        self.running = False
        self._publish_twist()
        self.get_logger().warn('motion sequence stopped')

    # ----- Sensor callbacks ------------------------------------------------
    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        twist = msg.twist.twist
        if not all(map(math.isfinite, (p.x, p.y, q.x, q.y, q.z, q.w,
                                       twist.angular.z, twist.linear.x, twist.linear.y))):
            return
        if math.hypot(q.x, q.y, q.z, q.w) < 1e-6:
            return
        self.x, self.y = p.x, p.y
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_unwrapped += wrap(yaw - self.yaw) if self.odom_ready else yaw
        self.yaw = yaw
        self.yaw_rate = twist.angular.z
        self.linear_speed = math.hypot(twist.linear.x, twist.linear.y)
        self.odom_ready = True
        self.last_odom_time = time.monotonic()

    def _on_imu_yaw(self, msg: Float64):
        if not math.isfinite(msg.data):
            return
        if self._last_imu is None:
            self._imu_unwrapped = msg.data
        else:
            delta = wrap(msg.data - self._last_imu)
            self._imu_unwrapped += delta
            dt = time.monotonic() - self.last_imu_time
            if dt > 1e-5:
                self.imu_rate = delta / dt
        self._last_imu = msg.data
        self.imu_ready = True
        self.last_imu_time = time.monotonic()

    def _on_markers(self, msg: Float64MultiArray):
        values = list(msg.data)
        if (len(values) % 3 or not all(map(math.isfinite, values))
                or any(mid < 0 or not float(mid).is_integer() for mid in values[::3])):
            self.get_logger().warning('ignoring malformed marker_centers message')
            return
        self.markers = {
            int(round(values[i])): (float(values[i + 1]), float(values[i + 2]))
            for i in range(0, len(values), 3)
        }
        self.last_marker_time = time.monotonic()

    def visible_markers(self):
        """Latest frame as {id: (cx, cy)}; an empty dict if the frame expired."""
        if time.monotonic() - self.last_marker_time > FEEDBACK_AGE:
            return {}
        return self.markers.copy()

    def _log_markers(self):
        if not self.marker_logging_enabled:
            return
        markers = self.visible_markers()
        if not markers:
            self.get_logger().info('ArUco: none visible')
            return
        values = ', '.join(f'{mid}: cx={cx:+.3f}, cy={cy:+.3f}'
                           for mid, (cx, cy) in sorted(markers.items()))
        self.get_logger().info(f'ArUco visible ({len(markers)}): {values}')

    # ----- Non-blocking action executor -----------------------------------
    def _begin(self, action, now):
        fresh_odom = self.odom_ready and now - self.last_odom_time <= FEEDBACK_AGE
        if action.kind == 'move':
            if not fresh_odom:
                return False
            action.start_x, action.start_y = self.x, self.y
            action.start_yaw = self.yaw
        elif action.kind == 'rotate':
            action.use_imu = self.imu_ready and now - self.last_imu_time <= FEEDBACK_AGE
            if not action.use_imu and not fresh_odom:
                return False
            yaw = self._imu_unwrapped if action.use_imu else self.odom_unwrapped
            action.target_yaw = yaw + action.value
        elif action.kind == 'servo':
            if not self.servo_pub.get_subscription_count():
                return False
            self.servo_pub.publish(Float64(data=action.value))
        if action.kind in ('move', 'rotate'):
            action.deadline = now + 4.0 + 3.0 * abs(action.value) / action.speed
        action.started_at = now
        self.get_logger().info(f'action: {action.kind} {action.value:g}')
        return True

    def _abort(self, message):
        self.error = message
        self.get_logger().error(message)
        self.stop()

    def _move_step(self, action, now):
        if (action.until is not None and not action.marker_stop
                and now - self.last_marker_time <= FEEDBACK_AGE):
            action.marker_stop = bool(action.until(self.visible_markers()))
        if action.marker_stop:
            self._publish_twist()
            return self._settled(action, self.last_odom_time, self.linear_speed <= 0.025)
        # Construct the target in the fixed odom frame and express the
        # remaining vector in the current body frame for mecanum control.
        c, s = math.cos(action.start_yaw), math.sin(action.start_yaw)
        dx = action.start_x + action.value * (c*action.direction_x - s*action.direction_y) - self.x
        dy = action.start_y + action.value * (s*action.direction_x + c*action.direction_y) - self.y
        distance = math.hypot(dx, dy)
        tolerance = 0.015 if action.retried and action.until is None else 0.008
        if distance <= min(tolerance, (0.25 if action.retried else 0.20) * action.value):
            self._publish_twist()
            return self._settled(action, self.last_odom_time, self.linear_speed <= 0.025)
        action.in_tolerance_since = None
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        speed = min(action.speed, max(action.min_move_speed, 2.5 * distance))
        scale = speed / distance
        heading_error = wrap(action.start_yaw - self.yaw)
        self._publish_twist(scale * (c*dx + s*dy), scale * (-s*dx + c*dy),
                            clamp(2.0 * heading_error, 0.6))
        return False

    def _rotate_step(self, action, now):
        if action.use_imu:
            yaw, rate = self._imu_unwrapped, self.imu_rate
        else:
            yaw, rate = self.odom_unwrapped, self.yaw_rate
        error = action.target_yaw - yaw
        if abs(error) <= min(math.radians(2 if action.retried else 1), abs(action.value) * 0.2):
            self._publish_twist()
            sample_time = self.last_imu_time if action.use_imu else self.last_odom_time
            return self._settled(action, sample_time, abs(rate) <= math.radians(4))
        action.in_tolerance_since = None
        self._publish_twist(w=clamp(2.8 * error - 0.15 * rate, action.speed))
        return False

    @staticmethod
    def _settled(action, now, slow):
        if not slow:
            action.in_tolerance_since = None
        elif action.in_tolerance_since is None:
            action.in_tolerance_since = now
        return slow and now - action.in_tolerance_since >= SETTLE_TIME

    def _timeout(self, action):
        self._abort(f'{action.kind}: повтор исчерпан, цель не подтверждена.')

    def _missing_feedback(self, action, now):
        if action.kind == 'rotate' and action.use_imu:
            if now - self.last_imu_time > FEEDBACK_AGE:
                return 'IMU'
        elif now - self.last_odom_time > FEEDBACK_AGE:
            return '/odom'
        return None

    def _tick(self):
        if not self.running:
            return
        now = time.monotonic()
        if self.current is None:
            if not self.actions:
                self.running = False
                self.finished = True
                self.get_logger().info('motion sequence finished')
                return
            action = self.actions[0]
            if self.dry_run:
                self.get_logger().info(
                    f'preview {action.kind}: value={action.value:g}, speed={action.speed:g}, '
                    f'direction=({action.direction_x:g},{action.direction_y:g}), wait={action.duration:g}s')
                self.actions.pop(0)
                return
            if not self._begin(action, now):
                if now - self.waiting_since >= START_TIMEOUT:
                    self._abort(f'{action.kind}: required feedback or servo subscriber unavailable')
                return
            self.current = self.actions.pop(0)

        action = self.current
        elapsed = now - action.started_at
        if action.kind in ('move', 'rotate'):
            missing = self._missing_feedback(action, now)
            if missing:
                self._publish_twist()
                action.in_tolerance_since = None
                if action.paused_at is None:
                    action.paused_at = now
                    self.get_logger().warning(f'Пауза: жду {missing}, цель сохранена.')
                elif now - action.paused_at >= 5.0:
                    self._abort(f'{missing}: связь отсутствует 5 с, положение не подтверждено.')
                return
            if action.paused_at is not None:
                action.deadline += now - action.paused_at
                action.paused_at = None
                self.get_logger().info('Связь восстановлена, продолжаю к исходной цели.')
            if now > action.deadline:
                self._publish_twist()
                if action.retried:
                    self._timeout(action)
                    return
                action.retried = True
                action.in_tolerance_since = None
                action.deadline = now + 4.0 + abs(action.value) / action.speed
                self.get_logger().warning(f'{action.kind}: дополнительная попытка до той же цели.')
                return
            done = (self._move_step(action, now) if action.kind == 'move'
                    else self._rotate_step(action, now))
        else:
            done = elapsed >= action.duration

        if done:
            if action.kind in ('move', 'rotate'):
                self._publish_twist()
            self.get_logger().info(f'completed: {action.kind}')
            self.current = None
            self.waiting_since = now

    def _publish_twist(self, x=0.0, y=0.0, w=0.0):
        if self.dry_run:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(x), float(y), float(w)
        self.cmd_pub.publish(msg)


def build_sequence(robot: RoverMotionScript):
    """Edit this function to make a field-test sequence."""
    return (robot
            .move_forward(0.30, speed_mps=0.12)
            .rotate(90.0, speed_deg_s=45.0)
            .strafe_right(0.40, speed_mps=0.12)
            .servo(0.0, settle_s=1.0)
            .servo(110.0)
            .rotate(-90.0, speed_deg_s=45.0))


def main(args=None):
    rclpy.init(args=args)
    robot = RoverMotionScript()
    try:
        build_sequence(robot).start()
        while rclpy.ok() and robot.running:
            rclpy.spin_once(robot, timeout_sec=0.1)
        if robot.error:
            raise SystemExit(1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if robot.running and rclpy.ok():
            robot.stop()
        robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
