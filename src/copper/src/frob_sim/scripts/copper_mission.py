#!/usr/bin/env python3
"""Two-wall Copper mission. All inputs are robot observations in the simulation namespace."""
import json
import math
from pathlib import Path
import runpy
from statistics import median

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String


WALL_FIT = runpy.run_path(str(Path(get_package_prefix('frob_base')) / 'lib/frob_base/wall_follow.py'))['fit']


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def detect(image, detector):
    conversions = {'rgb8': cv2.COLOR_RGB2GRAY, 'bgr8': cv2.COLOR_BGR2GRAY,
                   'rgba8': cv2.COLOR_RGBA2GRAY, 'bgra8': cv2.COLOR_BGRA2GRAY}
    data = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
    if image.encoding in ('mono8', '8UC1'):
        gray = data[:, :image.width]
    elif image.encoding in conversions:
        channels = 4 if 'a' in image.encoding else 3
        pixels = data[:, :image.width * channels].reshape(image.height, image.width, channels)
        gray = cv2.cvtColor(pixels, conversions[image.encoding])
    else:
        raise ValueError(f'Unsupported camera encoding {image.encoding}')
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): float(c.reshape(4, 2)[:, 0].mean() / image.width * 2 - 1)
            for i, c in zip(ids.flatten(), corners)}


class CopperMission(Node):
    def __init__(self):
        super().__init__('mission')
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 1)
        self.status = self.create_publisher(String, 'mission/status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.targets = set(self.declare_parameter('target_ids', [2, 4]).value)
        self.completed = set()
        self.seen = set()
        self.target = None
        self.wall_number = 1
        self.phase = 'WAIT'
        self.reason = ''
        self.entered = None
        self.edge_since = None
        self.last_report = -math.inf
        self.x = self.y = self.yaw = self.yaw_rate = 0.0
        self.odom_stamp = self.image_stamp = self.scan_stamp = self.fit_stamp = -math.inf
        self.wall = None
        self.wall_yaw = None
        self.normals = []
        self.markers = {}
        self.sweep_x = .30
        self.front_gap = None
        self.target_gap = float(self.declare_parameter('far_wall_clearance', .20).value)
        self.recon_return_x = float(self.declare_parameter('recon_return_x', 0.0).value)
        self.row_distance = .40
        self.stroke = .055
        self.saved_gap = self.row_distance
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image', self.image, qos_profile_sensor_data)
        self.create_timer(.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.yaw_rate = msg.twist.twist.angular.z
        self.odom_stamp = self.stamp(msg)

    def image(self, msg):
        try:
            self.markers = detect(msg, self.detector)
        except (ValueError, cv2.error) as error:
            self.change('FAILED', str(error))
            return
        self.image_stamp = self.stamp(msg)

    def scan(self, msg):
        self.scan_stamp = self.stamp(msg)
        if self.phase in ('WAIT', 'RECON_FORWARD'):
            # Lidar at x=.162 and nose at x=.308, measured in the base frame.
            forward = []
            for i, r in enumerate(msg.ranges):
                angle = msg.angle_min + i * msg.angle_increment
                if math.cos(angle) < -0.996 and msg.range_min <= r <= msg.range_max:
                    forward.append(.162 - r * math.cos(angle) - .308)
            self.front_gap = median(forward) if len(forward) >= 3 else None
        if self.phase not in ('ACQUIRE', 'RESTORE_GAP', 'SWEEP', 'CENTER', 'APPROACH', 'HOLD', 'RETRACT'):
            return
        points = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not msg.range_min <= r <= msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            x, y = .162 - r * math.cos(a), r * math.sin(a)
            if .26 < x < .55 and abs(y) < .75:
                points.append((x, y))
        # Near a wall end, the useful patch is asymmetric. Translate lateral origin
        # to its midpoint to keep the same RANSAC coverage tests used on the rover.
        if len(points) < 12:
            return
        ys = sorted(y for _, y in points)
        mid = (ys[len(ys)//20] + ys[-1-len(ys)//20]) / 2
        estimate = WALL_FIT([(x, y-mid) for x, y in points])
        if estimate:
            distance, angle, _ = estimate
            if abs(angle) < .27:
                self.wall = distance + mid * math.sin(angle), angle
                if self.phase == 'ACQUIRE' and self.wall_yaw is None and self.scan_stamp > self.fit_stamp:
                    # Interpolate odom yaw to the measurement time before anchoring.
                    skew = self.scan_stamp - self.odom_stamp
                    if abs(skew) <= .3:
                        observed = self.yaw + self.yaw_rate * skew + angle
                        if self.normals:
                            observed = self.normals[0] + wrap(observed - self.normals[0])
                        self.normals.append(observed)
                        self.normals = self.normals[-7:]
                        if len(self.normals) == 7 and max(self.normals)-min(self.normals) < math.radians(1.5):
                            self.wall_yaw = median(self.normals)
                self.fit_stamp = self.scan_stamp

    def change(self, phase, reason=''):
        if self.phase == phase:
            return
        self.get_logger().info(f'{self.phase} -> {phase} {reason}')
        self.phase, self.reason, self.entered = phase, reason, self.now()
        self.edge_since = None
        self.cmd.publish(Twist())
        self.report()

    def report(self):
        self.last_report = self.now()
        self.status.publish(String(data=json.dumps(dict(stage=self.phase, wall=self.wall_number,
            target=self.target, completed=sorted(self.completed), visible=sorted(self.markers),
            seen=sorted(self.seen), x=round(self.x, 3), y=round(self.y, 3), detail=self.reason))))

    def drive(self, x=0., y=0., w=0.):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(x), float(y), float(w)
        self.cmd.publish(msg)

    def tick(self):
        now = self.now()
        if self.entered is None:
            self.entered = now
        age = now - self.entered
        if now - self.last_report > .5:
            self.report()
        if self.phase in ('DONE', 'FAILED'):
            self.drive()
            return
        if age > (90 if self.phase == 'WAIT' else 45):
            self.change('FAILED', f'timeout in {self.phase}')
            return
        if now - min(self.image_stamp, self.scan_stamp, self.odom_stamp) > .7:
            self.drive()
            return
        if self.phase == 'WAIT':
            self.change('RECON_FORWARD', f'nose clearance target {self.target_gap:.3f} m')
            return
        if self.phase == 'RECON_FORWARD':
            if self.front_gap is None:
                self.drive()
                return
            error = self.front_gap - self.target_gap
            if error <= .003:
                self.change('RECON_BACK', f'nose clearance {self.front_gap:.3f} m')
            else:
                self.drive(x=clamp(1.8 * error, .18))
            return
        if self.phase == 'RECON_BACK':
            error = self.recon_return_x - self.x
            if abs(error) <= .025:
                self.change('BACKUP', f'returned to start area at x={self.x:.2f} m')
            else:
                self.drive(x=clamp(1.8 * error, .18))
            return
        if self.phase == 'BACKUP':
            error = -self.sweep_x - self.x
            if abs(error) < .004:
                self.change('TURN')
            else:
                self.drive(x=clamp(2.5 * error, .15), w=clamp(-2*self.yaw, .35))
            return
        sign = 1 if self.wall_number == 1 else -1
        if self.phase == 'TURN':
            error = wrap(sign * math.pi/2 - self.yaw)
            if abs(error) < .015 and abs(self.yaw_rate) < .05:
                self.wall = self.wall_yaw = None
                self.normals.clear()
                self.fit_stamp = -math.inf
                self.change('ACQUIRE')
            else:
                self.drive(w=clamp(2.5*error - .12*self.yaw_rate, .95))
            return
        if self.wall is None or now - self.fit_stamp > .45:
            self.drive()
            return
        gap, angle = self.wall
        if self.wall_yaw is None:
            self.drive()
            return
        error_yaw = wrap(self.wall_yaw - self.yaw)
        measured = angle - self.yaw_rate * max(0., self.odom_stamp-self.fit_stamp)
        if abs(wrap(error_yaw-measured)) > math.radians(3):
            self.drive()
            return
        turn = clamp(1.6*error_yaw - .35*self.yaw_rate, .30)
        if max(abs(error_yaw), abs(measured)) > math.radians(1.5):
            self.drive(w=turn)
            return
        if self.phase in ('ACQUIRE', 'RESTORE_GAP'):
            if abs(gap-self.row_distance) > .006:
                self.drive(x=clamp(2*(gap-self.row_distance), .07), w=turn)
            elif age > .35:
                self.change('SWEEP')
            else:
                self.drive(w=turn)
            return
        if self.phase in ('SWEEP', 'CENTER'):
            self.seen.update(self.markers)
        if self.phase == 'SWEEP':
            if abs(gap-self.row_distance) > .015:
                self.change('RESTORE_GAP', f'sweep wall distance {gap:.3f} m')
                return
            candidates = self.targets.intersection(self.markers) - self.completed
            if candidates:
                self.target = min(candidates, key=lambda i: abs(self.markers[i]))
                self.change('CENTER', f'camera ID {self.target}')
                return
            remaining = self.sweep_x - sign*self.x
            if remaining > .004:
                self.drive(y=-min(.11, max(.022, 2.3*remaining)), w=turn)
            elif self.edge_since is None:
                self.edge_since = now
                self.drive()
            elif now-self.edge_since >= .5:
                if self.wall_number == 1:
                    self.wall_number = 2
                    self.change('TURN', 'end of first wall')
                else:
                    self.change('FAILED', f'finished both walls, missing {sorted(self.targets-self.completed)}')
            return
        offset = self.markers.get(self.target)
        if self.phase == 'CENTER':
            if offset is None:
                self.drive()
            elif abs(offset) <= .028:
                self.saved_gap = gap
                self.change('APPROACH', f'ID {self.target}, initial wall distance {gap:.3f} m')
            else:
                self.drive(y=clamp(-.36*offset, .10), w=turn)
            return
        if self.phase == 'APPROACH':
            if offset is None:
                self.drive()
                return
            error = gap - (self.saved_gap-self.stroke)
            if error <= .002:
                self.change('HOLD', f'ID {self.target}, wall distance {gap:.3f} m')
            else:
                self.drive(x=clamp(2.5*error,.065), y=clamp(-.20*offset,.04), w=turn)
            return
        if self.phase == 'HOLD':
            self.drive()
            if age >= 1.0:
                self.change('RETRACT', f'held ID {self.target} for {age:.2f} s')
            return
        if self.phase == 'RETRACT':
            error = gap-self.saved_gap
            if abs(error) < .003:
                self.completed.add(self.target)
                self.target = None
                self.change('DONE' if self.targets <= self.completed else 'SWEEP',
                            f'wall distance restored to {gap:.3f} m')
            else:
                self.drive(x=clamp(2.5*error, .075), w=turn)


def main():
    rclpy.init()
    node = CopperMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
