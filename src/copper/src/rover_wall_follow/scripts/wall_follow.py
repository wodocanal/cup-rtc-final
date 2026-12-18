#!/usr/bin/env python3
"""Face the front wall while travelling to the robot's right."""

import math
import random
import time
from statistics import median

import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray


def fit(points, prior=None):
    """Choose a broad front-facing surface by occupied lateral bins, then fit TLS."""
    if len(points) < 12:
        return None
    best = None
    rng = random.Random(72)
    tolerance = 0.012
    for _ in range(90):
        (x, y), (u, v) = rng.sample(points, 2)
        if abs(v - y) < 0.23:
            continue
        angle = math.atan((x - u) / (v - y))
        if abs(angle) > math.radians(35):
            continue
        nx, ny = math.cos(angle), math.sin(angle)
        d = nx * x + ny * y
        # At a corner several long faces can compete. Track the acquired face.
        if prior and (abs(angle - prior[1]) > 0.14 or abs(d - prior[0]) > 0.07):
            continue
        hits = [(a, b) for a, b in points if abs(nx * a + ny * b - d) < tolerance]
        bins = len({math.floor(b / 0.08) for _, b in hits})
        if (
            bins < 5
            or len(hits) < 12
            or max(b for _, b in hits) - min(b for _, b in hits) < 0.40
        ):
            continue
        # A front-wall reference must have support across the forward axis.
        if min(b for _, b in hits) > -0.08 or max(b for _, b in hits) < 0.08:
            continue
        score = (bins, len(hits))
        if best is None or score > best[0]:
            best = score, hits
    if best is None:
        return None
    hits = best[1]
    x = sum(a for a, _ in hits) / len(hits)
    y = sum(b for _, b in hits) / len(hits)
    xx = sum((a - x) ** 2 for a, _ in hits)
    yy = sum((b - y) ** 2 for _, b in hits)
    xy = sum((a - x) * (b - y) for a, b in hits)
    angle = 0.5 * math.atan2(-2 * xy, yy - xx)
    nx, ny = math.cos(angle), math.sin(angle)
    d = x * nx + y * ny
    return d, angle, [p for p in points if abs(nx * p[0] + ny * p[1] - d) < tolerance]


def limit(x, maximum):
    return max(-maximum, min(maximum, x))


class WallFollow(Node):
    def __init__(self):
        super().__init__("wall_follow")
        self.active = self.declare_parameter("enabled", False).value
        self.target = self.declare_parameter("target_distance", 0.50).value
        self.angle_only = self.declare_parameter("angle_only", False).value
        self.speed = self.declare_parameter("right_speed", 0.16).value
        duration = self.declare_parameter("duration", 5.0).value
        if not (
            0.32 <= self.target <= 1.4
            and 0 <= self.speed <= 0.20
            and 0 < duration <= 600
        ):
            raise ValueError("Check target_distance, right_speed and duration")
        self.until = time.monotonic() + duration
        self.cmd = self.create_publisher(Twist, "wall_follow/cmd_vel", 1)
        self.state = self.create_publisher(Float64MultiArray, "wall_follow/state", 1)
        self.facing = self.create_publisher(Bool, "wall_follow/facing_wall", 1)
        self.facing_since = None
        self.marks = self.create_publisher(MarkerArray, "wall_follow/markers", 1)
        self.create_subscription(LaserScan, "scan", self.scan, qos_profile_sensor_data)
        self.create_timer(0.08, self.watch)
        self.aligned_samples = 0
        self.wall_yaw = None
        self.acquisition = []
        self.yaw = 0.0
        self.translation_ready = False
        self.turn_trim = 0.0
        self.control_stamp = -math.inf
        self.yaw_rate = 0.0
        self.rate_stamp = -math.inf
        self.create_subscription(Odometry, "odom", self.odometry, 1)
        self.last = -math.inf
        self.prior = None
        self.last_fit = -math.inf

    def odometry(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
        )
        self.rate_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.yaw_rate = msg.twist.twist.angular.z

    def update_facing(self, within_tolerance):
        now = time.monotonic()
        if not within_tolerance:
            self.facing_since = None
        elif self.facing_since is None:
            self.facing_since = now
        self.facing.publish(
            Bool(data=self.facing_since is not None and now - self.facing_since >= 0.5)
        )

    def watch(self):
        if time.monotonic() - self.last > 0.35:
            self.update_facing(False)
        if self.active and (
            time.monotonic() - self.last > 0.35 or time.monotonic() >= self.until
        ):
            self.cmd.publish(Twist())
            if time.monotonic() >= self.until:
                self.active = False
                rclpy.shutdown()

    def scan(self, msg):
        stamp = msg.header.stamp
        age = self.get_clock().now().nanoseconds / 1e9 - stamp.sec - stamp.nanosec / 1e9
        if msg.header.frame_id != "laser" or not -0.05 <= age <= 0.35:
            self.update_facing(False)
            if self.active:
                self.cmd.publish(Twist())
            return
        self.last = time.monotonic()
        points = []
        blocked = False
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not msg.range_min <= r <= msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            # Fixed URDF laser joint: translation (.162,0), roll=pi, yaw=pi.
            x, y = 0.162 - r * math.cos(a), r * math.sin(a)
            if -0.21 < x < 0.26 and -0.36 < y < 0.18:
                blocked = True
            if 0.19 < x < 1.65 and abs(y) < 0.9:
                points.append((x, y))
        if time.monotonic() - self.last_fit > 0.5 and self.prior:
            if self.active:
                self.cmd.publish(Twist())
                self.active = False
            self.prior = None
            self.wall_yaw = None
            self.acquisition.clear()
            self.translation_ready = False
        estimate = fit(points, self.prior)
        cmd = Twist()
        markers = []

        def draw(idx, kind, coords, rgb, size):
            m = Marker()
            m.header.frame_id = "base_link"
            m.header.stamp = stamp
            m.ns, m.id, m.type = "wall", idx, kind
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = size
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.0
            m.points = [Point(x=float(x), y=float(y), z=0.04) for x, y in coords]
            m.lifetime.nanosec = 450000000
            markers.append(m)

        hits = set()
        state = [0.0, math.nan, math.nan, 0.0, 0.0]
        within_tolerance = False
        if estimate:
            d, ang, accepted = estimate
            self.prior = (d, ang)
            self.last_fit = time.monotonic()
            hits = set(accepted)
            nx, ny = math.cos(ang), math.sin(ang)
            offsets = [ny * x - nx * y for x, y in hits]
            ends = min(offsets), max(offsets)
            state = [1.0, d, ang, float(len(accepted)), ends[1] - ends[0]]
            for idx, dist, color in [
                (2, d, (0.0, 1.0, 0.0)),
                (3, d - self.target, (0.0, 0.8, 1.0)),
            ]:
                draw(
                    idx,
                    Marker.LINE_LIST,
                    [(dist * nx + t * ny, dist * ny - t * nx) for t in ends],
                    color,
                    0.012,
                )
            rate_age = self.get_clock().now().nanoseconds * 1e-9 - self.rate_stamp
            if not blocked and 0 <= rate_age <= 0.3 and math.isfinite(self.yaw_rate):
                # Anchor the selected wall normal in odom. Each new return
                # verifies that reference; a protrusion cannot steer the robot.
                if self.wall_yaw is None:
                    observed = self.yaw + ang - self.yaw_rate * max(0.0, age)
                    if self.acquisition:
                        observed = self.acquisition[0] + math.remainder(
                            observed - self.acquisition[0], 2 * math.pi
                        )
                    self.acquisition.append(observed)
                    self.acquisition = self.acquisition[-7:]
                    if len(self.acquisition) == 7 and max(self.acquisition) - min(
                        self.acquisition
                    ) < math.radians(1.5):
                        self.wall_yaw = median(self.acquisition)
                if self.wall_yaw is not None:
                    error = math.remainder(self.wall_yaw - self.yaw, 2 * math.pi)
                    measured = ang - self.yaw_rate * max(0.0, age)
                    agrees = abs(error - measured) <= math.radians(3.0)
                    within_tolerance = (
                        agrees
                        and max(abs(error), abs(measured)) <= math.radians(1)
                        and abs(self.yaw_rate) <= math.radians(2)
                    )
                    if within_tolerance:
                        self.aligned_samples = min(5, self.aligned_samples + 1)
                    elif (
                        max(abs(error), abs(measured)) > math.radians(1.7)
                        or self.aligned_samples < 5
                    ):
                        self.aligned_samples = 0
                    if agrees:
                        now = time.monotonic()
                        dt = now - self.control_stamp
                        self.control_stamp = now
                        if (
                            not self.active
                            or dt > 0.3
                            or abs(error) < math.radians(0.65)
                            or self.turn_trim * error < 0
                            or abs(self.yaw_rate) > math.radians(3)
                        ):
                            self.turn_trim = 0.0
                        elif abs(self.yaw_rate) < math.radians(1):
                            self.turn_trim = limit(
                                self.turn_trim + math.copysign(0.045 * dt, error), 0.14
                            )
                        cmd.angular.z = limit(
                            1.6 * error + self.turn_trim - 0.35 * self.yaw_rate, 0.30
                        )
                        if abs(error) < math.radians(0.35) and abs(
                            self.yaw_rate
                        ) < math.radians(1):
                            cmd.angular.z = 0.0
                        if self.aligned_samples == 5 and not self.angle_only:
                            # Separate standoff correction from a straight strafe.
                            gap = d - self.target
                            if abs(gap) > 0.035:
                                self.translation_ready = False
                            elif abs(gap) < 0.015:
                                self.translation_ready = True
                            if self.translation_ready:
                                cmd.linear.y = -self.speed
                            else:
                                cmd.linear.x = limit(0.8 * gap, 0.065)
                    else:
                        self.aligned_samples = 0
                    draw(
                        4,
                        Marker.ARROW,
                        [(0.0, 0.0), (0.36 * math.cos(error), 0.36 * math.sin(error))],
                        (0.9, 0.15, 0.8),
                        0.018,
                    )
            else:
                self.aligned_samples = 0
        else:
            self.aligned_samples = 0
        draw(0, Marker.POINTS, hits, (0.2, 1.0, 0.3), 0.022)
        draw(
            1,
            Marker.POINTS,
            [p for p in points if p not in hits],
            (1.0, 0.45, 0.0),
            0.022,
        )
        self.update_facing(within_tolerance)
        self.marks.publish(MarkerArray(markers=markers))
        self.state.publish(Float64MultiArray(data=state + [float(blocked)]))
        if self.active:
            self.cmd.publish(cmd if time.monotonic() < self.until else Twist())


def main():
    rclpy.init()
    node = WallFollow()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.active and rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
