#!/usr/bin/env python3
"""Short lateral scan of the front panel, then return to the start by odometry."""
import math
import time
from pathlib import Path
import runpy

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

fit = runpy.run_path(str(Path(__file__).with_name('wall_follow.py')))['fit']


class PanelPass(Node):
    def __init__(self):
        super().__init__('panel_scan_pass')
        self.travel = self.declare_parameter('left_distance', 0.075).value
        self.right_travel = self.declare_parameter('right_distance', 0.).value
        if not (0 < self.travel <= .40 and 0 <= self.right_travel <= .40):
            raise ValueError('maximum travel from the start is 0.40 m on either side')
        self.speed = self.declare_parameter('speed', .055).value
        if not 0 < self.speed <= .20:
            raise ValueError('speed must be in (0, 0.20] m/s')
        self.initial_lateral = self.declare_parameter('initial_lateral', 0.).value
        self.target_gap = self.declare_parameter('target_gap', 0.).value
        self.resume_right = self.declare_parameter('resume_right', False).value
        self.pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.pose = self.wall = None
        self.points = []
        self.rate = 0.
        self.scan_time = self.odom_time = -math.inf
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)

    def fresh(self, msg):
        stamp = msg.header.stamp
        return abs(self.get_clock().now().nanoseconds / 1e9 - stamp.sec - stamp.nanosec / 1e9) < .35

    def odom(self, msg):
        if self.fresh(msg):
            p = msg.pose.pose
            self.pose = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
            self.rate = msg.twist.twist.angular.z
            self.odom_time = time.monotonic()

    def scan(self, msg):
        if not self.fresh(msg) or msg.header.frame_id != 'laser':
            return
        self.points = []
        for i, r in enumerate(msg.ranges):
            if msg.range_min <= r <= msg.range_max:
                a = msg.angle_min + i * msg.angle_increment
                self.points.append((.162 - r * math.cos(a), r * math.sin(a)))
        points = [(x, y) for x, y in self.points if .30 < x < .70 and abs(y) < .78]
        self.wall = None
        if points:
            # Centre the visible panel patch for a one-sided view near its end.
            ys = sorted(y for _, y in points)
            middle = (ys[len(ys)//20] + ys[-1-len(ys)//20]) / 2
            result = fit([(x, y-middle) for x, y in points])
            if result:
                distance, angle, hits = result
                self.wall = distance + middle * math.sin(angle), angle, hits
        self.scan_time = time.monotonic()

    def stop(self):
        for _ in range(6):
            self.pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=.03)
            time.sleep(.025)

    def run_pass(self):
        end = time.monotonic() + 10
        while self.pose is None or self.wall is None or time.monotonic()-min(self.scan_time,self.odom_time) > .25:
            if time.monotonic() > end:
                raise RuntimeError('No fresh frontal panel fit or odometry')
            rclpy.spin_once(self, timeout_sec=.05)
        x0, y0, a0 = self.pose
        gap0 = self.target_gap or self.wall[0]
        route = [] if self.resume_right else [(self.travel, 'left')]
        if self.right_travel:
            route.append((-self.right_travel, 'right'))
        route.append((0., 'return'))
        previous = self.initial_lateral
        for goal, label in route:
            end = time.monotonic() + 12 + abs(goal-previous)/.04
            previous = goal
            gaps = []
            side_clear_after = 0.
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=.04)
                if self.wall is None or time.monotonic()-min(self.scan_time,self.odom_time) > .4:
                    self.pub.publish(Twist())
                    if time.monotonic()-min(self.scan_time,self.odom_time) > 1.:
                        raise RuntimeError('Sensor stream lost')
                    continue
                d, a, _ = self.wall
                x, y, yaw = self.pose
                lateral = self.initial_lateral -(x-x0)*math.sin(a0) + (y-y0)*math.cos(a0)
                error = goal-lateral
                if abs(error) < .004:
                    break
                if abs(d-gap0) > .065 or abs(a) > .22 or abs(math.remainder(yaw-a0, math.tau)) > .22:
                    raise RuntimeError(f'Gap or heading outside bounds at y={lateral:.3f}: d={d:.3f}, angle={math.degrees(a):.1f}')
                direction = math.copysign(1., error)
                if any(-.17 < px < .34 and .12 < direction*py < .21 for px,py in self.points):
                    side_clear_after = time.monotonic() + .65
                if time.monotonic() < side_clear_after:
                    self.pub.publish(Twist())
                    continue
                cmd = Twist()
                cmd.angular.z = max(-.10,min(.10, 1.1*a-.30*self.rate))
                cmd.linear.x = max(-.07, min(.07, 1.8*(d-gap0)))
                if abs(a) < math.radians(3) and abs(d-gap0) < .035:
                    cmd.linear.y = direction*min(self.speed,max(.022,1.7*abs(error)))
                    gaps.append(d)
                self.pub.publish(cmd)

            else:
                raise RuntimeError('Timeout during '+label)
            self.stop()
            x,y,_ = self.pose
            measured = self.initial_lateral -(x-x0)*math.sin(a0)+(y-y0)*math.cos(a0)
            self.get_logger().info(f'{label}: y={measured:.3f} m, wall range={min(gaps):.3f}..{max(gaps):.3f} m')


def main():
    rclpy.init()
    node = PanelPass()
    try:
        node.run_pass()
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
