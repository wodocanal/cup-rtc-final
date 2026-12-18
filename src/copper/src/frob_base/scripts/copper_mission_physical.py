#!/usr/bin/env python3
"""Physical Copper mission.

The mission mirrors the Gazebo Copper state machine, but reads the live UVC
camera collector's JSON file on the Orange Pi.  It stays idle until started.
"""
import json
import math
import time
from pathlib import Path
import runpy

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

FIT = runpy.run_path(str(Path(__file__).with_name('wall_follow.py')))['fit']


def clamp(value, limit):
    return max(-limit, min(limit, value))


def wrap(value):
    return math.atan2(math.sin(value), math.cos(value))


class CopperPhysicalMission(Node):
    def __init__(self):
        super().__init__('copper_physical_mission')
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 1)
        self.status = self.create_publisher(
            String, 'mission/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.camera_file = Path(self.declare_parameter(
            'camera_state', '/tmp/frob-camera-state.json').value)
        self.dry_run = bool(self.declare_parameter('dry_run', False).value)
        self.skip_recon = bool(self.declare_parameter('skip_recon', False).value)
        self.targets = {int(v) for v in self.declare_parameter(
            'target_ids', [2, 4]).value}
        self.speed = float(self.declare_parameter('lateral_speed', .24).value)
        self.speed = max(.08, min(.24, self.speed))
        self.wall_gap = float(self.declare_parameter('wall_gap', .40).value)
        self.stroke = float(self.declare_parameter('approach_stroke', .045).value)
        self.row_half_width = float(self.declare_parameter('row_half_width', .40).value)
        self.phase = 'WAIT'
        self.reason = ''
        self.entered = time.monotonic()
        self.initial_pose = None
        self.wall_number = 1
        self.wall = None
        self.wall_yaw = None
        self.normals = []
        self.markers = {}
        self.marker_tracks = {}
        self.seen = set()
        self.completed = set()
        self.target = None
        self.saved_gap = self.wall_gap
        self.edge_since = None
        self.last_status = 0.0
        self.camera_stamp = -math.inf
        self.scan_stamp = -math.inf
        self.odom_stamp = -math.inf
        self.x = self.y = self.yaw = self.yaw_rate = 0.0
        self.fit_stamp = -math.inf
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan, qos_profile_sensor_data)
        self.create_timer(.05, self.tick)
        self.create_timer(.10, self.read_camera)

    def stamp(self, msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2 * (q.w*q.z + q.x*q.y),
                              1 - 2 * (q.y*q.y + q.z*q.z))
        self.yaw_rate = msg.twist.twist.angular.z
        self.odom_stamp = time.monotonic()
        if self.initial_pose is None:
            self.initial_pose = (self.x, self.y, self.yaw)

    def read_camera(self):
        try:
            data = json.loads(self.camera_file.read_text())
            stamp = float(data['t'])
            # The reader uses monotonic time, as does this node.
            if stamp >= self.camera_stamp:
                self.camera_stamp = stamp
                observed = {int(i): float(v) for i, v in
                            data.get('centers', data.get('offsets', {})).items()}
                self.markers = observed
                for marker_id, offset in observed.items():
                    track = self.marker_tracks.setdefault(marker_id, {'hits': 0})
                    track.update(offset=offset, last_seen=stamp, hits=track['hits'] + 1)
                # Keep a track for diagnostics and consecutive-frame gating,
                # while motion control uses only observations from the recent
                # 0.25 s window.
                cutoff = stamp - .25
                self.marker_tracks = {
                    marker_id: track for marker_id, track in self.marker_tracks.items()
                    if track.get('last_seen', -math.inf) >= cutoff
                }
                self.markers = {
                    marker_id: track['offset'] for marker_id, track in self.marker_tracks.items()
                    if track.get('last_seen', -math.inf) >= cutoff
                }
        except (OSError, ValueError, TypeError, KeyError):
            return

    def scan(self, msg):
        self.scan_stamp = time.monotonic()
        points = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not msg.range_min <= r <= msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            x, y = .162 - r * math.cos(a), r * math.sin(a)
            if .26 < x < .70 and abs(y) < .78:
                points.append((x, y))
        if len(points) < 12:
            return
        ys = sorted(y for _, y in points)
        mid = (ys[len(ys)//20] + ys[-1-len(ys)//20]) / 2
        result = FIT([(x, y-mid) for x, y in points])
        if result:
            distance, angle, hits = result
            hit_count = len(hits) if hasattr(hits, '__len__') else int(hits)
            if abs(angle) < .30 and hit_count >= 8:
                self.wall = (distance + mid * math.sin(angle), angle)
                self.fit_stamp = time.monotonic()
                if self.phase == 'ACQUIRE':
                    observed = self.yaw + angle
                    if self.normals:
                        observed = self.normals[0] + wrap(observed - self.normals[0])
                    self.normals.append(observed)
                    self.normals = self.normals[-7:]
                    if (len(self.normals) == 7 and
                            max(self.normals) - min(self.normals) < math.radians(2.5)):
                        self.wall_yaw = sorted(self.normals)[len(self.normals) // 2]

    def drive(self, x=0., y=0., w=0.):
        if self.dry_run:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(x), float(y), float(w)
        self.cmd.publish(msg)

    def stop(self):
        self.drive()

    def change(self, phase, reason=''):
        self.get_logger().info(f'{self.phase} -> {phase} {reason}')
        self.phase, self.reason, self.entered = phase, reason, time.monotonic()
        self.edge_since = None
        self.stop()

    def report(self):
        self.status.publish(String(data=json.dumps({
            'stage': self.phase, 'wall': self.wall_number,
            'target': self.target, 'completed': sorted(self.completed),
            'visible': sorted(self.markers), 'seen': sorted(self.seen),
            'detail': self.reason})))

    def fresh(self, need_camera=False):
        now = time.monotonic()
        sensors_ok = now - self.odom_stamp < .7 and now - self.scan_stamp < .7
        return sensors_ok and (not need_camera or now - self.camera_stamp < .7)

    def local_pose(self):
        """Return forward and left displacement from the starting pose."""
        x0, y0, a0 = self.initial_pose
        dx, dy = self.x - x0, self.y - y0
        return math.cos(a0)*dx + math.sin(a0)*dy, -math.sin(a0)*dx + math.cos(a0)*dy

    def tick(self):
        now = time.monotonic()
        if now - self.last_status > .5:
            self.report(); self.last_status = now
        if self.phase in ('DONE', 'FAILED'):
            self.stop(); return
        if now - self.entered > (90 if self.phase == 'WAIT' else 45):
            self.change('FAILED', 'state timeout'); return
        if not self.fresh(self.phase in ('SWEEP', 'CENTER', 'APPROACH', 'HOLD', 'RETRACT')):
            self.stop(); return
        if self.phase == 'WAIT':
            self.change('ACQUIRE' if self.skip_recon else 'RECON_FORWARD',
                        'start lateral scan' if self.skip_recon else 'start fresh run'); return
        # Keep the same reconnaissance and return used by the simulator.
        if self.phase == 'RECON_FORWARD':
            self.drive(x=.16)
            if self.initial_pose and self.local_pose()[0] > .50:
                self.change('RECON_BACK');
            return
        if self.phase == 'RECON_BACK':
            self.drive(x=-.16)
            if self.initial_pose and abs(self.local_pose()[0]) < .04:
                self.change('TURN');
            return
        if self.phase == 'TURN':
            direction = 1 if self.wall_number == 1 else -1
            target = self.initial_pose[2] + direction * math.pi/2
            error = wrap(target - self.yaw)
            if abs(error) < .025 and abs(self.yaw_rate) < .08:
                self.wall = self.wall_yaw = None; self.normals.clear()
                self.change('ACQUIRE')
            else:
                self.drive(w=clamp(2.2 * error - .15*self.yaw_rate, .65))
            return
        if self.wall is None or now - self.fit_stamp > .5:
            self.stop(); return
        gap, angle = self.wall
        if self.wall_yaw is None:
            self.stop(); return
        yaw_error = wrap(self.wall_yaw - self.yaw)
        turn = clamp(1.7*yaw_error - .35*self.yaw_rate, .25)
        if abs(yaw_error) > math.radians(2.2) or abs(angle) > math.radians(4):
            self.drive(w=turn); return
        if self.phase == 'ACQUIRE':
            self.drive(x=clamp(1.8*(gap-self.wall_gap), .07), w=turn)
            if abs(gap-self.wall_gap) < .012:
                self.change('SWEEP'); return
        elif self.phase == 'SWEEP':
            self.seen.update(self.markers)
            candidates = {marker_id for marker_id in self.targets.intersection(self.markers)
                          if self.marker_tracks.get(marker_id, {}).get('hits', 0) >= 2}
            if candidates:
                self.target = min(candidates, key=lambda i: abs(self.markers[i]))
                self.change('CENTER', 'target visible'); return
            sign = 1 if self.wall_number == 1 else -1
            travelled = self.local_pose()[1]*sign
            if travelled < self.row_half_width:
                self.drive(y=sign*self.speed, w=turn)
            elif self.edge_since is None:
                self.edge_since = now; self.stop()
            elif now-self.edge_since > .7:
                if self.wall_number == 1:
                    self.wall_number = 2; self.change('TURN', 'first wall complete')
                else:
                    self.change('FAILED', 'targets missing: %s' % sorted(self.targets-self.completed))
        elif self.phase == 'CENTER':
            offset = self.markers.get(self.target)
            if offset is None:
                self.stop()
            elif abs(offset) < .035:
                self.saved_gap = gap; self.change('APPROACH')
            else:
                self.drive(y=clamp(-.36*offset, .10), w=turn)
        elif self.phase == 'APPROACH':
            offset = self.markers.get(self.target)
            if offset is None:
                self.stop()
                return
            error = gap - (self.saved_gap-self.stroke)
            if error <= .003: self.change('HOLD')
            else: self.drive(x=clamp(2.3*error, .065), y=clamp(-.18*offset, .04), w=turn)
        elif self.phase == 'HOLD':
            self.stop()
            if now-self.entered >= 1.0: self.change('RETRACT')
        elif self.phase == 'RETRACT':
            error = gap-self.saved_gap
            if abs(error) < .005:
                self.completed.add(self.target); self.target = None
                self.change('DONE' if self.targets <= self.completed else 'SWEEP')
            else: self.drive(x=clamp(2.3*error, .075), w=turn)


def main():
    rclpy.init(); node = CopperPhysicalMission()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.stop(); node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__': main()
