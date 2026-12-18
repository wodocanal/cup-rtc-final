"""Offline closed-loop regression tests. No DDS context or hardware is opened."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import rover_motion_script as script
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Float64MultiArray


class SequenceTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.commands = {'/cmd_vel': Mock(), '/servo/angle': Mock()}
        self.params = {}
        node = script.Node
        def parameter(key, value):
            self.params[key] = SimpleNamespace(value=value)
            return self.params[key]

        for mock in (
            patch.object(node, '__init__', return_value=None),
            patch.object(node, 'declare_parameter', side_effect=parameter),
            patch.object(node, 'get_parameter', side_effect=self.params.get),
            patch.object(node, 'create_publisher', side_effect=lambda typ, topic, qos: self.commands[topic]),
            patch.object(node, 'get_logger', return_value=Mock()),
            patch.object(node, 'create_timer'),
            patch.object(node, 'create_subscription'),
            patch.object(script.time, 'monotonic', side_effect=lambda: self.now),
        ):
            mock.start()
            self.addCleanup(mock.stop)
        self.robot = script.RoverMotionScript()
        self.robot.dry_run = False
        for pub in self.commands.values():
            pub.get_subscription_count.return_value = 1
        self.x, self.y, self.angle = 1.1, -0.8, math.radians(175)
        self.command = Twist()
        self.commands['/cmd_vel'].publish.side_effect = self.receive_command

    def receive_command(self, command):
        self.command = command

    def step(self):
        dt = 0.02
        cmd = self.command
        c, s = math.cos(self.angle), math.sin(self.angle)
        self.x += dt * (c * cmd.linear.x - s * cmd.linear.y)
        self.y += dt * (s * cmd.linear.x + c * cmd.linear.y)
        self.angle += dt * cmd.angular.z
        self.now += dt
        msg = Odometry()
        msg.pose.pose.position.x, msg.pose.pose.position.y = self.x, self.y
        q = msg.pose.pose.orientation
        q.w, q.z = math.cos(self.angle / 2), math.sin(self.angle / 2)
        msg.twist.twist = cmd
        self.robot._on_odom(msg)
        self.robot._on_imu_yaw(Float64(data=script.wrap(self.angle)))
        self.robot._tick()

    def run_queue(self):
        self.robot.start()
        for _ in range(5000):
            self.step()
            if self.robot.finished:
                break
        self.assertTrue(self.robot.finished)
        self.assertEqual(self.command, Twist())

    def test_distance_and_relative_turns(self):
        for direction, dx, dy in [('forward', 1, 0), ('backward', -1, 0),
                                   ('left', 0, 1), ('right', 0, -1)]:
            x, y = self.x, self.y
            c, s = math.cos(self.angle), math.sin(self.angle)
            self.robot.move(.3, .15, direction)
            self.run_queue()
            self.assertAlmostEqual(self.x-x, .3*(dx*c-dy*s), delta=.012)
            self.assertAlmostEqual(self.y-y, .3*(dx*s+dy*c), delta=.012)
        for degrees in (90, -180, 360):
            angle = self.angle
            self.robot.rotate(degrees, 30)
            self.run_queue()
            self.assertAlmostEqual(math.degrees(self.angle-angle), degrees, delta=1.1)

    def test_sequence_and_concurrent_camera(self):
        script.build_sequence(self.robot)
        self.robot.start()
        self.step()
        self.robot._on_markers(Float64MultiArray(data=[2., -.5, .3, 4., .1, -.2]))
        self.assertEqual(self.robot.markers, {2: (-.5,.3), 4: (.1,-.2)})
        self.robot._on_markers(Float64MultiArray(data=[]))
        self.assertFalse(self.robot.markers)
        for _ in range(5000):
            self.step()
            if self.robot.finished:
                break
        self.assertTrue(self.robot.finished)
        angles = [call.args[0].data for call in self.commands['/servo/angle'].publish.call_args_list]
        self.assertEqual(angles[0], 0.)
        self.assertEqual(len(angles), 2)
        self.assertEqual(self.command, Twist())

    def test_stop_on_centered_marker(self):
        def target(markers):
            return 2 in markers and abs(markers[2][0]) < .1

        self.robot.move_forward(.8, .15, until=target).start()
        self.step()
        self.robot._on_markers(Float64MultiArray(data=[2., .7, .1]))
        self.step()
        self.assertGreater(self.command.linear.x, 0)
        self.robot._on_markers(Float64MultiArray(data=[2., .04, .1]))
        self.step()
        self.assertEqual(self.command, Twist())
        for _ in range(20):
            self.step()
        self.assertTrue(self.robot.finished)
        self.assertEqual(self.command, Twist())

    def test_stale_feedback(self):
        self.robot.move_forward(.5).start()
        self.step()
        self.now += 1
        self.robot._tick()
        self.assertTrue(self.robot.running)
        self.assertEqual(self.command, Twist())
        self.now += 5.1
        self.robot._tick()
        self.assertFalse(self.robot.running)
        self.assertEqual(self.command, Twist())

    def test_dry_servo(self):
        self.robot.dry_run = True
        self.robot.servo(0).start()
        self.robot._tick()
        for pub in self.commands.values():
            pub.publish.assert_not_called()


if __name__ == '__main__':
    unittest.main()
