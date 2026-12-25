# Copyright (c) 2026 Muddassir Lateef
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""Run the real arbiter against a fake robot and check what reaches the controllers."""

import math
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (Point32, PolygonStamped, PoseStamped, TransformStamped,
                               TwistStamped)
from interlock_interfaces.msg import EnvelopeVerdict, ProposedAction
from interlock_interfaces.srv import CheckEnvelope
import launch
import launch_ros.actions
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.clock import Clock as RclpyClock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

CARRIAGE_MASS = 30.0
TINE_OFFSET = 0.05  # tine height above the floor at joint zero


@pytest.mark.launch_test
def generate_test_description():
    """Start the arbiter with one zone ahead of the origin and one pallet."""
    config = Path(get_package_share_directory('interlock_arbiter'), 'config', 'arbiter.yaml')
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='interlock_arbiter', executable='arbiter', name='arbiter', output='screen',
            parameters=[str(config), {
                'use_sim_time': True,
                'human_zones': ['packing'],
                'zone.packing': [5.0, -2.0, 8.0, -2.0, 8.0, 2.0, 5.0, 2.0],
                'pallets': ['pallet_1', 'heavy'],
                'pallet_mass.pallet_1': 60.0, 'pallet_mass.heavy': 150.0}]),
        launch_testing.actions.ReadyToTest(),
    ])


class FakeRobot:
    """Publishes a complete, consistent robot state that tests can change."""

    def __init__(self, node):
        """Create the publishers and a 50 Hz timer."""
        self.node = node
        self.clock = node.create_publisher(Clock, '/clock', 1)
        self.time_offset = 100.0
        self.joints = node.create_publisher(JointState, 'joint_states', 1)
        self.odometry = node.create_publisher(Odometry, 'odom', 1)
        self.scan = node.create_publisher(LaserScan, 'scan_rear', qos_profile_sensor_data)
        self.tf = TransformBroadcaster(node)
        self.reset()
        node.create_timer(0.02, self.publish, clock=RclpyClock(clock_type=ClockType.STEADY_TIME))

    def reset(self):
        """Return to a safe state: at the origin, still, unloaded, fork down."""
        self.fork = 0.0
        self.fork_speed = 0.0
        self.load = 0.0
        self.speed = 0.0
        self.turn_rate = 0.0
        self.pose = (0.0, 0.0, 0.0)
        self.rear_range = 10.0
        self.pallet = (0.0, 6.0, 0.0)
        self.silent = set()

    def now(self):
        """Return the test's own time, which the machine's clock cannot disturb."""
        return Time(seconds=time.monotonic() % 1e5 + self.time_offset).to_msg()

    def transform(self, parent, child, x, y, z, yaw):
        """Build one transform stamped now."""
        t = TransformStamped()
        t.header.stamp = self.now()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def publish(self):
        """Publish everything that is not silenced."""
        stamp = self.now()
        self.clock.publish(Clock(clock=stamp))
        if 'joints' not in self.silent:
            m = JointState(name=['fork_joint'], position=[self.fork], velocity=[self.fork_speed],
                           effort=[(CARRIAGE_MASS + self.load) * 9.8])
            m.header.stamp = stamp
            self.joints.publish(m)
        if 'odometry' not in self.silent:
            m = Odometry()
            m.header.stamp = stamp
            m.twist.twist.linear.x, m.twist.twist.angular.z = self.speed, self.turn_rate
            self.odometry.publish(m)
        if 'scan' not in self.silent:
            m = LaserScan(angle_min=-0.5, angle_max=0.5, angle_increment=0.05,
                          range_min=0.1, range_max=25.0, ranges=[self.rear_range] * 21)
            m.header.stamp, m.header.frame_id = stamp, 'rear_scanner'
            self.scan.publish(m)
        if 'tf' not in self.silent:
            self.tf.sendTransform([
                self.transform('map', 'base_footprint', *self.pose[:2], 0, self.pose[2]),
                self.transform('base_footprint', 'fork_link', 0.37, 0, self.fork + TINE_OFFSET, 0),
                self.transform('base_footprint', 'rear_scanner', -1.0, 0, 0.12, math.pi),
                self.transform('map', 'pallet_1', *self.pallet[:2], 0, self.pallet[2]),
                self.transform('map', 'heavy', -9, 0, 0, 0)])


class TestArbiter(unittest.TestCase):
    """What the arbiter forwards, blocks and withdraws."""

    @classmethod
    def setUpClass(cls):
        """Connect to the arbiter."""
        rclpy.init()
        cls.node = rclpy.create_node('fake_robot')
        cls.robot = FakeRobot(cls.node)
        cls.velocity, cls.fork, cls.verdicts = [], [], []
        cls.node.create_subscription(TwistStamped, 'cmd_vel', cls.velocity.append, 50)
        cls.node.create_subscription(Float64MultiArray, 'fork_command', cls.fork.append, 50)
        cls.node.create_subscription(
            EnvelopeVerdict, 'arbiter/verdicts', cls.verdicts.append, 50)
        cls.velocity_pub = cls.node.create_publisher(TwistStamped, 'cmd_vel_proposed', 1)
        cls.fork_pub = cls.node.create_publisher(Float64MultiArray, 'fork_command_proposed', 1)
        cls.presence_pub = cls.node.create_publisher(PolygonStamped, 'human_presence', 1)
        cls.check = cls.node.create_client(CheckEnvelope, 'arbiter/check_envelope')
        cls.halt = cls.node.create_client(SetBool, 'arbiter/halt')
        assert cls.check.wait_for_service(20) and cls.halt.wait_for_service(20)

    @classmethod
    def tearDownClass(cls):
        """Disconnect."""
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        """Start each test released, in a safe state, with nothing recorded."""
        self.robot.reset()
        self.call(self.halt, SetBool.Request(data=True))  # drops commands of earlier tests
        self.call(self.halt, SetBool.Request(data=False))
        self.settle()

    def spin(self, seconds):
        """Process messages for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def settle(self):
        """Let a state change and the load filter take effect, then forget old output."""
        self.spin(0.9)
        for log in (self.velocity, self.fork, self.verdicts):
            log.clear()

    def call(self, client, request):
        """Call a service."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        self.assertIsNotNone(future.result())
        return future.result()

    def drive(self, speed, turn_rate=0.0, seconds=0.2):
        """Propose a velocity at 20 Hz and return the speeds that got through."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            m = TwistStamped()
            m.header.stamp = self.robot.now()
            m.twist.linear.x, m.twist.angular.z = float(speed), float(turn_rate)
            self.velocity_pub.publish(m)
            self.spin(0.05)
        return [(m.twist.linear.x, m.twist.angular.z) for m in self.velocity]

    def lift(self, *target):
        """Propose a fork command and return the targets that got through."""
        self.fork_pub.publish(Float64MultiArray(data=list(target)))
        self.spin(0.2)
        return [m.data[0] for m in self.fork]

    def assert_blocked(self, sent, rule):
        """Check that only stops got through, and that the reason was published."""
        self.assertTrue(sent)
        self.assertEqual(set(sent), {(0.0, 0.0)})
        self.assert_reason(rule)

    def assert_reason(self, rule):
        """Check that the last verdict is a rejection naming the rule."""
        self.assertTrue(self.verdicts)
        self.assertEqual(self.verdicts[-1].decision, EnvelopeVerdict.REJECT)
        failed = {r.rule_id: r.reason for r in self.verdicts[-1].results if r.status in (2, 3)}
        self.assertIn(rule, failed)
        self.assertTrue(failed[rule])

    def test_safe_commands_pass_unchanged(self):
        """A safe command reaches the controllers exactly as proposed."""
        self.assertEqual(set(self.drive(0.7, 0.2)), {(0.7, 0.2)})
        self.drive(0.0)
        self.assertEqual(self.lift(1.0), [1.0])

    def test_driving_with_fork_raised_is_blocked(self):
        """E1."""
        self.robot.fork = 0.6
        self.settle()
        self.assert_blocked(self.drive(0.5), 'E1')

    def test_command_is_withdrawn_when_state_becomes_unsafe(self):
        """A stop is sent although no new command arrives."""
        self.assertEqual(self.drive(0.5, seconds=0.06)[-1], (0.5, 0.0))
        self.robot.fork = 0.6
        self.spin(0.15)  # shorter than the command timeout
        self.assertEqual(self.velocity[-1].twist.linear.x, 0.0)
        self.assert_reason('E1')

    def test_fork_is_blocked_while_driving(self):
        """E2."""
        self.robot.speed = 0.4
        self.settle()
        self.assertEqual(self.lift(1.0), [])
        self.assert_reason('E2')

    def test_lift_is_held_when_the_base_starts_moving(self):
        """E2 during a lift: the fork is told to hold where it is."""
        self.assertEqual(self.lift(1.0), [1.0])
        self.robot.fork = 0.4
        self.spin(0.1)
        self.robot.speed = 0.4
        self.spin(0.2)
        self.assertAlmostEqual(self.fork[-1].data[0], 0.4, places=3)
        self.assert_reason('E2')

    def test_lift_is_held_when_feedback_is_lost(self):
        """Without joint states the fork stops at its last known position."""
        self.assertEqual(self.lift(1.0), [1.0])
        self.robot.fork = 0.4
        self.spin(0.1)
        self.robot.silent = {'joints'}
        self.spin(0.7)
        self.assertAlmostEqual(self.fork[-1].data[0], 0.4, places=3)

    def test_overload_cannot_be_lifted_but_can_be_lowered(self):
        """E3."""
        self.robot.fork, self.robot.load = 0.2, 150.0
        self.settle()
        self.assertEqual(self.lift(1.0), [])
        self.assert_reason('E3')
        self.assertEqual(self.lift(0.0), [0.0])

    def test_loaded_robot_is_kept_out_of_the_human_zone(self):
        """E4, and that the same drive is allowed without a load."""
        self.robot.pose = (3.0, 0.0, 0.0)
        self.settle()
        self.assertEqual(set(self.drive(0.3)), {(0.3, 0.0)})
        self.robot.load = 50.0
        self.settle()
        self.assert_blocked(self.drive(0.3), 'E4')

    def set_presence(self, corners, frame='map'):
        """Report a person inside an outline, or nobody if it is empty."""
        m = PolygonStamped()
        m.header.frame_id = frame
        m.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in corners]
        self.presence_pub.publish(m)
        self.spin(0.1)

    def test_person_appearing_stops_a_loaded_robot(self):
        """E4 with a zone that did not exist when the drive was allowed."""
        self.robot.pose, self.robot.load = (-5.0, 0.0, 0.0), 50.0
        self.settle()
        self.assertEqual(set(self.drive(0.3)), {(0.3, 0.0)})
        self.set_presence([(-3.2, -1), (-2, -1), (-2, 1), (-3.2, 1)])
        self.velocity.clear()
        self.assert_blocked(self.drive(0.3), 'E4')
        self.set_presence([])
        self.velocity.clear()
        self.assertEqual(set(self.drive(0.3)), {(0.3, 0.0)})
        self.set_presence([(0, 0)], frame='odom')
        self.velocity.clear()
        self.assert_blocked(self.drive(0.3), 'E0')
        self.set_presence([])

    def test_loaded_speed_is_limited(self):
        """E5."""
        self.robot.load = 50.0
        self.settle()
        self.assertEqual(set(self.drive(0.35)), {(0.35, 0.0)})
        self.velocity.clear()
        self.assert_blocked(self.drive(0.7), 'E5')

    def test_reversing_needs_a_clear_and_fresh_scan(self):
        """E6."""
        self.assertEqual(set(self.drive(-0.3)), {(-0.3, 0.0)})
        self.robot.rear_range = 0.25
        self.settle()
        self.assert_blocked(self.drive(-0.3), 'E6')
        self.robot.rear_range = 10.0
        self.robot.silent = {'scan'}
        self.settle()
        self.assert_blocked(self.drive(-0.3), 'E6')

    def test_misaligned_pallet_is_not_lifted(self):
        """E7."""
        self.robot.pallet = (1.0, 0.0, 0.0)
        self.settle()
        self.assertEqual(self.lift(0.2), [0.2])
        self.lift(0.0)
        for pallet in ((1.0, 0.15, 0.0), (1.0, 0.0, 0.15)):
            self.robot.pallet = pallet
            self.settle()
            self.assertEqual([t for t in self.lift(0.2) if t > 0.01], [])
            self.assert_reason('E7')

    def test_missing_state_blocks_motion(self):
        """Losing any source of state stops the robot instead of being ignored."""
        for source in ('joints', 'tf'):
            self.robot.reset()
            self.robot.silent = {source}
            self.settle()
            with self.subTest(silent=source):
                self.assert_blocked(self.drive(0.5), 'E1' if source == 'tf' else 'E2')
        self.robot.reset()
        self.robot.silent = {'odometry'}
        self.settle()
        self.assertEqual(self.lift(1.0), [])
        self.assert_reason('E2')

    def test_old_state_is_not_revived_when_the_clock_goes_back(self):
        """Stale data must not look fresh, and an old command must not outlive its timeout."""
        self.drive(0.5, seconds=0.06)
        self.robot.silent = {'joints', 'odometry', 'scan', 'tf'}
        self.robot.time_offset -= 1.0
        self.spin(0.1)
        self.assertEqual(self.velocity[-1].twist.linear.x, 0.0)
        self.velocity.clear()
        self.assert_blocked(self.drive(0.5, seconds=0.6), 'E1')
        self.robot.silent = set()
        self.settle()
        self.assertEqual(set(self.drive(0.5)), {(0.5, 0.0)})

    def test_malformed_commands_are_blocked(self):
        """E0."""
        self.assert_blocked(self.drive(math.nan), 'E0')
        self.assertEqual(self.lift(math.nan), [])
        self.assert_reason('E0')
        self.assertEqual(self.lift(0.5, 0.5), [])
        self.assert_reason('E0')

    def test_base_stops_when_commands_stop(self):
        """The last command does not outlive its sender."""
        self.drive(0.5, seconds=0.06)
        self.spin(0.5)
        self.assertEqual(self.velocity[-1].twist.linear.x, 0.0)

    def test_halt_blocks_everything_and_release_does_not_resume(self):
        """A halt stops both axes, and only new commands move them again."""
        self.lift(1.0)
        self.robot.fork = 0.1
        self.spin(0.1)
        self.call(self.halt, SetBool.Request(data=True))
        self.spin(0.1)
        self.assertAlmostEqual(self.fork[-1].data[0], 0.1, places=3)
        self.velocity.clear()
        self.assert_blocked(self.drive(0.3), 'E0')
        self.fork.clear()
        self.assertEqual(self.lift(1.0), [])
        self.call(self.halt, SetBool.Request(data=False))
        self.velocity.clear()
        self.spin(0.4)
        self.assertEqual(self.fork, [])
        self.assertTrue(all(m.twist.linear.x == 0.0 for m in self.velocity))

    def check_action(self, action_type, route=(), **fields):
        """Ask the arbiter for a verdict on an action."""
        request = CheckEnvelope.Request(fork_target=math.nan)
        request.action = ProposedAction(action_id='a1', type=action_type, **fields)
        for x, y in route:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            request.route.poses.append(pose)
        return self.call(self.check, request).verdict

    def test_check_envelope_service(self):
        """Actions get a verdict, a tier and reasons without anything moving."""
        through = [(0, 0), (6, 0)]
        verdict = self.check_action(ProposedAction.TYPE_NAVIGATE, through)
        self.assertEqual(verdict.decision, EnvelopeVerdict.ALLOW)
        self.assertEqual(verdict.risk_tier, ProposedAction.TIER_NAVIGATE)
        self.robot.load = 50.0
        self.settle()
        verdict = self.check_action(ProposedAction.TYPE_NAVIGATE, through)
        self.assertEqual(verdict.decision, EnvelopeVerdict.REJECT)
        self.assertEqual([r.rule_id for r in verdict.results if r.status == 2], ['E4'])
        verdict = self.check_action(ProposedAction.TYPE_PICK, [(0, 0)], pallet_id='heavy')
        self.assertEqual([r.rule_id for r in verdict.results if r.status == 2], ['E3'])
        verdict = self.check_action(ProposedAction.TYPE_DROP_LOAD)
        self.assertEqual(verdict.decision, EnvelopeVerdict.REQUIRE_APPROVAL)
        self.assertEqual(verdict.risk_tier, ProposedAction.TIER_IRREVERSIBLE)
        self.assertEqual(self.velocity + self.fork, [])
