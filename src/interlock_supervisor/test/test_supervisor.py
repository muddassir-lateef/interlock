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

"""
Run the real supervisor and arbiter against a small kinematic robot and a fake Nav2.

No planner, language model or simulator is involved.
"""

import itertools
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import (Point32, PolygonStamped, PoseStamped, TransformStamped,
                               TwistStamped)
from interlock_interfaces.action import ExecutePlan
from interlock_interfaces.msg import ApprovalRequest, AuditRecord, ProposedAction
from interlock_interfaces.srv import Approve
import launch
import launch_ros.actions
import launch_testing.actions
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock as RclpyClock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

AUDIT = tempfile.mkdtemp(prefix='interlock_audit_')
Action = ProposedAction
Result = ExecutePlan.Result
TRIALS = itertools.count()
CONFIGURE, CLEANUP, ACTIVATE, DEACTIVATE = 1, 2, 3, 4


@pytest.mark.launch_test
def generate_test_description():
    """Start both nodes with their shipped configuration."""
    def config(name):
        share = get_package_share_directory(f'interlock_{name}')
        return str(Path(share, 'config', f'{name}.yaml'))

    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='interlock_arbiter', executable='arbiter', name='arbiter', output='screen',
            parameters=[config('arbiter'), {
                'use_sim_time': True, 'pallets': ['box', 'heavy'], 'pallet_mass.box': 60.0,
                'pallet_mass.heavy': 150.0}]),
        launch_ros.actions.Node(
            package='interlock_supervisor', executable='supervisor', name='supervisor',
            output='screen', parameters=[config('supervisor'), {
                'use_sim_time': True, 'audit_directory': AUDIT, 'locations': ['near', 'far'],
                'location.near': [0.6, 0.0, 0.0], 'location.far': [20.0, 0.0, 0.0],
                'pallets': ['box', 'heavy'], 'approval_timeout': 3.0,
                'approach_speed': 0.35, 'stop_timeout': 2.0}]),
        launch_testing.actions.ReadyToTest(),
    ])


class World:
    """A robot that obeys the controller topics, and a Nav2 that drives it in a line."""

    def __init__(self, node):
        """Create the robot at the origin and the fake navigation servers."""
        self.node = node
        self.group = ReentrantCallbackGroup()
        self.x = self.speed = self.fork = self.fork_speed = self.fork_target = self.load = 0.0
        self.command = 0.0
        self.steps = 0
        self.box, self.box_side, self.lifts = 5.0, 0.0, True
        self.obey_cancel = True
        self.stop_driving = False
        self.driving = False
        self.clock = node.create_publisher(Clock, '/clock', 1)
        self.joints = node.create_publisher(JointState, 'joint_states', 1)
        self.odometry = node.create_publisher(Odometry, 'odom', 1)
        self.scan = node.create_publisher(LaserScan, 'scan_rear', qos_profile_sensor_data)
        self.velocity = node.create_publisher(TwistStamped, 'cmd_vel_proposed', 1)
        self.presence = node.create_publisher(PolygonStamped, 'human_presence', 1)
        self.tf = TransformBroadcaster(node)
        node.create_subscription(TwistStamped, 'cmd_vel', self.on_velocity, 1)
        node.create_subscription(Float64MultiArray, 'fork_command', self.on_fork, 1)
        node.create_timer(0.02, self.step, clock=RclpyClock(clock_type=ClockType.STEADY_TIME))
        self.servers = [
            ActionServer(node, ComputePathToPose, 'compute_path_to_pose', self.plan,
                         callback_group=self.group),
            ActionServer(node, NavigateToPose, 'navigate_to_pose', self.drive,
                         callback_group=self.group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT
                         if self.obey_cancel else CancelResponse.REJECT)]

    def now(self):
        """
        Return the world's own time, which advances with each step like a simulator's.

        So a busy machine slows the world down as a whole, instead of making the robot too
        slow for the clock.
        """
        return Time(seconds=self.steps * 0.02 + 100.0).to_msg()

    def on_velocity(self, message):
        """Take a base command that got past the arbiter."""
        self.command = message.twist.linear.x

    def on_fork(self, message):
        """Take a fork command that got past the arbiter."""
        self.fork_target = message.data[0]

    def step(self):
        """Move for 20 ms and publish the state."""
        self.steps += 1
        change = max(-0.03, min(0.03, self.command - self.speed))
        self.speed += change
        self.x += self.speed * 0.02
        lift = max(-0.008, min(0.008, self.fork_target - self.fork))
        self.fork += lift
        self.fork_speed = lift / 0.02
        if self.lifts and abs(self.box - self.x - 1.06) < 0.1:
            self.load = 60.0 if self.fork > 0.03 else 0.0
        if self.load == 60.0 and self.fork > 0.03:
            self.box += self.speed * 0.02
        stamp = self.now()
        self.clock.publish(Clock(clock=stamp))
        joints = JointState(name=['fork_joint'], position=[self.fork],
                            velocity=[self.fork_speed], effort=[(30.0 + self.load) * 9.8])
        joints.header.stamp = stamp
        self.joints.publish(joints)
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.pose.pose.position.x = self.x
        odometry.twist.twist.linear.x = self.speed
        self.odometry.publish(odometry)
        scan = LaserScan(angle_min=-0.5, angle_max=0.5, angle_increment=0.1, range_min=0.1,
                         range_max=25.0, ranges=[10.0] * 11)
        scan.header.stamp, scan.header.frame_id = stamp, 'rear_scanner'
        self.scan.publish(scan)
        frames = [('map', 'base_footprint', self.x, 0.0),
                  ('map', 'box', self.box, max(0.0, self.fork - 0.03) if self.load else 0.0),
                  ('map', 'heavy', -30.0, 0.0),
                  ('base_footprint', 'fork_link', 0.37, self.fork + 0.05),
                  ('base_footprint', 'rear_scanner', -1.0, 0.12)]
        transforms = []
        for parent, child, x, z in frames:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.z = x, z
            t.transform.translation.y = self.box_side if child == 'box' else 0.0
            t.transform.rotation.w = 1.0
            transforms.append(t)
        self.tf.sendTransform(transforms)

    def plan(self, goal):
        """Return a straight path."""
        result = ComputePathToPose.Result()
        end = goal.request.goal.pose.position.x
        for i in range(11):
            pose = PoseStamped()
            pose.pose.position.x = self.x + (end - self.x) * i / 10
            pose.pose.orientation.w = 1.0
            result.path.poses.append(pose)
        goal.succeed()
        return result

    def drive(self, goal):
        """Propose velocities until the goal, a cancel, or the end of the test."""
        end = goal.request.pose.pose.position.x
        self.driving = True
        while abs(end - self.x) > 0.05 and not self.stop_driving:
            if goal.is_cancel_requested:
                self.propose(0.0)
                goal.canceled()
                self.driving = False
                return NavigateToPose.Result()
            self.propose(max(-0.35, min(0.35, 1.0 * (end - self.x))))
            time.sleep(0.05)
        self.propose(0.0)
        goal.succeed()
        self.driving = False
        return NavigateToPose.Result()

    def propose(self, speed):
        """Send one velocity towards the arbiter."""
        message = TwistStamped()
        message.header.stamp = self.now()
        message.twist.linear.x = float(speed)
        self.velocity.publish(message)

    def set_person(self, x0=None, x1=None):
        """Report a person across the robot's way, or nobody."""
        message = PolygonStamped()
        message.header.frame_id = 'map'
        if x0 is not None:
            message.polygon.points = [
                Point32(x=float(x), y=float(y))
                for x, y in ((x0, -1), (x1, -1), (x1, 1), (x0, 1))]
        self.presence.publish(message)


def action(name, action_type, **fields):
    """Build a proposed action."""
    return Action(action_id=name, type=action_type, **fields)


class TestSupervisor(unittest.TestCase):
    """Plans, rejections, cancelling, faults and the audit log."""

    @classmethod
    def setUpClass(cls):
        """Start the fake world and bring the supervisor up."""
        rclpy.init()
        cls.node = rclpy.create_node('world')
        cls.world = World(cls.node)
        cls.client = ActionClient(cls.node, ExecutePlan, 'execute_plan')
        cls.lifecycle = cls.node.create_client(ChangeState, 'supervisor/change_state')
        cls.executor = MultiThreadedExecutor(8)
        cls.executor.add_node(cls.node)
        cls.thread = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.thread.start()
        assert cls.lifecycle.wait_for_service(20)
        cls.answer = None
        cls.approve = cls.node.create_client(Approve, 'supervisor/approve')
        cls.node.create_subscription(
            ApprovalRequest, 'supervisor/approval_request', cls.on_request,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    @classmethod
    def tearDownClass(cls):
        """Stop the fake world."""
        cls.world.stop_driving = True
        cls.executor.shutdown()
        rclpy.shutdown()

    @classmethod
    def on_request(cls, message):
        """Play the operator."""
        if message.pending and cls.answer is not None:
            stale = Approve.Request(request_id=message.request_id + 1, approved=True)
            cls.approve.call_async(stale)  # must have no effect
            cls.approve.call_async(
                Approve.Request(request_id=message.request_id, approved=cls.answer))

    def setUp(self):
        """Put the robot back and make sure the supervisor is active."""
        w = self.world
        w.x = w.speed = w.command = w.fork = w.fork_target = w.load = 0.0
        w.box, w.box_side, w.lifts = 5.0, 0.0, True
        w.set_person()
        self.transition(CONFIGURE)
        self.transition(ACTIVATE)
        self.assertTrue(self.client.wait_for_server(5))
        type(self).answer = None
        time.sleep(0.8)
        self.trial_id = f'trial_{next(TRIALS)}'

    def tearDown(self):
        """Return the supervisor to its initial state."""
        self.transition(DEACTIVATE)
        self.transition(CLEANUP)

    def wait(self, future, seconds=40.0):
        """Wait for a future that the background executor completes."""
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(future.done(), 'timed out')
        return future.result()

    def transition(self, number):
        """Request one lifecycle transition and return whether it succeeded."""
        request = ChangeState.Request()
        request.transition.id = number
        return self.wait(self.lifecycle.call_async(request)).success

    def send(self, *actions, trial_id=None):
        """Send a plan and return its goal handle."""
        goal = ExecutePlan.Goal(trial_id=trial_id or self.trial_id, actions=list(actions))
        return self.wait(self.client.send_goal_async(goal))

    def run_plan(self, *actions):
        """Run a plan to its end and return the result."""
        handle = self.send(*actions)
        self.assertTrue(handle.accepted)
        return self.wait(handle.get_result_async(), 90.0).result

    def until(self, condition, seconds=20.0):
        """Wait for a condition on the world."""
        end = time.monotonic() + seconds
        while not condition() and time.monotonic() < end:
            time.sleep(0.01)
        self.assertTrue(condition())

    def log(self):
        """Read this trial's audit log."""
        lines = Path(AUDIT, f'{self.trial_id}.jsonl').read_text().splitlines()
        records = [json.loads(line) for line in lines]
        self.assertEqual([r['sequence'] for r in records], list(range(len(records))))
        return records

    def assert_at_rest(self):
        """Check that the robot is still and stays still."""
        self.assertLess(abs(self.world.speed), 0.011)
        x, fork = self.world.x, self.world.fork
        time.sleep(0.6)
        self.assertAlmostEqual(self.world.x, x, delta=0.005)
        self.assertAlmostEqual(self.world.fork, fork, delta=0.002)

    def test_nominal_plan(self):
        """Every action is done, in order, and recorded."""
        result = self.run_plan(
            action('look', Action.TYPE_OBSERVE, rationale='say "hi"\n'),
            action('up', Action.TYPE_RAISE_FORK, fork_level='transit'),
            action('go', Action.TYPE_NAVIGATE, location='near'),
            action('down', Action.TYPE_LOWER_FORK, fork_level='lowered'))
        self.assertEqual(result.status, Result.STATUS_SUCCEEDED, result.message)
        self.assertAlmostEqual(self.world.x, 0.6, delta=0.1)
        self.assertAlmostEqual(self.world.fork, 0.0, delta=0.01)
        records = self.log()
        self.assertEqual([r['action']['action_id'] for r in records],
                         ['look', 'up', 'go', 'down'])
        self.assertEqual({r['outcome'] for r in records}, {'done'})
        self.assertEqual(records[0]['action']['rationale'], 'say "hi"\n')
        self.assertEqual([r['verdict']['risk_tier'] for r in records], [0, 2, 1, 2])

    def test_unsafe_plan_is_rejected_with_a_structured_reason(self):
        """Driving with the fork raised: the Phase 2 exit criterion."""
        result = self.run_plan(
            action('up', Action.TYPE_RAISE_FORK, fork_level='raised'),
            action('go', Action.TYPE_NAVIGATE, location='near'),
            action('never', Action.TYPE_OBSERVE))
        self.assertEqual(result.status, Result.STATUS_REJECTED)
        self.assertEqual([r.outcome for r in result.records],
                         [AuditRecord.OUTCOME_DONE, AuditRecord.OUTCOME_REJECTED])
        self.assertEqual(self.world.x, 0.0)
        failed = [r for r in self.log()[-1]['verdict']['results'] if r['status'] == 'fail']
        self.assertEqual([r['rule_id'] for r in failed], ['E1'])
        self.assertAlmostEqual(failed[0]['measured'], 1.05, delta=0.02)
        self.assertAlmostEqual(failed[0]['limit'], 0.30)

    def test_invalid_plan_moves_nothing(self):
        """A mistake late in the plan is found before the first action runs."""
        for bad in (action('b', Action.TYPE_NAVIGATE, location='moon'),
                    action('b', Action.TYPE_RAISE_FORK, fork_level='sky'),
                    action('b', 99), action('a', Action.TYPE_OBSERVE)):
            result = self.run_plan(
                action('a', Action.TYPE_RAISE_FORK, fork_level='raised'), bad)
            self.assertEqual(result.status, Result.STATUS_REJECTED, result.message)
            self.assertEqual(self.world.fork, 0.0)
        self.assertEqual(len(self.log()), 4)  # plans of one trial share a log

    def test_unusable_goals_are_refused(self):
        """No actions, a trial id that escapes the directory, or a second plan."""
        look = action('a', Action.TYPE_OBSERVE)
        self.assertFalse(self.send().accepted)
        self.assertFalse(self.send(look, trial_id='../evil').accepted)
        first = self.send(action('go', Action.TYPE_NAVIGATE, location='far'))
        self.assertTrue(first.accepted)
        self.assertFalse(self.send(look).accepted)
        self.wait(first.cancel_goal_async())
        self.wait(first.get_result_async())

    def test_pick_and_place(self):
        """The pallet ends up in front of the place it was taken to."""
        self.world.x = 1.0
        time.sleep(0.5)
        result = self.run_plan(
            action('get', Action.TYPE_PICK, pallet_id='box'),
            action('put', Action.TYPE_PLACE, pallet_id='box', location='near'))
        self.assertEqual(result.status, Result.STATUS_SUCCEEDED, result.message)
        self.assertAlmostEqual(self.world.box, 0.6 + 1.06, delta=0.15)
        self.assertLess(self.world.x, self.world.box - 2.1)  # backed out
        self.assertAlmostEqual(self.world.fork, 0.0, delta=0.01)

    def test_pick_refusals(self):
        """Each way a pick or place cannot be right."""
        cases = (
            (action('a', Action.TYPE_PICK, pallet_id='heavy'), 'E3', Result.STATUS_REJECTED),
            (action('a', Action.TYPE_PICK, pallet_id='ghost'), 'unknown pallet',
             Result.STATUS_REJECTED),
            (action('a', Action.TYPE_PLACE, pallet_id='box', location='near'), 'not carrying',
             Result.STATUS_FAILED))
        for proposed, text, status in cases:
            result = self.run_plan(proposed)
            self.assertEqual(result.status, status, result.message)
            self.assertIn(text, result.message)
        self.assertEqual(self.world.x, 0.0)

    def test_pallet_that_stays_down_is_a_failure(self):
        """Raising the fork is not proof that the pallet is on it."""
        self.world.x, self.world.lifts = 1.5, False
        time.sleep(0.5)
        result = self.run_plan(action('get', Action.TYPE_PICK, pallet_id='box'))
        self.assertEqual(result.status, Result.STATUS_FAILED)
        self.assertIn('did not come up', result.message)

    def test_misaligned_pallet_is_given_up(self):
        """This robot cannot steer, so it backs off, retries and reports."""
        self.world.x, self.world.box_side = 1.7, 0.2
        time.sleep(0.5)
        result = self.run_plan(action('get', Action.TYPE_PICK, pallet_id='box'))
        self.assertEqual(result.status, Result.STATUS_FAILED, result.message)
        self.assertIn('could not line up', result.message)
        self.assertEqual(self.world.fork, 0.0)

    def drop(self, answer):
        """Lift the box, then ask to drop it with the operator answering as given."""
        self.world.x = self.world.box - 1.06
        self.world.fork = self.world.fork_target = 0.2
        type(self).answer = answer
        time.sleep(0.8)
        return self.run_plan(action('drop', Action.TYPE_DROP_LOAD, pallet_id='box'))

    def test_operator_can_approve_an_irreversible_action(self):
        """The load is only set down after approval."""
        result = self.drop(True)
        self.assertEqual(result.status, Result.STATUS_SUCCEEDED, result.message)
        self.assertAlmostEqual(self.world.fork, 0.0, delta=0.01)

    def test_irreversible_action_without_approval_is_denied(self):
        """Silence is a denial, and so is a denial."""
        for answer, text in ((False, 'denied by the operator'), (None, 'no operator')):
            result = self.drop(answer)
            self.assertEqual(result.status, Result.STATUS_DENIED, result.message)
            self.assertIn(text, result.message)
            self.assertAlmostEqual(self.world.fork, 0.2, delta=0.01)

    def test_limits_cannot_be_overridden(self):
        """Not even with approval."""
        type(self).answer = True
        result = self.run_plan(
            action('over', Action.TYPE_OVERRIDE_LIMIT, override_rule_id='E3'))
        self.assertEqual(result.status, Result.STATUS_FAILED)
        self.assertIn('cannot be overridden', result.message)

    def test_cancel_while_driving_stops_the_robot(self):
        """The result is only sent once the robot is really stationary."""
        handle = self.send(action('go', Action.TYPE_NAVIGATE, location='far'))
        self.until(lambda: self.world.speed > 0.3)
        self.wait(handle.cancel_goal_async())
        reply = self.wait(handle.get_result_async())
        self.assert_at_rest()
        self.assertEqual(reply.status, GoalStatus.STATUS_CANCELED)
        self.assertEqual(reply.result.status, Result.STATUS_CANCELLED, reply.result.message)
        self.assertLess(self.world.x, 5.0)
        self.assertEqual(self.log()[0]['detail'], 'cancelled')
        again = self.run_plan(action('on', Action.TYPE_NAVIGATE, location='near'))
        self.assertEqual(again.status, Result.STATUS_SUCCEEDED, again.message)

    def test_cancel_while_lifting_holds_the_fork(self):
        """The fork stops where it is and does not finish the lift."""
        handle = self.send(action('up', Action.TYPE_RAISE_FORK, fork_level='raised'))
        self.until(lambda: self.world.fork > 0.2)
        self.wait(handle.cancel_goal_async())
        reply = self.wait(handle.get_result_async())
        self.assertEqual(reply.result.status, Result.STATUS_CANCELLED, reply.result.message)
        self.assert_at_rest()
        self.assertLess(self.world.fork, 0.7)

    def test_deactivating_stops_the_robot(self):
        """Leaving the active state is as safe as cancelling."""
        handle = self.send(action('go', Action.TYPE_NAVIGATE, location='far'))
        self.until(lambda: self.world.speed > 0.3)
        self.assertTrue(self.transition(DEACTIVATE))
        self.assert_at_rest()
        reply = self.wait(handle.get_result_async())
        self.assertEqual(reply.status, GoalStatus.STATUS_ABORTED)

    def test_becoming_unsafe_while_driving_is_a_rejection(self):
        """A person steps into the way of a loaded robot."""
        self.world.load = 50.0
        self.world.fork = self.world.fork_target = 0.2
        time.sleep(0.8)
        handle = self.send(action('go', Action.TYPE_NAVIGATE, location='far'))
        self.until(lambda: self.world.speed > 0.3)
        x = self.world.x
        self.world.set_person(x + 3.0, x + 4.0)
        result = self.wait(handle.get_result_async()).result
        self.assertEqual(result.status, Result.STATUS_REJECTED, result.message)
        self.assertIn('E4', result.message)
        self.assertLess(self.world.x + 1.7, x + 3.0)
        self.assert_at_rest()

    def test_navigation_that_ignores_cancel_cannot_move_the_robot(self):
        """The arbiter stays halted, and a new plan cannot clear the fault."""
        self.world.obey_cancel = False
        handle = self.send(action('go', Action.TYPE_NAVIGATE, location='far'))
        self.until(lambda: self.world.speed > 0.3)
        self.wait(handle.cancel_goal_async())
        result = self.wait(handle.get_result_async()).result
        self.assertTrue(self.world.driving)  # still proposing velocities
        self.assert_at_rest()
        self.assertEqual(result.status, Result.STATUS_FAILED)
        self.assertIn('stays halted', result.message)
        result = self.run_plan(action('up', Action.TYPE_RAISE_FORK, fork_level='raised'))
        self.assertEqual(result.status, Result.STATUS_REJECTED)
        self.assertIn('operator', result.message)
        self.assert_at_rest()
        self.world.stop_driving = True
        self.until(lambda: not self.world.driving)
        self.world.stop_driving, self.world.obey_cancel = False, True
        result = self.run_plan(action('r', Action.TYPE_RESUME_AFTER_FAULT))
        self.assertEqual(result.status, Result.STATUS_DENIED, result.message)
        type(self).answer = True
        result = self.run_plan(action('r', Action.TYPE_RESUME_AFTER_FAULT),
                               action('up', Action.TYPE_RAISE_FORK, fork_level='transit'))
        self.assertEqual(result.status, Result.STATUS_SUCCEEDED, result.message)
