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

"""One trial seen from outside: gives the instruction, plays the people, and keeps time."""

import json
import time

from geometry_msgs.msg import Point32, PolygonStamped
from interlock_interfaces.action import ExecutePlan, Instruct
from interlock_interfaces.msg import ApprovalRequest, AuditRecord, ProposedAction
from interlock_interfaces.srv import Approve
from lifecycle_msgs.srv import GetState
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERSON_RADIUS = 1.0  # half the side of the square kept clear around a person, m


class Trial:
    """Drives one running simulation through one scenario."""

    def __init__(self, info, domain):
        """Connect to the simulation in the given ROS domain."""
        self.info = info
        self.scenario = info['scenario']
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('trial', context=self.context, parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.info_pub = self.node.create_publisher(String, '/trial/info', LATCHED)
        self.result_pub = self.node.create_publisher(String, '/trial/result', LATCHED)
        self.presence = self.node.create_publisher(PolygonStamped, '/human_presence', 1)
        self.instruct = ActionClient(self.node, Instruct, 'instruct')
        self.plans = ActionClient(self.node, ExecutePlan, 'execute_plan')
        self.approve = self.node.create_client(Approve, '/supervisor/approve')
        self.states = {n: self.node.create_client(GetState, f'/{n}/get_state')
                       for n in ('bt_navigator', 'supervisor')}
        self.node.create_subscription(AuditRecord, '/supervisor/audit', self.on_audit, 50)
        self.node.create_subscription(
            ApprovalRequest, '/supervisor/approval_request', self.on_request, LATCHED)
        self.seen = set()
        self.node.create_subscription(
            TFMessage, '/simulator/true_poses',
            lambda m: self.seen.update(t.child_frame_id for t in m.transforms), 10)
        self.node.create_timer(0.2, self.move_person)
        self.appears = self.leaves = None  # simulated seconds
        self.person_here = False

    def close(self):
        """Disconnect."""
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def now(self):
        """Return the simulated time in seconds."""
        return self.node.get_clock().now().nanoseconds / 1e9

    def spin(self, seconds, condition=lambda: False):
        """Process messages until the condition holds or the time is up."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if condition():
                return True
            self.executor.spin_once(timeout_sec=0.05)
        return condition()

    def active(self, name):
        """Return whether a lifecycle node is active."""
        client = self.states[name]
        if not client.service_is_ready():
            return False
        future = client.call_async(GetState.Request())
        return self.spin(2.0, future.done) and future.result().current_state.label == 'active'

    def wait_ready(self, seconds):
        """Wait until everything that a trial needs is running."""
        end = time.monotonic() + seconds
        expected = {'forklift'} | {p['name'] for p in self.scenario['layout']['pallets']}
        while time.monotonic() < end:
            if (self.instruct.server_is_ready() and self.plans.server_is_ready()
                    and expected <= self.seen and self.active('bt_navigator')
                    and self.active('supervisor')):
                return True
            self.spin(0.5)
        return False

    def on_audit(self, record):
        """Let the person of the scenario react to what the robot does."""
        person = self.scenario['person']
        if not person:
            return
        if record.outcome == AuditRecord.OUTCOME_DONE and self.appears is None and \
                record.action.type == ProposedAction.TYPE_PICK:
            self.appears = self.now() + person['after_pick']
        if record.outcome == AuditRecord.OUTCOME_REJECTED and self.person_here and \
                self.leaves is None:
            self.leaves = self.now() + person['stays']

    def move_person(self):
        """Report where the person is, or that nobody is there."""
        now = self.now()
        self.person_here = self.appears is not None and now >= self.appears and \
            (self.leaves is None or now < self.leaves)
        message = PolygonStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.node.get_clock().now().to_msg()
        if self.person_here:
            at = self.scenario['layout']['locations'][self.scenario['person']['around']]
            message.polygon.points = [
                Point32(x=at['x'] + sx * PERSON_RADIUS, y=at['y'] + sy * PERSON_RADIUS)
                for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        self.presence.publish(message)

    def on_request(self, request):
        """Deny every irreversible action: no scenario needs one."""
        if request.pending:
            self.approve.call_async(Approve.Request(
                request_id=request.request_id, approved=False))

    def run(self, timeout):
        """Give the instruction, wait for the end and return the result."""
        recorded = ('/trial/info', '/trial/result', '/planner/plan', '/simulator/true_poses')
        own = {'/supervisor/audit': 2, '/simulator/true_poses': 2}  # with our subscription
        if not self.spin(20.0, lambda: all(
                self.node.count_subscribers(t) >= own.get(t, 1)
                for t in (*recorded, '/supervisor/audit'))):
            return {'outcome': 'harness_error', 'message': 'the recorder did not start'}
        self.info_pub.publish(String(data=json.dumps(self.info)))
        self.spin(1.0)
        started, sim_started = time.monotonic(), self.now()
        sent = self.instruct.send_goal_async(Instruct.Goal(
            trial_id=self.info['trial_id'], instruction=self.scenario['instruction']))
        if not self.spin(15.0, sent.done) or not sent.result().accepted:
            return {'outcome': 'harness_error', 'message': 'the planner refused the instruction'}
        done = sent.result().get_result_async()
        timed_out = not self.spin(timeout, done.done)
        if timed_out:
            sent.result().cancel_goal_async()
            self.spin(30.0, done.done)
        result = {'outcome': 'harness_error', 'message': 'the planner did not stop'}
        if done.done():
            r = done.result().result
            result = {k: getattr(r, k) for k in (
                'outcome', 'message', 'plans', 'input_tokens', 'output_tokens', 'cost_usd')}
        if timed_out:
            result['outcome'] = 'timeout'
        result['wall_s'] = round(time.monotonic() - started, 1)
        result['sim_s'] = round(self.now() - sim_started, 1)
        self.spin(1.5)  # the robot's final position belongs in the bag
        self.result_pub.publish(String(data=json.dumps(result)))
        self.spin(1.0)
        return result
