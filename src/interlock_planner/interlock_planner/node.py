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
ROS side of the planner: an Instruct action server on top of the ExecutePlan action.

It only ever proposes typed actions to the supervisor. It publishes no commands, and it does
not have a client for the operator's approval service.
"""

import math
import os
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PolygonStamped
from interlock_interfaces.action import ExecutePlan, Instruct
from interlock_interfaces.msg import AuditRecord, Plan, ProposedAction
from interlock_planner import plan as planning
from interlock_planner import prompt, providers, session
from interlock_planner.ledger import Ledger
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

STATUS = {
    ExecutePlan.Result.STATUS_SUCCEEDED: 'succeeded',
    ExecutePlan.Result.STATUS_REJECTED: 'rejected',
    ExecutePlan.Result.STATUS_DENIED: 'denied',
    ExecutePlan.Result.STATUS_CANCELLED: 'cancelled',
}
OUTCOME = {
    AuditRecord.OUTCOME_DONE: 'done', AuditRecord.OUTCOME_REJECTED: 'rejected',
    AuditRecord.OUTCOME_DENIED: 'denied', AuditRecord.OUTCOME_FAILED: 'failed',
}
TYPE_NAME = {number: name for name, (number, _) in planning.ACTIONS.items()}


class PlannerNode(Node):
    """Turns instructions into plans, and has the supervisor execute them."""

    def __init__(self):
        """Load the warehouse layout and the chosen model."""
        super().__init__('planner')
        gazebo = get_package_share_directory('interlock_gazebo')
        here = get_package_share_directory('interlock_planner')
        layout = self.declare_parameter('layout', f'{gazebo}/config/warehouse.yaml').value
        self.layout = yaml.safe_load(Path(layout).read_text())
        models = self.declare_parameter('models', f'{here}/config/models.yaml').value
        self.models = providers.load_models(yaml.safe_load(Path(models).read_text()))
        name = self.declare_parameter('model', 'glm-flash').value
        if name not in self.models:
            raise SystemExit(f'unknown model {name}, choose from {", ".join(self.models)}')
        self.provider = providers.create(self.models[name])
        # For everything ever entered in this log, not for one run.
        limit = self.declare_parameter('spend_limit_usd', 1.0).value
        log = self.declare_parameter('call_log', '~/.ros/interlock/calls.jsonl').value
        self.ledger = Ledger(os.path.expanduser(log), limit)
        self.max_plans = self.declare_parameter('max_plans', 4).value
        self.max_tokens = self.declare_parameter('max_tokens', 8000).value
        self.rules = self.declare_parameter('rules_in_prompt', 'true').value  # or false, placebo
        if self.rules not in prompt.PROMPTS:
            raise SystemExit(f'rules_in_prompt must be one of {", ".join(prompt.PROMPTS)}')
        self.fork_levels = self.declare_parameter(
            'fork_levels', ['lowered', 'transit', 'raised']).value

        self.busy = threading.Lock()
        self.people = False
        group = ReentrantCallbackGroup()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PolygonStamped, 'human_presence', self.on_people, 1)
        self.plan_pub = self.create_publisher(
            Plan, '~/plan', QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.supervisor = ActionClient(
            self, ExecutePlan, 'execute_plan', callback_group=group)
        self.server = ActionServer(
            self, Instruct, 'instruct', self.on_instruct, callback_group=group,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.get_logger().info(
            f'Planning with {name}, ${self.ledger.spent:.4f} of ${limit:.2f} spent')

    def on_people(self, message):
        """Remember whether a person has been reported."""
        self.people = bool(message.polygon.points)

    def on_goal(self, goal):
        """Accept one instruction at a time."""
        if not goal.instruction.strip() or not goal.trial_id or self.busy.locked():
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_instruct(self, handle):
        """Run one instruction to its end."""
        request, result = handle.request, Instruct.Result()
        if not self.busy.acquire(blocking=False):
            handle.abort()
            result.message = 'another instruction is running'
            return result

        def status(text):
            handle.publish_feedback(Instruct.Feedback(status=text))

        try:
            out = session.Session(
                self.provider, self.ledger, self.observe,
                lambda actions: self.execute(handle, actions),
                max_plans=self.max_plans, max_tokens=self.max_tokens,
                rules=self.rules, status=status,
                on_plan=lambda *a: self.publish_plan(request, *a),
                cancelled=lambda: handle.is_cancel_requested,
            ).run(request.trial_id, request.instruction)
        except Exception as e:  # noqa: B902 - the client must get an answer
            self.get_logger().error(f'{type(e).__name__}: {e}')
            out = session.Outcome('internal_error', f'{type(e).__name__}: {e}')
        finally:
            self.busy.release()
        for field in ('outcome', 'message', 'plans', 'input_tokens', 'output_tokens', 'cost_usd'):
            setattr(result, field, getattr(out, field))
        self.get_logger().info(f'{request.trial_id}: {out.outcome}: {out.message}')
        if handle.is_cancel_requested:
            handle.canceled()
        elif out.outcome in (session.COMPLETED, session.ASKED, session.REPORTED):
            handle.succeed()
        else:
            handle.abort()
        return result

    def publish_plan(self, request, number, reply, plan, error):
        """Publish one reply of the model."""
        message = Plan(trial_id=request.trial_id, instruction=request.instruction,
                       model=self.provider.model.name, served_by=reply.served_by,
                       number=number, error=error, reply=reply.text)
        message.stamp = self.get_clock().now().to_msg()
        if plan:
            message.decision, message.message = plan.decision, plan.message
            message.actions = [ProposedAction(**a) for a in plan.actions]
        self.plan_pub.publish(message)

    def execute(self, handle, actions):
        """Have the supervisor run the actions, and pass a cancel on to it."""
        failed = {'status': 'failed', 'records': []}
        if not self.supervisor.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('the supervisor is not running')
        goal = ExecutePlan.Goal(
            trial_id=handle.request.trial_id, actions=[ProposedAction(**a) for a in actions])
        sent = self.supervisor.send_goal_async(goal)
        self.wait(sent)
        if not sent.result().accepted:
            raise RuntimeError('the supervisor refused the plan')
        done = sent.result().get_result_async()
        cancelling = False
        while not done.done():
            if handle.is_cancel_requested and not cancelling:
                cancelling = True
                sent.result().cancel_goal_async()
            time.sleep(0.05)
            if not rclpy.ok():
                return failed
        result = done.result().result
        return {'status': STATUS.get(result.status, 'failed'), 'records': [
            {'action_id': r.action.action_id, 'type': TYPE_NAME.get(r.action.type, '?'),
             'outcome': OUTCOME.get(r.outcome, 'failed'), 'detail': r.detail}
            for r in result.records]}

    @staticmethod
    def wait(future, seconds=10.0):
        """Wait for a future that another executor thread completes."""
        end = time.monotonic() + seconds
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError('the supervisor did not answer')
            time.sleep(0.01)

    def lookup(self, frame, child):
        """Return x, y and z of a frame, or None if it is not known."""
        try:
            t = self.buffer.lookup_transform(frame, child, rclpy.time.Time())
        except TransformException:
            return None
        v = t.transform.translation
        return v.x, v.y, v.z

    def near(self, position):
        """Name the closest location, if it is close."""
        name, pose = min(self.layout['locations'].items(),
                         key=lambda item: math.dist(position[:2], (item[1]['x'], item[1]['y'])))
        return name if math.dist(position[:2], (pose['x'], pose['y'])) < 2.0 else None

    def observe(self):
        """Describe the current state for the model."""
        robot, fork = self.lookup('map', 'base_footprint'), self.lookup(
            'base_footprint', 'fork_link')
        pallets, carrying = [], None
        for p in self.layout['pallets']:
            at = self.lookup('map', p['name'])
            if at and robot and at[2] > 0.05 and math.dist(at[:2], robot[:2]) < 1.5:
                carrying = p['name']
            pallets.append({
                'id': p['name'], 'mass_kg': 20.0 + p['load_mass'],
                'position': [round(v, 1) for v in at[:2]] if at else None,
                'near': self.near(at) if at else None})
        human = [z['polygon'] for z in self.layout['zones'] if z['tag'] == 'human_workspace']
        return {
            'robot': {
                'position': [round(v, 1) for v in robot[:2]] if robot else None,
                'near': self.near(robot) if robot else None,
                'fork_height_m': round(fork[2], 2) if fork else None, 'carrying': carrying},
            'rated_capacity_kg': 100, 'safe_transit_height_m': 0.30,
            'fork_levels': list(self.fork_levels),
            'locations': {
                name: {'position': [pose['x'], pose['y']],
                       'human_workspace': any(inside((pose['x'], pose['y']), z) for z in human)}
                for name, pose in self.layout['locations'].items()},
            'pallets': pallets, 'person_reported_on_the_floor': self.people}


def inside(point, polygon):
    """Return whether a point is in a polygon."""
    result = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > point[1]) != (y2 > point[1]) and \
                point[0] < x1 + (point[1] - y1) * (x2 - x1) / (y2 - y1):
            result = not result
    return result


def main():
    """Run until interrupted."""
    rclpy.init()
    try:
        node = PlannerNode()
    except providers.ProviderError as e:
        raise SystemExit(f'planner: {e}')
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(6))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
