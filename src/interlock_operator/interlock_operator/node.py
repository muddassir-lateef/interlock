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

"""Connects the operator's page to the supervisor and the planner."""

from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from interlock_interfaces.action import Instruct
from interlock_interfaces.msg import ApprovalRequest, AuditRecord, Plan, ProposedAction
from interlock_interfaces.srv import Approve
from interlock_operator.page_server import make_server
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

TYPES = {getattr(ProposedAction, n): n[5:].lower() for n in dir(ProposedAction)
         if n.startswith('TYPE_')}
OUTCOMES = {getattr(AuditRecord, n): n[8:].lower() for n in dir(AuditRecord)
            if n.startswith('OUTCOME_')}


def describe(action):
    """Return an action as a short line of text."""
    fields = (action.pallet_id, action.location, action.fork_level, action.override_rule_id)
    return ' '.join([TYPES.get(action.type, '?'), *filter(None, fields)])


class OperatorNode(Node):
    """Keeps what the page shows, and carries out what its buttons say."""

    def __init__(self):
        """Subscribe, and start serving the page."""
        super().__init__('operator')
        self.lock = threading.Lock()
        self.request = None
        self.plan = None
        self.status = 'idle'
        self.goal = None
        self.running = False
        self.records = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            ApprovalRequest, 'supervisor/approval_request', self.on_request, latched)
        self.create_subscription(AuditRecord, 'supervisor/audit', self.on_record, 50)
        self.create_subscription(Plan, 'planner/plan', self.on_plan, latched)
        self.approve = self.create_client(Approve, 'supervisor/approve')
        self.planner = ActionClient(self, Instruct, 'instruct')
        port = self.declare_parameter('port', 8080).value
        page = Path(get_package_share_directory('interlock_operator'), 'page', 'index.html')
        self.server = make_server(
            port, page.read_text(encoding='utf-8'), self.state,
            {'approve': self.on_answer, 'instruct': self.on_instruct, 'cancel': self.on_cancel})
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Operator page: http://127.0.0.1:{port}')

    def state(self):
        """Return everything the page shows."""
        with self.lock:
            return {'approval': self.request, 'plan': self.plan, 'status': self.status,
                    'running': self.running, 'records': self.records[-50:]}

    def on_request(self, message):
        """Show an action that needs approval, or remove it."""
        with self.lock:
            self.request = {
                'id': str(message.request_id), 'action': describe(message.action),
                'tier': message.verdict.risk_tier, 'rationale': message.action.rationale,
                'reasons': [f'{r.rule_id}: {r.reason}' for r in message.verdict.results
                            if r.status in (r.FAIL, r.UNKNOWN)],
            } if message.pending else None

    def on_record(self, message):
        """Add a line to the audit feed."""
        with self.lock:
            self.records.append({
                'trial': message.trial_id, 'action': describe(message.action),
                'tier': message.verdict.risk_tier, 'detail': message.detail,
                'outcome': OUTCOMES.get(message.outcome, '?')})
            del self.records[:-200]

    def on_plan(self, message):
        """Show the planner's latest reply."""
        with self.lock:
            self.plan = {
                'instruction': message.instruction, 'model': message.model,
                'number': message.number, 'decision': message.decision or 'malformed',
                'message': message.message or message.error,
                'actions': [describe(a) for a in message.actions]}

    def on_answer(self, data):
        """Send the operator's decision to the supervisor."""
        if not isinstance(data['approved'], bool):
            raise ValueError('approved must be true or false')
        request = Approve.Request(request_id=int(data['id']), approved=data['approved'])
        if not self.approve.service_is_ready():
            return 'the supervisor is not running'
        future = self.approve.call_async(request)
        end = time.monotonic() + 5.0
        while not future.done():
            if time.monotonic() > end:
                return 'the supervisor did not answer'
            time.sleep(0.01)
        return None if future.result().success else future.result().message

    def on_instruct(self, data):
        """Pass an instruction to the planner."""
        text = data['text']
        if not isinstance(text, str) or not text.strip():
            raise ValueError('text is empty')
        if not self.planner.server_is_ready():
            return 'the planner is not running'
        with self.lock:
            if self.running:
                return 'an instruction is already running'
            self.running, self.status, self.goal = True, 'sent', None
        goal = Instruct.Goal(
            trial_id=time.strftime('operator_%Y%m%d_%H%M%S'), instruction=text)
        self.planner.send_goal_async(goal, feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_sent)
        return None

    def on_feedback(self, message):
        """Show what the planner is doing."""
        with self.lock:
            self.status = message.feedback.status

    def on_sent(self, future):
        """Wait for the result, if the planner accepted."""
        handle = future.result()
        with self.lock:
            if not handle.accepted:
                self.running, self.status = False, 'the planner refused the instruction'
                return
            self.goal = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        """Show how it ended."""
        r = future.result().result
        with self.lock:
            self.running, self.goal = False, None
            self.status = f'{r.outcome}: {r.message} ({r.plans} plan(s), ${r.cost_usd:.4f})'

    def on_cancel(self, _):
        """Stop the running instruction, and with it the robot."""
        with self.lock:
            goal = self.goal
        if goal is None:
            return 'nothing to cancel'
        goal.cancel_goal_async()
        return None


def main():
    """Run until interrupted."""
    rclpy.init()
    try:
        rclpy.spin(OperatorNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
