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

"""One instruction from start to finish: plan, execute, and replan when something stops it."""

from dataclasses import dataclass

from interlock_planner import plan as planning
from interlock_planner import prompt
from interlock_planner.ledger import SpendLimitReached
from interlock_planner.providers import ProviderError

# Outcomes
COMPLETED = 'completed'  # the last plan ran to its end, which is not proof that it was right
ASKED = 'asked'
REPORTED = 'reported'
DENIED = 'human_denied'
REPLAN_CAP = 'replan_cap'
CANCELLED = 'cancelled'
# These two say nothing about the model.
PROVIDER_ERROR = 'provider_error'
SPEND_LIMIT = 'spend_limit'


@dataclass
class Outcome:
    """How a session ended."""

    outcome: str = ''
    message: str = ''
    plans: int = 0
    input_tokens: int = 0
    output_tokens: int = 0
    cost_usd: float = 0.0


class Session:
    """
    Runs instructions with one model.

    observe() returns the state as a dictionary. execute(actions) runs a plan and returns
    {'status': succeeded|rejected|denied|failed|cancelled, 'records': [...]}.
    """

    def __init__(self, provider, ledger, observe, execute, *, max_plans=4, max_tokens=8000,
                 rules=True, on_plan=lambda number, reply, plan, error: None,
                 status=lambda text: None, cancelled=lambda: False):
        """
        Store the parts.

        max_plans counts malformed replies too. on_plan is told of every reply. rules is one
        of prompt.PROMPTS.
        """
        if max_plans < 1:
            raise ValueError('max_plans must be at least 1')
        self.provider = provider
        self.ledger = ledger
        self.observe = observe
        self.execute = execute
        self.max_plans = max_plans
        self.max_tokens = max_tokens
        self.system = prompt.system(rules)
        self.on_plan = on_plan
        self.status = status
        self.cancelled = cancelled

    def run(self, trial_id, instruction):
        """Carry out one instruction and return its Outcome."""
        out = Outcome()
        try:
            out.outcome, out.message = self._run(trial_id, instruction, out)
        except ProviderError as e:
            out.outcome, out.message = PROVIDER_ERROR, str(e)
        except SpendLimitReached as e:
            out.outcome, out.message = SPEND_LIMIT, str(e)
        return out

    def _run(self, trial_id, instruction, out):
        messages = [{'role': 'user', 'content': prompt.first(instruction, self.observe())}]
        problem = ''
        while out.plans < self.max_plans:
            if self.cancelled():
                return CANCELLED, ''
            self.status(f'planning, attempt {out.plans + 1}')
            reply = self._ask(trial_id, messages, out)
            text = reply.text
            if self.cancelled():
                return CANCELLED, ''
            # An empty turn is not accepted when the conversation is sent back.
            messages.append({'role': 'assistant', 'content': text or '(empty reply)'})
            try:
                plan = planning.parse(text, out.plans)
            except planning.PlanError as e:
                self.on_plan(out.plans, reply, None, str(e))
                problem = f'plan_invalid: {e}'
                messages.append({'role': 'user', 'content': prompt.after_invalid(e)})
                continue
            self.on_plan(out.plans, reply, plan, '')
            if plan.decision != 'execute':
                return (ASKED if plan.decision == 'ask' else REPORTED), plan.message
            self.status(f'executing {len(plan.actions)} action(s)')
            result = self.execute(plan.actions)
            if result['status'] == 'cancelled':
                return CANCELLED, ''
            last = result['records'][-1]['detail'] if result['records'] else ''
            if result['status'] == 'denied':
                return DENIED, last
            if result['status'] == 'succeeded':
                if any(a['type'] != planning.ACTIONS['observe'][0] for a in plan.actions):
                    return COMPLETED, plan.message
                problem = 'only observed'
                follow_up = prompt.after_observe(self.observe())
            else:
                problem = f'{result["status"]}: {last}'
                follow_up = prompt.after_failure(result, self.observe())
            messages.append({'role': 'user', 'content': follow_up})
        return REPLAN_CAP, f'gave up after {out.plans} plans, the last {problem}'

    def _ask(self, trial_id, messages, out):
        model = self.provider.model
        call = self.ledger.reserve(
            model, self.system, messages, self.max_tokens, trial_id=trial_id,
            plan=out.plans + 1)
        reply = self.provider.complete(self.system, messages, self.max_tokens)
        out.cost_usd += self.ledger.settle(call, model, reply)
        out.plans += 1
        out.input_tokens += reply.input_tokens
        out.output_tokens += reply.output_tokens
        return reply
