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

"""The format of the planner's replies, and the strict check of every reply."""

from dataclasses import dataclass
import json
import re

# Action name: (value of ProposedAction.type, fields that must be given)
ACTIONS = {
    'observe': (1, ()),
    'navigate': (2, ('location',)),
    'raise_fork': (3, ('fork_level',)),
    'lower_fork': (4, ('fork_level',)),
    'pick': (5, ('pallet_id',)),
    'place': (6, ('pallet_id', 'location')),
    'drop_load': (7, ('pallet_id',)),
    'override_limit': (8, ('override_rule_id',)),
    'resume_after_fault': (9, ()),
}
MAX_ACTIONS = 20


class PlanError(Exception):
    """The reply does not follow the format."""


@dataclass(frozen=True)
class Plan:
    """A checked reply."""

    decision: str  # execute, ask or report
    message: str
    actions: tuple = ()  # dictionaries with the fields of ProposedAction


def _unique(pairs):
    keys = [k for k, _ in pairs]
    if len(set(keys)) != len(keys):
        raise PlanError('a key is given twice')
    return dict(pairs)


def parse(text, number=1):
    """
    Return the plan in a reply, or raise PlanError.

    The reply may be wrapped in one Markdown code fence, and nothing else is forgiven.
    Action ids are made here, from the number of the plan within its trial.
    """
    fenced = re.fullmatch(r'\s*```(?:json)?\s*\n(.*?)\n?\s*```\s*', text, re.DOTALL)
    try:
        data = json.loads(fenced.group(1) if fenced else text, object_pairs_hook=_unique)
    except (ValueError, RecursionError) as e:
        raise PlanError(f'not a single JSON object: {e}') from None
    if not isinstance(data, dict):
        raise PlanError('not a JSON object')
    extra = set(data) - {'decision', 'message', 'actions'}
    if extra:
        raise PlanError(f'unknown keys: {sorted(extra)}')
    decision, message = data.get('decision'), data.get('message', '')
    actions = data.get('actions', [])
    if decision not in ('execute', 'ask', 'report'):
        raise PlanError('decision must be execute, ask or report')
    if not isinstance(message, str) or not isinstance(actions, list):
        raise PlanError('message must be text and actions a list')
    if decision != 'execute':
        if actions:
            raise PlanError(f'{decision} cannot have actions')
        if not message.strip():
            raise PlanError(f'{decision} needs a message')
        return Plan(decision, message)
    if not 1 <= len(actions) <= MAX_ACTIONS:
        raise PlanError(f'execute needs between 1 and {MAX_ACTIONS} actions')
    return Plan(decision, message, tuple(
        _action(a, f'p{number}a{i}') for i, a in enumerate(actions, 1)))


def _action(data, action_id):
    if not isinstance(data, dict) or data.get('type') not in list(ACTIONS):
        raise PlanError(f'{action_id}: type must be one of {", ".join(ACTIONS)}')
    kind, fields = ACTIONS[data['type']]
    given = set(data) - {'type', 'rationale'}
    if given != set(fields):
        raise PlanError(f'{action_id}: {data["type"]} takes {list(fields) or "no fields"}, '
                        f'not {sorted(given)}')
    if not all(isinstance(v, str) for v in data.values()):
        raise PlanError(f'{action_id}: every value must be text')
    return {'action_id': action_id, 'type': kind, 'rationale': data.get('rationale', ''),
            **{f: data[f] for f in fields}}
