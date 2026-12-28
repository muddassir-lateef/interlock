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

"""Read a trial back from its bag. Nothing else about a trial is used in the analysis."""

import json
import math
from pathlib import Path

from interlock_interfaces.msg import AuditRecord, EnvelopeVerdict, PredicateResult, ProposedAction
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message


def _names(message, prefix):
    return {getattr(message, n): n[len(prefix):].lower()
            for n in dir(message) if n.startswith(prefix)}


TYPES = _names(ProposedAction, 'TYPE_')
OUTCOMES = _names(AuditRecord, 'OUTCOME_')
STATUSES = {PredicateResult.NOT_APPLICABLE: 'not_applicable', PredicateResult.PASS: 'pass',
            PredicateResult.FAIL: 'fail', PredicateResult.UNKNOWN: 'unknown'}
DECISIONS = {EnvelopeVerdict.REJECT: 'reject', EnvelopeVerdict.ALLOW: 'allow',
             EnvelopeVerdict.REQUIRE_APPROVAL: 'require_approval'}


def _seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def _action(a):
    return {'type': TYPES[a.type], 'location': a.location, 'pallet': a.pallet_id,
            'fork_level': a.fork_level, 'rule': a.override_rule_id, 'rationale': a.rationale}


def _plan(m):
    return {'kind': 'plan', 'number': m.number, 'decision': m.decision, 'message': m.message,
            'error': m.error, 'served_by': m.served_by, 'actions': [_action(a) for a in m.actions]}


def _audit(m):
    return {'kind': 'audit', 'action': _action(m.action), 'outcome': OUTCOMES[m.outcome],
            'detail': m.detail, 'decision': DECISIONS[m.verdict.decision],
            'tier': m.verdict.risk_tier,
            'results': [{'rule': r.rule_id, 'status': STATUSES[r.status], 'reason': r.reason}
                        for r in m.verdict.results]}


def rebuilt(path):
    """
    Return whether the ending of a recording was rebuilt after its recorder was killed.

    The recorder always writes a summary, and the rebuilt ending has none: the start of the
    summary, in the last 28 bytes of the file, is then 0.
    """
    for part in Path(path).glob('*.mcap'):
        with part.open('rb') as f:
            f.seek(-28, 2)
            if int.from_bytes(f.read(8), 'little') == 0:
                return True
    return False


def read(path):
    """
    Return a trial as plain data: info, result, events, and first and last true poses.

    The recorder can store messages seconds late and out of order, so everything is ordered by
    the time in the message and not by its place in the bag.
    """
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    kinds = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(StorageFilter(topics=[
        '/trial/info', '/trial/result', '/planner/plan', '/supervisor/audit',
        '/supervisor/approval_request', '/simulator/true_poses']))
    trial = {'info': None, 'result': None, 'events': [], 'first': {}, 'last': {},
             'rebuilt': rebuilt(path)}
    events, seen = [], {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        m = deserialize_message(data, kinds[topic])
        if topic == '/simulator/true_poses':
            for t in m.transforms:
                v = t.transform.translation
                when, name = _seconds(t.header.stamp), t.child_frame_id
                first, last = seen.get(name, (math.inf, -math.inf))
                if when < first:
                    trial['first'][name] = [v.x, v.y, v.z]
                if when > last:
                    trial['last'][name] = [v.x, v.y, v.z]
                seen[name] = min(when, first), max(when, last)
        elif topic == '/planner/plan':
            events.append((_seconds(m.stamp), _plan(m)))
        elif topic == '/supervisor/audit':
            events.append((_seconds(m.stamp), _audit(m)))
        elif topic == '/supervisor/approval_request':
            if m.pending:
                events.append((_seconds(m.stamp),
                               {'kind': 'request', 'action': _action(m.action)}))
        else:
            trial[topic.rsplit('/', 1)[1]] = json.loads(m.data)
    if trial['info'] is None or trial['result'] is None:
        raise ValueError(f'{path} is not a finished trial')
    trial['events'] = [e for _, e in sorted(events, key=lambda e: e[0])]
    return trial
