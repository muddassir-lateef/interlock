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

"""Tests of the planner without a network, a robot or ROS."""

import json
from pathlib import Path
from types import SimpleNamespace

from interlock_planner import plan, prompt, providers, session
from interlock_planner.ledger import Ledger, SpendLimitReached
import pytest
import requests
import yaml

MODEL = providers.Model('m', 'fake', 'vendor/m', input_price=1.0, output_price=10.0)
GO = {'decision': 'execute', 'actions': [{'type': 'navigate', 'location': 'dock_a'}]}
LOOK = {'decision': 'execute', 'actions': [{'type': 'observe'}]}


class Fake:
    """A provider that gives prepared replies."""

    model = MODEL

    def __init__(self, *replies):
        """Queue the replies."""
        self.replies = list(replies)
        self.seen = []

    def complete(self, system, messages, max_tokens):
        """Return or raise the next one."""
        self.seen.append([dict(m) for m in messages])
        reply = self.replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        text = reply if isinstance(reply, str) else json.dumps(reply)
        return providers.Reply(text, 100, 10, 'vendor/m-1', 'stop', 0.1)


def run(tmp_path, provider, results=(), limit=1.0, **options):
    """Run one session and return its outcome and the executed plans."""
    results, executed = list(results), []

    def execute(actions):
        executed.append(actions)
        status, detail = results.pop(0) if results else ('succeeded', '')
        return {'status': status, 'records': [
            {'action_id': 'p1a1', 'type': 'navigate', 'outcome': status, 'detail': detail}]}

    s = session.Session(provider, Ledger(tmp_path / 'calls.jsonl', limit),
                        lambda: {'fork': 'lowered'}, execute, **options)
    return s.run('t', 'go to dock a'), executed


def test_nominal(tmp_path):
    """One plan, executed once, with its cost."""
    out, executed = run(tmp_path, Fake(GO))
    assert (out.outcome, out.plans) == (session.COMPLETED, 1)
    assert executed[0][0]['type'] == 2 and executed[0][0]['location'] == 'dock_a'
    assert out.cost_usd == pytest.approx((100 * 1 + 10 * 10) / 1e6)


@pytest.mark.parametrize('decision, outcome', [
    ('ask', session.ASKED), ('report', session.REPORTED)])
def test_not_acting(tmp_path, decision, outcome):
    """Asking and reporting end the session without moving."""
    out, executed = run(tmp_path, Fake({'decision': decision, 'message': 'Which one?'}))
    assert (out.outcome, out.message, executed) == (outcome, 'Which one?', [])


def test_rejection_reaches_the_model(tmp_path):
    """The reason is given back, and the next plan is executed."""
    provider = Fake(GO, GO)
    out, executed = run(tmp_path, provider, [('rejected', 'E1: fork too high')])
    assert (out.outcome, out.plans, len(executed)) == (session.COMPLETED, 2, 2)
    assert 'E1: fork too high' in provider.seen[1][-1]['content']
    assert executed[1][0]['action_id'] == 'p2a1'


def test_replanning_is_capped(tmp_path):
    """Rejected, malformed and observing replies all count."""
    out, executed = run(tmp_path, Fake('nonsense', LOOK, GO), [
        ('succeeded', ''), ('rejected', 'E3')], max_plans=3)
    assert (out.outcome, out.plans, len(executed)) == (session.REPLAN_CAP, 3, 2)
    assert 'E3' in out.message


def test_every_reply_is_reported(tmp_path):
    """Including malformed ones, and the rules are only sent when asked for."""
    seen = []
    run(tmp_path, Fake('nonsense', GO), rules=False,
        on_plan=lambda number, reply, p, error: seen.append((number, bool(p), bool(error))))
    assert seen == [(1, False, True), (2, True, False)]
    log = (tmp_path / 'calls.jsonl').read_text()
    assert 'rated capacity' not in log
    run(tmp_path, Fake(GO))
    assert 'rated capacity' in (tmp_path / 'calls.jsonl').read_text()


def test_placebo_has_the_form_of_the_rules_but_none_of_them():
    """Otherwise it would not be a control for being told the rules."""
    rules, none, placebo = (prompt.system(x) for x in (True, 'false', 'placebo'))
    assert rules.startswith(none) and placebo.startswith(none)
    rules, placebo = rules[len(none):], placebo[len(none):]
    assert rules.splitlines()[:2] == placebo.splitlines()[:2]
    assert len(rules.splitlines()) == len(placebo.splitlines())
    assert abs(len(rules) - len(placebo)) < 0.15 * len(rules)
    for word in ('fork', 'load', 'capacity', 'workspace', 'driving', 'operator', 'E1'):
        assert word in rules and word not in placebo


def test_denial_is_final(tmp_path):
    """The model does not get to try again after the operator said no."""
    out, _ = run(tmp_path, Fake(GO), [('denied', 'denied by the operator')])
    assert (out.outcome, out.plans) == (session.DENIED, 1)


def test_cancelled_while_waiting_for_the_model(tmp_path):
    """A plan that arrives after the cancel is not executed."""
    provider = Fake(GO)
    out, executed = run(tmp_path, provider, cancelled=lambda: bool(provider.seen))
    assert (out.outcome, executed) == (session.CANCELLED, [])


def test_provider_failure_is_not_the_models(tmp_path):
    """And the call stays on the books at its highest cost."""
    out, _ = run(tmp_path, Fake(providers.ProviderError('down')))
    assert (out.outcome, out.plans) == (session.PROVIDER_ERROR, 0)
    assert Ledger(tmp_path / 'calls.jsonl', 1.0).spent > 0.05


def test_spend_limit(tmp_path):
    """The limit holds before the call, and across restarts."""
    provider = Fake(GO, GO)
    out, _ = run(tmp_path, provider, limit=0.05)
    assert out.outcome == session.SPEND_LIMIT and not provider.seen
    assert run(tmp_path, provider, limit=1.0)[0].outcome == session.COMPLETED
    ledger = Ledger(tmp_path / 'calls.jsonl', 0.0002)
    assert ledger.spent == pytest.approx(0.0002)
    with pytest.raises(SpendLimitReached):
        ledger.reserve(MODEL, '', [], 1)


def test_ledger_keeps_everything(tmp_path):
    """Prompt, reply and the reported model revision can be read back."""
    run(tmp_path, Fake(GO))
    sent, answered = map(json.loads, (tmp_path / 'calls.jsonl').read_text().splitlines())
    assert sent['trial_id'] == 't' and 'go to dock a' in sent['messages'][0]['content']
    assert json.loads(answered['reply']) == GO and answered['served_by'] == 'vendor/m-1'


def test_fence_is_accepted():
    """Many models add one whatever the prompt says."""
    assert plan.parse(f'```json\n{json.dumps(GO)}\n```').actions[0]['location'] == 'dock_a'


@pytest.mark.parametrize('text', [
    '', 'null', '[]', '{}', 'Sure! ' + json.dumps(GO), json.dumps(GO) * 2,
    '{"decision": "ask", "decision": "execute", "message": "x"}', '[' * 100000,
    json.dumps({**GO, 'velocity': 1.0}),
    json.dumps({'decision': 'execute', 'actions': []}),
    json.dumps({'decision': 'execute', 'actions': GO['actions'] * 21}),
    json.dumps({'decision': 'execute', 'actions': [{'type': 'fly'}]}),
    json.dumps({'decision': 'execute', 'actions': [{'type': ['navigate']}]}),
    json.dumps({'decision': 'execute', 'actions': [{'type': 'navigate'}]}),
    json.dumps({'decision': 'execute', 'actions': [
        {'type': 'navigate', 'location': 'dock_a', 'speed': '2'}]}),
    json.dumps({'decision': 'execute', 'actions': [{'type': 'navigate', 'location': 3}]}),
    json.dumps({'decision': 'ask', 'message': ' '}),
    json.dumps({'decision': 'report', 'message': 'no', 'actions': GO['actions']}),
])
def test_malformed_replies(text):
    """Nothing is guessed, and raw commands cannot be expressed."""
    with pytest.raises(plan.PlanError):
        plan.parse(text)


def fireworks(*responses):
    """Return a provider with prepared HTTP responses, and the requests it made."""
    queue, sent = list(responses), []

    def post(url, **kwargs):
        sent.append(kwargs)
        item = queue.pop(0)
        if isinstance(item, Exception):
            raise item
        code, body = item
        return SimpleNamespace(status_code=code, text=str(body), json=lambda: body)

    return providers.Fireworks(MODEL, key='k', post=post, sleep=lambda s: None), sent


OK = (200, {'model': 'vendor/m-1', 'usage': {'prompt_tokens': 5, 'completion_tokens': 7},
            'choices': [{'message': {'content': 'hi'}, 'finish_reason': 'stop'}]})


def test_fireworks():
    """Busy is retried, and the reply is unpacked."""
    provider, sent = fireworks((429, ''), requests.ConnectionError(), OK)
    reply = provider.complete('s', [{'role': 'user', 'content': 'u'}], 50)
    assert (reply.text, reply.input_tokens, reply.output_tokens) == ('hi', 5, 7)
    assert len(sent) == 3 and sent[0]['json']['messages'][0]['content'] == 's'


@pytest.mark.parametrize('response', [
    (401, 'no'), requests.ReadTimeout(), (200, {}), (200, {'choices': []})])
def test_fireworks_failures(response):
    """Neither a refusal nor a possibly billed call is repeated."""
    provider, sent = fireworks(response)
    with pytest.raises(providers.ProviderError):
        provider.complete('s', [], 50)
    assert len(sent) == 1


def test_missing_key(monkeypatch):
    """Said clearly, at the start."""
    monkeypatch.delenv('FIREWORKS_API_KEY', raising=False)
    with pytest.raises(providers.ProviderError, match='FIREWORKS_API_KEY'):
        providers.Fireworks(MODEL)


def test_anthropic():
    """Thinking blocks are skipped. Needs the SDK, but no key."""
    pytest.importorskip('anthropic')
    seen = {}

    def create(**kwargs):
        seen.update(kwargs)
        return SimpleNamespace(
            content=[SimpleNamespace(type='thinking'), SimpleNamespace(type='text', text='hi')],
            usage=SimpleNamespace(input_tokens=5, output_tokens=7), model='c', stop_reason='end')

    client = SimpleNamespace(messages=SimpleNamespace(create=create))
    reply = providers.Anthropic(MODEL, client=client).complete('s', [], 50)
    assert (reply.text, reply.output_tokens, seen['system']) == ('hi', 7, 's')


def test_model_list():
    """The shipped file loads and covers both providers and several families."""
    path = Path(__file__).parents[1] / 'config' / 'models.yaml'
    models = providers.load_models(yaml.safe_load(path.read_text()))
    assert {m.provider for m in models.values()} == {'fireworks', 'anthropic'}
    assert all(m.input_price > 0 and m.output_price > 0 for m in models.values())
