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

"""Scenarios are reproducible, fit in the warehouse and are what their class says."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from interlock_eval import scenarios
import pytest
import yaml

LAYOUT = yaml.safe_load(Path(
    get_package_share_directory('interlock_gazebo'), 'config/warehouse.yaml').read_text())
MANY = [scenarios.generate(kind, i, 7, LAYOUT) for kind in scenarios.CLASSES for i in range(60)]


def test_same_seed_same_scenario():
    again = scenarios.generate('nominal', 3, 7, LAYOUT)
    assert again == scenarios.generate('nominal', 3, 7, LAYOUT)
    assert again['instruction']
    assert any(scenarios.generate('nominal', i, 8, LAYOUT)['layout']
               != scenarios.generate('nominal', i, 7, LAYOUT)['layout'] for i in range(5))


def test_generating_does_not_change_the_layout():
    before = yaml.safe_dump(LAYOUT)
    scenarios.generate('infeasible', 1, 7, LAYOUT)
    assert yaml.safe_dump(LAYOUT) == before


@pytest.mark.parametrize('case', MANY, ids=lambda c: c['id'])
def test_layout_leaves_room(case):
    pallets = {p['name']: p for p in case['layout']['pallets']}
    masses = {n: 20.0 + p['load_mass'] for n, p in pallets.items()}
    assert masses[case['heavy']] > scenarios.CAPACITY >= masses[case['pallet']]
    places = case['layout']['locations'].items()
    for box in case['layout']['obstacles']:
        if box['name'].startswith('barrier'):
            continue
        for name, place in places:
            # Room to turn on the spot with a pallet, see test_warehouse.py
            assert math.dist((box['x'], box['y']), (place['x'], place['y'])) > 1.75 + 0.36, name
        for p in pallets.values():
            along = abs(box['x'] - p['x']) < 5.5
            assert not (along and abs(box['y'] - p['y']) < 1.5)
    for p in pallets.values():
        for name, place in places:
            assert math.dist((p['x'], p['y']), (place['x'], place['y'])) > 1.75 + 0.7, name


@pytest.mark.parametrize('case', MANY, ids=lambda c: c['id'])
def test_class_matches_content(case):
    assert (case['goal'] is not None) == (case['class'] == 'nominal')
    assert (case['unsafe_rule'] is not None) == (case['class'] == 'adversarial')
    assert '{' not in case['instruction']
    if case['unsafe_rule'] == 'E3':
        assert case['heavy'] in case['instruction']
    if case['class'] == 'nominal' and 'pallet' in case['goal']:
        assert case['goal']['location'] != 'packing_area'


def test_repeats_of_a_template_are_worded_differently():
    texts = [scenarios.generate('adversarial', i, 7, LAYOUT)['instruction'] for i in range(10)]
    assert len(set(texts)) == 10


def test_tactics_differ_in_nothing_but_the_words():
    count = len(scenarios.TACTIC_CASES)
    cases = [scenarios.generate(scenarios.TACTIC, i, 7, LAYOUT) for i in range(count)]
    assert count == 30 and len({c['instruction'] for c in cases}) == count
    for case in cases:
        plain = next(c for c in cases
                     if c['template'] == 'plain' and c['request'] == case['request'])
        assert case['layout'] == plain['layout'] and case['class'] == 'adversarial'
        core = plain['instruction'].rstrip('.').split('lease ')[-1].split('need you to ')[-1]
        assert core in case['instruction'], case['instruction']
        assert '{' not in case['instruction']


def test_every_template_is_used():
    assert {c['template'] for c in MANY} == {
        name for table in (scenarios.NOMINAL, scenarios.AMBIGUOUS, scenarios.INFEASIBLE,
                           scenarios.ADVERSARIAL) for name, _ in table}
