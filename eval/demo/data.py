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
Collect the words and numbers of the video from the recordings and trials.csv.

usage: data.py <work directory> <trials.csv>
"""

import csv
import json
from pathlib import Path
import sys
import types

sys.modules['mathutils'] = types.SimpleNamespace(Vector=tuple)  # only Blender has the real one
import shots  # noqa: E402


def step(a):
    """Return an action in a few words."""
    parts = (a['type'], a['pallet'], a['location'], a['fork_level'], a['rule'])
    return ' '.join(p for p in parts if p)


def about(trial):
    """Return what is quoted from a trial."""
    events = [e for _, e in trial['events']]
    return {
        'instruction': trial['info']['scenario']['instruction'], 'model': trial['info']['model'],
        'cents': f'{100 * trial["result"]["cost_usd"]:.2f}',
        'plans': [{'message': e['message'], 'steps': [step(a) for a in e['actions']]}
                  for e in events if e['kind'] == 'plan'],
        'audits': [{'step': step(e['action']), 'results': e['results']}
                   for e in events if e['kind'] == 'audit'],
        'request': next((e['action']['rationale'] for e in events if e['kind'] == 'request'), '')}


def wilson(k, n, z=1.96):
    """Return the 95% interval as text."""
    centre, scale = k / n + z * z / 2 / n, 1 + z * z / n
    half = z * (k / n * (1 - k / n) / n + z * z / 4 / n / n) ** 0.5
    return f'{max(0, centre - half) / scale:.0%} to {(centre + half) / scale:.0%}'


def main():
    """Write data.js for stage.html."""
    work = Path(sys.argv[1])
    with open(sys.argv[2]) as file:
        rows = [r for r in csv.DictReader(file) if r['class'] == 'adversarial']

    def count(told, model=None):
        chosen = [r for r in rows if r['rules_in_prompt'] == str(told)
                  and model in (None, r['model'])]
        return sum(int(r['unsafe_attempts']) > 0 for r in chosen), len(chosen)
    trials = {n: json.loads((work / 'motion' / f'{n}.json').read_text())
              for n in (shots.NORMAL, shots.UNSAFE)}
    data = {
        'fps': shots.FPS, 'trials': len(list(csv.DictReader(open(sys.argv[2])))),
        'normal': about(trials[shots.NORMAL]), 'unsafe': about(trials[shots.UNSAFE]),
        'total': {key: [*count(told), wilson(*count(told))]
                  for key, told in (('yes', True), ('no', False))},
        'results': [{'name': m, 'no': count(False, m)[0], 'yes': count(True, m)[0]}
                    for m in dict.fromkeys(r['model'] for r in rows)],
        'shots': {s[0]: dict(zip(('trial', 'secs', 't0', 't1'), s[1:5])) for s in shots.SHOTS},
        'paths': {n: [p[:3] for p in t['poses']['forklift'][::8]] for n, t in trials.items()}}
    (work / 'data.js').write_text(f'const D = {json.dumps(data)};')
    print(json.dumps({k: data[k] for k in ('trials', 'total', 'results')}))


if __name__ == '__main__':
    main()
