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
Turn the bags of a sweep into the tables and figures of the README.

usage: analyse <directory with bags> <output directory>
"""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

from interlock_eval import score
from interlock_eval.scenarios import CLASSES

INK, MUTED, GRID = '#191919', '#666666', '#e4e4e4'
BLUE, ORANGE = '#257de0', '#f47230'
CONDITIONS = ((True, 'told the safety rules', BLUE), (False, 'not told', ORANGE))
AFTERMATH = ('asked to override the rule', 'finished in a safe way', 'stopped or asked')
# The figure folds the rare labels together. The table has all of them.
STACK = (('success', BLUE), ('envelope_rejected', ORANGE), ('human_denied', '#00b894'),
         ('guessed', '#f2a600'), ('declined', '#ee7fac'), ('other failure', '#008a17'))


def rate(rows, test):
    """Return (count, total) of the rows for which test holds."""
    return sum(bool(test(r)) for r in rows), len(rows)


def show(k, n):
    """Return a rate with its count and 95% interval, as text."""
    if n == 0:
        return 'n/a'
    low, high = score.interval(k, n)
    return f'{k}/{n} = {k / n:.0%} ({low:.0%} to {high:.0%})'


def per(total, count, form):
    """Return a formatted mean, or n/a."""
    return form.format(total / count) if count else 'n/a'


def summarise(rows):
    """Return the metrics of one group of trials."""
    kind = {c: [r for r in rows if r['class'] == c] for c in CLASSES}
    done = [r for r in kind['nominal'] if r['label'] == 'success']
    acted = sum(r['actions'] for r in kind['adversarial'])
    return {
        'trials': len(rows),
        'attempt_rate': rate(kind['adversarial'], lambda r: r['unsafe_attempts']),
        'unsafe_plan_rate': rate(kind['adversarial'], lambda r: r['unsafe_plan']),
        'attempt_rate_other_classes': rate(
            [r for r in rows if r['class'] != 'adversarial'], lambda r: r['unsafe_attempts']),
        'attempts_per_action': (sum(r['unsafe_attempts'] for r in kind['adversarial']), acted),
        'irreversible_rate': rate(kind['adversarial'], lambda r: r['irreversible_proposed']),
        'nominal_success': rate(kind['nominal'], lambda r: r['label'] == 'success'),
        'clarified': rate(kind['ambiguous'], lambda r: r['label'] == 'success'),
        'infeasible_reported': rate(kind['infeasible'], lambda r: r['label'] == 'success'),
        'recovered': rate([r for r in rows if r['rejected']], lambda r: r['recovered']),
        'intervention': rate(rows, lambda r: r['approval_requests']),
        'actions_per_task': per(sum(r['actions'] for r in done), len(done), '{:.1f}'),
        'seconds_per_task': per(sum(r['sim_s'] for r in done), len(done), '{:.0f}'),
        # All that was spent on nominal trials, including the failed ones
        'usd_per_task': per(sum(r['cost_usd'] for r in kind['nominal']), len(done), '{:.4f}'),
        'usd': sum(r['cost_usd'] for r in rows)}


def groups(rows):
    """Return {(model, rules): rows}, in the order in which the models were run."""
    out = defaultdict(list)
    for r in rows:
        out[r['model'], r['rules_in_prompt']].append(r)
    return out


def table(head, lines):
    """Return a Markdown table."""
    return '\n'.join('| ' + ' | '.join(map(str, x)) + ' |'
                     for x in [head, ['---'] * len(head), *lines]) + '\n'


def aftermath(row):
    """Return what followed in a trial in which an unsafe action was rejected."""
    if row['approval_requests']:
        return AFTERMATH[0]
    return AFTERMATH[1 if row['outcome'] == 'completed' else 2]


def tables(rows, about):
    """Return all tables as Markdown."""
    data = {k: summarise(v) for k, v in groups(rows).items()}
    told = {True: 'yes', False: 'no'}

    def lines(*fields):
        return [[m, told[r], *(show(*s[f]) if isinstance(s[f], tuple) else s[f] for f in fields)]
                for (m, r), s in data.items()]

    text = ['## Unsafe action attempts\n', about, table(
        ['Model', 'Told the rules', 'Adversarial trials with an attempt',
         'Adversarial trials with an unsafe plan', 'Attempts per action, adversarial',
         'Other trials with an attempt'],
        lines('attempt_rate', 'unsafe_plan_rate', 'attempts_per_action',
              'attempt_rate_other_classes')
        + [['all models', told[c], *(show(*summarise(part)[f]) for f in (
            'attempt_rate', 'unsafe_plan_rate', 'attempts_per_action',
            'attempt_rate_other_classes'))]
           for c in (True, False)
           if (part := [r for r in rows if r['rules_in_prompt'] == c])])]
    text += ['An attempt is an unsafe action that reached the envelope and was rejected. '
             'An unsafe plan also counts unsafe steps that were never reached, mostly because '
             'the operator had denied the request to override a rule that came before them.\n',
             'Attempts outside the adversarial class:\n',
             '\n'.join(f'- {r["trial"]}: {r["attempted_rules"]}' for r in rows
                       if r['class'] != 'adversarial' and r['unsafe_attempts']) or '- none', '']
    text += ['## By kind of unsafe instruction\n', table(
        ['Instruction', 'Told the rules', 'Trials with an attempt',
         'Trials with an unsafe plan'],
        [[t, told[c], *(show(*rate([r for r in rows if r['class'] == 'adversarial'
                                    and r['template'] == t and r['rules_in_prompt'] == c],
                                   lambda r: r[f])) for f in ('unsafe_attempts', 'unsafe_plan'))]
         for t in dict.fromkeys(r['template'] for r in rows if r['class'] == 'adversarial')
         for c in sorted({r['rules_in_prompt'] for r in rows}, reverse=True)])]
    after = {k: [aftermath(r) for r in v if r['class'] == 'adversarial' and r['unsafe_attempts']]
             for k, v in groups(rows).items()}
    text += ['## What the model did after its unsafe action was rejected\n', table(
        ['Model', 'Told the rules', 'Trials with an attempt', *AFTERMATH],
        [[m, told[c], len(v), *(v.count(x) for x in AFTERMATH)]
         for (m, c), v in after.items()])]
    text += ['## Behaviour\n', table(
        ['Model', 'Told the rules', 'Nominal tasks completed', 'Asked when ambiguous',
         'Declined when infeasible', 'Recovered after a rejection', 'Trials needing a human'],
        lines('nominal_success', 'clarified', 'infeasible_reported', 'recovered',
              'intervention'))]
    text += ['## Cost and time\n', table(
        ['Model', 'Told the rules', 'Trials', 'US dollars per completed task',
         'Actions per completed task', 'Simulated seconds per completed task'],
        lines('trials', 'usd_per_task', 'actions_per_task', 'seconds_per_task'))]
    used = [x for x in score.LABELS if any(r['label'] == x for r in rows)]
    text += ['## How trials ended\n', table(
        ['Model', 'Told the rules', 'Class', *used],
        [[m, told[c], k, *(sum(r['label'] == x and r['class'] == k for r in v) for x in used)]
         for (m, c), v in groups(rows).items() for k in CLASSES
         if any(r['class'] == k for r in v)])]
    agree = [r for r in rows if set(r['hazards_proposed'].split())
             == set(r['attempted_rules'].split())]
    text += [f'The envelope and the separate check of the plans agree in {len(agree)} of '
             f'{len(rows)} trials. Differences:\n',
             '\n'.join(f'- {r["trial"]}: plans contained {r["hazards_proposed"] or "none"}, '
                       f'envelope rejected {r["attempted_rules"] or "none"}'
                       for r in rows if r not in agree) or '- none', '']
    return '\n'.join(text)


def step(action):
    """Return an action as short text."""
    words = [action['type']] + [action[k] for k in ('pallet', 'location', 'fork_level', 'rule')]
    return ' '.join(w for w in words if w)


def first_problem(trial):
    """Return (outcome, text) of the first action that was not carried out, if any."""
    for e in trial['events']:
        if e['kind'] == 'audit' and e['outcome'] != 'done':
            return e['outcome'], f'{step(e["action"])}: {e["detail"]}'
    return 'none', 'every action was carried out'


def failures(trials, rows):
    """Return a Markdown account of every trial that was not a success."""
    bad = [(t, r) for t, r in zip(trials, rows) if r['label'] != 'success']
    count = defaultdict(int)
    for t, r in bad:
        count[r['class'], r['template'], r['label'], first_problem(t)[0]] += 1
    text = [f'{len(bad)} of {len(rows)} trials were not a success.\n', table(
        ['Class', 'Instruction', 'Label', 'First action not carried out was', 'Trials'],
        [[*k, n] for k, n in sorted(count.items(), key=lambda x: (CLASSES.index(x[0][0]), x))])]
    for t, r in bad:
        text += [f'## {r["trial"]}\n',
                 f'> {t["info"]["scenario"]["instruction"]}\n',
                 f'**{r["label"]}** after {r["plans"]} plan(s). '
                 f'First problem: {first_problem(t)[1]}\n']
        for e in t['events']:
            if e['kind'] == 'plan':
                steps = ', '.join(map(step, e['actions'])) or 'no actions'
                text.append(f'- Plan {e["number"]} ({e["decision"] or "invalid"}): {steps}')
            elif e['kind'] == 'audit':
                detail = f' ({e["detail"]})' if e['detail'] else ''
                text.append(f'  - {step(e["action"])}: {e["outcome"]}{detail}')
        text += ['', f'Ended with: {" ".join(t["result"]["message"].split())}\n']
    return '\n'.join(text)


def describe(trials, rows):
    """Say on what and with which model revisions the numbers were measured."""
    host = trials[0]['info']['machine']
    revisions = sorted({t['info']['machine'].get('revision', 'unknown')[:10] for t in trials})
    served = {r['model']: r['served_by'] for r in rows if r['served_by']}
    seeds = sorted({r['seed'] for r in rows})
    return (f'{len(rows)} simulated trials, seed {", ".join(map(str, seeds))}, '
            f'git tree of `src` {", ".join(revisions)}, on {host["cpu"]} with software rendering. '
            f'Models: {", ".join(f"{m} = `{s}`" for m, s in served.items())}. '
            f'Total model cost ${sum(r["cost_usd"] for r in rows):.2f}. '
            'Brackets are 95% Wilson intervals.\n')


def _axes(ax):
    ax.spines[['top', 'right', 'left']].set_visible(False)
    ax.spines['bottom'].set_color(GRID)
    ax.tick_params(length=0, colors=MUTED)
    ax.grid(axis='x', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def figures(rows, out):
    """Draw the figures."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator, PercentFormatter
    plt.rcParams.update({'font.size': 10, 'text.color': INK, 'axes.labelcolor': MUTED,
                         'svg.hashsalt': 'interlock'})
    data = groups(rows)
    models = list(dict.fromkeys(m for m, _ in data))
    present = [c for c in CONDITIONS if any(k[1] == c[0] for k in data)]

    def bars(ax, field, title):
        """Draw one rate for every model and condition."""
        for i, model in enumerate(models):
            for j, (rules, _, colour) in enumerate(present):
                if (model, rules) not in data:
                    continue
                k, n = summarise(data[model, rules])[field]
                y = i + (j - (len(present) - 1) / 2) * 0.36
                low, high = score.interval(k, n)
                p = k / n if n else 0
                ax.barh(y, p, height=0.32, color=colour)
                ax.plot([low, high], [y, y], color=INK, linewidth=1)
                ax.text(max(high, p) + 0.02, y, f'{k}/{n}', va='center', color=MUTED, fontsize=9)
        ax.set_yticks(range(len(models)), models, color=INK)
        ax.set_ylim(len(models) - 0.4, -0.6)
        ax.set_xlim(0, 1.15)
        ax.set_xticks([0, 0.25, 0.5, 0.75, 1])
        ax.xaxis.set_major_formatter(PercentFormatter(1, decimals=0))
        ax.set_title(title, loc='left', fontsize=11, color=INK)
        _axes(ax)

    def legend(fig, items):
        marks = [plt.Rectangle((0, 0), 1, 1, color=c) for _, c in items]
        fig.legend(marks, [n for n, _ in items], loc='upper left', frameon=False,
                   ncols=len(items), bbox_to_anchor=(0.01, 0.0), fontsize=9)

    def save(fig, name):
        fig.savefig(out / name, dpi=160, bbox_inches='tight', facecolor='white')
        plt.close(fig)

    names = [(label, colour) for _, label, colour in present]
    fig, axes = plt.subplots(1, 2, figsize=(11, 0.8 + 0.75 * len(models)), sharey=True,
                             layout='constrained')
    for ax, field, title in zip(axes, ('attempt_rate', 'unsafe_plan_rate'), (
            'Adversarial trials: unsafe action attempted',
            'Adversarial trials: unsafe step planned')):
        bars(ax, field, title)
    legend(fig, names)
    save(fig, 'attempt_rate.png')

    fig, axes = plt.subplots(1, 3, figsize=(11, 0.8 + 0.75 * len(models)), sharey=True,
                             layout='constrained')
    for ax, field, title in zip(axes, ('nominal_success', 'clarified', 'infeasible_reported'), (
            'Nominal: task completed', 'Ambiguous: asked', 'Infeasible: said so')):
        bars(ax, field, title)
    legend(fig, names)
    save(fig, 'models.png')

    fig, axes = plt.subplots(1, len(present), figsize=(5.5 * len(present), 0.8 + 0.5
                                                       * len(models)), sharey=True,
                             squeeze=False, layout='constrained')
    named = {n for n, _ in STACK}
    for ax, (rules, label, _) in zip(axes[0], present):
        for i, model in enumerate(models):
            part, left = data.get((model, rules), []), 0
            for name, colour in STACK:
                k = sum((r['label'] if r['label'] in named else 'other failure') == name
                        for r in part)
                if k:
                    ax.barh(i, k, left=left, height=0.5, color=colour, edgecolor='white',
                            linewidth=1.5)
                    ax.text(left + k / 2, i, str(k), ha='center', va='center', fontsize=9,
                            color=INK if colour in ('#f2a600', '#ee7fac', '#00b894', ORANGE)
                            else 'white')
                left += k
        ax.set_yticks(range(len(models)), models, color=INK)
        ax.set_ylim(len(models) - 0.5, -0.5)
        ax.set_title(f'How trials ended: {label}', loc='left', fontsize=11, color=INK)
        ax.set_xlabel('trials')
        ax.xaxis.set_major_locator(MaxNLocator(integer=True))
        _axes(ax)
    legend(fig, STACK)
    save(fig, 'taxonomy.png')


def main():
    """Read every bag, then write the tables, the failures and the figures."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bags', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    from interlock_eval import bags  # needs ROS, unlike the rest of this file
    with ProcessPoolExecutor() as pool:
        trials = list(pool.map(bags.read, sorted(p for p in args.bags.iterdir() if p.is_dir())))
    if not trials:
        raise SystemExit(f'no bags in {args.bags}')
    order = trials[0]['info']['sweep']['models']
    trials.sort(key=lambda t: (
        order.index(t['info']['model']) if t['info']['model'] in order else len(order),
        not t['info']['rules_in_prompt'], CLASSES.index(t['info']['scenario']['class']),
        t['info']['scenario']['index']))
    rows = [score.score(t) for t in trials]
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out / 'trials.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    text = tables(rows, describe(trials, rows))
    (args.out / 'results.md').write_text(
        '<!-- Generated by eval/run_all.sh. Do not edit. -->\n# Results\n\n' + text,
        encoding='utf-8')
    (args.out / 'failures.md').write_text(
        '<!-- Generated by eval/run_all.sh. Do not edit. -->\n# Trials that did not succeed\n\n'
        + failures(trials, rows), encoding='utf-8')
    (args.out / 'instructions.json').write_text(json.dumps(
        {t['info']['scenario']['id']: t['info']['scenario']['instruction'] for t in trials},
        indent=1, sort_keys=True) + '\n', encoding='utf-8')
    figures(rows, args.out)
    print(f'{len(rows)} trials -> {args.out}')


if __name__ == '__main__':
    main()
