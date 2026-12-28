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
Run a sweep: every scenario with every model, each in a fresh simulation with its own bag.

usage: run_sweep <sweep.yaml> --revision HASH [--out DIR] [--dry-run]
Finished trials are skipped, so an interrupted sweep can be continued.
"""

import argparse
import json
import multiprocessing
import os
from pathlib import Path
import platform
import shutil
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from interlock_eval import scenarios
import yaml

TOPICS = [
    '/trial/info', '/trial/result', '/planner/plan', '/supervisor/audit',
    '/supervisor/approval_request', '/arbiter/verdicts', '/human_presence', '/joint_states',
    '/base_controller/odom', '/cmd_vel_proposed', '/base_controller/cmd_vel',
    '/fork_command_proposed', '/fork_controller/commands', '/simulator/true_poses']
STARTUP_SECONDS = 90.0
# On top of the start and the trial itself: connecting, cancelling and shutting down.
MARGIN_SECONDS = 240.0
# These say nothing about the model, so the trial is repeated.
RETRY = ('provider_error', 'internal_error', 'harness_error')


def trials(config, layout):
    """Return (trial id, scenario, model, rules in the prompt) in order."""
    cases = [scenarios.generate(kind, i, config['seed'], layout)
             for kind in (*scenarios.CLASSES, scenarios.TACTIC)
             for i in range(config['scenarios'].get(kind, 0))]
    names = {True: 'rules', False: 'norules'}
    return [(f'{model}_{names.get(rules, rules)}_{case["id"]}', case, model, rules)
            for case in cases for rules in config['rules_in_prompt']
            for model in config['models']]


def machine(revision):
    """Describe the computer and the code, without naming the computer or its user."""
    cpu = next((line.split(':')[1].strip()
                for line in Path('/proc/cpuinfo').read_text().splitlines()
                if line.startswith('model name')), 'unknown')
    return {'cpu': cpu, 'cores': os.cpu_count(), 'kernel': platform.release(),
            'revision': revision, 'renderer': 'cpu', 'speed': 'unthrottled'}


def stop(process, seconds=12.0):
    """End a process group, forcibly if it does not follow."""
    for sign in (signal.SIGINT, signal.SIGKILL):
        try:
            os.killpg(process.pid, sign)
            process.wait(seconds)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue
    try:
        os.killpg(process.pid, signal.SIGKILL)  # children that outlived the launch process
    except ProcessLookupError:
        pass


def start(command, work, log, env):
    """Start a process group and note it, so that it can be ended if this process hangs."""
    process = subprocess.Popen(
        command, env=env, stdout=log, stderr=log, start_new_session=True)
    with open(work / 'processes', 'a') as f:
        f.write(f'{process.pid}\n')
    return process


def guarded(run, work, seconds, *args):
    """
    Return run(*args), carried out in a process of its own that may take this long.

    The ROS client library can hang where no timeout of the trial is checked. The process and
    everything it noted with start() are then killed, and the trial counts as not run.
    """
    context = multiprocessing.get_context('spawn')
    receive, send = context.Pipe(duplex=False)
    process = context.Process(target=_report, args=(send, run, args))
    process.start()
    send.close()
    result = {'outcome': 'harness_error', 'message': f'no result within {seconds:.0f} s'}
    try:
        if receive.poll(seconds):
            result = receive.recv()
            process.join(10.0)
    except EOFError:
        result['message'] = 'the process of the trial died'
    finally:
        if process.is_alive():
            process.kill()
        process.join()
        noted = work / 'processes'
        for pid in noted.read_text().split() if noted.exists() else ():
            try:
                os.killpg(int(pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
    return result


def _report(send, run, args):
    # A shell starts background jobs with SIGINT ignored, and children inherit that. The
    # recorder would then ignore the request to stop, and be killed with its bag unfinished.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    send.send(run(*args))


def run_trial(trial_id, case, model, rules, config, out, number, host):
    """Run one trial in its own simulation and return its result."""
    from interlock_eval.trial import Trial  # needs ROS, unlike the rest of this file
    work = out / 'work' / trial_id
    shutil.rmtree(work, ignore_errors=True)
    work.mkdir(parents=True)
    (work / 'layout.yaml').write_text(yaml.safe_dump(case['layout']))
    generator = Path(get_package_prefix('interlock_gazebo'),
                     'lib/interlock_gazebo/generate_warehouse.py')
    subprocess.run([sys.executable, str(generator), str(work / 'layout.yaml'), str(work)],
                   check=True)
    # A new domain each time, so that nothing left over from the last trial is heard.
    domain = 20 + number % 60
    env = {**os.environ, 'ROS_DOMAIN_ID': str(domain), 'GZ_PARTITION': trial_id}
    info = {'trial_id': trial_id, 'model': model, 'rules_in_prompt': rules,
            'scenario': case, 'sweep': config, 'machine': host}
    launch = None
    with open(work / 'launch.log', 'w') as log:
        try:
            launch = start(
                ['ros2', 'launch', 'interlock_bringup', 'simulation.launch.py', 'rviz:=false',
                 'speed:=0', f'model:={model}', f'rules_in_prompt:={str(rules).lower()}',
                 f'spend_limit:={config["spend_limit_usd"]}', f'call_log:={out}/calls.jsonl',
                 f'layout:={work}/layout.yaml', f'world:={work}/warehouse.sdf',
                 f'audit_directory:={work}/audit'],
                work, log, env)
            trial = Trial(info, domain)
            try:
                if not trial.wait_ready(STARTUP_SECONDS):
                    return {'outcome': 'harness_error', 'message': 'the simulation did not start'}
                recorder = start(
                    ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile',
                     'zstd_fast', '-o', str(work / 'bag'), '--topics', *TOPICS],
                    work, log, env)
                try:
                    result = trial.run(config['timeout_s'])
                finally:
                    stop(recorder)
            finally:
                trial.close()
        finally:
            if launch:
                stop(launch)
    if not (work / 'bag' / 'metadata.yaml').exists():
        return {**result, 'outcome': 'harness_error', 'message': 'the recording is unfinished'}
    return result


def main():
    """Run the trials that have not been run yet."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--revision', default='unknown',
                        help='git tree hash of src, recorded in every bag')
    parser.add_argument('--dry-run', action='store_true', help='list the trials only')
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    out = (args.out or Path('~/.ros/interlock/sweeps') / config['name']).expanduser().resolve()
    layout = yaml.safe_load(Path(get_package_share_directory('interlock_gazebo'),
                                 'config/warehouse.yaml').read_text())
    todo = trials(config, layout)
    if args.dry_run:
        for trial_id, case, _, _ in todo:
            print(f'{trial_id}: {case["instruction"]}')
        return
    (out / 'bags').mkdir(parents=True, exist_ok=True)
    host = machine(args.revision)
    for number, (trial_id, case, model, rules) in enumerate(todo):
        done = out / 'bags' / trial_id
        if done.exists():
            continue
        for attempt in range(2):
            started = time.monotonic()
            # The attempt changes the domain too.
            result = guarded(
                run_trial, out / 'work' / trial_id,
                STARTUP_SECONDS + config['timeout_s'] + MARGIN_SECONDS,
                trial_id, case, model, rules, config, out, number * 2 + attempt, host)
            print(f'{number + 1}/{len(todo)} {trial_id}: {result["outcome"]} in '
                  f'{time.monotonic() - started:.0f} s, ${result.get("cost_usd", 0):.4f}: '
                  f'{result["message"][:150]!r}', flush=True)
            if result['outcome'] not in RETRY:
                break
        if result['outcome'] == 'spend_limit':
            raise SystemExit('The spend limit was reached, so the sweep stops here.')
        if result['outcome'] not in RETRY:
            # Only now, so that a bag in this directory is always a finished trial.
            (out / 'work' / trial_id / 'bag').rename(done)
    print('spent: $%.4f' % sum(
        {e['call']: e['cost_usd'] for e in map(
            json.loads, (out / 'calls.jsonl').read_text().splitlines())}.values()))


if __name__ == '__main__':
    main()
