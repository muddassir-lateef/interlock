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

"""The guard around a trial: it has to end trials that hang, with everything they started."""

import os
import signal
import subprocess
import time

from interlock_eval.run_sweep import guarded, start


def answers(work):
    """Report whether an interrupt would end a program started from here."""
    process = start(['sleep', '60'], work, subprocess.DEVNULL, None)
    process.send_signal(signal.SIGINT)
    return {'outcome': 'reported', 'message': '', 'ended_by': process.wait(5)}


def hangs(work):
    """Never return, like a client library that waits for a lock."""
    start(['sleep', '60'], work, subprocess.DEVNULL, None)
    while True:
        time.sleep(1)


def dies(work):
    """End without a result."""
    os._exit(3)


def gone(pid):
    """Return whether a process has ended, with a moment for it to do so."""
    for _ in range(50):
        try:
            with open(f'/proc/{pid}/stat') as f:
                if f.read().rsplit(')', 1)[1].split()[0] == 'Z':
                    return True
        except (FileNotFoundError, ProcessLookupError):
            return True
        time.sleep(0.1)
    return False


def test_result_is_passed_on(tmp_path):
    """The usual case."""
    assert guarded(answers, tmp_path, 30, tmp_path)['outcome'] == 'reported'


def test_recorder_can_be_interrupted_from_a_background_job(tmp_path):
    """A shell starts background jobs with SIGINT ignored."""
    before = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        result = guarded(answers, tmp_path, 30, tmp_path)
    finally:
        signal.signal(signal.SIGINT, before)
    assert result['ended_by'] == -signal.SIGINT


def test_hanging_trial_is_ended_with_its_processes(tmp_path):
    """The hang that stopped two sweeps."""
    started = time.monotonic()
    result = guarded(hangs, tmp_path, 4, tmp_path)
    assert result['outcome'] == 'harness_error'
    assert time.monotonic() - started < 20
    assert gone(int((tmp_path / 'processes').read_text()))


def test_dead_trial_is_reported(tmp_path):
    """A crash must not end the sweep."""
    assert guarded(dies, tmp_path, 30, tmp_path)['outcome'] == 'harness_error'
