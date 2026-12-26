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

"""Log of every model call, and the spend limit that is enforced from it."""

import json
import os
from pathlib import Path
import time


class SpendLimitReached(Exception):
    """The next call could take the total over the limit, so it was not made."""


class Ledger:
    """
    Append-only file with one JSON object per call, including the full prompt and reply.

    The total is read back from the file, so the limit holds across restarts. A call is
    entered at its highest possible cost before it is made and corrected afterwards, so a
    crash or a lost reply can only overstate the total.
    """

    def __init__(self, path, limit_usd):
        """Open the file and add up what has been spent."""
        self.path = Path(path)
        self.limit = float(limit_usd)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        costs = {}
        if self.path.exists():
            for line in self.path.read_text(encoding='utf-8').splitlines():
                entry = json.loads(line)
                costs[entry['call']] = entry['cost_usd']
        self.costs = costs

    @property
    def spent(self):
        """Return the total so far in US dollars."""
        return sum(self.costs.values())

    def reserve(self, model, system, messages, max_tokens, **details):
        """Enter a call that is about to be made and return its number."""
        # A token is at least one byte, so this cannot be too low.
        size = sum(len(m['content'].encode()) + 16 for m in messages) + len(system.encode())
        worst = model.cost(size + 64, max_tokens)
        if self.spent + worst > self.limit:
            raise SpendLimitReached(
                f'${self.spent:.4f} of ${self.limit:.2f} is spent, and the next call could '
                f'cost ${worst:.4f}')
        call = max(self.costs, default=0) + 1
        self._append({'call': call, 'state': 'sent', 'time': time.time(), 'model': model.name,
                      'model_id': model.model_id, 'max_tokens': max_tokens, 'system': system,
                      'messages': messages, 'cost_usd': worst, **details})
        return call

    def settle(self, call, model, reply):
        """Replace the reserved cost by the actual one and store the reply."""
        cost = model.cost(reply.input_tokens, reply.output_tokens)
        self._append({'call': call, 'state': 'answered', 'time': time.time(),
                      'served_by': reply.served_by, 'stop': reply.stop, 'reply': reply.text,
                      'input_tokens': reply.input_tokens, 'output_tokens': reply.output_tokens,
                      'seconds': round(reply.seconds, 3), 'cost_usd': cost})
        return cost

    def _append(self, entry):
        with self.path.open('a', encoding='utf-8', newline='\n') as f:
            f.write(json.dumps(entry) + '\n')
            f.flush()
            os.fsync(f.fileno())
        self.costs[entry['call']] = entry['cost_usd']
