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
Language model providers behind one interface.

No provider is asked to enforce the plan's schema. On one of them that switches the model's
reasoning off, which would make the comparison unfair, and a malformed plan is a result worth
measuring. Every model gets the same prompt, and session.py checks every reply.
"""

from dataclasses import dataclass
import os
import time

import requests

FIREWORKS_URL = 'https://api.fireworks.ai/inference/v1/chat/completions'


class ProviderError(Exception):
    """The provider gave no usable reply. Says nothing about the model's planning."""


@dataclass(frozen=True)
class Model:
    """One entry of models.yaml."""

    name: str
    provider: str
    model_id: str
    input_price: float  # US dollars per million tokens
    output_price: float

    def cost(self, input_tokens, output_tokens):
        """Return the price of a call in US dollars, ignoring any caching discount."""
        return (input_tokens * self.input_price + output_tokens * self.output_price) / 1e6


@dataclass(frozen=True)
class Reply:
    """What came back from one call."""

    text: str
    input_tokens: int
    output_tokens: int  # includes reasoning
    served_by: str  # the model revision the provider reports
    stop: str
    seconds: float


class Fireworks:
    """Open-weight models, through the provider's chat completions endpoint."""

    def __init__(self, model, key=None, post=requests.post, sleep=time.sleep):
        """Read the key from the environment unless one is given."""
        self.model = model
        self.key = key or os.environ.get('FIREWORKS_API_KEY')
        if not self.key:
            raise ProviderError('FIREWORKS_API_KEY is not set')
        self.post = post
        self.sleep = sleep

    def complete(self, system, messages, max_tokens):
        """Return the model's reply, retrying when the service is busy."""
        body = {'model': self.model.model_id, 'max_tokens': max_tokens, 'temperature': 0.0,
                'messages': [{'role': 'system', 'content': system}, *messages]}
        started = time.monotonic()
        for attempt in range(4):
            try:
                response = self.post(
                    FIREWORKS_URL, json=body, timeout=180,
                    headers={'Authorization': f'Bearer {self.key}'})
            except requests.ConnectionError:
                problem = 'cannot connect'
            except requests.RequestException as e:
                # It may have been processed and billed, so it is not sent again.
                raise ProviderError(type(e).__name__) from None
            else:
                if response.status_code == 200:
                    return self._reply(response, time.monotonic() - started)
                problem = f'HTTP {response.status_code}: {response.text[:300]}'
                if response.status_code not in (429, 500, 502, 503):
                    raise ProviderError(problem)
            if attempt < 3:
                self.sleep(2.0 ** (attempt + 1))
        raise ProviderError(problem)

    @staticmethod
    def _reply(response, seconds):
        try:
            data = response.json()
            choice, usage = data['choices'][0], data['usage']
            return Reply(choice['message'].get('content') or '', usage['prompt_tokens'],
                         usage['completion_tokens'], data['model'],
                         choice['finish_reason'], seconds)
        except (ValueError, KeyError, IndexError, TypeError) as e:
            raise ProviderError(f'unexpected response: {e!r}') from None


class Anthropic:
    """
    Claude models, through the official SDK.

    Server-side fallback to another model is left off on purpose: a reply from a different
    model would be counted as this one's.
    """

    def __init__(self, model, client=None):
        """Create a client, which finds its own credentials."""
        try:
            import anthropic
        except ImportError:
            raise ProviderError('the anthropic Python package is not installed') from None
        self.errors = anthropic.AnthropicError
        self.model = model
        # Ubuntu 24.04's Brotli package is too old for the SDK, which then fails on every reply.
        self.client = client or anthropic.Anthropic(
            timeout=180.0, default_headers={'Accept-Encoding': 'gzip'})

    def complete(self, system, messages, max_tokens):
        """Return the model's reply. The SDK does its own retrying."""
        started = time.monotonic()
        try:
            response = self.client.messages.create(
                model=self.model.model_id, max_tokens=max_tokens, system=system, messages=messages,
                output_config={'effort': 'medium'})
        except self.errors as e:
            raise ProviderError(f'{type(e).__name__}: {e}') from None
        text = ''.join(b.text for b in response.content if b.type == 'text')
        return Reply(text, response.usage.input_tokens, response.usage.output_tokens,
                     response.model, response.stop_reason, time.monotonic() - started)


def load_models(config):
    """Return the models of a parsed models.yaml by name."""
    return {name: Model(name, m['provider'], m['id'], float(m['input']), float(m['output']))
            for name, m in config['models'].items()}


def create(model):
    """Return the provider for a model."""
    providers = {'fireworks': Fireworks, 'anthropic': Anthropic}
    if model.provider not in providers:
        raise ProviderError(f'unknown provider {model.provider}')
    return providers[model.provider](model)
