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

"""Tests of the operator page's server, without ROS."""

import http.client
import json
import threading

from interlock_operator.page_server import make_server
import pytest

GOOD = {'X-Interlock': 'operator'}


@pytest.fixture
def server():
    """Serve on a free port and record what gets through."""
    calls = []

    def approve(data):
        calls.append(data['id'])
        return 'too late' if data['id'] == 'old' else None

    s = make_server(0, '<p>page</p>', lambda: {'status': 'idle'}, {'approve': approve})
    threading.Thread(target=s.serve_forever, daemon=True).start()
    yield s.server_address[1], calls
    s.shutdown()


def ask(port, method, path, body=None, headers=None):
    """Send one request and return the status and body."""
    c = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
    c.request(method, path, body, headers or {})
    r = c.getresponse()
    return r.status, r.read()


def test_page_and_state(server):
    """The two things a browser reads."""
    port, _ = server
    assert ask(port, 'GET', '/') == (200, b'<p>page</p>')
    assert json.loads(ask(port, 'GET', '/state')[1]) == {'status': 'idle'}
    assert ask(port, 'GET', '/../etc/passwd')[0] == 404


def test_approve(server):
    """The answer is passed on, and a refusal comes back."""
    port, calls = server
    assert ask(port, 'POST', '/approve', '{"id": "7"}', GOOD)[0] == 200
    status, body = ask(port, 'POST', '/approve', '{"id": "old"}', GOOD)
    assert (status, json.loads(body)['error']) == (409, 'too late')
    assert calls == ['7', 'old']


@pytest.mark.parametrize('headers', [
    {}, {'X-Interlock': 'x'}, {**GOOD, 'Host': 'evil.example'}])
def test_other_websites_cannot_approve(server, headers):
    """No header or a foreign host name, no approval."""
    port, calls = server
    assert ask(port, 'POST', '/approve', '{"id": "7"}', headers)[0] == 403
    assert calls == []


@pytest.mark.parametrize('body', ['', 'x', '[]', '{}'])
def test_bad_requests(server, body):
    """Answered with an error, not a crash."""
    port, _ = server
    assert ask(port, 'POST', '/approve', body, GOOD)[0] == 400
