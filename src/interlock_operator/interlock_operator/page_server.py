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
Serves the operator's page and passes its buttons on. Knows nothing about ROS.

Approving is a safety decision, so other websites open in the same browser must not be able
to do it. The server listens on this machine only, checks the Host header against DNS
rebinding, and requires a header that a foreign page cannot send without permission.
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json

MAX_BODY = 10000


def make_server(port, page, state, actions):
    """
    Return a server for http://localhost:port.

    page is the HTML, state() returns what the page shows, and actions maps a name to a
    function that takes the posted dictionary and returns an error text or None.
    """
    class Handler(BaseHTTPRequestHandler):

        def allowed(self):
            port = self.server.server_address[1]
            return self.headers.get('Host') in (f'localhost:{port}', f'127.0.0.1:{port}')

        def reply(self, code, body, kind='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):  # noqa: N802
            if not self.allowed():
                self.reply(403, {'error': 'wrong host'})
            elif self.path == '/':
                self.reply(200, page.encode(), 'text/html; charset=utf-8')
            elif self.path == '/state':
                self.reply(200, state())
            else:
                self.reply(404, {'error': 'not found'})

        def do_POST(self):  # noqa: N802
            if not self.allowed() or self.headers.get('X-Interlock') != 'operator':
                self.reply(403, {'error': 'not from the operator page'})
                return
            action = actions.get(self.path.lstrip('/'))
            if action is None:
                self.reply(404, {'error': 'not found'})
                return
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 <= size <= MAX_BODY:
                    raise ValueError('bad size')
                data = json.loads(self.rfile.read(size) or b'{}')
                if not isinstance(data, dict):
                    raise ValueError('not an object')
                error = action(data)
            except (ValueError, KeyError, TypeError) as e:
                self.reply(400, {'error': f'bad request: {e}'})
                return
            self.reply(409 if error else 200, {'error': error})

        def log_message(self, *args):
            pass

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)
