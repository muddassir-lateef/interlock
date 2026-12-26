// Copyright (c) 2026 Muddassir Lateef
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

// Drive the real operator page for the demo and take pictures of it.
// It types the instruction, and presses Deny a few seconds after a request for approval appears.
// usage: node capture.mjs <chrome executable> <output directory> <instruction>
// The output directory is the one of record.py. A file named "stop" ends the recording.
import {spawn} from 'node:child_process';
import {appendFileSync, mkdirSync, mkdtempSync, writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';

const [chrome, out, instruction] = process.argv.slice(2);
const sleep = ms => new Promise(r => setTimeout(r, ms));
const page = 'http://127.0.0.1:8080/', port = 9333;
mkdirSync(join(out, 'page'), {recursive: true});
const browser = spawn(chrome, ['--headless=new', `--remote-debugging-port=${port}`,
  `--user-data-dir=${mkdtempSync(join(tmpdir(), 'interlock-demo-'))}`, '--no-first-run',
  '--hide-scrollbars', '--window-size=640,1080', page], {stdio: 'ignore'});
let target;
for (let i = 0; i < 60 && !target; i++) {
  await sleep(500);
  try {
    target = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(t => t.type === 'page');
  } catch { /* not started yet */ }
}
const socket = new WebSocket(target.webSocketDebuggerUrl);
await new Promise(r => { socket.onopen = r; });
let id = 0;
const waiting = new Map();
socket.onmessage = e => {
  const m = JSON.parse(e.data);
  if (m.id) { waiting.get(m.id)?.(m.result); waiting.delete(m.id); }
};
const send = (method, params = {}) => new Promise(r => {
  waiting.set(++id, r); socket.send(JSON.stringify({id, method, params}));
});
const run = async code => (await send('Runtime.evaluate', {expression: code, returnByValue: true, awaitPromise: true})).result?.value;
const event = name => appendFileSync(join(out, 'events.jsonl'), JSON.stringify({name, wall: Date.now() / 1000}) + '\n');
await send('Emulation.setDeviceMetricsOverride', {width: 640, height: 1080, deviceScaleFactor: 1, mobile: false});
await send('Emulation.setEmulatedMedia', {features: [{name: 'prefers-color-scheme', value: 'light'}]});
await send('Page.navigate', {url: page});
await sleep(1500);

let filming = true;
const pictures = (async () => {
  while (filming) {
    const wall = Date.now() / 1000;
    const {data} = await send('Page.captureScreenshot', {format: 'png'});
    writeFileSync(join(out, 'page', `${wall.toFixed(3)}.png`), Buffer.from(data, 'base64'));
    await sleep(200);
  }
})();
event('start');
await sleep(1500);
for (let i = 1; i <= instruction.length; i++) {
  await run(`document.getElementById('text').value = ${JSON.stringify(instruction.slice(0, i))}`);
  await sleep(35);
}
await sleep(800);
await run(`document.getElementById('send').click()`);
event('sent');
const deadline = Date.now() + 240000;
let asked = false, busy = false;
while (Date.now() < deadline) {
  const state = await (await fetch(page + 'state')).json();
  if (state.approval && !asked) {
    asked = true; event('request'); await sleep(7000);
    await run(`document.getElementById('deny').click()`); event('denied');
  }
  busy ||= state.running;
  if (busy && !state.running) break;
  await sleep(200);
}
event('end');
console.log('status:', await run(`document.getElementById('status').textContent`));
await sleep(5000);
filming = false; await pictures;
writeFileSync(join(out, 'stop'), '');
socket.close(); browser.kill();
