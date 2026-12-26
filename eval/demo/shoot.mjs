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

// Take the pictures of stage.html, frame by frame.
// usage: node shoot.mjs <chrome> <work> <output> <film folder> <all | from-to | t,t,...> [port]
// from-to are frame numbers, so that parts can run side by side; t are seconds.
import {spawn} from 'node:child_process'; import {mkdirSync, mkdtempSync, writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os'; import {join} from 'node:path';
import {pathToFileURL} from 'node:url';
const [chrome, work, folder, film, what, port = '9341'] = process.argv.slice(2), out = join(work, folder); mkdirSync(out, {recursive: true});
const b = spawn(chrome, ['--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${mkdtempSync(join(tmpdir(), 'stage-'))}`,
  '--no-first-run', '--hide-scrollbars', '--allow-file-access-from-files', '--window-size=1920,1080', `${new URL('stage.html', import.meta.url)}?film=${film}&work=${encodeURIComponent(pathToFileURL(work))}`], {stdio: 'ignore'});
let target; for (let i = 0; i < 60 && !target; i++) { await new Promise(r => setTimeout(r, 300)); try { target = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(t => t.type === 'page'); } catch {} }
const ws = new WebSocket(target.webSocketDebuggerUrl); await new Promise(r => ws.onopen = r); let id = 0; const w = new Map();
ws.onmessage = e => { const m = JSON.parse(e.data); if (m.id) { w.get(m.id)(m); w.delete(m.id); } };
const send = (method, params = {}) => new Promise(r => { w.set(++id, r); ws.send(JSON.stringify({id, method, params})); });
await send('Emulation.setDeviceMetricsOverride', {width: 1920, height: 1080, deviceScaleFactor: 1, mobile: false});
const ev = async x => { const r = await send('Runtime.evaluate', {expression: x, awaitPromise: true, returnByValue: true}); if (r.result.exceptionDetails) throw Error(JSON.stringify(r.result.exceptionDetails.exception?.description)); return r.result.result.value; };
for (let i = 0; i < 100 && !await ev('document.readyState === "complete" && !!window.LENGTH'); i++) await new Promise(r => setTimeout(r, 200));
 const length = await ev('LENGTH'), FPS = await ev('FPS'); let list;
if (what === 'all' || /^\d+-\d+$/.test(what)) { const [a, z] = what === 'all' ? [0, 1e9] : what.split('-').map(Number); list = []; for (let i = a; i < Math.min(z, Math.round(length * FPS)); i++) list.push([i, i / FPS]); }
else list = what.split(',').map(x => [Math.round(x * FPS), Number(x)]);
const t0 = Date.now(); try { for (const [i, t] of list) { const f = join(out, String(i).padStart(5, '0') + '.jpg'); await ev(`seek(${t})`);
  const r = await send('Page.captureScreenshot', {format: 'jpeg', quality: 95}); writeFileSync(f, Buffer.from(r.result.data, 'base64')); } console.log('length', length, 'frames', list.length, 'ms/frame', (Date.now() - t0) / list.length); }
catch (e) { console.log('ERROR', e.message); process.exitCode = 1; } ws.close(); b.kill();
