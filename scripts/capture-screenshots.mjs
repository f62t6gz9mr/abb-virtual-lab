// Headless Chrome CDP screenshot helper (Node 24 built-in WebSocket).
// Usage: node scripts/capture-screenshots.mjs <url> <outDir>
import { execFile, spawn } from 'node:child_process';
import fs from 'node:fs';
import path from 'node:path';

const url = process.argv[2] || 'http://localhost:4173/';
const outDir = process.argv[3] || 'docs/screenshots';
const CHROME = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
const PORT = 9229;
fs.mkdirSync(outDir, { recursive: true });

const chrome = spawn(CHROME, [
  '--headless=new', `--remote-debugging-port=${PORT}`,
  '--no-sandbox', '--disable-gpu-sandbox', '--use-angle=swiftshader',
  '--window-size=1600,950', '--hide-scrollbars', 'about:blank',
], { stdio: 'ignore' });

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function getWsUrl() {
  for (let i = 0; i < 30; i++) {
    try {
      const res = await fetch(`http://127.0.0.1:${PORT}/json/list`);
      const targets = await res.json();
      const page = targets.find((t) => t.type === 'page');
      if (page?.webSocketDebuggerUrl) return page.webSocketDebuggerUrl;
    } catch {}
    await sleep(500);
  }
  throw new Error('CDP page target not ready');
}

let id = 0;
const pending = new Map();
let ws;
function send(method, params = {}) {
  const msgId = ++id;
  ws.send(JSON.stringify({ id: msgId, method, params }));
  return new Promise((resolve, reject) => pending.set(msgId, { resolve, reject }));
}
async function evaluate(expression) {
  const r = await send('Runtime.evaluate', { expression, returnByValue: true, awaitPromise: true });
  if (r.result?.exceptionDetails) throw new Error('eval failed: ' + JSON.stringify(r.result.exceptionDetails).slice(0, 300));
  return r.result?.result?.value;
}
async function shot(name) {
  const r = await send('Page.captureScreenshot', { format: 'png' });
  fs.writeFileSync(path.join(outDir, name), Buffer.from(r.data, 'base64'));
  console.log('saved', name);
}

try {
  ws = new WebSocket(await getWsUrl());
  await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.id && pending.has(msg.id)) {
      const { resolve, reject } = pending.get(msg.id);
      pending.delete(msg.id);
      msg.error ? reject(new Error(JSON.stringify(msg.error))) : resolve(msg.result);
    }
  };
  await send('Page.enable');
  await send('Runtime.enable');
  await send('Emulation.setDeviceMetricsOverride', { width: 1600, height: 950, deviceScaleFactor: 1, mobile: false });
  await send('Page.navigate', { url });
  // Wait for loading overlay to disappear / canvas pixels.
  for (let i = 0; i < 40; i++) {
    await sleep(1000);
    const ready = await evaluate(`!!document.querySelector('canvas') && !document.getElementById('loading-overlay')`);
    if (ready) break;
  }
  await sleep(3000);
  await shot('01-workstation.png');
  // Open FlexPendant.
  await evaluate(`document.getElementById('btn-toggle-fp')?.click()`);
  await sleep(1500);
  await shot('02-flexpendant.png');
  // Back to default, then open settings for a third view.
  await evaluate(`document.getElementById('btn-toggle-fp')?.click()`);
  await sleep(800);
  await evaluate(`document.getElementById('btn-open-settings')?.click()`);
  await sleep(1200);
  await shot('03-settings.png');
} finally {
  chrome.kill();
}
