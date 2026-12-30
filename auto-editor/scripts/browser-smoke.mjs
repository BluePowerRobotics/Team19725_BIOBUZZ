// Auto Studio v2 browser smoke test (headless Edge/Chrome over CDP).
//
// Prerequisites:
//   1. cd auto-editor/web && npm run build
//   2. cd auto-editor/web && npm run serve      (serves dist at http://127.0.0.1:4173/auto/)
//   3. node auto-editor/scripts/browser-smoke.mjs [--page URL] [--out DIR] [--edge PATH] [--port 9333]
//
// Covers (offline MockTransport): editor palette, timeline path-lane drag + save/reload
// persistence, visualizer iframe + postMessage bridge, importing real v3 .pp.json via the
// visualizer export bridge (2 fixtures), robot-control tab rendering, and a Mock run.
// Exits 0 only when every check passes. Screenshots are written to --out (default: temp dir).
import { spawn } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = resolve(dirname(fileURLToPath(import.meta.url)), '..', '..');
const FIXTURES = join(ROOT, 'TeamCode', 'src', 'test', 'resources', 'auto-studio', 'paths');

function arg(name, fallback) {
  const i = process.argv.indexOf(`--${name}`);
  if (i >= 0 && process.argv[i + 1]) return process.argv[i + 1];
  return fallback;
}

const PAGE = arg('page', 'http://127.0.0.1:4173/auto/');
const PORT = Number(arg('port', '9333'));
const OUT = resolve(arg('out', join(tmpdir(), `auto-studio-smoke-${Date.now()}`)));
const EDGE = arg('edge', [
  process.env.EDGE_PATH,
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
  'C:\\Program Files\\Microsoft\\Edge\\Application\\msedge.exe',
  'C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe',
].find((p) => p && existsSync(p)) || '');

if (!EDGE) {
  console.error('No Edge/Chrome binary found; pass --edge <path>.');
  process.exit(2);
}
mkdirSync(OUT, { recursive: true });

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const results = [];
function check(name, ok, detail = '') {
  results.push({ name, ok: !!ok, detail });
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? ' :: ' + detail : ''}`);
}

try {
  const res = await fetch(PAGE);
  if (!res.ok) throw new Error(`preview returned HTTP ${res.status}`);
} catch (e) {
  console.error(`Preview not reachable at ${PAGE} (${e.message}). Start it with: cd auto-editor/web && npm run serve`);
  process.exit(2);
}

const PROFILE = join(OUT, `profile-${Date.now()}`);
mkdirSync(PROFILE, { recursive: true });

const edge = spawn(EDGE, [
  '--headless=new', '--disable-gpu', '--no-first-run', '--no-default-browser-check',
  '--disable-background-networking', '--disable-sync',
  `--remote-debugging-port=${PORT}`, `--user-data-dir=${PROFILE}`,
  '--window-size=1680,1000', '--hide-scrollbars', PAGE,
], { stdio: 'ignore' });

let ws;
let nextId = 1;
const pending = new Map();

async function connect() {
  for (let i = 0; i < 80; i++) {
    try {
      const list = await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json();
      const page = list.find((t) => t.type === 'page' && t.url.includes('/auto/'));
      if (page) {
        ws = new WebSocket(page.webSocketDebuggerUrl);
        await new Promise((ok, bad) => { ws.onopen = ok; ws.onerror = bad; });
        ws.onmessage = (ev) => {
          const msg = JSON.parse(ev.data);
          if (msg.id && pending.has(msg.id)) {
            const { res, rej } = pending.get(msg.id);
            pending.delete(msg.id);
            if (msg.error) rej(new Error(JSON.stringify(msg.error))); else res(msg.result);
          } else if (msg.method === 'Page.javascriptDialogOpening') {
            console.log('dialog:', msg.params.type, JSON.stringify(msg.params.message));
            send('Page.handleJavaScriptDialog', { accept: true }).catch(() => {});
          }
        };
        return;
      }
    } catch { /* retry */ }
    await sleep(250);
  }
  throw new Error('no CDP page target');
}

function send(method, params = {}) {
  const id = nextId++;
  return new Promise((res, rej) => {
    pending.set(id, { res, rej });
    ws.send(JSON.stringify({ id, method, params }));
  });
}

async function ev(expr, awaitPromise = true) {
  const r = await send('Runtime.evaluate', { expression: expr, returnByValue: true, awaitPromise });
  if (r.exceptionDetails) throw new Error('EVAL FAIL: ' + JSON.stringify(r.exceptionDetails).slice(0, 800));
  return r.result.value;
}

async function shot(name) {
  const r = await send('Page.captureScreenshot', { format: 'png' });
  writeFileSync(join(OUT, `${name}.png`), Buffer.from(r.data, 'base64'));
}

async function waitFor(expr, timeoutMs = 15000, label = expr) {
  const t0 = Date.now();
  while (Date.now() - t0 < timeoutMs) {
    try { if (await ev(expr)) return true; } catch { /* retry */ }
    await sleep(200);
  }
  console.log('TIMEOUT waiting for:', label);
  return false;
}

const clickText = (text) => ev(`(() => {
  const els = Array.from(document.querySelectorAll('button, [role=tab]'));
  const el = els.find((b) => (b.textContent || '').replace(/\\s+/g, ' ').includes(${JSON.stringify(text)}));
  if (!el) return false;
  el.click();
  return true;
})()`);

const mouse = (type, x, y, extra = {}) =>
  send('Input.dispatchMouseEvent', { type, x, y, ...extra });

async function dragRightHandle(px) {
  const h = await ev(`(() => {
    const b = document.querySelector('.tl-block.editable') || document.querySelector('.tl-block');
    if (!b) return null;
    const r = b.querySelector('.tl-handle.right')?.getBoundingClientRect();
    return r ? { x: r.x + r.width / 2, y: r.y + r.height / 2 } : null;
  })()`);
  if (!h) return false;
  await mouse('mouseMoved', h.x, h.y);
  await mouse('mousePressed', h.x, h.y, { button: 'left', clickCount: 1 });
  for (let i = 1; i <= 6; i++) {
    await mouse('mouseMoved', h.x + (px * i) / 6, h.y, { button: 'left', buttons: 1 });
    await sleep(30);
  }
  await mouse('mouseReleased', h.x + px, h.y, { button: 'left', clickCount: 1 });
  await sleep(400);
  return true;
}

async function selectFirstPathBlock() {
  const c = await ev(`(() => {
    const b = document.querySelector('.tl-block.editable') || document.querySelector('.tl-block');
    if (!b) return null;
    const r = b.getBoundingClientRect();
    return { x: r.x + r.width / 2, y: r.y + r.height / 2 };
  })()`);
  if (!c) return false;
  await mouse('mouseMoved', c.x, c.y);
  await mouse('mousePressed', c.x, c.y, { button: 'left', clickCount: 1 });
  await mouse('mouseReleased', c.x, c.y, { button: 'left', clickCount: 1 });
  await sleep(300);
  return true;
}

const readTimelineDetail = () => ev(`document.querySelector('.timeline-details')?.innerText || ''`);
function parseWindow(text) {
  const m = text.match(/开始\s*\n?\s*([\d.]+)\s*s[\s\S]*?结束\s*\n?\s*([\d.]+)\s*s/);
  return m ? { start: Number(m[1]), end: Number(m[2]) } : null;
}

try {
  await connect();
  await send('Runtime.enable');
  await send('Page.enable');
  await waitFor(`document.querySelectorAll('.palette-item').length >= 8`, 20000, 'editor palette');
  await sleep(600);
  await shot('t1-editor');

  // --- editor palette ---
  const palette = await ev(`(() => {
    const item = document.querySelector('.palette-item');
    const r = item.getBoundingClientRect();
    const t = document.querySelector('.palette-item-title');
    return { count: document.querySelectorAll('.palette-item').length, w: Math.round(r.width),
      titleW: t ? Math.round(t.getBoundingClientRect().width) : 0 };
  })()`);
  check('editor palette visible (>=8 items, item width sane)', palette.count >= 8 && palette.w > 150,
    JSON.stringify(palette));

  // --- timeline path lane: drag, save, reload persistence ---
  await clickText('时间轴');
  await sleep(500);
  await shot('t2-timeline');
  const blocks = await ev(`document.querySelectorAll('.tl-block').length`);
  const selected = await selectFirstPathBlock();
  const beforeText = await readTimelineDetail();
  const before = parseWindow(beforeText);
  const dragged = await dragRightHandle(120);
  const afterText = await readTimelineDetail();
  const after = parseWindow(afterText);
  await shot('t3-timeline-dragged');
  const dragOk = dragged && before && after && after.end > before.end + 0.5;
  check('timeline path block draggable (right handle)', dragOk,
    `blocks=${blocks} selected=${selected} before=${JSON.stringify(before)} after=${JSON.stringify(after)}`);

  await clickText('保存');
  await sleep(500);

  await send('Page.reload', {});
  await waitFor(`document.querySelectorAll('.palette-item').length >= 8`, 20000, 'reload palette');
  await sleep(800);
  await clickText('时间轴');
  await sleep(600);
  await selectFirstPathBlock();
  const reloadedText = await readTimelineDetail();
  const reloaded = parseWindow(reloadedText);
  await shot('t3b-timeline-reloaded');
  check('timeline window persists after save + reload', !!after && !!reloaded
    && Math.abs(reloaded.start - after.start) < 0.011 && Math.abs(reloaded.end - after.end) < 0.011,
    `reloaded=${JSON.stringify(reloaded)} expected=${JSON.stringify(after)}`);

  // --- visualizer iframe + bridge ---
  await clickText('可视化器');
  await sleep(500);
  const ready = await waitFor(`document.querySelector('.viz-status')?.innerText.includes('桥接已就绪')`, 25000, 'visualizer bridge ready');
  const viz = await ev(`(() => {
    const f = document.querySelector('iframe.viz-frame');
    const w = f && f.contentWindow;
    return { hasIframe: !!f, api: !!(w && w.__autoStudioRRV),
      parse: !!(w && w.__autoStudioRRV && typeof w.__autoStudioRRV.parse === 'function'),
      serialize: !!(w && w.__autoStudioRRV && typeof w.__autoStudioRRV.serialize === 'function') };
  })()`);
  check('visualizer iframe loaded with bridge API', ready && viz.hasIframe && viz.api && viz.parse && viz.serialize,
    JSON.stringify(viz));
  await sleep(500);
  await shot('t4-visualizer');

  // --- import two real v3 paths through the visualizer export bridge ---
  const paths = [
    { file: 'real-hivedown-v3.pp.json', expect: /-8\.75/ },
    { file: 'real-pushgroundball-v3.pp.json', expect: null },
  ];
  for (const p of paths) {
    const doc = readFileSync(join(FIXTURES, p.file), 'utf8');
    const rowsBefore = await ev(`Array.from(document.querySelectorAll('.path-row')).map((r) => r.innerText).join('||')`);
    await ev(`(() => {
      const f = document.querySelector('iframe.viz-frame').contentWindow;
      f.postMessage({ source: 'auto-studio', type: 'load-path', path: ${JSON.stringify(doc)} }, location.origin);
      return true;
    })()`);
    await sleep(1500);
    await clickText('从可视化器导入路径');
    await waitFor(`Array.from(document.querySelectorAll('.path-row')).map((r) => r.innerText).join('||') !== ${JSON.stringify(rowsBefore)}`,
      12000, `path import (${p.file})`);
    await sleep(500);
    const rows = await ev(`Array.from(document.querySelectorAll('.path-row')).map((r) => r.innerText.replace(/\\n/g,' | '))`);
    const hasV4 = rows.some((r) => r.includes('4.0.0') || /v4/i.test(r));
    const coordsOk = !p.expect || rows.some((r) => p.expect.test(r));
    check(`visualizer export bridge imports ${p.file}`, hasV4 && coordsOk, rows.map((r) => r.slice(0, 120)).join(' || '));
    await shot(`t5-import-${p.file.replace(/[^a-z0-9]/gi, '_')}`);
  }
  await clickText('保存');
  await sleep(600);
  const savedText = await ev(`document.body.innerText`);
  check('program saves with imported paths (validation passes)', /已保存/.test(savedText) && /校验通过/.test(savedText),
    (savedText.match(/校验[^\n]*/) || [''])[0]);

  // --- robot control tab renders (offline: 8000 panel mocked/disabled) ---
  await clickText('机器人控制');
  await sleep(700);
  const dashText = await ev(`document.body.innerText`);
  check('robot control tab renders FtcDashboard panel',
    /FtcDashboard|8000|OpMode/i.test(dashText) && /INIT|START|手柄/i.test(dashText), '');
  await shot('t6-dashboard');

  // --- mock run ---
  await clickText('程序编辑');
  await sleep(400);
  const ran = await clickText('▶ 运行');
  await sleep(1500);
  const runStates = await ev(`document.body.innerText.match(/RUNNING|DONE|STOPPED|ERROR/g)?.slice(0, 6) || []`);
  await shot('t7-run');
  check('mock run starts and reports state', ran && runStates.length > 0, JSON.stringify(runStates));
  await clickText('■ 停止');
  await sleep(500);
  await shot('t8-stopped');
} catch (e) {
  console.error('SMOKE ERROR:', (e && e.stack) || e);
  check('smoke script completed without exception', false, String(e && e.message || e));
  try { await shot('error'); } catch { /* ignore */ }
} finally {
  try { ws && ws.close(); } catch { /* ignore */ }
  edge.kill();
  await sleep(300);
}

const failed = results.filter((r) => !r.ok);
console.log(`\n${failed.length === 0 ? 'ALL PASS' : 'FAILED'} (${results.length - failed.length}/${results.length})`);
console.log(`screenshots: ${OUT}`);
process.exit(failed.length === 0 ? 0 : 1);
