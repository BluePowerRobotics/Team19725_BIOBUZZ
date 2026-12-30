#!/usr/bin/env node
/**
 * Offline PC preview server.
 *
 * Mounts dist/ at /auto/ exactly like the robot's 8080 static server and maps
 * the robot's root-level helper aliases (/fields/*, /robot.png, ...).
 *
 *   node scripts/serve.mjs [--port 4173]
 *   http://127.0.0.1:4173/auto/
 */
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(scriptDir, '..');
const distRoot = path.join(webRoot, 'dist');

const ALIAS_FILES = [
  'robot.png',
  'logo-duck.svg',
  'gif.worker.js',
  'loading.svg',
  'MecanumDuck.png',
  'JefferyThePotato.png',
  'favicon.ico',
  'manifest.webmanifest',
];

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.ico': 'image/x-icon',
  '.webmanifest': 'application/manifest+json',
  '.woff2': 'font/woff2',
  '.woff': 'font/woff',
  '.ttf': 'font/ttf',
  '.map': 'application/json',
  '.txt': 'text/plain; charset=utf-8',
};

const args = process.argv.slice(2);
const portFlag = args.indexOf('--port');
const port = Number(portFlag >= 0 ? args[portFlag + 1] : process.env.PORT || 4173);
const host = '127.0.0.1';

if (!fs.existsSync(path.join(distRoot, 'index.html'))) {
  console.error(`[serve] ${distRoot} has no index.html. Run "npm run build" first.`);
  process.exit(1);
}

function sendFile(req, res, filePath) {
  let stat;
  try {
    stat = fs.statSync(filePath);
  } catch {
    return false;
  }
  if (!stat.isFile()) return false;
  const ext = path.extname(filePath).toLowerCase();
  res.statusCode = 200;
  res.setHeader('Content-Type', MIME[ext] ?? 'application/octet-stream');
  res.setHeader('Content-Length', stat.size);
  res.setHeader('Cache-Control', 'no-cache');
  if (req.method === 'HEAD') {
    res.end();
    return true;
  }
  fs.createReadStream(filePath).pipe(res);
  return true;
}

function resolveInside(root, relative) {
  const target = path.resolve(root, relative);
  const prefix = root.endsWith(path.sep) ? root : root + path.sep;
  if (target !== root && !target.startsWith(prefix)) return null;
  return target;
}

const server = http.createServer((req, res) => {
  if (req.method !== 'GET' && req.method !== 'HEAD') {
    res.statusCode = 405;
    res.setHeader('Allow', 'GET, HEAD');
    res.end('Method Not Allowed');
    return;
  }
  let urlPath;
  try {
    urlPath = decodeURIComponent((req.url ?? '/').split('?')[0]);
  } catch {
    res.statusCode = 400;
    res.end('Bad Request');
    return;
  }

  if (urlPath === '/' || urlPath === '/auto') {
    res.statusCode = 302;
    res.setHeader('Location', '/auto/');
    res.end();
    return;
  }

  let relative = null;
  if (urlPath.startsWith('/auto/')) {
    relative = urlPath.slice('/auto/'.length);
    if (relative === '' || relative.endsWith('/')) relative += 'index.html';
  } else if (urlPath.startsWith('/fields/')) {
    relative = urlPath.slice(1);
    if (relative.endsWith('/')) relative += 'index.html';
  } else {
    const rootName = urlPath.slice(1);
    if (ALIAS_FILES.includes(rootName)) relative = rootName;
  }

  if (relative === null) {
    res.statusCode = 404;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Not Found');
    return;
  }

  const target = resolveInside(distRoot, relative);
  if (!target || !sendFile(req, res, target)) {
    res.statusCode = 404;
    res.setHeader('Content-Type', 'text/plain; charset=utf-8');
    res.end('Not Found');
  }
});

server.listen(port, host, () => {
  console.log(`[serve] Auto Studio v2 preview: http://${host}:${port}/auto/`);
  console.log('[serve] Visualizer iframe:    http://127.0.0.1:%d/auto/visualizer/', port);
  console.log('[serve] No robot required — use the Mock connection in the toolbar.');
});
