#!/usr/bin/env node
/**
 * Copy the read-only RR-Visualizer standalone payload (and the robot's
 * root-level helper assets) into web/public so Vite can bundle them.
 *
 * The visualizer directory is copied verbatim, including its own sw.js and
 * auto-studio-bridge.js. Only the allow-listed helper files are copied to the
 * web root — notably sw.js is NOT copied there (service worker scope).
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(scriptDir, '..');
const repoRoot = path.resolve(webRoot, '..', '..');
const visualizerSrc = path.join(repoRoot, 'auto-editor', 'RR-Visualizer-Standalone');
const publicRoot = path.join(webRoot, 'public');

const ROOT_ALIASES = [
  'robot.png',
  'logo-duck.svg',
  'gif.worker.js',
  'loading.svg',
  'MecanumDuck.png',
  'JefferyThePotato.png',
  'favicon.ico',
  'manifest.webmanifest',
];

if (!fs.existsSync(visualizerSrc)) {
  throw new Error(`Visualizer source not found: ${visualizerSrc}`);
}

fs.mkdirSync(publicRoot, { recursive: true });

// 1. visualizer/ — verbatim copy (stale files removed so the deploy matches).
const visualizerDest = path.join(publicRoot, 'visualizer');
fs.rmSync(visualizerDest, { recursive: true, force: true });
fs.cpSync(visualizerSrc, visualizerDest, { recursive: true });
console.log(`[sync-visualizer] copied visualizer -> ${path.relative(webRoot, visualizerDest)}`);

// 2. fields/ — root-level alias for /fields/*.
const fieldsSrc = path.join(visualizerSrc, 'fields');
const fieldsDest = path.join(publicRoot, 'fields');
if (fs.existsSync(fieldsSrc)) {
  fs.rmSync(fieldsDest, { recursive: true, force: true });
  fs.cpSync(fieldsSrc, fieldsDest, { recursive: true });
  console.log(`[sync-visualizer] copied fields -> ${path.relative(webRoot, fieldsDest)}`);
} else {
  console.warn(`[sync-visualizer] WARN: ${fieldsSrc} not found; /fields/* will be unavailable`);
}

// 3. Root helper aliases.
let copied = 0;
for (const name of ROOT_ALIASES) {
  const src = path.join(visualizerSrc, name);
  if (!fs.existsSync(src)) {
    console.warn(`[sync-visualizer] WARN: missing helper ${name}`);
    continue;
  }
  fs.copyFileSync(src, path.join(publicRoot, name));
  copied += 1;
}
console.log(`[sync-visualizer] copied ${copied}/${ROOT_ALIASES.length} root helper files`);

const bridge = path.join(visualizerDest, 'auto-studio-bridge.js');
if (!fs.existsSync(bridge)) {
  console.warn('[sync-visualizer] WARN: auto-studio-bridge.js is not present in the visualizer source yet');
} else {
  console.log('[sync-visualizer] bridge included: auto-studio-bridge.js');
}
