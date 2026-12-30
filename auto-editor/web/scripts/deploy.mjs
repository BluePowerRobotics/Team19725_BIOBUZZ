#!/usr/bin/env node
/**
 * Synchronise the Vite build into the robot's Android assets.
 *
 *   auto-editor/web/dist  ->  TeamCode/src/main/assets/auto/
 *
 * Known generated directories (assets/, visualizer/, fields/) are replaced as
 * a whole so stale hashed bundles never linger. Unknown files under the
 * destination are left untouched. sw.js is never copied to the auto/ root.
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const scriptDir = path.dirname(fileURLToPath(import.meta.url));
const webRoot = path.resolve(scriptDir, '..');
const repoRoot = path.resolve(webRoot, '..', '..');
const distRoot = path.join(webRoot, 'dist');
const destRoot = path.join(repoRoot, 'TeamCode', 'src', 'main', 'assets', 'auto');

const REPLACED_DIRS = ['assets', 'visualizer', 'fields'];

if (!fs.existsSync(path.join(distRoot, 'index.html'))) {
  console.error(`[deploy] ${distRoot} has no index.html. Run "npm run build" first.`);
  process.exit(1);
}
if (!fs.existsSync(path.join(distRoot, 'visualizer', 'index.html'))) {
  console.error('[deploy] dist/visualizer/index.html is missing. Run "npm run build" first.');
  process.exit(1);
}

fs.mkdirSync(destRoot, { recursive: true });
let files = 0;

for (const name of REPLACED_DIRS) {
  const src = path.join(distRoot, name);
  const dest = path.join(destRoot, name);
  if (!fs.existsSync(src)) continue;
  fs.rmSync(dest, { recursive: true, force: true });
  fs.cpSync(src, dest, { recursive: true });
  console.log(`[deploy] replaced ${name}/`);
}

for (const entry of fs.readdirSync(distRoot, { withFileTypes: true })) {
  if (REPLACED_DIRS.includes(entry.name)) continue;
  if (entry.name === 'sw.js') continue; // never expose at /auto/sw.js (scope conflict)
  const src = path.join(distRoot, entry.name);
  const dest = path.join(destRoot, entry.name);
  if (entry.isDirectory()) {
    fs.rmSync(dest, { recursive: true, force: true });
    fs.cpSync(src, dest, { recursive: true });
  } else {
    fs.copyFileSync(src, dest);
  }
  console.log(`[deploy] copied ${entry.name}`);
}

function countFiles(dir) {
  let total = 0;
  for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
    const full = path.join(dir, entry.name);
    total += entry.isDirectory() ? countFiles(full) : 1;
  }
  return total;
}

files = countFiles(destRoot);
console.log(`[deploy] done: ${path.relative(repoRoot, destRoot)} (${files} files)`);
