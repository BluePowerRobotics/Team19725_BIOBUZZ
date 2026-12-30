import { defineConfig, type Plugin } from 'vitest/config';
import react from '@vitejs/plugin-react';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const rootDir = path.dirname(fileURLToPath(import.meta.url));
const publicDir = path.resolve(rootDir, 'public');

/** Root-level aliases the robot static server exposes from auto/. */
export const ROOT_ALIASES = [
  'fields',
  'robot.png',
  'logo-duck.svg',
  'gif.worker.js',
  'loading.svg',
  'MecanumDuck.png',
  'JefferyThePotato.png',
  'favicon.ico',
  'manifest.webmanifest',
];

const MIME: Record<string, string> = {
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
  '.map': 'application/json',
};

function isAliasPath(urlPath: string): boolean {
  const clean = decodeURIComponent(urlPath.split('?')[0] ?? '');
  if (clean.startsWith('/fields/')) return true;
  return ROOT_ALIASES.some((name) => clean === `/${name}`);
}

/**
 * The robot serves every file under auto/ at /auto/<path> and additionally
 * exposes the helper assets at the root (/fields/*, /robot.png, ...). Vite
 * serves public/ under the configured base only, so map those root aliases
 * explicitly during development.
 */
function robotRootAliases(): Plugin {
  return {
    name: 'auto-studio-robot-root-aliases',
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        if (!req.url || (req.method !== 'GET' && req.method !== 'HEAD')) return next();
        const urlPath = req.url.split('?')[0] ?? '';
        if (urlPath === '/' || urlPath === '/auto') {
          res.statusCode = 302;
          res.setHeader('Location', '/auto/');
          res.end();
          return;
        }
        if (!isAliasPath(urlPath)) return next();
        const relative = decodeURIComponent(urlPath).replace(/^\/+/, '');
        const target = path.resolve(publicDir, relative);
        if (!target.startsWith(publicDir + path.sep)) return next();
        if (!fs.existsSync(target) || !fs.statSync(target).isFile()) return next();
        res.statusCode = 200;
        res.setHeader('Content-Type', MIME[path.extname(target).toLowerCase()] ?? 'application/octet-stream');
        res.setHeader('Cache-Control', 'no-cache');
        if (req.method === 'HEAD') {
          res.end();
          return;
        }
        fs.createReadStream(target).pipe(res);
      });
    },
  };
}

export default defineConfig({
  base: '/auto/',
  plugins: [react(), robotRootAliases()],
  publicDir,
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    target: 'es2022',
    sourcemap: false,
  },
  server: {
    host: '0.0.0.0',
    port: 5173,
  },
  preview: {
    host: '0.0.0.0',
    port: 4173,
  },
  test: {
    environment: 'node',
    include: ['src/**/*.test.ts'],
  },
});
