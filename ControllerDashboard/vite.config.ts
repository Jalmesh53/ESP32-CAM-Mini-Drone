import fs from 'node:fs'
import path from 'node:path'
import react from '@vitejs/plugin-react'
import { defineConfig, type Plugin } from 'vite'

function collectFiles(dir: string, baseDir: string): string[] {
  const results: string[] = []
  for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
    const full = path.join(dir, entry.name)
    if (entry.isDirectory()) {
      results.push(...collectFiles(full, baseDir))
    } else if (entry.name !== 'sw.js') {
      const rel = '/' + path.relative(baseDir, full).replace(/\\/g, '/')
      results.push(rel)
    }
  }
  return results
}

function offlineServiceWorkerPlugin(): Plugin {
  let outDir = 'dist'
  return {
    name: 'offline-sw-generator',
    configResolved(config) {
      outDir = path.resolve(config.root, config.build.outDir)
    },
    closeBundle() {
      if (!fs.existsSync(outDir)) return
      const assets = ['/', ...collectFiles(outDir, outDir)]
      const version = `esp32-drone-${Date.now()}`
      const swCode = `// Auto-generated offline Service Worker for ESP32 Mini Drone
const CACHE_NAME = ${JSON.stringify(version)};
const PRECACHE_URLS = ${JSON.stringify(assets, null, 2)};

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(PRECACHE_URLS))
  );
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_NAME).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener('fetch', (event) => {
  const req = event.request;
  if (req.method !== 'GET') return;

  const url = new URL(req.url);
  // Never intercept ESP32-CAM streams, firmware pages, or cross-origin requests
  if (url.origin !== self.location.origin) return;
  if (url.pathname === '/stream' || url.pathname === '/ws' || url.pathname === '/update') return;

  event.respondWith(
    caches.match(req).then((cached) => {
      if (cached) return cached;
      return fetch(req).catch(() => {
        if (req.mode === 'navigate') {
          return caches.match('/index.html');
        }
        return new Response('Offline', { status: 503, statusText: 'Offline' });
      });
    })
  );
});
`;
      fs.writeFileSync(path.join(outDir, 'sw.js'), swCode, 'utf8');
    },
  }
}

// https://vite.dev/config/
export default defineConfig({
  plugins: [react(), offlineServiceWorkerPlugin()],
})
