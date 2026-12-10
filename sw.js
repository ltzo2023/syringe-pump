const CACHE_NAME = 'shar-pump-v13';
const APP_VERSION = '20261210-speedlimit';
const ASSETS = [
  './',
  './index.html',
  `./style.css?v=${APP_VERSION}`,
  `./app.js?v=${APP_VERSION}`,
  './manifest.json',
  './icon.svg',
  './icon-192.png',
  './icon-512.png',
  './icon-maskable-192.png',
  './icon-maskable-512.png',
  './apple-touch-icon.png'
];

self.addEventListener('install', (e) => {
  e.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(ASSETS))
  );
  self.skipWaiting();
});

self.addEventListener('activate', (e) => {
  e.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_NAME).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener('fetch', (e) => {
  // HTML 走网络优先，确保每次拿到最新页面；其他静态资源走缓存优先
  if (e.request.mode === 'navigate' || e.request.url.endsWith('/')) {
    e.respondWith(
      fetch(e.request).then((resp) => {
        const clone = resp.clone();
        caches.open(CACHE_NAME).then((cache) => cache.put('./index.html', clone));
        return resp;
      }).catch(() => caches.match('./index.html'))
    );
    return;
  }
  e.respondWith(
    caches.match(e.request).then((cached) => {
      return cached || fetch(e.request).then((resp) => {
        return resp;
      }).catch(() => cached);
    })
  );
});
