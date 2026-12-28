'use strict';
const CACHE = 'truckvision360-v319';
const CORE = ['./', './index.html', './truckvision.js?v=20261202-06', './sensor-perception.js?v=20261129-16', './vehicle-physics.js?v=20261202-03', './articulated-planner.js?v=20261202-03', './planner-worker.js?v=20261202-02', './voice.js?v=20261123-4', './camera-geometry.js?v=20261202-01', './camera-frame-freshness.js?v=20261225-01', './camera-measure.js?v=20261225-01', './manifest.webmanifest', './icon.svg', './apple-touch-icon.png', './icon-512.png'];
self.addEventListener('install', event => {
  event.waitUntil(caches.open(CACHE).then(cache => cache.addAll(CORE)).then(() => self.skipWaiting()));
});
self.addEventListener('activate', event => {
  event.waitUntil(caches.keys().then(keys => Promise.all(keys.filter(key => key.startsWith('truckvision360-') && key !== CACHE).map(key => caches.delete(key)))).then(() => self.clients.claim()));
});
self.addEventListener('fetch', event => {
  const request = event.request;
  if (request.method !== 'GET' || new URL(request.url).origin !== self.location.origin) return;

  // Register the lifetime extension synchronously. A successful response may be
  // returned to the page immediately while its cache write finishes in the
  // background; waitUntil keeps the worker alive until that write settles.
  let finishCacheWrite;
  let cacheWriteFinished = false;
  const cacheWriteLifetime = new Promise(resolve => { finishCacheWrite = resolve; });
  const finish = () => {
    if (cacheWriteFinished) return;
    cacheWriteFinished = true;
    finishCacheWrite();
  };
  event.waitUntil(cacheWriteLifetime);

  const matchCurrentCache = requestToMatch =>
    caches.open(CACHE).then(cache => cache.match(requestToMatch));

  const cacheSuccessfulResponse = response => {
    if (!response || !response.ok) {
      finish();
      return response;
    }
    caches.open(CACHE)
      .then(cache => cache.put(request, response.clone()))
      .catch(() => undefined)
      .then(finish);
    return response;
  };

  const url = new URL(request.url);
  const isAppCode = request.mode === 'navigate' || /\.(?:html|js)$/.test(url.pathname);
  if (isAppCode) {
    event.respondWith(fetch(request).then(cacheSuccessfulResponse).catch(() => {
      finish();
      return matchCurrentCache(request).then(cached =>
        cached || (request.mode === 'navigate'
          ? matchCurrentCache(new URL('./index.html', self.location.href).href)
          : Promise.reject(new Error('Offline resource unavailable')))
      );
    }).catch(error => {
      finish();
      throw error;
    }));
  } else {
    event.respondWith(matchCurrentCache(request).then(cached => {
      if (cached) {
        finish();
        return cached;
      }
      return fetch(request).then(cacheSuccessfulResponse);
    }).catch(error => {
      finish();
      throw error;
    }));
  }
});
