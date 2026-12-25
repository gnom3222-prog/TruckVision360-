'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const root = path.join(__dirname, '..');
const read = file => fs.readFileSync(path.join(root, file), 'utf8');
const png = file => fs.readFileSync(path.join(root, file));

function assertPngDimensions(file, width, height) {
  const bytes = png(file);
  assert.deepEqual([...bytes.subarray(0, 8)], [137, 80, 78, 71, 13, 10, 26, 10], file + ' must be a PNG');
  assert.equal(bytes.readUInt32BE(16), width, file + ' width');
  assert.equal(bytes.readUInt32BE(20), height, file + ' height');
}

test('mobile viewport preserves user pinch zoom', () => {
  const html = read('index.html');
  const viewport = html.match(/<meta\s+name="viewport"\s+content="([^"]+)"\s*>/i);
  assert.ok(viewport, 'index.html must declare a viewport');
  assert.match(viewport[1], /(?:^|,)width=device-width(?:,|$)/);
  assert.match(viewport[1], /(?:^|,)initial-scale=1(?:,|$)/);
  assert.doesNotMatch(viewport[1], /(?:^|,)maximum-scale\s*=/i,
    'a fixed maximum scale must not prevent user zoom');
  assert.doesNotMatch(viewport[1], /(?:^|,)user-scalable\s*=\s*no(?:,|$)/i,
    'user-scalable=no must not disable pinch zoom');
});

test('iOS home-screen metadata references a valid 180px touch icon', () => {
  const html = read('index.html');
  assert.match(html, /<meta name="apple-mobile-web-app-capable" content="yes">/);
  assert.match(html, /<meta name="apple-mobile-web-app-title" content="TruckVision 360">/);
  assert.ok(html.includes('<link rel="apple-touch-icon" sizes="180x180" href="./apple-touch-icon.png">'));
  assertPngDimensions('apple-touch-icon.png', 180, 180);
});

test('web app manifest advertises a valid 512px raster install icon', () => {
  const manifest = JSON.parse(read('manifest.webmanifest'));
  const icon = manifest.icons.find(item =>
    item.src === './icon-512.png' &&
    item.sizes === '512x512' &&
    item.type === 'image/png' &&
    String(item.purpose).split(' ').includes('maskable')
  );
  assert.ok(icon, 'manifest must expose the 512px PNG icon for install surfaces');
  assertPngDimensions('icon-512.png', 512, 512);
});


test('camera freshness helper loads before measurement code and is versioned for PWA',()=>{
  const html = read('index.html');
  const helper = html.indexOf('camera-frame-freshness.js?v=20261225-01');
  const measurement = html.indexOf('camera-measure.js?v=20261225-01');
  assert.ok(helper >= 0, 'camera freshness helper must be loaded');
  assert.ok(measurement > helper, 'freshness helper must load before camera measurement code');
  assert.match(read('sw.js'), /camera-frame-freshness\\.js\\?v=20261225-01/);
});

test('service worker installs the v319 core including camera freshness and removes only stale TruckVision caches', async () => {
  const listeners = new Map();
  const addedAssets = [];
  const deletedCaches = [];
  let skipWaitingCalls = 0;
  let claimCalls = 0;
  const cache = {
    addAll: async assets => { addedAssets.push(...Array.from(assets)); }
  };
  const sandbox = {
    self: {
      addEventListener: (type, handler) => listeners.set(type, handler),
      skipWaiting: async () => { skipWaitingCalls++; },
      clients: { claim: async () => { claimCalls++; } }
    },
    caches: {
      open: async name => {
        assert.equal(name, 'truckvision360-v319');
        return cache;
      },
      keys: async () => ['truckvision360-v307', 'truckvision360-v308', 'truckvision360-v309', 'truckvision360-v310', 'truckvision360-v311', 'truckvision360-v312', 'truckvision360-v313', 'truckvision360-v314', 'truckvision360-v315', 'truckvision360-v319', 'unrelated-app-cache'],
      delete: async name => { deletedCaches.push(name); return true; }
    }
  };

  vm.runInNewContext(read('sw.js'), sandbox, { filename: 'sw.js' });

  let installPromise;
  listeners.get('install')({ waitUntil: promise => { installPromise = promise; } });
  assert.ok(installPromise, 'install must register its cache population promise');
  await installPromise;

  assert.ok(addedAssets.includes('./index.html'));
  assert.ok(addedAssets.includes('./manifest.webmanifest'));
  assert.ok(addedAssets.includes('./apple-touch-icon.png'));
  assert.ok(addedAssets.includes('./icon-512.png'));
  assert.ok(addedAssets.includes('./vehicle-physics.js?v=20261202-03'));
  assert.ok(addedAssets.includes('./articulated-planner.js?v=20261202-03'));
  assert.ok(addedAssets.includes('./planner-worker.js?v=20261202-02'));
  assert.ok(addedAssets.includes('./camera-geometry.js?v=20261202-01'));
  assert.ok(addedAssets.includes('./camera-frame-freshness.js?v=20261225-01'));
  assert.ok(addedAssets.includes('./camera-measure.js?v=20261225-01'));
  assert.equal(skipWaitingCalls, 1);

  let activatePromise;
  listeners.get('activate')({ waitUntil: promise => { activatePromise = promise; } });
  assert.ok(activatePromise, 'activate must register its cleanup promise');
  await activatePromise;

  assert.deepEqual(deletedCaches, ['truckvision360-v307', 'truckvision360-v308', 'truckvision360-v309', 'truckvision360-v310', 'truckvision360-v311', 'truckvision360-v312', 'truckvision360-v313', 'truckvision360-v314', 'truckvision360-v315']);
  assert.equal(claimCalls, 1);
});

test('service worker serves the cached app shell for an offline navigation without reading other app caches', async () => {
  const listeners = new Map();
  const offlineShell = { source: 'cached-index' };
  const cacheLookups = [];
  const globalCacheLookups = [];
  const lifetimePromises = [];
  const navigationRequest = {
    method: 'GET',
    mode: 'navigate',
    url: 'https://truckvision.test/'
  };
  const sandbox = {
    self: {
      addEventListener: (type, handler) => listeners.set(type, handler),
      location: { origin: 'https://truckvision.test', href: 'https://truckvision.test/sw.js' }
    },
    caches: {
      match: async request => {
        globalCacheLookups.push(request);
        return { source: 'unrelated-app-index' };
      },
      open: async name => {
        assert.equal(name, 'truckvision360-v319');
        return {
          match: async request => {
            cacheLookups.push(request);
            return request === 'https://truckvision.test/index.html' ? offlineShell : undefined;
          },
          put: async () => {}
        };
      }
    },
    fetch: async () => { throw new Error('offline'); },
    URL,
  };

  vm.runInNewContext(read('sw.js'), sandbox, { filename: 'sw.js' });

  let responsePromise;
  listeners.get('fetch')({
    request: navigationRequest,
    waitUntil: promise => lifetimePromises.push(promise),
    respondWith: promise => { responsePromise = promise; }
  });

  assert.ok(responsePromise, 'navigation request must be handled by the service worker');
  assert.equal(lifetimePromises.length, 1, 'fetch must register its lifetime promise synchronously');
  assert.equal(await responsePromise, offlineShell);
  await Promise.all(lifetimePromises);
  assert.equal(cacheLookups.length, 2);
  assert.equal(cacheLookups[0], navigationRequest);
  assert.equal(cacheLookups[1], 'https://truckvision.test/index.html');
  assert.equal(globalCacheLookups.length, 0, 'offline navigation must not read another app cache');
});

test('service worker keeps successful network cache writes alive without delaying the response', async () => {
  async function verifyNetworkWrite({ url, mode, failWrite }) {
    const listeners = new Map();
    const lifetimePromises = [];
    let releaseWrite;
    let markWriteStarted;
    const writeGate = new Promise(resolve => { releaseWrite = resolve; });
    const writeStarted = new Promise(resolve => { markWriteStarted = resolve; });
    const response = { ok: true, clone: () => ({ cached: true }) };
    const cache = {
      match: async () => undefined,
      put: async (request, copiedResponse) => {
        markWriteStarted();
        assert.deepEqual(copiedResponse, { cached: true });
        if (failWrite) throw new Error('simulated quota error');
        await writeGate;
      }
    };
    const sandbox = {
      self: {
        addEventListener: (type, handler) => listeners.set(type, handler),
        location: { origin: 'https://truckvision.test', href: 'https://truckvision.test/sw.js' }
      },
      caches: {
        match: async () => undefined,
        open: name => {
          assert.equal(name, 'truckvision360-v319');
          return { then: onOpened => onOpened(cache) };
        }
      },
      fetch: async () => response,
      URL,
    };

    vm.runInNewContext(read('sw.js'), sandbox, { filename: 'sw.js' });

    let responsePromise;
    listeners.get('fetch')({
      request: {
        method: 'GET',
        mode,
        url: 'https://truckvision.test' + url
      },
      waitUntil: promise => lifetimePromises.push(promise),
      respondWith: promise => { responsePromise = promise; }
    });

    assert.equal(lifetimePromises.length, 1, 'cache lifetime must be registered before asynchronous work');
    assert.strictEqual(await responsePromise, response, 'cache storage must not delay the network response');
    await writeStarted;

    let lifetimeSettled = false;
    const lifetime = lifetimePromises[0].then(() => { lifetimeSettled = true; });
    await Promise.resolve();

    if (failWrite) {
      await lifetime;
      assert.equal(lifetimeSettled, true, 'cache write failure must release the worker lifetime');
    } else {
      assert.equal(lifetimeSettled, false, 'worker lifetime must cover the pending cache write');
      releaseWrite();
      await lifetime;
      assert.equal(lifetimeSettled, true, 'worker lifetime must settle after the cache write');
    }
  }

  await verifyNetworkWrite({ url: '/vehicle-physics.js?v=20261202-03', mode: 'same-origin', failWrite: false });
  await verifyNetworkWrite({ url: '/truckvision.js?v=20261202-06', mode: 'same-origin', failWrite: false });
  await verifyNetworkWrite({ url: '/articulated-planner.js?v=20261202-03', mode: 'same-origin', failWrite: false });
  await verifyNetworkWrite({ url: '/planner-worker.js?v=20261202-02', mode: 'same-origin', failWrite: false });
  await verifyNetworkWrite({ url: '/camera-geometry.js?v=20261202-01', mode: 'same-origin', failWrite: false });
  await verifyNetworkWrite({ url: '/icon-512.png', mode: 'no-cors', failWrite: true });
});


test('service worker does not serve stale query-versioned assets while offline', async () => {
  async function verifyExactCacheMatch({ path: resourcePath, mode }) {
    const listeners = new Map();
    const cacheLookups = [];
    const globalCacheLookups = [];
    const lifetimePromises = [];
    const staleVersion = { source: 'stale-query-version' };
    const currentCache = {
      match: async request => {
        cacheLookups.push(request);
        return undefined;
      },
      put: async () => {}
    };
    const sandbox = {
      self: {
        addEventListener: (type, handler) => listeners.set(type, handler),
        location: { origin: 'https://truckvision.test', href: 'https://truckvision.test/sw.js' }
      },
      caches: {
        match: async request => {
          globalCacheLookups.push(request);
          return staleVersion;
        },
        open: async name => {
          assert.equal(name, 'truckvision360-v319');
          return currentCache;
        }
      },
      fetch: async () => { throw new Error('offline'); },
      URL
    };

    vm.runInNewContext(read('sw.js'), sandbox, { filename: 'sw.js' });

    const resourceRequest = {
      method: 'GET',
      mode,
      url: 'https://truckvision.test' + resourcePath
    };
    let responsePromise;
    listeners.get('fetch')({
      request: resourceRequest,
      waitUntil: promise => lifetimePromises.push(promise),
      respondWith: promise => { responsePromise = promise; }
    });

    assert.ok(responsePromise);
    await assert.rejects(responsePromise, /offline|Offline resource unavailable/);
    await Promise.all(lifetimePromises);
    assert.equal(cacheLookups.length, 1);
    assert.equal(cacheLookups[0], resourceRequest);
    assert.equal(globalCacheLookups.length, 0,
      'a stale response in another origin cache must not satisfy this app request');
  }

  await verifyExactCacheMatch({ path: '/vehicle-physics.js?v=20261202-03', mode: 'same-origin' });
  await verifyExactCacheMatch({ path: '/truckvision.js?v=20261202-06', mode: 'same-origin' });
  await verifyExactCacheMatch({ path: '/articulated-planner.js?v=20261202-03', mode: 'same-origin' });
  await verifyExactCacheMatch({ path: '/planner-worker.js?v=20261202-02', mode: 'same-origin' });
  await verifyExactCacheMatch({ path: '/camera-geometry.js?v=20261202-01', mode: 'same-origin' });
  await verifyExactCacheMatch({ path: '/icon.svg?v=20261201-8', mode: 'no-cors' });
});
