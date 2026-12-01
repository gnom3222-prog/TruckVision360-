'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const root = path.join(__dirname, '..');
const read = file => fs.readFileSync(path.join(root, file), 'utf8');
const png = file => fs.readFileSync(path.join(root, file));

function assertPngDimensions(file, width, height) {
  const bytes = png(file);
  assert.deepEqual([...bytes.subarray(0, 8)], [137, 80, 78, 71, 13, 10, 26, 10], file + ' must be a PNG');
  assert.equal(bytes.readUInt32BE(16), width, file + ' width');
  assert.equal(bytes.readUInt32BE(20), height, file + ' height');
}

test('iOS home-screen metadata references a valid 180px touch icon', () => {
  const html = read('index.html');
  assert.match(html, /<meta name="apple-mobile-web-app-capable" content="yes">/);
  assert.match(html, /<meta name="apple-mobile-web-app-title" content="TruckVision 360">/);
  assert.match(html, /<link rel="apple-touch-icon" sizes="180x180" href="\.\/apple-touch-icon\.png">/);
  assertPngDimensions('apple-touch-icon.png', 180, 180);
});

test('web app manifest advertises a valid 512px raster install icon', () => {
  const manifest = JSON.parse(read('manifest.webmanifest'));
  const icon = manifest.icons.find(item =>
    item.src === './icon-512.png' &&
    item.sizes === '512x512' &&
    item.type === 'image/png' &&
    String(item.purpose).split(/\s+/).includes('maskable')
  );
  assert.ok(icon, 'manifest must expose the 512px PNG icon for install surfaces');
  assertPngDimensions('icon-512.png', 512, 512);
});

test('service worker rotates its cache and pre-caches both raster icons', () => {
  const sw = read('sw.js');
  assert.match(sw, /const CACHE = 'truckvision360-v305';/);
  assert.match(sw, /'\.\/apple-touch-icon\.png'/);
  assert.match(sw, /'\.\/icon-512\.png'/);
});
