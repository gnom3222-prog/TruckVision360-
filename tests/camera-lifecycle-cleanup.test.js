'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const source = fs.readFileSync(path.join(__dirname, '..', 'camera-measure.js'), 'utf8');

test('camera stop invalidates pending starts and releases every active media track', () => {
  const start = source.indexOf('function stop(){');
  const end = source.indexOf('\nfunction choose(', start);
  assert.notEqual(start, -1, 'camera stop handler must exist');
  assert.ok(end > start, 'camera stop handler boundary must be identifiable');
  const stop = source.slice(start, end);
  assert.match(stop, /stopFrameObservation\(\)/, 'frame observation must stop');
  assert.match(stop, /streamRequestId\+\+/, 'in-flight camera acquisition must be invalidated');
  assert.match(stop, /startPending=false/, 'pending state must be cleared');
  assert.match(stop, /activeStream\?\.getTracks\(\)\.forEach\(t=>t\.stop\(\)\)/, 'all acquired tracks must be stopped');
  assert.match(stop, /v\.srcObject=null/, 'video preview must be detached');
  assert.match(stop, /Hcal=null/, 'camera calibration must be invalidated');
});

test('page entering the background stops an active or pending camera request', () => {
  const start = source.indexOf("document.addEventListener('visibilitychange'");
  const end = source.indexOf("window.addEventListener('pagehide',stop)", start);
  assert.notEqual(start, -1, 'visibility lifecycle handler must exist');
  assert.ok(end > start, 'visibility handler must precede pagehide cleanup');
  const handler = source.slice(start, end);
  assert.match(handler, /document\.visibilityState==='hidden'/);
  assert.match(handler, /stream\|\|startPending/);
  assert.match(handler, /stop\(\)/);
});

test('pagehide always invokes camera cleanup', () => {
  assert.match(source, /window\.addEventListener\('pagehide',stop\)/);
});
