'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const source = fs.readFileSync(path.join(__dirname, '..', 'camera-measure.js'), 'utf8');

test('camera permission denial releases acquired media and clears preview before reporting', () => {
  const catchStart = source.indexOf('}catch(e){', source.indexOf('async function start()'));
  const cleanup = source.indexOf('failedStream?.getTracks().forEach(t=>t.stop())', catchStart);
  const clearPreview = source.indexOf('v.srcObject=null', cleanup);
  const permissionMessage = source.indexOf("NotAllowedError:navigator.standalone===true", clearPreview);
  assert.notEqual(catchStart, -1, 'camera start must have an explicit failure handler');
  assert.ok(cleanup > catchStart, 'failed camera streams must be stopped');
  assert.ok(clearPreview > cleanup, 'failed preview must be detached');
  assert.ok(permissionMessage > clearPreview, 'permission failure guidance must be shown only after cleanup');
});

test('standalone PWA permission failure explains force-quit and Safari-tab fallback without bypassing consent', () => {
  const start = source.indexOf("NotAllowedError:navigator.standalone===true");
  assert.notEqual(start, -1, 'standalone PWA permission branch must remain explicit');
  const end = source.indexOf("NotFoundError:", start);
  const branch = source.slice(start, end);
  assert.match(branch, /полностью закройте TruckVision в переключателе приложений/i);
  assert.match(branch, /обычной вкладке Safari/i);
  assert.match(branch, /не гарантированное исправление/i);
  assert.doesNotMatch(branch, /автоматически разреш|обойти разрешен/i);
});

test('regular Safari permission failure directs the operator to site camera settings', () => {
  const start = source.indexOf("NotAllowedError:navigator.standalone===true");
  const end = source.indexOf("NotFoundError:", start);
  const branch = source.slice(start, end);
  assert.match(branch, /настройках Safari/i);
  assert.match(branch, /нажмите «Включить камеру» ещё раз/i);
});
