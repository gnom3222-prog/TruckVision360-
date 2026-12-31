'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const root = path.join(__dirname, '..');
const read = file => fs.readFileSync(path.join(root, file), 'utf8');

test('installed PWA camera flow does not open external link sheets', () => {
  // WebKit #332895 reports a standalone Home Screen web-app permission lock
  // after an in-app target=_blank sheet is dismissed. Keep the active app
  // shell and camera controller free of this trigger. This static regression
  // guard does not reproduce or fix the iOS shell bug.
  for (const file of ['index.html', 'camera-measure.js']) {
    const source = read(file);
    assert.doesNotMatch(source, /<a\b[^>]*\btarget\s*=\s*["']_blank["']/i,
      file + ' must not open target=_blank sheets from the installed app flow');
    assert.doesNotMatch(source, /\bwindow\.open\s*\(/,
      file + ' must not open a secondary browsing context from the installed app flow');
  }
});

test('iPhone camera preview remains inline and muted', () => {
  // WebKit can route a playing video without playsinline into its native
  // full-screen player. Keep the preview element configured for inline use.
  const html = read('index.html');
  const video = html.match(/<video\b[^>]*\bid=["']measureVideo["'][^>]*>/i);
  assert.ok(video, 'index.html must contain the measureVideo preview element');
  assert.match(video[0], /\bplaysinline\b/i,
    'measureVideo must request inline playback on iPhone');
  assert.match(video[0], /\bmuted\b/i,
    'measureVideo must be muted for inline autoplay compatibility');
});
