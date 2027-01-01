'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const source = fs.readFileSync(path.join(__dirname, '..', 'index.html'), 'utf8');

test('standalone camera workflow does not open external links in an in-app sheet', () => {
  // WebKit bug 332895 reports that dismissing a target=_blank sheet can
  // leave a Home Screen web app unable to request camera permission.
  // Keep navigation in the current browsing context unless a device-tested
  // recovery design is added deliberately.
  const blankTargetAnchor = /<a\b(?=[^>]*\btarget\s*=\s*["']_blank["'])[^>]*>/i;
  assert.doesNotMatch(source, blankTargetAnchor,
    'avoid target=_blank links that open an in-app sheet in iOS Home Screen PWA');
});

test('standalone app does not open external browsing contexts programmatically', () => {
  assert.doesNotMatch(source, /\bwindow\s*\.\s*open\s*\(/i,
    'avoid programmatic external sheets that can trigger the WebKit camera permission lock');
});
