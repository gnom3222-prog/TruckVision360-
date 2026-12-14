'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

test('iOS standalone viewport exposes safe-area insets', () => {
  const html = fs.readFileSync(path.join(__dirname, '..', 'index.html'), 'utf8');
  const viewport = html.match(/<meta\\s+name=["']viewport["'][^>]*>/i);
  assert.ok(viewport, 'viewport meta tag must exist');
  assert.match(viewport[0], /viewport-fit=cover/i);
  assert.match(html, /safe-area-inset-(?:top|right|bottom|left)/i);
});
