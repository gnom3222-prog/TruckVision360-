'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');

const root=path.resolve(__dirname,'..');
const html=fs.readFileSync(path.join(root,'index.html'),'utf8');
const camera=fs.readFileSync(path.join(root,'camera-measure.js'),'utf8');

test('frame freshness helper loads before camera measurement module',()=>{
 const helper=html.indexOf('camera-frame-freshness.js');
 const cameraScript=html.indexOf('camera-measure.js');
 assert.notEqual(helper,-1);
 assert.notEqual(cameraScript,-1);
 assert.ok(helper<cameraScript);
});

test('camera refuses to start when freshness monitor is unavailable',()=>{
 assert.match(camera,/if\(!frameMonitor\)[\s\S]{0,180}измерение камеры заблокировано/i);
});

test('camera measurement requires a fresh callback-backed frame before locking',()=>{
 assert.match(camera,/frameMonitor\.snapshot\(performance\.now\(\)\)/);
 assert.match(camera,/if\(!freshness\.fresh\)[\s\S]{0,220}Измерение заблокировано/i);
});

test('frame observation uses presentedFrames when supported and a time fallback otherwise',()=>{
 assert.match(camera,/requestVideoFrameCallback/);
 assert.match(camera,/metadata\?\.presentedFrames/);
 assert.match(camera,/requestAnimationFrame/);
});

test('camera stop and muted-track paths stop frame observation',()=>{
 assert.match(camera,/function stop\(\)\{stopFrameObservation\(\)/);
 assert.match(camera,/const invalidateMutedFrame=\(\)=>\{[\s\S]{0,100}stopFrameObservation\(\)/);
});
