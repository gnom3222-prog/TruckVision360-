'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const root=path.resolve(__dirname,'..');
const html=fs.readFileSync(path.join(root,'index.html'),'utf8');
const camera=fs.readFileSync(path.join(root,'camera-measure.js'),'utf8');

test('camera recovery control is exposed in the measurement panel',()=>{
 assert.match(html,/id="cameraRefresh"[^>]*>Восстановить изображение/);
 assert.match(camera,/\$\('cameraRefresh'\)\?\.addEventListener\('click',refreshVideoLayer\)/);
});

test('video layer recovery reuses only the existing live stream',()=>{
 const start=camera.indexOf('function refreshVideoLayer(){');
 const end=camera.indexOf('function stop(){',start);
 assert.ok(start>=0&&end>start,'recovery function must be defined before stop()');
 const recovery=camera.slice(start,end);
 assert.match(recovery,/track\.readyState!=='live'/);
 assert.match(recovery,/v\.srcObject=null/);
 assert.match(recovery,/v\.srcObject=activeStream/);
 assert.match(recovery,/v\.play\(\)/);
 assert.doesNotMatch(recovery,/getUserMedia/);
});

test('recovery invalidates calibration and repeatability before resuming measurements',()=>{
 const start=camera.indexOf('function refreshVideoLayer(){');
 const end=camera.indexOf('function stop(){',start);
 const recovery=camera.slice(start,end);
 for(const token of ['Hcal=null','referencePoints=null','clearGateRepeatability(true)','clearObstacleRepeatability(true)','clearPlaneConfirmation()','startFrameObservation(activeStream)']){
  assert.ok(recovery.includes(token),'missing recovery invariant: '+token);
 }
});

test('recovery does not silently reacquire a camera stream',()=>{
 const start=camera.indexOf('function refreshVideoLayer(){');
 const end=camera.indexOf('function stop(){',start);
 const recovery=camera.slice(start,end);
 assert.doesNotMatch(recovery,/navigator\.mediaDevices|getUserMedia/);
 assert.match(recovery,/отдельным нажатием/);
});
