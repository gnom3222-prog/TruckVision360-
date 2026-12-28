'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {createFrameFreshnessMonitor}=require('../camera-frame-freshness.js');

test('monitor waits for first frame then reports fresh frames',()=>{
 const monitor=createFrameFreshnessMonitor({startupGraceMs:1000,staleAfterMs:500});
 assert.equal(monitor.start(10).state,'warming');
 assert.equal(monitor.snapshot(900).state,'warming');
 assert.equal(monitor.observe(1,950).state,'fresh');
 assert.equal(monitor.observe(2,1100).fresh,true);
});
test('monitor fails closed when frame callbacks stop',()=>{
 const monitor=createFrameFreshnessMonitor({staleAfterMs:200});
 monitor.start(0);
 monitor.observe(7,50);
 assert.equal(monitor.snapshot(250).state,'fresh');
 const stale=monitor.snapshot(251);
 assert.equal(stale.state,'stale');
 assert.equal(stale.fresh,false);
 assert.equal(stale.frameId,7);
});
test('repeated callback for same frame does not refresh its age',()=>{
 const monitor=createFrameFreshnessMonitor({staleAfterMs:100});
 monitor.start(0);
 monitor.observe(3,10);
 assert.equal(monitor.observe(3,80).fresh,true);
 assert.equal(monitor.observe(3,111).fresh,false);
});
test('out-of-order frame IDs are rejected instead of refreshing stale evidence',()=>{
 const monitor=createFrameFreshnessMonitor({staleAfterMs:100});
 monitor.start(0);
 monitor.observe(10,10);
 assert.throws(()=>monitor.observe(9,90),/Frame IDs must be monotonic/);
 assert.equal(monitor.snapshot(111).fresh,false);
});
test('stop clears frame evidence and inactive observations stay stopped',()=>{
 const monitor=createFrameFreshnessMonitor();
 monitor.start(0);
 monitor.observe(1,20);
 assert.equal(monitor.stop().state,'stopped');
 assert.equal(monitor.observe(2,30).state,'stopped');
});
test('invalid thresholds and non-monotonic timestamps are rejected',()=>{
 assert.throws(()=>createFrameFreshnessMonitor({staleAfterMs:0}));
 const monitor=createFrameFreshnessMonitor();
 monitor.start(10);
 monitor.observe(1,20);
 assert.throws(()=>monitor.observe(2,19),/monotonic/);
 const later=createFrameFreshnessMonitor({staleAfterMs:100});
 later.start(10);
 later.observe(1,30);
 assert.throws(()=>later.snapshot(29),/precedes last observed frame/);
});

test('invalid frame identifiers are rejected instead of becoming freshness evidence',()=>{
 const monitor=createFrameFreshnessMonitor({staleAfterMs:100});
 monitor.start(0);
 for(const frameId of [-1,0.5,NaN,Infinity,Number.MAX_SAFE_INTEGER+1]){
  assert.throws(()=>monitor.observe(frameId,10),
   /non-negative safe-integer frame ID/);
 }
 assert.equal(monitor.snapshot(101).fresh,false);
});
