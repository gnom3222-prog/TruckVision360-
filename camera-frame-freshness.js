(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionFrameFreshness=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';

 // Pure state tracker. The caller supplies monotonic timestamps and increasing
 // numeric frame IDs from requestVideoFrameCallback (or a tested fallback).
 // It deliberately does not request permissions, own timers, or reconnect streams.
 function createFrameFreshnessMonitor(options={}){
  const staleAfterMs=options.staleAfterMs===undefined?750:options.staleAfterMs;
  const startupGraceMs=options.startupGraceMs===undefined?1500:options.startupGraceMs;
  if(!Number.isFinite(staleAfterMs)||staleAfterMs<=0||
     !Number.isFinite(startupGraceMs)||startupGraceMs<0){
   throw new Error('Frame freshness thresholds must be finite; staleAfterMs > 0 and startupGraceMs >= 0.');
  }
  let active=false,startedAt=null,lastFrameAt=null,lastFrameId=null;
  function start(now){
   if(!Number.isFinite(now))throw new Error('A finite monotonic start timestamp is required.');
   active=true;startedAt=now;lastFrameAt=null;lastFrameId=null;
   return snapshot(now);
  }
  function stop(){
   active=false;startedAt=null;lastFrameAt=null;lastFrameId=null;
   return {state:'stopped',fresh:false,frameId:null,ageMs:null};
  }
  function observe(frameId,now){
   if(!active)return {state:'stopped',fresh:false,frameId:null,ageMs:null};
   if(!Number.isFinite(now)||!Number.isSafeInteger(frameId)||frameId<0)
    throw new Error('A non-negative safe-integer frame ID and finite monotonic timestamp are required.');
   if(lastFrameAt!==null&&now<lastFrameAt)
    throw new Error('Frame timestamps must be monotonic.');
   if(lastFrameId!==null&&frameId<lastFrameId)
    throw new Error('Frame IDs must be monotonic; restart observation after a stream reset.');
   if(frameId!==lastFrameId){lastFrameId=frameId;lastFrameAt=now;}
   return snapshot(now);
  }
  function snapshot(now){
   if(!active)return {state:'stopped',fresh:false,frameId:null,ageMs:null};
   if(!Number.isFinite(now))throw new Error('A finite monotonic timestamp is required.');
   if(now<startedAt)throw new Error('Snapshot timestamp precedes monitor start.');
   if(lastFrameAt!==null&&now<lastFrameAt)
    throw new Error('Snapshot timestamp precedes last observed frame.');
   if(lastFrameAt===null){
    const waitingMs=now-startedAt;
    return {state:waitingMs<=startupGraceMs?'warming':'stale',fresh:false,frameId:null,ageMs:null,waitingMs};
   }
   const ageMs=now-lastFrameAt;
   return {state:ageMs<=staleAfterMs?'fresh':'stale',fresh:ageMs<=staleAfterMs,frameId:lastFrameId,ageMs};
  }
  return Object.freeze({start,observe,snapshot,stop});
 }
 return Object.freeze({createFrameFreshnessMonitor});
});
