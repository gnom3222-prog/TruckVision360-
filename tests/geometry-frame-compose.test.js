'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {composeTransforms}=require('../geometry-frame-compose.js');
const base={schemaVersion:'truckvision-planar-frame-transform-v1',unit:'m',handedness:'right',axisConvention:'x-forward-y-left',yawUncertaintyRad:0};
const ab={...base,fromFrame:'A',toFrame:'B',translation:{x:1,y:0},yawRad:Math.PI/2};
const bc={...base,fromFrame:'B',toFrame:'C',translation:{x:0,y:2},yawRad:Math.PI/2};
test('composes chained rigid transforms in the declared frame order',()=>{
 const r=composeTransforms(ab,{x:0,y:0},bc,{x:0,y:0});
 assert.equal(r.transform.fromFrame,'A'); assert.equal(r.transform.toFrame,'C');
 assert.ok(Math.abs(r.transform.translation.x)<1e-12);
 assert.ok(Math.abs(r.transform.translation.y-3)<1e-12);
 assert.ok(Math.abs(r.transform.yawRad-Math.PI)<1e-12);
});
test('rejects disconnected frame chains and missing uncertainty bounds',()=>{
 assert.throws(()=>composeTransforms(ab,{x:0,y:0},{...bc,fromFrame:'X'},{x:0,y:0}),/chain/);
 assert.throws(()=>composeTransforms(ab,null,bc,{x:0,y:0}),/bounds/);
});
test('propagates interval and angular uncertainty conservatively',()=>{
 const a={...ab,yawUncertaintyRad:0.01};
 const b={...bc,yawUncertaintyRad:0.02};
 const r=composeTransforms(a,{x:0.1,y:0.2},b,{x:0.03,y:0.04});
 assert.ok(r.translationBounds.x>=0.03+0.2);
 assert.ok(r.translationBounds.y>=0.04+0.1);
 assert.equal(r.transform.yawUncertaintyRad,0.03);
});
test('caps accumulated angular uncertainty at the transform contract maximum',()=>{
 const a={...ab,yawUncertaintyRad:2.1};
 const b={...bc,yawUncertaintyRad:2.0};
 const r=composeTransforms(a,{x:0.01,y:0.01},b,{x:0.01,y:0.01});
 assert.equal(r.transform.yawUncertaintyRad,Math.PI);
 const validator=require('../geometry-frame-transform.js');
 assert.equal(validator.validateTransform(r.transform).valid,true);
});
