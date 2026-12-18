'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const frames=require('../geometry-frame-transform.js');

const transform={
 schemaVersion:'truckvision-planar-frame-transform-v1',
 fromFrame:'trailer-local-v1',toFrame:'vehicle-frame-v1',
 unit:'m',handedness:'right',axisConvention:'x-forward-y-left',
 translation:{x:10,y:2},yawRad:Math.PI/2,yawUncertaintyRad:0
};

test('validates explicit frame identity, units and axis convention',()=>{
 assert.equal(frames.validateTransform(transform).valid,true);
 assert.equal(frames.validateTransform({...transform,unit:'cm'}).valid,false);
 assert.equal(frames.validateTransform({...transform,handedness:'left'}).valid,false);
 assert.equal(frames.validateTransform({...transform,axisConvention:'x-right-y-forward'}).valid,false);
});

test('transforms trailer-local point into vehicle frame with translation and yaw',()=>{
 const point=frames.transformPoint({x:2,y:0},transform);
 assert.ok(Math.abs(point.x-10)<1e-12);
 assert.ok(Math.abs(point.y-4)<1e-12);
});

test('inverse transform round-trips points and swaps frame identity',()=>{
 const inverse=frames.invertTransform(transform);
 assert.equal(inverse.fromFrame,'vehicle-frame-v1');
 assert.equal(inverse.toFrame,'trailer-local-v1');
 const original={x:2.5,y:-1.25};
 const roundTrip=frames.transformPoint(frames.transformPoint(original,transform),inverse);
 assert.ok(Math.abs(roundTrip.x-original.x)<1e-12);
 assert.ok(Math.abs(roundTrip.y-original.y)<1e-12);
 assert.equal(inverse.yawUncertaintyRad,transform.yawUncertaintyRad);
});

test('inverse transform rejects invalid source transforms',()=>{
 assert.throws(()=>frames.invertTransform({...transform,translation:{x:NaN,y:0}}),/translation/);
});

test('propagates point and transform translation bounds conservatively',()=>{
 const result=frames.transformPointBounds(
  {x:2,y:0},{x:0.1,y:0.2},{...transform,yawUncertaintyRad:0.01},{x:0.03,y:0.04}
 );
 const angular=2*Math.hypot(2.1,0.2)*Math.sin(0.01/2);
 assert.ok(Math.abs(result.bounds.x-(0.23+angular))<1e-12);
 assert.ok(Math.abs(result.bounds.y-(0.14+angular))<1e-12);
 assert.equal(result.method,'axis-aligned worst-case interval propagation');
});

test('rejects missing translation uncertainty instead of assuming zero',()=>{
 assert.throws(()=>frames.transformPointBounds(
  {x:0,y:0},{x:0.1,y:0.1},transform,null
 ),/translation bounds/);
});

test('rejects non-finite point and malformed transform',()=>{
 assert.throws(()=>frames.transformPoint({x:NaN,y:0},transform),/finite/);
 assert.throws(()=>frames.transformPoint({x:0,y:0},{...transform,yawRad:Infinity}),/yawRad/);
});

test('propagates translation and yaw uncertainty into the inverse frame',()=>{
 const source={...transform,yawUncertaintyRad:0.01};
 const result=frames.invertTransformBounds(source,{x:0.03,y:0.04});
 const angular=2*Math.hypot(10.03,2.04)*Math.sin(0.01/2);
 assert.ok(Math.abs(result.translationBounds.x-(0.04+angular))<1e-12);
 assert.ok(Math.abs(result.translationBounds.y-(0.03+angular))<1e-12);
 assert.equal(result.transform.fromFrame,'vehicle-frame-v1');
 assert.equal(result.transform.toFrame,'trailer-local-v1');
 assert.equal(result.method,'inverse-frame axis-aligned worst-case interval propagation');
});

test('inverse uncertainty propagation rejects missing bounds',()=>{
 assert.throws(()=>frames.invertTransformBounds(transform,null),/translation bounds/);
});
