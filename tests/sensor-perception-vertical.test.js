'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const perception=require('../sensor-perception.js');

function frame(verticalRange){
 const timestamp=Date.now();
 return {
  frameId:'vertical-test',timestamp,coordinateFrame:'vehicle-local',
  coverage:{
   coordinateFrame:'vehicle-local',rangeReferencePoint:'tractor-rear-axle',complete:true,blindZones:[],
   sensorModels:[{
    id:'fusion-lidar',source:'lidar',timestamp,health:'healthy',
    extrinsics:{referencePoint:'tractor-rear-axle',position:{x:0,y:0,z:2},orientation:{yawDeg:0,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
    fieldOfView:{horizontalDeg:360,verticalDeg:30},
    calibration:{id:'vertical-test-calibration',method:'synthetic-test-fixture',status:'declared'}
   }],
   sectors:[{startDeg:0,endDeg:360,minRangeM:0.2,maxRangeM:60,
    source:'fused',sensorIds:['fusion-lidar'],timestamp,health:'healthy',occluded:false}]
  },
  vehiclePose:{x:10,y:20,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'beam-1',type:'overhead-beam',pose:{x:3,y:0,heading:0},
   dimensions:{length:2,width:0.2},confidence:0.95,source:'lidar',
   ...(verticalRange===undefined?{}:{verticalRange})
  }]
 };
}

test('perception frame preserves a measured vertical interval and uncertainty',()=>{
 const result=perception.toObstacles(frame({zMin:3.4,zMax:3.8,uncertainty:0.08,reference:'map-ground'}));
 assert.equal(result.length,1);
 assert.equal(result[0].zMin,3.4);
 assert.equal(result[0].zMax,3.8);
 assert.equal(result[0].zUncertainty,0.08);
});

test('perception frame remains backward compatible without vertical data',()=>{
 const result=perception.toObstacles(frame());
 assert.equal(result[0].zMin,undefined);
 assert.equal(result[0].zMax,undefined);
});

test('perception rejects malformed or inverted vertical intervals',()=>{
 const invalid=perception.validateFrame(frame({zMin:4,zMax:3,reference:'map-ground'}),Date.now());
 assert.ok(invalid.some(message=>message.includes('verticalRange')));
 const invalidUncertainty=perception.validateFrame(frame({zMin:2,zMax:3,uncertainty:4,reference:'map-ground'}),Date.now());
 assert.ok(invalidUncertainty.some(message=>message.includes('uncertainty')));
});

test('perception requires an explicit map-ground reference for vertical coordinates',()=>{
 const invalid=perception.validateFrame(frame({zMin:2,zMax:3}),Date.now());
 assert.ok(invalid.some(message=>message.includes('reference')));
});


test('vertical intervals require an explicit uncertainty instead of silently assuming zero',()=>{
 const invalid=perception.validateFrame(frame({zMin:2,zMax:3,reference:'map-ground'}),Date.now());
 assert.ok(invalid.some(message=>message.includes('verticalRange.uncertainty')));
});
