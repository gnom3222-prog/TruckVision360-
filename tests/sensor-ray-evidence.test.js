'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const perception=require('../sensor-perception.js');

function frame(rayOverrides){
 const timestamp=Date.now();
 const coverage={
  coordinateFrame:'vehicle-local',rangeReferencePoint:'tractor-rear-axle',
  complete:true,blindZones:[],
  sensorModels:[{
   id:'front-lidar',source:'lidar',timestamp,health:'healthy',
   extrinsics:{
    referencePoint:'tractor-rear-axle',
    position:{x:3.2,y:0,z:2.6},
    orientation:{yawDeg:0,pitchDeg:0,rollDeg:0},
    positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2
   },
   fieldOfView:{horizontalDeg:120,verticalDeg:30},
   calibration:{id:'ray-test',method:'synthetic-test-fixture',status:'declared'}
  }],
  sectors:[{
   startDeg:0,endDeg:360,minRangeM:0.2,maxRangeM:60,
   source:'lidar',sensorIds:['front-lidar'],timestamp,health:'healthy',occluded:false
  }]
 };
 if(rayOverrides!==undefined){
  coverage.rayEvidence=Array.isArray(rayOverrides)?rayOverrides:[rayOverrides];
 }
 return {
  frameId:'ray-evidence-test',timestamp,coordinateFrame:'vehicle-local',
  vehiclePose:{
   x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',
   positionUncertaintyM:0.02,headingUncertaintyDeg:0.2
  },
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage,objects:[]
 };
}
function ray(overrides={}){
 const timestamp=Date.now();
 return {
  id:'ray-001',sensorId:'front-lidar',timestamp,
  azimuthDeg:10,elevationDeg:0,rangeM:45,
  rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
  returnType:'no-return',measurementStatus:'valid',
  noReturnReason:'valid-no-return',
  ...overrides
 };
}

test('valid LiDAR no-return evidence is exposed only as an uncertain centerline, never as free-space area',()=>{
 const f=frame(ray());
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.status,'reported-rays-present');
 assert.equal(result.rayCount,1);
 assert.equal(result.hitRayCount,0);
 assert.equal(result.noReturnRayCount,1);
 assert.equal(result.centerlineOnlyEvidence,true);
 assert.equal(result.freeSpaceAreaVerified,false);
 assert.equal(result.routeFreeSpaceVerified,false);
 assert.ok(result.rays[0].reportedNoReturnCenterlineEnd.x>result.rays[0].originVehicleLocal.x);
 assert.ok(result.rays[0].angularHalfWidthAtLowerRangeM>0);
 assert.ok(result.rays[0].rearAxleRangeIntervalM[0]>result.rays[0].rangeIntervalM[0]);
});

test('valid LiDAR hit evidence is reported as a return point and not as a no-return segment',()=>{
 const f=frame(ray({returnType:'hit',noReturnReason:undefined,rangeM:8}));
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.hitRayCount,1);
 assert.equal(result.noReturnRayCount,0);
 assert.ok(result.rays[0].hitPointVehicleLocal);
 assert.equal(result.rays[0].reportedNoReturnCenterlineEnd,null);
 assert.equal(result.freeSpaceAreaVerified,false);
});

test('ray evidence requires explicit quality, range uncertainty and angular uncertainty',()=>{
 for(const patch of [
  {measurementStatus:'invalid'},
  {rangeUncertaintyM:undefined},
  {angularUncertaintyDeg:undefined},
  {returnType:'no-return',noReturnReason:undefined}
 ]){
  const f=frame(ray(patch));
  assert.ok(perception.validateFrame(f).length>0);
 }
});

test('ray evidence must reference a LiDAR inside its declared horizontal and vertical FOV',()=>{
 const outsideHorizontal=frame(ray({azimuthDeg:61}));
 assert.ok(perception.validateFrame(outsideHorizontal).some(message=>message.includes('горизонтальный FOV')));
 const outsideVertical=frame(ray({elevationDeg:16}));
 assert.ok(perception.validateFrame(outsideVertical).some(message=>message.includes('вертикальный FOV')));
 const camera=frame(ray({sensorId:'left-camera'}));
 camera.coverage.sensorModels.push({
  ...camera.coverage.sensorModels[0],id:'left-camera',source:'camera',
  calibration:{id:'ray-test-camera',method:'synthetic-test-fixture',status:'declared'}
 });
 camera.coverage.sectors[0].source='fused';
 camera.coverage.sectors[0].sensorIds.push('left-camera');
 assert.ok(perception.validateFrame(camera).some(message=>message.includes('должен ссылаться на LiDAR')));
});

test('ray evidence timestamp and uncertainty-expanded range must fit the matching coverage sector',()=>{
 const stale=frame(ray({timestamp:Date.now()-300}));
 assert.ok(perception.validateFrame(stale).some(message=>message.includes('timestamp')));
 const tooFar=frame(ray({rangeM:57,rangeUncertaintyM:0.05}));
 assert.ok(perception.validateFrame(tooFar).some(message=>message.includes('интервал дальности')));
});

test('ray direction is transformed by sensor extrinsics before selecting the vehicle coverage sector',()=>{
 const f=frame(ray({azimuthDeg:10}));
 f.coverage.sensorModels[0].extrinsics.orientation.yawDeg=180;
 f.coverage.sectors=[
  {startDeg:0,endDeg:180,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false},
  {startDeg:180,endDeg:360,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false}
 ];
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.ok(result.rays[0].vehicleBearingDeg>180&&result.rays[0].vehicleBearingDeg<200);
});

test('overlapping sector assignments are rejected as ambiguous for a measured ray',()=>{
 const f=frame(ray({azimuthDeg:-170}));
 f.coverage.sensorModels[0].fieldOfView.horizontalDeg=360;
 f.coverage.sectors=[
  {startDeg:0,endDeg:200,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false},
  {startDeg:180,endDeg:360,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false}
 ];
 assert.ok(perception.validateFrame(f).some(message=>message.includes('перекрывающиеся угловые интервалы')));
 assert.equal(perception.assessLidarRayEvidence(f).status,'invalid');
});

test('a zero-degree vertical LiDAR FOV remains a scan-plane-only ray declaration',()=>{
 const f=frame(ray({elevationDeg:0}));
 f.coverage.sensorModels[0].fieldOfView.verticalDeg=0;
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.rays[0].scanPlaneOnly,true);
 assert.equal(result.freeSpaceAreaVerified,false);
});

test('absence of measured rays is explicitly not assessed and does not imply an empty scene',()=>{
 const f=frame();
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.status,'not-assessed');
 assert.equal(result.rayCount,0);
 assert.equal(result.freeSpaceAreaVerified,false);
 assert.equal(result.routeFreeSpaceVerified,false);
});

test('full 360 by 180 degree FOV accepts wrapped horizontal boundaries but rejects a ray with no sector azimuth',()=>{
 const wrapped=frame(ray({azimuthDeg:180}));
 wrapped.coverage.sensorModels[0].fieldOfView={horizontalDeg:360,verticalDeg:180};
 assert.deepEqual(perception.validateFrame(wrapped),[]);

 const vertical=frame(ray({azimuthDeg:0,elevationDeg:90}));
 vertical.coverage.sensorModels[0].fieldOfView={horizontalDeg:360,verticalDeg:180};
 assert.ok(perception.validateFrame(vertical).some(message=>message.includes('вертикальный луч')));
});

test('a ray uncertainty interval crossing adjacent sectors requires both sectors to declare the LiDAR',()=>{
 const f=frame(ray({azimuthDeg:180,rangeM:30}));
 f.coverage.sensorModels[0].fieldOfView.horizontalDeg=360;
 f.coverage.sectors=[
  {startDeg:0,endDeg:180,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false},
  {startDeg:180,endDeg:360,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:f.timestamp,health:'healthy',occluded:false}
 ];
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.ok(result.rays[0].sectorAngularMarginDeg>0);
 assert.ok(result.rays[0].rearAxleRangeIntervalM[1]<60);

 const missingLink=frame(ray({azimuthDeg:180,rangeM:30}));
 missingLink.coverage.sensorModels[0].fieldOfView.horizontalDeg=360;
 missingLink.coverage.sensorModels.push({
  ...missingLink.coverage.sensorModels[0],id:'rear-lidar',
  extrinsics:{...missingLink.coverage.sensorModels[0].extrinsics,
   position:{x:-2.1,y:0,z:2.4},orientation:{yawDeg:180,pitchDeg:0,rollDeg:0}},
  calibration:{id:'ray-test-rear',method:'synthetic-test-fixture',status:'declared'}
 });
 missingLink.coverage.sectors=[
  {startDeg:0,endDeg:180,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['front-lidar'],timestamp:missingLink.timestamp,health:'healthy',occluded:false},
  {startDeg:180,endDeg:360,minRangeM:0.2,maxRangeM:60,source:'lidar',sensorIds:['rear-lidar'],timestamp:missingLink.timestamp,health:'healthy',occluded:false}
 ];
 assert.ok(perception.validateFrame(missingLink).some(message=>message.includes('не связан с этим LiDAR')));
});
