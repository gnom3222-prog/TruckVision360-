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
   beamModel:{id:'front-lidar-beam',shape:'elliptical-cone',divergenceConvention:'full-angle',horizontalFullAngleDeg:0.2,verticalFullAngleDeg:0.2,source:'manufacturer-spec',status:'declared'},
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
  id:'ray-001',pulseId:'pulse-001',returnIndex:0,returnCount:1,sensorId:'front-lidar',timestamp,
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
 assert.ok(result.rays[0].beamFootprint.horizontalRadiusAtFarRangeM>0);
 assert.ok(result.rays[0].beamFootprint.verticalRadiusAtFarRangeM>0);
 assert.ok(result.rays[0].beamFootprint.conservativeHorizontalEnvelopeHalfWidthAtFarRangeM>result.rays[0].beamFootprint.horizontalRadiusAtFarRangeM);
 assert.equal(result.rays[0].beamFootprint.status,'declared-not-verified');
 assert.equal(result.beamFootprintAssessed,true);
 assert.equal(result.beamEnvelopeVerified,false);
 assert.equal(result.pulseCount,1);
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

test('LiDAR FOV validation includes extrinsic orientation uncertainty and half beam divergence',()=>{
 const horizontal=frame(ray({azimuthDeg:59.7}));
 assert.ok(perception.validateFrame(horizontal).some(message=>message.includes('горизонтальный FOV')&&message.includes('расходимости')));
 const vertical=frame(ray({elevationDeg:14.7}));
 assert.ok(perception.validateFrame(vertical).some(message=>message.includes('вертикальный FOV')&&message.includes('расходимости')));
});

test('multi-return pulse groups require complete ordered returns from one synchronized ray',()=>{
 const f=frame();
 const timestamp=f.timestamp;
 f.coverage.rayEvidence=[
  ray({id:'pulse-return-near',pulseId:'pulse-multi-1',timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:20}),
  ray({id:'pulse-return-far',pulseId:'pulse-multi-1',timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:1,returnCount:2,rangeM:25})
 ];
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.pulseCount,1);
 assert.equal(result.multiReturnPulseCount,1);
 assert.equal(result.hitRayCount,2);
 assert.equal(result.noReturnRayCount,0);
});

test('incomplete, duplicate-index and mixed no-return pulse groups are rejected',()=>{
 const incomplete=frame(ray({pulseId:'pulse-incomplete',returnIndex:0,returnCount:2}));
 assert.ok(perception.validateFrame(incomplete).some(message=>message.includes('число записей не совпадает')));
 const duplicate=frame();
 const timestamp=duplicate.timestamp;
 duplicate.coverage.rayEvidence=[
  ray({id:'pulse-duplicate-a',pulseId:'pulse-duplicate',timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:20}),
  ray({id:'pulse-duplicate-b',pulseId:'pulse-duplicate',timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:21})
 ];
 assert.ok(perception.validateFrame(duplicate).some(message=>message.includes('returnIndex повторяется')));
 const mixed=frame();
 const mixedTimestamp=mixed.timestamp;
 mixed.coverage.rayEvidence=[
  ray({id:'pulse-mixed-no-return',pulseId:'pulse-mixed',timestamp:mixedTimestamp,returnType:'no-return',noReturnReason:'valid-no-return',returnIndex:0,returnCount:2}),
  ray({id:'pulse-mixed-hit',pulseId:'pulse-mixed',timestamp:mixedTimestamp,returnType:'hit',noReturnReason:undefined,returnIndex:1,returnCount:2,rangeM:25})
 ];
 assert.ok(perception.validateFrame(mixed).some(message=>message.includes('no-return не может смешиваться')));
});

test('ray evidence requires an explicit declared LiDAR beam model',()=>{
 const f=frame(ray());
 delete f.coverage.sensorModels[0].beamModel;
 assert.ok(perception.validateFrame(f).some(message=>message.includes('beamModel')));
 const invalid=frame(ray());
 invalid.coverage.sensorModels[0].beamModel.horizontalFullAngleDeg=0;
 assert.ok(perception.validateFrame(invalid).some(message=>message.includes('beamModel')));
});
