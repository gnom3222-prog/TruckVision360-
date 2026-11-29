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


function declareScanModel(f,overrides={}){
 f.coverage.sensorModels[0].scanModel={
  id:'front-lidar-scan-model',mode:'horizontal-sweep',
  coverageReference:'declared-horizontal-fov',
  maxAngularGapDeg:30,minimumAngularSamples:5,
  angularDedupToleranceDeg:0.01,rotationDirection:'increasing',
  maxScanDurationMs:500,maxInterPulseGapMs:100,maxInterScanGapMs:100,maxScanAgeMs:200,
  minAngularVelocityDegPerSec:0.1,maxAngularVelocityDegPerSec:10000,
  source:'measured',status:'declared',
  ...overrides
 };
 return f;
}
function scanRays(f,angles,scanId='scan-001',scanPlaneId='plane-0',scanOrdinal=0){
 return angles.map((azimuthDeg,index)=>ray({
  id:'scan-ray-'+index,pulseId:'scan-pulse-'+index,
  scanId,scanPlaneId,scanOrdinal,scanSequenceIndex:index,
  timestamp:f.timestamp-(angles.length-1-index)*10,azimuthDeg,
  elevationDeg:0,returnType:'hit',noReturnReason:undefined,rangeM:20
 }));
}

test('ray evidence without explicit scan identifiers is not misreported as a complete scan',()=>{
 const f=frame(ray());
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.scanSampling.status,'not-assessed');
 assert.equal(result.scanSampling.angularSamplingAssessed,false);
 assert.equal(result.scanSampling.angularCoverageVerified,false);
});

test('partial-FOV scan sampling includes both declared FOV boundaries',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-59.5,-29.75,0,29.75,59.5]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.status,'within-declared-angular-spacing');
 assert.equal(sampling.scanCount,1);
 assert.equal(sampling.scans[0].uniqueAngularSampleCount,5);
 assert.ok(Math.abs(sampling.scans[0].maxAngularGapDegObserved-29.75)<1e-9);
 assert.equal(sampling.angularCoverageVerified,false);
 assert.equal(sampling.scanContinuityVerified,false);
});

test('large angular gaps inside a declared scan are reported instead of interpolated away',()=>{
 const f=declareScanModel(frame(),{minimumAngularSamples:4,maxAngularGapDeg:30});
 f.coverage.rayEvidence=scanRays(f,[-59.5,-30,30,59.5]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.status,'sampling-gaps-or-insufficient-data');
 assert.equal(sampling.excessiveGapScanCount,1);
 assert.equal(sampling.scans[0].status,'angular-gap-exceeds-declared-limit');
 assert.equal(sampling.scans[0].largestGap.boundary,null);
 assert.equal(sampling.scans[0].largestGap.gapDeg,60);
});

test('full-circle scan sampling checks the wraparound gap across minus and plus 180 degrees',()=>{
 const f=declareScanModel(frame(),{maxAngularGapDeg:45,minimumAngularSamples:7});
 f.coverage.sensorModels[0].fieldOfView.horizontalDeg=360;
 f.coverage.rayEvidence=scanRays(f,[-150,-100,-50,0,50,100,150]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.fullCircle,true);
 assert.equal(scan.status,'angular-gap-exceeds-declared-limit');
 assert.equal(scan.maxAngularGapDegObserved,60);
 assert.ok(scan.largestGap.wraps);
});

test('repeated pulses at nearly identical azimuth do not inflate unique angular sample count',()=>{
 const f=declareScanModel(frame(),{minimumAngularSamples:2,angularDedupToleranceDeg:0.02});
 f.coverage.rayEvidence=scanRays(f,[10,10.005,10.01,10.015]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.uniqueAngularSampleCount,1);
 assert.equal(scan.duplicateAnglePulseCount,3);
 assert.equal(scan.status,'insufficient-angular-samples');
});

test('scan identifiers and declared scan model must be supplied together',()=>{
 const missingModel=frame(ray({scanId:'scan-1',scanPlaneId:'plane-0'}));
 assert.ok(perception.validateFrame(missingModel).some(message=>message.includes('без объявленной sensor.scanModel')));
 const missingIds=declareScanModel(frame(ray()));
 assert.ok(perception.validateFrame(missingIds).some(message=>message.includes('требует scanId и scanPlaneId')));
 const incompletePair=declareScanModel(frame(ray({scanId:'scan-1'})));
 assert.ok(perception.validateFrame(incompletePair).some(message=>message.includes('должны задаваться вместе')));
});

test('multi-return records from one pulse cannot be assigned to different scan planes',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[
  ray({id:'scan-multi-near',pulseId:'scan-multi',scanId:'scan-1',scanPlaneId:'plane-0',scanOrdinal:0,scanSequenceIndex:0,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:20}),
  ray({id:'scan-multi-far',pulseId:'scan-multi',scanId:'scan-1',scanPlaneId:'plane-1',scanOrdinal:0,scanSequenceIndex:0,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:1,returnCount:2,rangeM:25})
 ];
 assert.ok(perception.validateFrame(f).some(message=>message.includes('возвраты должны иметь один датчик, время, направление')));
});

test('invalid scan sampling declarations fail validation closed',()=>{
 const f=declareScanModel(frame());
 f.coverage.sensorModels[0].scanModel.maxAngularGapDeg=0;
 f.coverage.rayEvidence=scanRays(f,[-20,0,20,40,50]);
 assert.ok(perception.validateFrame(f).some(message=>message.includes('scanModel')));
});


test('scan timestamps follow the declared sequence and report bounded angular velocity',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-59.5,-29.75,0,29.75,59.5]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 const scan=sampling.scans[0];
 assert.equal(scan.temporalStatus,'within-declared-temporal-limits');
 assert.equal(scan.temporalContinuityAssessed,true);
 assert.equal(scan.scanDurationMs,40);
 assert.equal(scan.maxInterPulseGapMsObserved,10);
 assert.equal(scan.observedAngularVelocityMinDegPerSec,2975);
 assert.equal(scan.observedAngularVelocityMaxDegPerSec,2975);
 assert.equal(scan.scanContinuityVerified,false);
});

test('timestamps that reverse relative to scanSequenceIndex are reported as non-monotonic',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 const rays=f.coverage.rayEvidence;
 const timestamp=rays[1].timestamp;
 rays[1].timestamp=rays[2].timestamp;
 rays[2].timestamp=timestamp;
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.temporalStatus,'timestamps-not-in-sequence-order');
 assert.ok(scan.nonMonotonicTimestampCount>0);
});

test('scan rotation direction is checked against the declared sensor direction',()=>{
 const f=declareScanModel(frame(),{rotationDirection:'increasing'});
 f.coverage.rayEvidence=scanRays(f,[50,25,0,-25,-50]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.temporalStatus,'rotation-direction-mismatch');
 assert.equal(scan.rotationDirectionMismatchCount,4);
});

test('angular velocity outside the declared range is reported without inferring a free-space result',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-40,-20,0,20,40]);
 f.coverage.rayEvidence.forEach((item,index)=>{item.timestamp=f.timestamp-(4-index);});
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.freeSpaceAreaVerified,false);
 assert.equal(result.scanSampling.scans[0].temporalStatus,'angular-velocity-out-of-range');
 assert.equal(result.scanSampling.scans[0].angularVelocityOutOfRangeCount,4);
});

test('scan duration and inter-pulse gaps are checked independently',()=>{
 const f=declareScanModel(frame(),{maxScanDurationMs:30,maxInterPulseGapMs:50});
 f.coverage.rayEvidence=scanRays(f,[-40,-20,0,20,40]);
 const offsets=[150,140,20,10,0];
 f.coverage.rayEvidence.forEach((item,index)=>{item.timestamp=f.timestamp-offsets[index];});
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.scanDurationMs,150);
 assert.equal(scan.maxInterPulseGapMsObserved,120);
 assert.ok(scan.temporalWarnings.includes('scan-duration-exceeded'));
 assert.ok(scan.temporalWarnings.includes('inter-pulse-gap-exceeded'));
});

test('a scan older than its declared age limit is marked stale even inside frame synchronization tolerance',()=>{
 const f=declareScanModel(frame(),{maxScanAgeMs:50});
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 f.coverage.rayEvidence.forEach(item=>{item.timestamp-=100;});
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.scanAgeMs,100);
 assert.equal(scan.temporalStatus,'stale-scan');
});

test('missing sequence indices are counted as possible dropped pulses',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 f.coverage.rayEvidence.forEach((item,index)=>{item.scanSequenceIndex=[0,1,3,4,5][index];});
 assert.deepEqual(perception.validateFrame(f),[]);
 const scan=perception.assessLidarRayEvidence(f).scanSampling.scans[0];
 assert.equal(scan.temporalStatus,'sequence-index-gaps');
 assert.equal(scan.sequenceGapCount,1);
 assert.equal(scan.missingSequenceSampleCount,1);
});

test('duplicate sequence indices from different pulses are rejected',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 f.coverage.rayEvidence[2].scanSequenceIndex=1;
 assert.ok(perception.validateFrame(f).some(message=>message.includes('scanSequenceIndex повторяется')));
});

test('all returns of one pulse must share the same scan sequence index',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[
  ray({id:'seq-return-near',pulseId:'seq-multi',scanId:'scan-1',scanPlaneId:'plane-0',scanOrdinal:0,scanSequenceIndex:4,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:20}),
  ray({id:'seq-return-far',pulseId:'seq-multi',scanId:'scan-1',scanPlaneId:'plane-0',scanOrdinal:0,scanSequenceIndex:5,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:1,returnCount:2,rangeM:25})
 ];
 assert.ok(perception.validateFrame(f).some(message=>message.includes('возвраты должны иметь один датчик, время, направление')));
});

test('temporal scan declarations require direction, duration, pulse-gap, age and angular-speed bounds',()=>{
 const f=declareScanModel(frame());
 delete f.coverage.sensorModels[0].scanModel.rotationDirection;
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 assert.ok(perception.validateFrame(f).some(message=>message.includes('scanModel')));
});

function previousScanSummary(f,overrides={}){
 return {
  sensorId:'front-lidar',scanPlaneId:'plane-0',scanId:'scan-previous',
  scanOrdinal:10,firstTimestamp:f.timestamp-70,lastTimestamp:f.timestamp-50,
  pulseCount:5,firstSequenceIndex:0,lastSequenceIndex:4,
  ...overrides
 };
}

test('cross-scan continuity is assessed only against an explicit complete predecessor history',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'scan-current','plane-0',11);
 f.coverage.scanHistory={complete:true,previousScans:[previousScanSummary(f)]};
 assert.deepEqual(perception.validateFrame(f),[]);
 const cross=perception.assessLidarRayEvidence(f).scanSampling.crossScanContinuity;
 assert.equal(cross.status,'within-declared-inter-scan-limits');
 assert.equal(cross.assessed,true);
 assert.equal(cross.pairCount,1);
 assert.equal(cross.issueCount,0);
 assert.equal(cross.maxInterScanGapMsObserved,10);
 assert.equal(cross.scanContinuityVerified,false);
});

test('cross-scan ordinal skips and excessive time gaps are reported without interpolation',()=>{
 const f=declareScanModel(frame(),{maxInterScanGapMs:100});
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'scan-current','plane-0',12);
 f.coverage.scanHistory={complete:true,previousScans:[previousScanSummary(f,{
  scanOrdinal:10,firstTimestamp:f.timestamp-250,lastTimestamp:f.timestamp-200
 })]};
 assert.deepEqual(perception.validateFrame(f),[]);
 const cross=perception.assessLidarRayEvidence(f).scanSampling.crossScanContinuity;
 assert.equal(cross.status,'inter-scan-discontinuity');
 assert.equal(cross.missingScanCount,1);
 assert.ok(cross.pairs[0].warnings.includes('scan-ordinal-gap'));
 assert.ok(cross.pairs[0].warnings.includes('inter-scan-gap-exceeded'));
 assert.equal(cross.scanContinuityVerified,false);
});

test('cross-scan timestamp overlap and reversed ordinal order are reported',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'scan-current','plane-0',9);
 f.coverage.scanHistory={complete:true,previousScans:[previousScanSummary(f,{
  scanOrdinal:10,firstTimestamp:f.timestamp-70,lastTimestamp:f.timestamp-50
 })]};
 assert.deepEqual(perception.validateFrame(f),[]);
 const cross=perception.assessLidarRayEvidence(f).scanSampling.crossScanContinuity;
 assert.equal(cross.status,'inter-scan-discontinuity');
 assert.ok(cross.pairs[0].warnings.includes('scan-time-overlap-or-order-mismatch'));
});

test('missing or incomplete scan history is not reported as a successful cross-scan check',()=>{
 const noHistory=declareScanModel(frame());
 noHistory.coverage.rayEvidence=scanRays(noHistory,[-50,-25,0,25,50]);
 const unavailable=perception.assessLidarRayEvidence(noHistory).scanSampling.crossScanContinuity;
 assert.equal(unavailable.status,'not-assessed-history-unavailable');
 assert.equal(unavailable.assessed,false);
 const incomplete=declareScanModel(frame());
 incomplete.coverage.rayEvidence=scanRays(incomplete,[-50,-25,0,25,50]);
 incomplete.coverage.scanHistory={complete:false,previousScans:[previousScanSummary(incomplete)]};
 assert.deepEqual(perception.validateFrame(incomplete),[]);
 const result=perception.assessLidarRayEvidence(incomplete).scanSampling.crossScanContinuity;
 assert.equal(result.status,'not-assessed-history-incomplete');
 assert.equal(result.assessed,false);
});

test('scan history rejects malformed time ranges, unknown sensors and duplicate ordinals',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'scan-current','plane-0',11);
 f.coverage.scanHistory={complete:true,previousScans:[
  previousScanSummary(f,{firstTimestamp:f.timestamp-20,lastTimestamp:f.timestamp-40}),
  previousScanSummary(f,{scanId:'scan-duplicate-ordinal',scanOrdinal:10}),
  previousScanSummary(f,{scanId:'unknown-sensor',sensorId:'missing-lidar',scanOrdinal:9})
 ]};
 const errors=perception.validateFrame(f);
 assert.ok(errors.some(message=>message.includes('непустой интервал времени')));
 assert.ok(errors.some(message=>message.includes('scanOrdinal повторяется')));
 assert.ok(errors.some(message=>message.includes('неизвестную scanModel')||message.includes('LiDAR с объявленной scanModel')));
});

test('all returns of one pulse must share the same scan ordinal',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[
  ray({id:'ordinal-return-near',pulseId:'ordinal-multi',scanId:'scan-1',scanPlaneId:'plane-0',scanOrdinal:1,scanSequenceIndex:4,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:0,returnCount:2,rangeM:20}),
  ray({id:'ordinal-return-far',pulseId:'ordinal-multi',scanId:'scan-1',scanPlaneId:'plane-0',scanOrdinal:2,scanSequenceIndex:4,timestamp:f.timestamp,returnType:'hit',noReturnReason:undefined,returnIndex:1,returnCount:2,rangeM:25})
 ];
 assert.ok(perception.validateFrame(f).some(message=>message.includes('возвраты должны иметь один датчик, время, направление')));
});

test('scan-enabled LiDAR requires a scan ordinal and a declared maximum inter-scan gap',()=>{
 const missingOrdinal=declareScanModel(frame());
 missingOrdinal.coverage.rayEvidence=scanRays(missingOrdinal,[-50,-25,0,25,50]);
 delete missingOrdinal.coverage.rayEvidence[2].scanOrdinal;
 assert.ok(perception.validateFrame(missingOrdinal).some(message=>message.includes('scanOrdinal должен быть целым')));

 const inconsistentOrdinal=declareScanModel(frame());
 inconsistentOrdinal.coverage.rayEvidence=scanRays(inconsistentOrdinal,[-50,-25,0,25,50]);
 inconsistentOrdinal.coverage.rayEvidence[2].scanOrdinal=1;
 assert.ok(perception.validateFrame(inconsistentOrdinal).some(message=>message.includes('scanOrdinal должен совпадать')));

 const missingGapBound=declareScanModel(frame());
 delete missingGapBound.coverage.sensorModels[0].scanModel.maxInterScanGapMs;
 missingGapBound.coverage.rayEvidence=scanRays(missingGapBound,[-50,-25,0,25,50]);
 assert.ok(perception.validateFrame(missingGapBound).some(message=>message.includes('межсканового промежутка')));
});


test('scan history cannot reuse the current ordinal for a different scan ID',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'scan-current','plane-0',11);
 f.coverage.scanHistory={complete:true,previousScans:[
  previousScanSummary(f,{scanId:'scan-ordinal-collision',scanOrdinal:11})
 ]};
 const errors=perception.validateFrame(f);
 assert.ok(errors.some(message=>message.includes('scanOrdinal не может одновременно обозначать другой scanId текущего кадра')));
});


test('historical continuity for a sensor plane without a current scan is not reported as healthy',()=>{
 const f=declareScanModel(frame());
 const rearModel={...f.coverage.sensorModels[0],id:'rear-lidar',scanModel:{...f.coverage.sensorModels[0].scanModel,id:'rear-lidar-scan-model'}};
 f.coverage.sensorModels.push(rearModel);
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50],'front-current','plane-0',12);
 f.coverage.scanHistory={complete:true,previousScans:[
  previousScanSummary(f,{sensorId:'rear-lidar',scanId:'rear-scan-10',scanOrdinal:10,firstTimestamp:f.timestamp-100,lastTimestamp:f.timestamp-90}),
  previousScanSummary(f,{sensorId:'rear-lidar',scanId:'rear-scan-11',scanOrdinal:11,firstTimestamp:f.timestamp-80,lastTimestamp:f.timestamp-70})
 ]};
 const result=perception.assessLidarScanSampling(f.coverage,f.coverage.rayEvidence,f.timestamp);
 assert.equal(result.crossScanContinuity.status,'inter-scan-discontinuity');
 assert.equal(result.crossScanContinuity.missingCurrentScanGroupCount,1);
 assert.equal(result.crossScanContinuity.issueCount,1);
 assert.equal(result.crossScanContinuity.scanContinuityVerified,false);
});


function addSecondLidar(f,id='rear-lidar'){
 const base=f.coverage.sensorModels[0];
 const model={
  ...base,id,timestamp:f.timestamp,
  extrinsics:{...base.extrinsics,position:{...base.extrinsics.position,x:-3.2}},
  beamModel:{...base.beamModel,id:id+'-beam'},
  scanModel:{...base.scanModel,id:id+'-scan-model'},
  calibration:{...base.calibration,id:id+'-calibration'}
 };
 f.coverage.sensorModels.push(model);
 f.coverage.sectors[0].sensorIds.push(id);
 return model;
}
function scanRaysForSensor(f,sensorId,angles,scanId,scanPlaneId,scanOrdinal,timeOffsetMs=0){
 return scanRays(f,angles,scanId,scanPlaneId,scanOrdinal).map(item=>({
  ...item,id:sensorId+'-'+scanId+'-'+item.id,pulseId:sensorId+'-'+scanId+'-'+item.pulseId,
  sensorId,timestamp:item.timestamp-timeOffsetMs
 }));
}
function declareScanSynchronization(f,requiredPlanes,overrides={}){
 requiredPlanes.forEach(plane=>{
  const model=f.coverage.sensorModels.find(item=>item.id===plane.sensorId);
  if(model&&model.timestampUncertaintyMs===undefined)model.timestampUncertaintyMs=1;
 });
 f.coverage.scanSynchronization={
  status:'declared',clockDomainId:'fusion-clock-test',
  timestampBasis:'unix-epoch-ms',frameTimestampUncertaintyMs:1,
  maxInterSensorSkewMs:25,maxInterPlaneSkewMs:15,
  requiredPlanes:requiredPlanes.map(plane=>({...plane})),
  ...overrides
 };
 return f;
}

test('required LiDAR sensors are synchronized within the declared common fusion clock domain',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,10),
  ...scanRaysForSensor(f,'rear-lidar',[-50,-25,0,25,50],'rear-current','plane-0',22,20)
 ];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'within-declared-synchronization-limits');
 assert.equal(sampling.scanSynchronization.presentRequiredPlaneCount,2);
 assert.equal(sampling.scanSynchronization.maxInterSensorSkewMsObserved,10);
 assert.equal(sampling.routeBlocking,false);
});

test('cross-sensor midpoint skew beyond the declared bound blocks route readiness',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,10),
  ...scanRaysForSensor(f,'rear-lidar',[-50,-25,0,25,50],'rear-current','plane-0',22,100)
 ];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'inter-sensor-skew-exceeded');
 assert.equal(sampling.scanSynchronization.interSensorSkewIssueCount,1);
 assert.equal(sampling.routeBlocking,true);
 assert.ok(sampling.routeBlockReasons.includes('scan-synchronization-inter-sensor-skew-exceeded'));
});

test('required vertical planes of one LiDAR are synchronized independently',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-lower','lower',12,10),
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-upper','upper',13,50)
 ];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'lower'},
  {sensorId:'front-lidar',scanPlaneId:'upper'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'inter-plane-skew-exceeded');
 assert.equal(sampling.scanSynchronization.interPlaneSkewIssueCount,1);
 assert.equal(sampling.routeBlocking,true);
});

test('a missing required sensor plane is reported even when the other LiDAR is current',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,0);
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'missing-required-scan-plane');
 assert.equal(sampling.scanSynchronization.missingRequiredPlaneCount,1);
 assert.equal(sampling.routeBlocking,true);
});

test('a required scan older than its sensor age limit blocks route readiness',()=>{
 const f=declareScanModel(frame(),{maxScanAgeMs:50});
 f.coverage.rayEvidence=scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,100);
 const secondModel=addSecondLidar(f);
 secondModel.scanModel.maxScanAgeMs=50;
 f.coverage.rayEvidence.push(...scanRaysForSensor(f,'rear-lidar',[-50,-25,0,25,50],'rear-current','plane-0',22,100));
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'required-scan-stale-or-future');
 assert.equal(sampling.scanSynchronization.staleRequiredScanCount,2);
 assert.equal(sampling.routeBlocking,true);
});

test('declared synchronization without current ray data is not assessed and blocks route readiness',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=[];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessLidarRayEvidence(f);
 assert.equal(result.status,'not-assessed');
 assert.equal(result.scanSampling.scanSynchronization.status,'missing-required-scan-plane');
 assert.equal(result.scanSampling.scanSynchronization.missingRequiredPlaneCount,2);
 assert.equal(result.scanSampling.routeBlocking,true);
});

test('scan synchronization declaration rejects independent clock bases and duplicate required planes',()=>{
 const badClock=declareScanModel(frame());
 badClock.coverage.rayEvidence=scanRays(badClock,[-50,-25,0,25,50]);
 declareScanSynchronization(badClock,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'front-lidar',scanPlaneId:'plane-1'}
 ],{timestampBasis:'device-local-clocks'});
 assert.ok(perception.validateFrame(badClock).some(message=>message.includes('unix-epoch-ms')));

 const duplicate=declareScanModel(frame());
 duplicate.coverage.rayEvidence=scanRays(duplicate,[-50,-25,0,25,50]);
 declareScanSynchronization(duplicate,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'front-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.ok(perception.validateFrame(duplicate).some(message=>message.includes('обязательная плоскость повторяется')));
});

test('scan synchronization remains not assessed when no explicit multi-sensor policy is declared',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.status,'not-assessed-configuration-unavailable');
 assert.equal(sampling.scanSynchronization.configured,false);
 assert.equal(sampling.routeBlocking,false);
});


test('clock uncertainty is added to the observed inter-sensor midpoint skew',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,10),
  ...scanRaysForSensor(f,'rear-lidar',[-50,-25,0,25,50],'rear-current','plane-0',22,34)
 ];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sync=perception.assessLidarRayEvidence(f).scanSampling.scanSynchronization;
 assert.equal(sync.maxInterSensorSkewMsObserved,24);
 assert.equal(sync.maxInterSensorSkewUpperBoundMsObserved,26);
 assert.equal(sync.status,'inter-sensor-skew-exceeded');
});

test('clock uncertainty is included in the conservative required-scan age bound',()=>{
 const f=declareScanModel(frame(),{maxScanAgeMs:50});
 addSecondLidar(f);
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,49),
  ...scanRaysForSensor(f,'rear-lidar',[-50,-25,0,25,50],'rear-current','plane-0',22,49)
 ];
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
 ]);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sync=perception.assessLidarRayEvidence(f).scanSampling.scanSynchronization;
 assert.equal(sync.status,'required-scan-stale-or-future');
 assert.equal(sync.staleRequiredScanCount,2);
 assert.equal(sync.maxRequiredScanAgeMsObserved,51);
});

test('required sensor timestamps need an explicit positive uncertainty bound',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=scanRays(f,[-50,-25,0,25,50]);
 declareScanSynchronization(f,[
  {sensorId:'front-lidar',scanPlaneId:'plane-0'},
  {sensorId:'front-lidar',scanPlaneId:'plane-1'}
 ]);
 delete f.coverage.sensorModels[0].timestampUncertaintyMs;
 assert.ok(perception.validateFrame(f).some(message=>message.includes('timestampUncertaintyMs')));
});


test('multiple scan-enabled LiDAR sensors require an explicit synchronization policy even if one current stream is absent',()=>{
 const f=declareScanModel(frame());
 addSecondLidar(f);
 f.coverage.rayEvidence=scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-current','plane-0',12,10);
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.configured,false);
 assert.equal(sampling.routeBlocking,true);
 assert.ok(sampling.routeBlockReasons.includes('lidar-multi-sensor-synchronization-not-declared'));
});

test('multiple vertical planes of one scan-enabled LiDAR require an explicit synchronization policy',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-lower','lower',12,10),
  ...scanRaysForSensor(f,'front-lidar',[-50,-25,0,25,50],'front-upper','upper',13,20)
 ];
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.configured,false);
 assert.equal(sampling.routeBlocking,true);
 assert.ok(sampling.routeBlockReasons.includes('lidar-multi-sensor-synchronization-not-declared'));
});


test('historical vertical planes without a current synchronization policy block route readiness when ray data is absent',()=>{
 const f=declareScanModel(frame());
 f.coverage.rayEvidence=[];
 f.coverage.scanHistory={complete:true,previousScans:[
  {sensorId:'front-lidar',scanPlaneId:'lower',scanId:'previous-lower',scanOrdinal:10,firstTimestamp:f.timestamp-150,lastTimestamp:f.timestamp-120,pulseCount:5,firstSequenceIndex:0,lastSequenceIndex:4},
  {sensorId:'front-lidar',scanPlaneId:'upper',scanId:'previous-upper',scanOrdinal:10,firstTimestamp:f.timestamp-150,lastTimestamp:f.timestamp-120,pulseCount:5,firstSequenceIndex:0,lastSequenceIndex:4}
 ]};
 assert.deepEqual(perception.validateFrame(f),[]);
 const sampling=perception.assessLidarRayEvidence(f).scanSampling;
 assert.equal(sampling.scanSynchronization.configured,false);
 assert.equal(sampling.routeBlocking,true);
 assert.ok(sampling.routeBlockReasons.includes('lidar-multi-sensor-synchronization-not-declared'));
});
