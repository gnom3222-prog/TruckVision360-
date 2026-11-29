'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const perception=require('../sensor-perception.js');

function completeCoverage(timestamp=Date.now()){
 const sensorModels=[
  {id:'front-lidar',source:'lidar',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:3.2,y:0,z:2.6},orientation:{yawDeg:0,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:120,verticalDeg:30},calibration:{id:'test-front',method:'synthetic-test-fixture',status:'declared'}},
  {id:'rear-lidar',source:'lidar',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:-2.1,y:0,z:2.4},orientation:{yawDeg:180,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:120,verticalDeg:30},calibration:{id:'test-rear',method:'synthetic-test-fixture',status:'declared'}},
  {id:'left-camera',source:'camera',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:1.2,y:1.1,z:2.8},orientation:{yawDeg:90,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:100,verticalDeg:60},calibration:{id:'test-left',method:'synthetic-test-fixture',status:'declared'}},
  {id:'right-camera',source:'camera',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:1.2,y:-1.1,z:2.8},orientation:{yawDeg:-90,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:100,verticalDeg:60},calibration:{id:'test-right',method:'synthetic-test-fixture',status:'declared'}}
 ];
 return {
  coordinateFrame:'vehicle-local',rangeReferencePoint:'tractor-rear-axle',complete:true,blindZones:[],sensorModels,
  sectors:[{
   startDeg:0,endDeg:360,minRangeM:0.2,maxRangeM:60,
   source:'fused',sensorIds:sensorModels.map(model=>model.id),
   timestamp,health:'healthy',occluded:false
  }]
 };
}
function frame(overrides={}){
 const timestamp=Date.now();
 return {
  frameId:'frame-1',timestamp,coordinateFrame:'vehicle-local',
  vehiclePose:{x:5,y:7,heading:Math.PI/2,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:completeCoverage(timestamp),
  objects:[{
   id:'obj-1',type:'pallet',pose:{x:10,y:2,heading:0},
   dimensions:{length:1.2,width:0.8},confidence:0.98,source:'fused'
  }],
  ...overrides
 };
}
test('accepts a fresh fused perception frame with declared complete 360 degree coverage',()=>{
 assert.deepEqual(perception.validateFrame(frame()),[]);
 const summary=perception.coverageSummary(frame().coverage);
 assert.equal(summary.azimuthCoverageDeg,360);
 assert.equal(summary.declaredMaximumRangeM,60);
 assert.equal(summary.minimumDetectionRangeM,0.2);
});

test('requires declared physical sensor extrinsics, field of view and calibration metadata',()=>{
 const valid=frame();
 assert.deepEqual(perception.validateFrame(valid),[]);
 const summary=perception.coverageSummary(valid.coverage);
 assert.equal(summary.sensorExtrinsicsDeclared,true);
 assert.equal(summary.sensorExtrinsicsVerified,false);
 assert.equal(summary.sensorModels.length,4);
 assert.equal(summary.sensorModels[0].extrinsics.referencePoint,'tractor-rear-axle');

 const missing=frame();
 delete missing.coverage.sensorModels;
 assert.ok(perception.validateFrame(missing).some(e=>e.includes('sensorModels')));

 const unknown=frame();
 unknown.coverage.sectors[0].sensorIds=['unknown-sensor'];
 assert.ok(perception.validateFrame(unknown).some(e=>e.includes('неизвестный физический датчик')));
});

test('rejects invalid sensor origins, orientations, field of view and undeclared calibration',()=>{
 const badOrigin=frame();
 badOrigin.coverage.sensorModels[0].extrinsics.position.z=20;
 assert.ok(perception.validateFrame(badOrigin).some(e=>e.includes('extrinsics.position')));

 const badFov=frame();
 badFov.coverage.sensorModels[0].fieldOfView.horizontalDeg=0;
 assert.ok(perception.validateFrame(badFov).some(e=>e.includes('fieldOfView')));

 const badCalibration=frame();
 badCalibration.coverage.sensorModels[0].calibration.status='verified';
 assert.ok(perception.validateFrame(badCalibration).some(e=>e.includes('status="declared"')));
});

test('requires every declared sensor model to be referenced by a coverage sector',()=>{
 const unused=frame();
 unused.coverage.sensorModels.push({
  ...unused.coverage.sensorModels[0],id:'unused-sensor',
  calibration:{id:'unused',method:'synthetic-test-fixture',status:'declared'}
 });
 assert.ok(perception.validateFrame(unused).some(e=>e.includes('неиспользуемый датчик')));
});

test('rejects live frames without explicit sensor coverage metadata',()=>{
 const f=frame();
 delete f.coverage;
 assert.ok(perception.validateFrame(f).some(e=>e.includes('coverage')));
});
test('rejects stale and future frames',()=>{
 const now=Date.now();
 assert.ok(perception.validateFrame(frame({timestamp:now-2000,coverage:completeCoverage(now-2000)}),now).some(e=>e.includes('устарел')));
 assert.ok(perception.validateFrame(frame({timestamp:now+1000,coverage:completeCoverage(now+1000)}),now).some(e=>e.includes('будущем')));
});
test('rejects duplicate IDs, invalid confidence and unsupported frame',()=>{
 const timestamp=Date.now();
 const f=frame({coordinateFrame:'world',objects:[
  {id:'same',type:'wall',pose:{x:1,y:0,heading:0},dimensions:{length:2,width:0.2},confidence:1,source:'lidar'},
  {id:'same',type:'wall',pose:{x:2,y:0,heading:0},dimensions:{length:2,width:0.2},confidence:2,source:'camera'}
 ],coverage:completeCoverage(timestamp)});
 const errors=perception.validateFrame(f);
 assert.ok(errors.some(e=>e.includes('vehicle-local')));
 assert.ok(errors.some(e=>e.includes('повторяется')));
 assert.ok(errors.some(e=>e.includes('confidence')));
});
test('accepts adjacent sensor sectors when their union covers the full azimuth',()=>{
 const timestamp=Date.now();
 const base=completeCoverage(timestamp).sectors[0];
 const coverage=completeCoverage(timestamp);
 coverage.sectors=[0,90,180,270].map((startDeg,index)=>({
  ...base,startDeg,endDeg:startDeg+90,sensorIds:[['front-lidar'],['rear-lidar'],['left-camera'],['right-camera']][index]
 }));
 assert.deepEqual(perception.validateCoverage(coverage,timestamp),[]);
 const summary=perception.coverageSummary(coverage);
 assert.equal(summary.sectorCount,4);
 assert.equal(summary.declaredMaximumRangeM,60);
});

test('requires sector ranges to share the tractor rear axle fusion reference',()=>{
 const timestamp=Date.now();
 const f=frame();
 delete f.coverage.rangeReferencePoint;
 assert.ok(perception.validateFrame(f).some(e=>e.includes('rangeReferencePoint')));
 const coverage=completeCoverage(timestamp);
 coverage.sectors=[
  {...coverage.sectors[0],startDeg:0,endDeg:180,maxRangeM:60},
  {...coverage.sectors[0],startDeg:180,endDeg:360,maxRangeM:52}
 ];
 const summary=perception.coverageSummary(coverage);
 assert.equal(summary.rangeReferencePoint,'tractor-rear-axle');
 assert.deepEqual(summary.sectors.map(s=>s.maxRangeM),[60,52]);
});

test('rejects an angular gap and declared blind zones in sensor coverage',()=>{
 const timestamp=Date.now();
 const gap=completeCoverage(timestamp);
 gap.sectors=[
  {...gap.sectors[0],startDeg:0,endDeg:170},
  {...gap.sectors[0],startDeg:190,endDeg:360}
 ];
 assert.ok(perception.validateCoverage(gap,timestamp).some(e=>e.includes('угловой пробел')));
 const blind=completeCoverage(timestamp);
 blind.blindZones=[{startDeg:90,endDeg:100,reason:'occlusion'}];
 assert.ok(perception.validateCoverage(blind,timestamp).some(e=>e.includes('необследованные')));
});
test('rejects inadequate range, excessive near-field blind range and unhealthy sectors',()=>{
 const timestamp=Date.now();
 const short=completeCoverage(timestamp);
 short.sectors[0].maxRangeM=25;
 assert.ok(perception.validateCoverage(short,timestamp).some(e=>e.includes('50 м')));
 const near=completeCoverage(timestamp);
 near.sectors[0].minRangeM=0.8;
 assert.ok(perception.validateCoverage(near,timestamp).some(e=>e.includes('0,5 м')));
 const unhealthy=completeCoverage(timestamp);
 unhealthy.sectors[0].health='degraded';
 assert.ok(perception.validateCoverage(unhealthy,timestamp).some(e=>e.includes('healthy')));
});
test('rejects unsynchronized coverage timestamps and unconfirmed occlusion state',()=>{
 const timestamp=Date.now();
 const coverage=completeCoverage(timestamp);
 coverage.sectors[0].timestamp+=1000;
 coverage.sectors[0].occluded=true;
 const errors=perception.validateCoverage(coverage,timestamp);
 assert.ok(errors.some(e=>e.includes('250 мс')));
 assert.ok(errors.some(e=>e.includes('occluded')));
});
test('checks sensor timestamp, duplicate IDs, source consistency and planar LiDAR FOV',()=>{
 const staleSensor=frame();
 staleSensor.coverage.sensorModels[0].timestamp+=1000;
 assert.ok(perception.validateFrame(staleSensor).some(e=>e.includes('sensorModels[0].timestamp')));

 const duplicate=frame();
 duplicate.coverage.sensorModels[1].id=duplicate.coverage.sensorModels[0].id;
 assert.ok(perception.validateFrame(duplicate).some(e=>e.includes('id повторяется')));

 const sourceMismatch=frame();
 sourceMismatch.coverage.sectors[0].source='camera';
 assert.ok(perception.validateFrame(sourceMismatch).some(e=>e.includes('source не совпадает')));

 const planarLidar=frame();
 planarLidar.coverage.sensorModels[0].fieldOfView.verticalDeg=0;
 assert.deepEqual(perception.validateFrame(planarLidar),[],
  'a 2D LiDAR may declare a zero-degree vertical scan plane; that does not prove 3D coverage');
});

test('converts vehicle-local oriented boxes into map polygons',()=>{
 const result=perception.toObstacles(frame());
 assert.equal(result.length,1);
 assert.equal(result[0].kind,'perception-obstacle');
 assert.equal(result[0].polygon.length,4);
 const center=result[0].polygon.reduce((a,p)=>({x:a.x+p.x/4,y:a.y+p.y/4}),{x:0,y:0});
 assert.ok(Math.abs(center.x-3)<1e-9);
 assert.ok(Math.abs(center.y-17)<1e-9);
});
test('rejects an object outside the supported 60 m sensor range',()=>{
 const timestamp=Date.now();
 const f=frame({objects:[{id:'far',type:'truck',pose:{x:61,y:0,heading:0},dimensions:{length:12,width:2.5},confidence:0.9,source:'lidar'}],coverage:completeCoverage(timestamp)});
 assert.ok(perception.validateFrame(f).some(e=>e.includes('дальше 60 м')));
});

test('live frame requires a bounded tractor rear-axle pose and measured trailer heading',()=>{
 const missingTrailer=frame();
 delete missingTrailer.trailerPose;
 assert.ok(perception.validateFrame(missingTrailer).some(e=>e.includes('trailerPose.heading')));
 const missingReference=frame();
 delete missingReference.vehiclePose.referencePoint;
 assert.ok(perception.validateFrame(missingReference).some(e=>e.includes('referencePoint')));
 const unboundedPose=frame();
 unboundedPose.vehiclePose.positionUncertaintyM=0;
 assert.ok(perception.validateFrame(unboundedPose).some(e=>e.includes('positionUncertaintyM')));
 const unboundedTrailer=frame();
 unboundedTrailer.trailerPose.headingUncertaintyDeg=0;
 assert.ok(perception.validateFrame(unboundedTrailer).some(e=>e.includes('trailerPose.headingUncertaintyDeg')));
});


test('screens detected objects against declared horizontal sensor FOV without claiming hardware visibility',()=>{
 const f=frame({objects:[{
  id:'front-object',type:'pallet',pose:{x:10,y:0,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar']
 }]});
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessObjectVisibility(f);
 assert.equal(result.status,'horizontal-fov-consistent');
 assert.equal(result.assessedObjectCount,1);
 assert.equal(result.possibleHorizontalFovCount,1);
 assert.equal(result.objects[0].status,'possible-horizontal-fov-overlap');
 assert.ok(result.objects[0].centerWithinHorizontalFov.includes('front-lidar'));
 assert.equal(result.verticalFovAssessed,false);
 assert.equal(result.physicalVisibilityVerified,false);
});

test('flags a detected object outside the selected sensor declared horizontal FOV',()=>{
 const f=frame({objects:[{
  id:'side-object',type:'pallet',pose:{x:0,y:10,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar']
 }]});
 const result=perception.assessObjectVisibility(f);
 assert.equal(result.objects[0].status,'outside-declared-horizontal-fov');
 assert.equal(result.outsideDeclaredHorizontalFovCount,1);
 assert.equal(result.physicalVisibilityVerified,false);
});

test('reports possible plan-view occlusion but does not claim 3D occlusion proof',()=>{
 const f=frame({objects:[
  {id:'target',type:'pallet',pose:{x:10,y:0,heading:0},
   dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar']},
  {id:'blocker',type:'wall',pose:{x:6,y:0,heading:0},
   dimensions:{length:1,width:2},confidence:0.99,source:'fused'}
 ]});
 const result=perception.assessObjectVisibility(f);
 const target=result.objects.find(item=>item.id==='target');
 assert.equal(target.status,'potentially-occluded-in-plan-view');
 assert.deepEqual(target.potentialPlanarOccluders,['blocker']);
 assert.equal(result.occlusionAssessment,'3d-center-ray-screening-only-when-height-datum-and-intervals-are-present; otherwise-2d-plan-view-only');
 assert.equal(result.verticalFovAssessed,false);
});

test('validates optional per-object sensor provenance identifiers',()=>{
 const f=frame();
 f.objects[0].sensorIds=['missing-sensor'];
 assert.ok(perception.validateFrame(f).some(error=>error.includes('неизвестный датчик')));
});


test('assesses vertical FOV only when an explicit map-ground vehicle height and attitude datum are present',()=>{
 const f=frame({objects:[{
  id:'elevated-object',type:'pallet',pose:{x:10,y:0,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
  verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}
 }]});
 const noDatum=perception.assessObjectVisibility(f);
 assert.equal(noDatum.verticalFovAssessed,false);
 assert.equal(noDatum.objects[0].verticalStatus,'not-assessed');
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessObjectVisibility(f);
 assert.equal(result.verticalFovAssessed,true);
 assert.equal(result.objects[0].verticalStatus,'possible-vertical-fov-overlap');
 assert.ok(result.objects[0].sensorResults.find(item=>item.sensorId==='front-lidar').verticalFov.centerWithin);
 assert.equal(result.physicalVisibilityVerified,false);
});

test('flags an object outside the declared vertical FOV without claiming physical visibility',()=>{
 const f=frame({objects:[{
  id:'low-object',type:'pallet',pose:{x:10,y:0,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
  verticalRange:{zMin:0,zMax:0.2,uncertainty:0.03,reference:'map-ground'}
 }]});
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessObjectVisibility(f);
 assert.equal(result.objects[0].verticalStatus,'outside-declared-vertical-fov');
 assert.equal(result.outsideDeclaredVerticalFovCount,1);
 assert.equal(result.physicalVisibilityVerified,false);
});

test('rejects a partial vertical pose datum instead of assuming a zero-height or level vehicle',()=>{
 const f=frame();
 f.vehiclePose.referenceHeightM=1;
 const errors=perception.validateFrame(f);
 assert.ok(errors.some(error=>error.includes('verticalDatum')));
 assert.ok(errors.some(error=>error.includes('referenceHeightUncertaintyM')));
 assert.ok(errors.some(error=>error.includes('pitchDeg')));
});

test('screens a 3D center ray against a blocker only when both objects have measured height intervals',()=>{
 const f=frame({objects:[
  {id:'target-3d',type:'pallet',pose:{x:10,y:0,heading:0},
   dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
   verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}},
  {id:'blocker-3d',type:'wall',pose:{x:6,y:0,heading:0},
   dimensions:{length:1,width:2},confidence:0.99,source:'fused',
   verticalRange:{zMin:2.9,zMax:3.2,uncertainty:0.05,reference:'map-ground'}}
 ]});
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessObjectVisibility(f);
 const target=result.objects.find(item=>item.id==='target-3d');
 assert.deepEqual(target.potential3dCenterRayOccluders,['blocker-3d']);
 assert.equal(result.possible3dCenterRayOcclusionCount,1);
 assert.equal(result.physicalVisibilityVerified,false);
});

test('does not promote a 2D planar blocker to a 3D occlusion without measured blocker height',()=>{
 const f=frame({objects:[
  {id:'target-unknown-blocker',type:'pallet',pose:{x:10,y:0,heading:0},
   dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
   verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}},
  {id:'blocker-without-height',type:'wall',pose:{x:6,y:0,heading:0},
   dimensions:{length:1,width:2},confidence:0.99,source:'fused'}
 ]});
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const target=perception.assessObjectVisibility(f).objects.find(item=>item.id==='target-unknown-blocker');
 assert.deepEqual(target.potential3dCenterRayOccluders,[]);
 assert.deepEqual(target.unknownHeightPlanarOccluders,['blocker-without-height']);
});


test('treats a zero-degree vertical LiDAR FOV as a scan plane, not volumetric vertical coverage',()=>{
 const f=frame({objects:[{
  id:'scan-plane-object',type:'beam',pose:{x:10,y:0,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
  verticalRange:{zMin:3.5,zMax:3.7,uncertainty:0.03,reference:'map-ground'}
 }]});
 f.coverage.sensorModels[0].fieldOfView.verticalDeg=0;
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const result=perception.assessObjectVisibility(f);
 const vertical=result.objects[0].sensorResults.find(item=>item.sensorId==='front-lidar').verticalFov;
 assert.equal(vertical.scanPlaneOnly,true);
 assert.equal(vertical.status,'possible-vertical-fov-overlap');
 assert.equal(vertical.centerWithin,false);
 assert.equal(result.physicalVisibilityVerified,false);
});


test('does not flag a 3D center-ray occlusion when the blocker height interval misses the ray',()=>{
 const f=frame({objects:[
  {id:'target-above-blocker',type:'pallet',pose:{x:10,y:0,heading:0},
   dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
   verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}},
  {id:'low-blocker',type:'wall',pose:{x:6,y:0,heading:0},
   dimensions:{length:1,width:2},confidence:0.99,source:'fused',
   verticalRange:{zMin:0,zMax:1,uncertainty:0.05,reference:'map-ground'}}
 ]});
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 assert.deepEqual(perception.validateFrame(f),[]);
 const target=perception.assessObjectVisibility(f).objects.find(item=>item.id==='target-above-blocker');
 assert.deepEqual(target.potentialPlanarOccluders,['low-blocker']);
 assert.deepEqual(target.potential3dCenterRayOccluders,[]);
});

test('vehicle pitch and roll alter the map-ground vertical FOV transform',()=>{
 const f=frame({objects:[{
  id:'sloped-road-object',type:'pallet',pose:{x:10,y:0,heading:0},
  dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
  verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}
 }]});
 f.vehiclePose={
  ...f.vehiclePose,verticalDatum:'map-ground',referenceHeightM:1,
  referenceHeightUncertaintyM:0.02,pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
 };
 const flat=perception.assessObjectVisibility(f).objects[0].sensorResults.find(item=>item.sensorId==='front-lidar').verticalFov;
 f.vehiclePose={...f.vehiclePose,pitchDeg:8,rollDeg:3};
 const tilted=perception.assessObjectVisibility(f).objects[0].sensorResults.find(item=>item.sensorId==='front-lidar').verticalFov;
 assert.notDeepEqual(tilted.verticalAngleRangeDeg,flat.verticalAngleRangeDeg);
});


test('rejects a missing vehicle pose without throwing while checking optional vertical metadata',()=>{
 const f=frame();
 delete f.vehiclePose;
 assert.ok(perception.validateFrame(f).some(error=>error.includes('vehiclePose')));
});
