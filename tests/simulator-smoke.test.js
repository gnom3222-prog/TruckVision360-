'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const physics=require('../vehicle-physics.js');
const planner=require('../articulated-planner.js');
const perception=require('../sensor-perception.js');
const cameraGeometry=require('../camera-geometry.js');

function completeCoverage(timestamp){
 const sensorModels=[
  {id:'front-lidar',source:'lidar',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:3.2,y:0,z:2.6},orientation:{yawDeg:0,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:120,verticalDeg:30},beamModel:{id:'test-front-beam',shape:'elliptical-cone',divergenceConvention:'full-angle',horizontalFullAngleDeg:0.2,verticalFullAngleDeg:0.2,source:'manufacturer-spec',status:'declared'},
   calibration:{id:'test-front',method:'synthetic-test-fixture',status:'declared'}},
  {id:'rear-lidar',source:'lidar',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:-2.1,y:0,z:2.4},orientation:{yawDeg:180,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:120,verticalDeg:30},beamModel:{id:'test-rear-beam',shape:'elliptical-cone',divergenceConvention:'full-angle',horizontalFullAngleDeg:0.2,verticalFullAngleDeg:0.2,source:'manufacturer-spec',status:'declared'},
   calibration:{id:'test-rear',method:'synthetic-test-fixture',status:'declared'}},
  {id:'left-camera',source:'camera',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:1.2,y:1.1,z:2.8},orientation:{yawDeg:90,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:100,verticalDeg:60},calibration:{id:'test-left',method:'synthetic-test-fixture',status:'declared'}},
  {id:'right-camera',source:'camera',timestamp,health:'healthy',
   extrinsics:{referencePoint:'tractor-rear-axle',position:{x:1.2,y:-1.1,z:2.8},orientation:{yawDeg:-90,pitchDeg:0,rollDeg:0},positionUncertaintyM:0.02,orientationUncertaintyDeg:0.2},
   fieldOfView:{horizontalDeg:100,verticalDeg:60},calibration:{id:'test-right',method:'synthetic-test-fixture',status:'declared'}}
 ];
 return {
  coordinateFrame:'vehicle-local',rangeReferencePoint:'tractor-rear-axle',complete:true,blindZones:[],sensorModels,
  sectors:[{startDeg:0,endDeg:360,minRangeM:0.2,maxRangeM:60,
   source:'fused',sensorIds:sensorModels.map(model=>model.id),
   timestamp,health:'healthy',occluded:false}]
 };
}

function bootSimulator(options={}){
 const root=path.join(__dirname,'..');
 const html=fs.readFileSync(path.join(root,'index.html'),'utf8');
 const source=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 const values={};
 for(const match of html.matchAll(/<([a-z][a-z0-9-]*)\b[^>]*\bid="([^"]+)"[^>]*>/gi)){
  const value=match[1].toLowerCase()==='input'?match[0].match(/\bvalue="([^"]*)"/):null;
  values[match[2]]=value?value[1]:'';
 }
 values.model='hybrid';
 const elements={};
 const frames=[];
 let drawCalls=0;
 let clock=Number.isFinite(options.now)?options.now:Date.now();
 let workerCreations=0;
 class SimulatorDate extends Date{
  static now(){return clock;}
 }
 const ctx={};
 for(const name of ['beginPath','moveTo','lineTo','setLineDash','stroke','closePath','fill','fillText','arc','clearRect','fillRect']){
  ctx[name]=()=>{if(name==='clearRect')drawCalls++;};
 }
 ctx.save=()=>{};
 ctx.restore=()=>{};
 const makeElement=(id,value='')=>({
  id,value,textContent:'',style:{},onclick:null,oninput:null,onchange:null,
  children:[],appendChild(child){this.children.push(child);return child;}
 });
 const getElementById=id=>{
  if(!elements[id])elements[id]=makeElement(id,values[id]??'');
  return elements[id];
 };
 for(const id of Object.keys(values))getElementById(id);
 elements.gatePositionUncertainty.value='0.05';
 elements.gateHeadingUncertaintyDeg.value='1';
 elements.gatePostWidthUncertainty.value='0.02';
 elements.gateDepthUncertainty.value='0.03';
 const canvas=getElementById('view');
 canvas.width=1000;
 canvas.height=650;
 canvas.getContext=()=>ctx;
 const windowObject={TruckVisionPhysics:options.physics||physics,TruckVisionPlanner:planner,TruckVisionPerception:perception,addEventListener:()=>{}};
 const sandbox={
  window:windowObject,
  document:{getElementById,createElement:tag=>makeElement(tag,'')},
  requestAnimationFrame:callback=>frames.push(callback),
  setTimeout:()=>1,
  clearTimeout:()=>{},
  Date:SimulatorDate,
  console
 };
 if(options.workerResult||options.trackWorker){
  sandbox.Worker=class TestWorker{
   constructor(url){this.url=url;this.terminated=false;workerCreations++;}
   postMessage(message){
    if(!options.workerResult)return;
    Promise.resolve().then(()=>{
     if(!this.terminated&&typeof this.onmessage==='function'){
      this.onmessage({data:{id:message.id,type:'result',result:options.workerResult}});
     }
    });
   }
   terminate(){this.terminated=true;}
  };
 }
 vm.runInNewContext(source,sandbox,{filename:'truckvision.js'});
 if(options.injectCoverage!==false){
  const setFrame=windowObject.TruckVisionSetPerceptionFrame;
  windowObject.TruckVisionSetPerceptionFrame=frame=>setFrame({
   ...frame,coverage:frame.coverage||completeCoverage(frame.timestamp)
  });
 }
 return {
  elements,frames,windowObject,
  advanceTime(ms){clock+=ms;},
  setNow(ms){clock=ms;},
  get workerCreations(){return workerCreations;},
  get drawCalls(){return drawCalls;}
 };
}


function validGateMeasurementProvenance(){
 return {
  schemaVersion:3,source:'browser-camera',method:'planar-homography-four-corner-reference',
  recordedAt:'2026-11-28T20:00:04.000Z',
   coplanarity:{confirmed:true,source:'operator-checkbox',referenceAndTargetSamePlane:true,visionVerified:false},
  independentMeasurementVerification:{confirmed:true,source:'operator-checkbox',method:'tape-or-laser-cross-check',visionVerified:false},
  camera:{requestedFacingMode:'environment',reportedFacingMode:'environment',videoWidth:1920,videoHeight:1080,deviceLabelPresent:false,
    lensModuleIdentification:'unverified',opticalZoomVerification:'unverified',lensDistortionCorrection:'not-applied',
    rollingShutterCorrection:'not-applied',intrinsicsCalibration:'not-calibrated'},
  reference:{referenceWidth:0.297,referenceHeight:0.210,sigmaPixels:2,sigmaReference:0.002},
  samples:[1,2,3].map(index=>({
   frameId:index,capturedAt:'2026-11-28T20:00:0'+index+'.000Z',videoTimeSeconds:index,
   frameWidth:1920,frameHeight:1080,width:3.8+(index-2)*0.002,height:4.1+(index-2)*0.002,
   sigmaWidth:0.01,sigmaHeight:0.01,coplanarityConfirmed:true,independentMeasurementConfirmed:true
  })),
  measurement:{
   width:3.802,height:4.102,sigmaWidth:0.01,sigmaHeight:0.01,
   nonlinearSensitivityModel:'axis-wise-±1sigma',
   jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
   jointSensitivityChecks:33,jointMismatchWidth:0.01,jointMismatchHeight:0.01
  },
  repeatability:{
   count:3,withinTolerance:true,meanWidth:3.8,meanHeight:4.1,
   rangeWidth:0.004,rangeHeight:0.004,sampleStdDevWidth:0.002,sampleStdDevHeight:0.002,
   widthTolerance:0.02,heightTolerance:0.02,widthEnvelopeBound:0.08,heightEnvelopeBound:0.12,
   uncertaintyModel:'observed-range-plus-per-frame-2sigma-screening'
  },
  mapRegistration:{
   positionSource:'operator-manual',headingSource:'operator-manual',
   anchor:{x:14.5,y:-2.25},headingDeg:37,
   poseUncertainty:{position:0.05,headingDeg:1},
   jambGeometry:{postWidth:0.25,depth:0.6,postWidthUncertainty:0.02,depthUncertainty:0.03},
   lintelGeometry:{enabled:false}
  },
  imagesStored:false,deviceIdentifiersStored:false,independenceClaimed:false
 };
}


function validCameraObstacleMeasurementProvenance({measurement,readings,repeatability,anchor,headingRadians,name,poseUncertainty,verticalMeasurement}){
 const reference={referenceWidth:0.297,referenceHeight:0.210,sigmaPixels:2,sigmaReference:0.002};
 return {
  schemaVersion:3,source:'browser-camera',method:'planar-homography-four-corner-reference',
  recordedAt:'2026-11-28T20:00:04.000Z',
  coplanarity:{confirmed:true,source:'operator-checkbox',referenceAndTargetSamePlane:true,visionVerified:false},
  independentMeasurementVerification:{confirmed:true,source:'operator-checkbox',method:'tape-or-laser-cross-check',visionVerified:false},
  camera:{requestedFacingMode:'environment',reportedFacingMode:'environment',videoWidth:1920,videoHeight:1080,deviceLabelPresent:false,
    lensModuleIdentification:'unverified',opticalZoomVerification:'unverified',lensDistortionCorrection:'not-applied',
    rollingShutterCorrection:'not-applied',intrinsicsCalibration:'not-calibrated'},
  reference,
  samples:readings.map((reading,index)=>({
   ...reading,frameId:index+1,capturedAt:'2026-11-28T20:00:0'+(index+1)+'.000Z',
   videoTimeSeconds:index+1,frameWidth:1920,frameHeight:1080,
   referenceWidth:reference.referenceWidth,referenceHeight:reference.referenceHeight,
   sigmaPixels:reference.sigmaPixels,sigmaReference:reference.sigmaReference,coplanarityConfirmed:true,independentMeasurementConfirmed:true
  })),
  measurement:{
   width:measurement.width,height:measurement.height,
   sigmaWidth:measurement.sigmaWidth,sigmaHeight:measurement.sigmaHeight,
   nonlinearSensitivityAvailable:measurement.nonlinearSensitivityAvailable,
   nonlinearWarning:measurement.nonlinearWarning,
   jointSensitivityAvailable:measurement.jointSensitivityAvailable,
   jointSensitivityFailure:measurement.jointSensitivityFailure,
   nonlinearSensitivityModel:measurement.nonlinearSensitivityModel,
   jointSensitivityModel:measurement.jointSensitivityModel,
   jointSensitivityChecks:measurement.jointSensitivityChecks,
   jointMismatchWidth:measurement.jointMismatchWidth,
   jointMismatchHeight:measurement.jointMismatchHeight
  },
  repeatability:{...repeatability},
  mapRegistration:{
   positionSource:'operator-manual',headingSource:'operator-manual',name,
   anchor:{...anchor},headingDeg:headingRadians*180/Math.PI,
   poseUncertainty:{...poseUncertainty}
  },
  verticalMeasurement:{...verticalMeasurement},
  imagesStored:false,deviceIdentifiersStored:false,independenceClaimed:false
 };
}

function calibrateSyntheticClearanceGeometry(elements){
 const syntheticValues={
  wheelbase:'3.8',hitchOffset:'0.58',kingpinAxles:'6.2',
  trailerKingpinToFront:'1.5',trailerLength:'13.6',trailerWidth:'2.55',
  trailerAxleSpacing:'1.31',trailerAxleSpacing12:'1.25',trailerAxleSpacing23:'1.35',tractorFrontOverhang:'5.1',
  tractorRearOverhang:'1.2',tractorBodyWidth:'2.55',
  cabOffset:'0.35',cabFront:'1.35',cabRear:'1.05',cabWidth:'2.5',
  tireLength:'0.72',tireWidth:'0.44',vehicleFootprintUncertainty:'0.05',
  tractorRearTireGroupWidth:'0.82',trailerTireGroupWidth:'0.82',
  mirrorOutboard:'0.35',mirrorLongitudinal:'3.0',mirrorLength:'0.8',
  tractorFrontTrack:'2.05',tractorRearTrack:'2.05',trailerTrack:'2.70',
  tractorSteeringTrack:'2.12'
 };
 const syntheticBounds={
  wheelbaseUncertainty:'0.03',hitchOffsetUncertainty:'0.02',
  kingpinAxlesUncertainty:'0.05',trailerKingpinToFrontUncertainty:'0.03',
  trailerLengthUncertainty:'0.05',trailerWidthUncertainty:'0.02',
  trailerAxleSpacingUncertainty:'0.02',trailerAxleSpacing12Uncertainty:'0.01',
  trailerAxleSpacing23Uncertainty:'0.01',tractorFrontOverhangUncertainty:'0.05',
  tractorRearOverhangUncertainty:'0.05',tractorBodyWidthUncertainty:'0.03',
  cabOffsetUncertainty:'0.02',cabFrontUncertainty:'0.03',
  cabRearUncertainty:'0.03',cabWidthUncertainty:'0.02',
  tireLengthUncertainty:'0.02',tireWidthUncertainty:'0.02',
  tractorRearTireGroupWidthUncertainty:'0.02',trailerTireGroupWidthUncertainty:'0.02',
  mirrorOutboardUncertainty:'0.02',mirrorLongitudinalUncertainty:'0.02',mirrorLengthUncertainty:'0.02',
  tractorFrontTrackUncertainty:'0.02',tractorRearTrackUncertainty:'0.02',
  trailerTrackUncertainty:'0.03',tractorSteeringTrackUncertainty:'0.02'
 };
 for(const [id,value] of Object.entries({...syntheticValues,...syntheticBounds})){
  assert.ok(elements[id], 'Synthetic calibration input is missing: '+id);
  elements[id].value=value;
 }
 const motionAxis=(min,max,uncertainty=0.005)=>({min,max,uncertainty});
 elements.cabMountHorizontalMotion.value=JSON.stringify({
  longitudinal:motionAxis(-0.02,0.02),lateral:motionAxis(-0.02,0.02),
  headingDeg:motionAxis(-0.5,0.5,0.1)
 });
 const mirrorMotion=offset=>({
  longitudinal:motionAxis(-0.01,0.01),lateral:motionAxis(-offset,offset),
  headingDeg:motionAxis(-0.4,0.4,0.1)
 });
 elements.mirrorHorizontalDeflection.value=JSON.stringify({
  left:mirrorMotion(0.02),right:mirrorMotion(0.025)
 });
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/,
  'Synthetic vehicle calibration must be accepted before a geometry test runs');
}


test('planner goal pose checks wrapped heading and trailer articulation',()=>{
 const q={x:0.2,y:-0.1,psi:-179*Math.PI/180,psiT:171*Math.PI/180};
 const goal={x:0,y:0,heading:179*Math.PI/180};
 const errors=planner.goalErrors(q,goal);
 assert.ok(Math.abs(errors.headingError-2*Math.PI/180)<1e-10);
 assert.ok(Math.abs(errors.articulation-10*Math.PI/180)<1e-10);
 assert.equal(planner.goalReached(q,goal,{
  positionTolerance:0.5,
  headingTolerance:5*Math.PI/180,
  maxTerminalArticulation:12*Math.PI/180
 }),true);
});

test('planner rejects a positional match with incorrect terminal course or trailer alignment',()=>{
 const goal={x:0,y:0,heading:0};
 const tolerances={positionTolerance:0.5,headingTolerance:10*Math.PI/180,maxTerminalArticulation:10*Math.PI/180};
 assert.equal(planner.goalReached({x:0.1,y:0,psi:30*Math.PI/180,psiT:30*Math.PI/180},goal,tolerances),false);
 assert.equal(planner.goalReached({x:0.1,y:0,psi:0,psiT:-20*Math.PI/180},goal,tolerances),false);
});

test('live perception frame enters the scene and triggers whole-vehicle collision warning',()=>{
 const {elements,windowObject}=bootSimulator();
 const result=windowObject.TruckVisionSetPerceptionFrame({
  frameId:'smoke-perception-001',
  timestamp:Date.now(),
  coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'obstacle-at-tractor',
   type:'pallet',
   pose:{x:0,y:0,heading:0},
   dimensions:{length:2,width:2,height:1},
   confidence:0.99,
   source:'fused'
  }]
 });
 assert.equal(result.ok,true);
 assert.equal(result.accepted,1);
 const coverage=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.equal(coverage.azimuthCoverageDeg,360);
 assert.equal(coverage.declaredMaximumRangeM,60);
 assert.match(elements.perceptionStatus.textContent,/физическая видимость не подтверждены/);
 assert.match(elements.perceptionStatus.textContent,/smoke-perception-001/);
 assert.match(elements.assistantAdvice.textContent,/пересекаются с препятствием/);
 assert.match(elements.assistantAdvice.textContent,/pallet · obstacle-at-tractor/);
});

test('expired live perception stays fail-closed and never falls back to demonstration obstacles',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now,trackWorker:true});
 const frame={
  frameId:'live-stale-guard-001',timestamp:now,
  coordinateFrame:'vehicle-local',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'live-obstacle',type:'pallet',pose:{x:0,y:0,heading:0},
   dimensions:{length:2,width:2},confidence:0.99,source:'fused'
  }]
 };
 assert.equal(simulator.windowObject.TruckVisionSetPerceptionFrame(frame).ok,true);
 assert.match(simulator.elements.cockpitStatus.textContent,/Датчики передали/);
 simulator.advanceTime(perception.MAX_AGE_MS+1);
 await simulator.elements.planRoute.onclick();
 assert.match(simulator.elements.perceptionStatus.textContent,/устарели/);
 assert.match(simulator.elements.routeAdvice.textContent,/демонстрационные препятствия не подставляются/);
 assert.match(simulator.elements.difficultyAdvice.textContent,/заблокирован/);
 assert.match(simulator.elements.cockpitStatus.textContent,/устарели/);
 assert.equal(simulator.windowObject.TruckVisionGetPerceptionCoverageDiagnostics(),null,
  'expired sensor coverage must not remain visible as current diagnostics');
 assert.equal(simulator.elements.planRoute.disabled,false);
 assert.equal(simulator.workerCreations,0,'planner must not run without a fresh live sensor frame');

 simulator.windowObject.TruckVisionClearPerceptionFrame();
 assert.match(simulator.elements.perceptionStatus.textContent,/Live-режим остаётся активным/);
 await simulator.elements.planRoute.onclick();
 assert.equal(simulator.workerCreations,0,'clearing a live frame must not silently restore the demo scene');

 const freshNow=Date.now();
 simulator.setNow(freshNow);
 const recovered=simulator.windowObject.TruckVisionSetPerceptionFrame({
  ...frame,frameId:'live-stale-guard-002',timestamp:freshNow
 });
 assert.equal(recovered.ok,true,'a fresh valid frame should restore live-scene planning eligibility');
 assert.doesNotMatch(simulator.elements.perceptionStatus.textContent,/устарели/);
 assert.match(simulator.elements.cockpitStatus.textContent,/Датчики передали/);
});

test('live perception refuses a fresh frame without explicit full sensor coverage',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now,trackWorker:true,injectCoverage:false});
 const result=simulator.windowObject.TruckVisionSetPerceptionFrame({
  frameId:'missing-coverage-001',timestamp:now,
  coordinateFrame:'vehicle-local',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},objects:[]
 });
 assert.equal(result.ok,false);
 assert.ok(result.errors.some(message=>message.includes('coverage')));
 assert.match(simulator.elements.perceptionStatus.textContent,/Кадр отклонён/);
 assert.match(simulator.elements.cockpitStatus.textContent,/устарели/);
 await simulator.elements.planRoute.onclick();
 assert.equal(simulator.workerCreations,0,'a frame without declared full coverage must not start the planner');
});

test('the first invalid live perception frame disables demo fallback and blocks planning',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now,trackWorker:true});
 const rejected=simulator.windowObject.TruckVisionSetPerceptionFrame({
  frameId:'invalid-live-frame-001',timestamp:now,
  coordinateFrame:'map',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},objects:[]
 });
 assert.equal(rejected.ok,false);
 assert.match(simulator.elements.perceptionStatus.textContent,/Кадр отклонён/);
 assert.match(simulator.elements.perceptionStatus.textContent,/демонстрационная карта не подставляется/);
 assert.match(simulator.elements.cockpitStatus.textContent,/устарели/);
 await simulator.elements.planRoute.onclick();
 assert.match(simulator.elements.routeAdvice.textContent,/данные LiDAR\/камер устарели/);
 assert.equal(simulator.workerCreations,0,'an invalid first live frame must not allow planning against demo obstacles');

 const freshNow=Date.now();
 simulator.setNow(freshNow);
 const recovered=simulator.windowObject.TruckVisionSetPerceptionFrame({
  frameId:'valid-live-frame-001',timestamp:freshNow,
  coordinateFrame:'vehicle-local',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},objects:[]
 });
 assert.equal(recovered.ok,true);
 assert.match(simulator.elements.cockpitStatus.textContent,/Датчики передали 0 объектов/);
});

test('simulator starts and exposes route controls',()=>{
 const {elements}=bootSimulator();
 assert.equal(typeof elements.planRoute.onclick,'function');
 assert.equal(elements.goalHeading.value,'0');
 assert.equal(elements.goalHeadingTolerance.value,'12');
 assert.equal(elements.goalArticulationLimit.value,'12');
 assert.equal(typeof elements.routeStart.onclick,'function');
 assert.equal(typeof elements.routePause.onclick,'function');
 assert.equal(typeof elements.routeConfirmGear.onclick,'function');
 assert.equal(typeof elements.routeStop.onclick,'function');
 const html=fs.readFileSync(path.join(__dirname,'..','index.html'),'utf8');
 assert.match(html,/<button id="routeConfirmGear"[^>]*hidden[^>]*disabled/);
});

test('simulator exposes measured gate geometry and invalidates a route when gate obstacles are enabled',()=>{
 const {elements}=bootSimulator();
 assert.equal(elements.gateEnabled.checked,undefined);
 assert.equal(elements.gateCenterX.value,'12');
 assert.equal(elements.gateCenterY.value,'0');
 assert.equal(elements.gateHeadingDeg.value,'90');
 assert.equal(typeof elements.gateEnabled.onchange,'function');
 elements.gateEnabled.checked=true;
 elements.gateEnabled.onchange();
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
});

test('gate jamb uncertainty controls advertise positive minima',()=>{
 const html=fs.readFileSync(path.join(__dirname,'..','index.html'),'utf8');
 for(const id of ['gatePostWidthUncertainty','gateDepthUncertainty']){
  const input=html.match(new RegExp('<input[^>]*id="'+id+'"[^>]*>'));
  assert.ok(input,'missing input '+id);
  assert.match(input[0],/min="0\.001"/,'input '+id+' must reject zero uncertainty');
 }
});

test('route planning is blocked when any enabled gate dimension or pose bound is zero',()=>{
 for(const field of ['gateWidthUncertainty','gatePostWidthUncertainty','gateDepthUncertainty','gatePositionUncertainty','gateHeadingUncertaintyDeg']){
  const {elements}=bootSimulator();
  elements.gateEnabled.checked=true;
  elements.gateWidthUncertainty.value='0.08';
  elements.gatePostWidthUncertainty.value='0.02';
  elements.gateDepthUncertainty.value='0.03';
  elements.gatePositionUncertainty.value='0.05';
  elements.gateHeadingUncertaintyDeg.value='1';
  elements[field].value='0';
  elements.planRoute.onclick();
  assert.ok(elements.routeAdvice.textContent.includes(field+': при включённых воротах задайте положительную границу неопределённости'));
  assert.match(elements.difficultyAdvice.textContent,/Сложность не рассчитана/);
 }
});

test('route planning is blocked when nominal gate jamb dimensions are invalid',()=>{
 for(const field of ['gatePostWidth','gateDepth']){
  const {elements}=bootSimulator();
  elements.gateEnabled.checked=true;
  elements.gateWidthUncertainty.value='0.08';
  elements.gatePostWidthUncertainty.value='0.02';
  elements.gateDepthUncertainty.value='0.03';
  elements.gatePositionUncertainty.value='0.05';
  elements.gateHeadingUncertaintyDeg.value='1';
  elements[field].value='0';
  elements.planRoute.onclick();
  assert.ok(elements.routeAdvice.textContent.includes(field+':'));
  assert.match(elements.difficultyAdvice.textContent,/Сложность не рассчитана/);
 }
});

test('camera gate registration rejects invalid jamb dimensions and zero jamb/pose bounds atomically',()=>{
 const {elements,windowObject}=bootSimulator();
 const fields=[
  ['gatePostWidth','0','0.25'],['gateDepth','0','0.6'],
  ['gatePostWidthUncertainty','0','0.02'],['gateDepthUncertainty','0','0.03'],
  ['gatePositionUncertainty','0','0.05'],['gateHeadingUncertaintyDeg','0','1']
 ];
 const before=[elements.gateWidth.value,elements.gateWidthUncertainty.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value];
 for(const [field,invalidValue,validValue] of fields){
  elements[field].value=invalidValue;
  assert.equal(windowObject.TruckVisionApplyGateRegistration({
   centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,
   widthUncertaintyBound:0.08,clearHeight:3.8,heightUncertaintyBound:0.05
  }),false,field+' must reject registration');
  assert.deepEqual([elements.gateWidth.value,elements.gateWidthUncertainty.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value],before);
  elements[field].value=validValue;
 }
 assert.equal(windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,
  widthUncertaintyBound:0.08,clearHeight:3.8,heightUncertaintyBound:0.05
 }),true,'registration should succeed after all valid jamb dimensions and positive bounds are restored');
});
 
test('route planning is blocked when an enabled gate lintel lacks alignment confirmation',()=>{
 const {elements}=bootSimulator();
 elements.gateEnabled.checked=true;
 elements.gateWidthUncertainty.value='0.08';
 elements.gatePositionUncertainty.value='0.05';
 elements.gateHeadingUncertaintyDeg.value='1';
 elements.gateLintelEnabled.checked=true;
 elements.gateLintelAlignmentConfirmed.checked=false;
 elements.planRoute.onclick();
 assert.match(elements.routeAdvice.textContent,/gateLintelAlignmentConfirmed: независимо подтвердите центрирование, параллельность и горизонтальность/);
});

test('route planning is blocked when an enabled lintel has any zero uncertainty bound',()=>{
 const fields=['gateLintelCameraHeightUncertainty','gateLintelFloorUncertainty','gateLintelThicknessUncertainty','gateLintelSpanUncertainty','gateLintelDepthUncertainty'];
 for(const field of fields){
  const {elements}=bootSimulator();
  elements.gateEnabled.checked=true;
  elements.gateWidthUncertainty.value='0.08';
  elements.gatePositionUncertainty.value='0.05';
  elements.gateHeadingUncertaintyDeg.value='1';
  elements.gateLintelEnabled.checked=true;
  elements.gateLintelAlignmentConfirmed.checked=true;
  for(const key of fields)elements[key].value='0.02';
  elements[field].value='0';
  elements.planRoute.onclick();
  assert.ok(elements.routeAdvice.textContent.includes(field+': для верхней перемычки задайте положительную границу неопределённости'));
 }
});

test('route planning is blocked for physically invalid lintel geometry even with positive bounds',()=>{
 const {elements}=bootSimulator();
 elements.gateEnabled.checked=true;
 elements.gateWidthUncertainty.value='0.08';
 elements.gatePositionUncertainty.value='0.05';
 elements.gateHeadingUncertaintyDeg.value='1';
 elements.gateLintelEnabled.checked=true;
 elements.gateLintelAlignmentConfirmed.checked=true;
 elements.gateLintelClearHeight.value='0.4';
 elements.gateLintelCameraHeightUncertainty.value='0.02';
 elements.gateLintelFloorUncertainty.value='0.02';
 elements.gateLintelThickness.value='0.25';
 elements.gateLintelThicknessUncertainty.value='0.01';
 elements.gateLintelSpan.value='4.6';
 elements.gateLintelSpanUncertainty.value='0.1';
 elements.gateLintelDepth.value='0.45';
 elements.gateLintelDepthUncertainty.value='0.02';
 elements.planRoute.onclick();
 assert.match(elements.routeAdvice.textContent,/gate: Для верхней перемычки нужны измеренные размеры/);
});

test('automatic route remains blocked when obstacle checks are disabled',()=>{
 const {elements}=bootSimulator();
 elements.obstaclesToggle.onclick();
 elements.planRoute.onclick();
 assert.match(elements.difficultyAdvice.textContent,/проверка препятствий отключена/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд заблокирован/);
});

test('route planning reports missing Web Worker support without blanking the simulator',async()=>{
 const {elements}=bootSimulator();
 elements.planRoute.onclick();
 await new Promise(resolve=>setImmediate(resolve));
 assert.match(elements.routeAdvice.textContent,/не поддерживает фоновый расчёт маршрута/);
 assert.equal(elements.planRoute.disabled,false);
 assert.equal(typeof elements.routeStart.onclick,'function');
});


test('canvas keeps rendering after a route-planning worker error',async()=>{
 const simulator=bootSimulator();
 const before=simulator.drawCalls;
 simulator.elements.planRoute.onclick();
 await new Promise(resolve=>setImmediate(resolve));
 assert.match(simulator.elements.routeAdvice.textContent,/не поддерживает фоновый расчёт маршрута/);
 assert.ok(simulator.drawCalls>before,'route planning should redraw the existing simulator scene');
 const frame=simulator.frames.shift();
 assert.equal(typeof frame,'function','the animation frame should remain scheduled');
 const afterPlanning=simulator.drawCalls;
 frame(16);
 assert.ok(simulator.drawCalls>afterPlanning,'the animation loop should continue drawing after the worker error');
 assert.ok(simulator.frames.length>0,'the next animation frame should be scheduled');
});

test('invalid model settings fail closed without replacing the last valid geometry',()=>{
 const {elements}=bootSimulator();
 elements.wheelbase.value='0';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры не применены/);
 assert.match(elements.routeAdvice.textContent,/wheelbase/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд заблокирован/);
});

test('changing a valid model setting invalidates the old route before playback',()=>{
 const {elements}=bootSimulator();
 elements.wheelbase.value='4.00';
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/параметры изменились/);
 assert.match(elements.difficultyAdvice.textContent,/прежняя оценка маршрута недействительна/);
});

test('negative measurement uncertainty blocks route playback instead of weakening clearance checks',()=>{
 const {elements}=bootSimulator();
 elements.measurementUncertainty.value='-0.01';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/measurementUncertainty/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд заблокирован/);
});

test('kinematic uncertainty settings include Ackermann, axle tracks and tire dimensions',()=>{
 const {elements}=bootSimulator();
 const ids=[
  'trailerAxleSpacingUncertainty','trailerAxleSpacing12Uncertainty','trailerAxleSpacing23Uncertainty',
  'trailerAxle1TrackUncertainty','trailerAxle2TrackUncertainty','trailerAxle3TrackUncertainty',
  'tractorSteeringTrackUncertainty','tractorFrontTrackUncertainty','tractorRearTrackUncertainty',
  'trailerTrackUncertainty','tractorRearTireGroupWidthUncertainty','trailerTireGroupWidthUncertainty',
  'tireLengthUncertainty','tireWidthUncertainty',
  'cabOffsetUncertainty','cabFrontUncertainty','cabRearUncertainty',
  'cabWidthUncertainty','tractorFrontOverhangUncertainty','tractorRearOverhangUncertainty',
  'tractorBodyWidthUncertainty','mirrorOutboardUncertainty',
  'mirrorLongitudinalUncertainty','mirrorLengthUncertainty'
 ];
 for(const id of ids)assert.equal(elements[id].value,'0',id+' should start as not-varied');
 elements.trailerAxleSpacing.value='1.3';
 elements.trailerAxleSpacing12.value='1.2';
 elements.trailerAxleSpacing23.value='1.4';
 elements.trailerAxle1Track.value='2.7';
 elements.trailerAxle2Track.value='2.8';
 elements.trailerAxle3Track.value='2.85';
 elements.tractorSteeringTrack.value='2.12';
 // These are explicit synthetic test measurements; suspension support tracks are blank by default.
 elements.tractorFrontTrack.value='2.05';
 elements.tractorRearTrack.value='2.05';
 elements.trailerAxleSpacingUncertainty.value='0.02';
 elements.trailerAxleSpacing12Uncertainty.value='0.02';
 elements.trailerAxleSpacing23Uncertainty.value='0.02';
 elements.trailerAxle1TrackUncertainty.value='0.02';
 elements.trailerAxle2TrackUncertainty.value='0.02';
 elements.trailerAxle3TrackUncertainty.value='0.02';
 elements.tractorSteeringTrackUncertainty.value='0.03';
 elements.tractorFrontTrackUncertainty.value='0.02';
 elements.tractorRearTrackUncertainty.value='0.02';
 elements.trailerTrackUncertainty.value='0.03';
 elements.tractorRearTireGroupWidth.value='0.72';
 elements.trailerTireGroupWidth.value='0.68';
 elements.tractorRearTireGroupWidthUncertainty.value='0.02';
 elements.trailerTireGroupWidthUncertainty.value='0.02';
 elements.tireLengthUncertainty.value='0.02';
 elements.tireWidthUncertainty.value='0.01';
 elements.cabOffsetUncertainty.value='0.05';
 elements.cabFrontUncertainty.value='0.05';
 elements.cabRearUncertainty.value='0.05';
 elements.cabWidthUncertainty.value='0.05';
 elements.tractorFrontOverhangUncertainty.value='0.02';
 elements.tractorRearOverhangUncertainty.value='0.02';
 elements.tractorBodyWidthUncertainty.value='0.02';
 elements.mirrorOutboardUncertainty.value='0.15';
 elements.mirrorLongitudinalUncertainty.value='0.10';
 elements.mirrorLengthUncertainty.value='0.10';
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/);
 const uiSource=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const physicsSource=fs.readFileSync(path.join(__dirname,'..','vehicle-physics.js'),'utf8');
 assert.match(uiSource,/const parameterUncertaintyMap=physics\.VEHICLE_PARAMETER_UNCERTAINTY_MAP/);
 assert.match(uiSource,/return physics\.vehicleParameterBoundsFromUncertainties\(cfg\)/);
 for(const mapping of [
  /trailerAxleSpacingUncertainty:'trailerAxleSpacing'/,
  /trailerAxleSpacing12Uncertainty:'trailerAxleSpacing12'/,
  /trailerAxleSpacing23Uncertainty:'trailerAxleSpacing23'/,
  /trailerAxle1TrackUncertainty:'trailerAxle1Track'/,
  /trailerAxle2TrackUncertainty:'trailerAxle2Track'/,
  /trailerAxle3TrackUncertainty:'trailerAxle3Track'/,
  /tractorSteeringTrackUncertainty:'tractorSteeringTrack'/,
  /tractorFrontTrackUncertainty:'tractorFrontTrack'/,
  /tractorRearTrackUncertainty:'tractorRearTrack'/,
  /trailerTrackUncertainty:'trailerTrack'/,
  /tractorRearTireGroupWidthUncertainty:'tractorRearTireGroupWidth'/,
  /trailerTireGroupWidthUncertainty:'trailerTireGroupWidth'/,
  /tireLengthUncertainty:'tireLength'/,
  /tireWidthUncertainty:'tireWidth'/,
  /cabOffsetUncertainty:'cabOffset'/,
  /cabFrontUncertainty:'cabFront'/,
  /cabRearUncertainty:'cabRear'/,
  /cabWidthUncertainty:'cabWidth'/,
  /tractorFrontOverhangUncertainty:'tractorFrontOverhang'/,
  /tractorRearOverhangUncertainty:'tractorRearOverhang'/,
  /tractorBodyWidthUncertainty:'tractorBodyWidth'/,
  /mirrorOutboardUncertainty:'mirrorOutboard'/,
  /mirrorLongitudinalUncertainty:'mirrorLongitudinal'/,
  /mirrorLengthUncertainty:'mirrorLength'/
 ])assert.match(physicsSource,mapping);
});

test('settings reject negative and non-finite tractor envelope tolerances before applying them',()=>{
 for(const field of [
  'tractorFrontOverhangUncertainty',
  'tractorRearOverhangUncertainty',
  'tractorBodyWidthUncertainty'
 ]){
  for(const invalidValue of ['-0.01','NaN']){
   const {elements}=bootSimulator();
   elements[field].value=invalidValue;
   elements.apply.onclick();
   assert.match(elements.routeAdvice.textContent,new RegExp(field+': погрешность должна быть конечным неотрицательным числом'));
   elements.routeStart.onclick();
   assert.match(elements.routeAdvice.textContent,/Автопроезд заблокирован/);
  }
 }
});

test('settings reject uncertainty intervals outside model limits instead of clipping them',()=>{
 const {elements}=bootSimulator();
 elements.tractorFrontOverhangUncertainty.value='100';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/tractorFrontOverhangUncertainty/);
 assert.match(elements.routeAdvice.textContent,/вне допустимого диапазона/);
});

test('unused common axle spacing and trailer track uncertainty are ignored when individual values are measured',()=>{
 const {elements}=bootSimulator();
 elements.trailerAxleSpacing12.value='1.2';
 elements.trailerAxleSpacing23.value='1.4';
 elements.trailerAxle1Track.value='2.7';
 elements.trailerAxle2Track.value='2.8';
 elements.trailerAxle3Track.value='2.85';
 elements.trailerAxleSpacingUncertainty.value='2';
 elements.trailerTrack.value='1.2';
 elements.trailerTrackUncertainty.value='1.5';
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/);
});

test('tire-group uncertainty is rejected until a measured nominal group width is entered',()=>{
 const {elements}=bootSimulator();
 elements.tractorRearTireGroupWidthUncertainty.value='0.10';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/tractorRearTireGroupWidthUncertainty/);
 assert.match(elements.routeAdvice.textContent,/сначала задайте измеренную номинальную ширину группы задних шин тягача/);
});


test('live assistant and map withhold numeric clearance when vehicle geometry bounds are uncalibrated',()=>{
 const {elements,windowObject}=bootSimulator();
 assert.match(elements.assistantAdvice.textContent,/Зазор до препятствий не подтверждён/);
 assert.match(elements.assistantAdvice.textContent,/геометрия автопоезда не откалибрована/);
 assert.equal(elements.cockpitClearance.textContent,'—');
 assert.match(elements.cockpitNearest.textContent,/Геометрия автопоезда не откалибрована; зазор не подтверждён/);
 const diagnostics=windowObject.TruckVisionGetClearanceDiagnostics();
 assert.equal(diagnostics.scene.clearanceGeometryCalibration.status,'incomplete');
 assert.equal(diagnostics.parts.length,3);
 assert.ok(diagnostics.parts.every(part=>!Number.isFinite(part.effective)));
 assert.ok(diagnostics.parts.every(part=>part.clearanceScope==='not-calculated'));
 assert.ok(diagnostics.parts.every(part=>part.color==='#8795a4'));
});


test('live assistant identifies the nearest vehicle part and named obstacle',()=>{
 const {elements}=bootSimulator();
 calibrateSyntheticClearanceGeometry(elements);
 assert.match(elements.assistantAdvice.textContent,/Ближайший объект:/);
 assert.match(elements.assistantAdvice.textContent,/Часть автопоезда: (тягач|кабина|полуприцеп)\./);
 assert.match(elements.assistantAdvice.textContent,/Расчётный зазор/);
});

test('current-pose and per-part clearance include vehicle and obstacle uncertainty envelopes',()=>{
 const {elements,windowObject}=bootSimulator();
 calibrateSyntheticClearanceGeometry(elements);
 const getDiagnostics=windowObject.TruckVisionGetClearanceDiagnostics;
 assert.equal(typeof getDiagnostics,'function');
 const baseline=getDiagnostics();
 assert.equal(baseline.parts.length,3);
 assert.ok(baseline.parts.every(part=>Number.isFinite(part.effective)));
 assert.ok(baseline.parts.every(part=>part.clearanceScope==='nominal-current-pose'));
 assert.ok(baseline.parts.every(part=>part.calibrationStatus==='bounded-operator-inputs'));
 assert.ok(baseline.parts.every(part=>part.geometryLowerBound<=part.distance+1e-9));
 elements.obstaclePositionUncertainty.value='0.80';
 elements.obstacleSizeUncertainty.value='0.40';
 elements.vehicleFootprintUncertainty.value='0.20';
 elements.measurementUncertainty.value='0.30';
 elements.apply.onclick();
 const bounded=getDiagnostics();
 assert.equal(bounded.uncertainty.obstaclePosition,0.8);
 assert.equal(bounded.uncertainty.obstacleSize,0.4);
 assert.equal(bounded.uncertainty.vehicleFootprint,0.2);
 assert.ok(bounded.parts.every((part,index)=>part.effective<=baseline.parts[index].effective+1e-9));
 assert.ok(bounded.scene.nearest.effectiveDistance<=baseline.scene.nearest.effectiveDistance+1e-9);
 assert.ok(bounded.parts.every(part=>['тягач','кабина','полуприцеп'].includes(part.vehiclePart)));
});

test('uncertainty-envelope overlap is not misreported as a nominal collision',()=>{
 const {elements,windowObject}=bootSimulator();
 calibrateSyntheticClearanceGeometry(elements);
 elements.measurementUncertainty.value='5';
 elements.apply.onclick();
 const diagnostics=windowObject.TruckVisionGetClearanceDiagnostics();
 assert.equal(diagnostics.scene.collision,false);
 assert.ok(diagnostics.scene.nearest.effectiveDistance<0);
 assert.match(elements.assistantAdvice.textContent,/оболочка погрешности пересекается с контуром/);
 assert.doesNotMatch(elements.assistantAdvice.textContent,/Стоп! Расчётные контуры/);
});

test('live assistant fails closed when obstacle checks are disabled',()=>{
 const {elements}=bootSimulator();
 elements.obstaclesToggle.onclick();
 assert.match(elements.assistantAdvice.textContent,/Проверка препятствий отключена/);
 assert.match(elements.assistantAdvice.textContent,/Свободный путь не подтверждён/);
 assert.doesNotMatch(elements.assistantAdvice.textContent,/Путь по текущему положению свободен/);
});

test('simulator explains joint endpoint and one-factor midpoint parameter coverage',()=>{
 const root=path.join(__dirname,'..');
 const source=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 assert.match(source,/stable-across-joint-endpoint-combinations/);
 assert.match(source,/stable-across-pairwise-endpoint-scenarios/);
 assert.match(source,/середины отдельных диапазонов по одному параметру/);
 assert.match(source,/не полный перебор всех комбинаций/);
});


test('camera obstacle registration requires three repeatable measurements and applies their conservative envelope',()=>{
 const {elements,windowObject}=bootSimulator();
 const measurement={
  width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01,
  conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty),false);
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(repeatability.withinTolerance,true);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability),false,'a camera obstacle without independent height confirmation must be rejected');
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,'',poseUncertainty,repeatability,verticalMeasurement),false);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,{positionX:0,positionY:0.15,headingDeg:2},repeatability,verticalMeasurement),false,'zero X uncertainty must be rejected');
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,{positionX:0.1,positionY:0,headingDeg:2},repeatability,verticalMeasurement),false,'zero Y uncertainty must be rejected');
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,{positionX:0.1,positionY:0.15,headingDeg:0},repeatability,verticalMeasurement),false,'zero heading uncertainty must be rejected');
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability,verticalMeasurement),true);
 assert.match(windowObject.TruckVisionCameraObstacleVerticalStatus,/только по горизонтальной 2D-оболочке/);
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
 assert.equal(windowObject.TruckVisionClearCameraObstacles(),true);
});

test('camera obstacle registration rejects a two-frame or unstable repeatability result',()=>{
 const {windowObject}=bootSimulator();
 const measurement={
  width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01,
  conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true};
 const validRepeatability=cameraGeometry.summarizeRepeatability([
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 const twoFrames={...validRepeatability,count:2};
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,twoFrames,verticalMeasurement),false);
 const unstable=cameraGeometry.summarizeRepeatability([
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.2,height:1.1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(unstable.withinTolerance,false);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,unstable,verticalMeasurement),false);
});

test('camera obstacle registration rejects inconsistent repeatability uncertainty summaries',()=>{
 const {windowObject}=bootSimulator();
 const measurement={
  width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01,
  conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true};
 const valid=cameraGeometry.summarizeRepeatability([
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,{...valid,maxSigmaWidth:0.001},verticalMeasurement),false);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,{...valid,widthEnvelopeBound:0.001},verticalMeasurement),false);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,{...valid,maxDeviationWidth:valid.rangeWidth+0.01},verticalMeasurement),false);
});
 
test('camera obstacle registration records three-frame provenance with explicit manual map and height sources',()=>{
 const {windowObject}=bootSimulator();
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 const measurement={
  ...readings[2],conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false,
  nonlinearSensitivityModel:'axis-wise-±1sigma',
  jointSensitivityAvailable:true,jointSensitivityChecks:33,jointSensitivityFailure:null,
  jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
  jointMismatchWidth:0.01,jointMismatchHeight:0.01
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 const provenance=validCameraObstacleMeasurementProvenance({measurement,readings,repeatability,anchor,headingRadians:heading,name,poseUncertainty,verticalMeasurement});
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability,verticalMeasurement,provenance),true);
 const records=windowObject.TruckVisionGetCameraObstacleProvenance();
 assert.equal(records.length,1);
 assert.equal(records[0].status,'recorded');
 assert.equal(records[0].metadata.samples.length,3);
 assert.equal(records[0].metadata.mapRegistration.positionSource,'operator-manual');
 assert.equal(records[0].metadata.verticalMeasurement.source,'manual-independent-measurement');
 assert.equal(records[0].metadata.coplanarity.confirmed,true);
  assert.equal(records[0].metadata.coplanarity.visionVerified,false);
  assert.equal(records[0].metadata.imagesStored,false);
 assert.equal(records[0].metadata.deviceIdentifiersStored,false);
 assert.equal(windowObject.TruckVisionClearCameraObstacles(),true);
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability,verticalMeasurement),true);
 const unrecorded=windowObject.TruckVisionGetCameraObstacleProvenance();
 assert.equal(unrecorded[0].status,'not-recorded');
 assert.equal(unrecorded[0].metadata,null);
});

test('camera obstacle registration rejects inconsistent provenance without adding an obstacle',()=>{
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 const measurement={
  ...readings[2],conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false,
  nonlinearSensitivityModel:'axis-wise-±1sigma',
  jointSensitivityAvailable:true,jointSensitivityChecks:33,jointSensitivityFailure:null,
  jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
  jointMismatchWidth:0.01,jointMismatchHeight:0.01
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 const mutations=[
  provenance=>{provenance.coplanarity.confirmed=false;},
  provenance=>{delete provenance.coplanarity;},
  provenance=>{provenance.independentMeasurementVerification.confirmed=false;},
  provenance=>{delete provenance.independentMeasurementVerification;},
  provenance=>{provenance.samples[1].independentMeasurementConfirmed=false;},
  provenance=>{provenance.samples[0].coplanarityConfirmed=false;},
  provenance=>{provenance.samples[1].capturedAt=provenance.samples[0].capturedAt;},
  provenance=>{provenance.samples[2].frameWidth=1280;},
  provenance=>{provenance.repeatability.meanWidth+=0.1;},
  provenance=>{provenance.measurement.jointMismatchWidth+=0.1;},
  provenance=>{provenance.measurement.jointSensitivityModel='unrelated-model';},
  provenance=>{provenance.reference.sigmaPixels=21;},
  provenance=>{provenance.reference.sigmaPixels=3;},
  provenance=>{provenance.samples[1].referenceWidth+=0.01;},
  provenance=>{provenance.camera.reportedWidth=0;},
  provenance=>{provenance.mapRegistration.anchor.x+=0.1;},
  provenance=>{provenance.verticalMeasurement.height+=0.1;},
  provenance=>{delete provenance.camera.rollingShutterCorrection;},
  provenance=>{provenance.camera.rollingShutterCorrection='applied';},
  provenance=>{provenance.camera.opticalZoomVerification='confirmed-1x';},
  provenance=>{provenance.camera.deviceLabel='private-camera-name';},
  provenance=>{provenance.schemaVersion=1;}
 ];
 for(const mutate of mutations){
  const {windowObject}=bootSimulator();
  const provenance=validCameraObstacleMeasurementProvenance({measurement,readings,repeatability,anchor,headingRadians:heading,name,poseUncertainty,verticalMeasurement});
  mutate(provenance);
  assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability,verticalMeasurement,provenance),false);
  assert.equal(windowObject.TruckVisionGetCameraObstacleProvenance().length,0);
 }
});

test('camera obstacle registration rejects joint sensitivity mismatch above the 25 percent screening threshold',()=>{
 const {windowObject}=bootSimulator();
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 const measurement={
  ...readings[2],conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false,
  nonlinearSensitivityModel:'axis-wise-±1sigma',
  jointSensitivityAvailable:true,jointSensitivityChecks:33,jointSensitivityFailure:null,
  jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
  jointMismatchWidth:0.30,jointMismatchHeight:0.01
 };
 const anchor={x:3,y:4},heading=Math.PI/2,name='Опорный столб';
 const poseUncertainty={positionX:0.1,positionY:0.15,headingDeg:2};
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 const provenance=validCameraObstacleMeasurementProvenance({measurement,readings,repeatability,anchor,headingRadians:heading,name,poseUncertainty,verticalMeasurement});
 assert.equal(windowObject.TruckVisionAddCameraObstacle(measurement,anchor,heading,name,poseUncertainty,repeatability,verticalMeasurement,provenance),false);
 assert.equal(windowObject.TruckVisionGetCameraObstacleProvenance().length,0);
});

test('camera registration atomically applies measured gate pose and enables jamb obstacles',()=>{
 const {elements,windowObject}=bootSimulator();
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12
 });
 assert.equal(applied,true);
 assert.equal(elements.gateWidth.value,'3.80');
 assert.equal(elements.gateWidthUncertainty.value,'0.080');
 assert.equal(elements.gateCenterX.value,'14.50');
 assert.equal(elements.gateCenterY.value,'-2.25');
 assert.equal(elements.gateHeadingDeg.value,'37.00');
 assert.equal(elements.gateLintelClearHeight.value,'4.100');
 assert.equal(elements.gateLintelCameraHeightUncertainty.value,'0.120');
 assert.equal(elements.gateEnabled.checked,true);
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
});

test('camera gate registration records three-frame measurement provenance and invalidates it after manual edits',()=>{
 const {elements,windowObject}=bootSimulator();
 const provenance=validGateMeasurementProvenance();
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12,measurementProvenance:provenance
 });
 assert.equal(applied,true);
 const stored=windowObject.TruckVisionGetGateMeasurementProvenance();
 assert.equal(stored.status,'current');
 assert.equal(stored.metadata.samples.length,3);
 assert.equal(stored.metadata.mapRegistration.positionSource,'operator-manual');
 assert.equal(stored.metadata.imagesStored,false);
 assert.match(elements.gateMeasurementProvenance.textContent,/3 отдельных кадра/);
 assert.match(elements.gateMeasurementProvenance.textContent,/вручную/);
 elements.apply.onclick();
 assert.equal(windowObject.TruckVisionGetGateMeasurementProvenance().status,'current',
  'applying unchanged displayed gate values must preserve current provenance');
 elements.gateWidth.value='3.75';
 elements.apply.onclick();
 const stale=windowObject.TruckVisionGetGateMeasurementProvenance();
 assert.equal(stale.status,'stale-after-manual-edit');
 assert.ok(stale.staleFields.includes('gateWidth'));
 assert.match(elements.gateMeasurementProvenance.textContent,/после измерения изменены вручную: gateWidth/);
});

test('camera gate provenance rejects inconsistent timestamps, frame dimensions, aggregates and map registration',()=>{
 const makeRegistration=provenance=>({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12,measurementProvenance:provenance
 });
 const cases=[
  provenance=>{provenance.coplanarity.confirmed=false;},
  provenance=>{delete provenance.coplanarity;},
  provenance=>{provenance.independentMeasurementVerification.confirmed=false;},
  provenance=>{delete provenance.independentMeasurementVerification;},
  provenance=>{provenance.samples[1].independentMeasurementConfirmed=false;},
  provenance=>{provenance.samples[0].coplanarityConfirmed=false;},
  provenance=>{provenance.samples[1].capturedAt=provenance.samples[0].capturedAt;},
  provenance=>{provenance.samples[2].frameWidth=1280;},
  provenance=>{provenance.repeatability.meanWidth+=0.1;},
  provenance=>{provenance.mapRegistration.anchor.x+=0.1;},
  provenance=>{delete provenance.camera.lensDistortionCorrection;},
  provenance=>{provenance.camera.lensDistortionCorrection='applied';},
  provenance=>{provenance.camera.intrinsicsCalibration='calibrated';},
  provenance=>{provenance.camera.deviceId='private-device-id';},
  provenance=>{provenance.camera.reportedWidth=0;},
  provenance=>{provenance.schemaVersion=1;}
 ];
 for(const mutate of cases){
  const {elements,windowObject}=bootSimulator();
  const provenance=validGateMeasurementProvenance();
  mutate(provenance);
  assert.equal(windowObject.TruckVisionApplyGateRegistration(makeRegistration(provenance)),false);
  assert.equal(windowObject.TruckVisionGetGateMeasurementProvenance(),null);
  assert.equal(elements.gateWidth.value,'3.50','invalid provenance must not partially update gate settings');
 }
});

test('camera gate registration rejects malformed provenance atomically',()=>{
 const {elements,windowObject}=bootSimulator();
 const before=[elements.gateWidth.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value];
 const provenance=validGateMeasurementProvenance();
 provenance.samples=provenance.samples.slice(0,2);
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12,measurementProvenance:provenance
 });
 assert.equal(applied,false);
 assert.deepEqual([elements.gateWidth.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value],before);
 assert.equal(windowObject.TruckVisionGetGateMeasurementProvenance(),null);
});

test('camera measurement source records capture metadata without storing frames or device identifiers',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','camera-measure.js'),'utf8');
 assert.match(source,/frameId:frameCaptureId,capturedAt:frameCapturedAt,videoTimeSeconds:frameCaptureTime/);
 assert.match(source,/registration\.measurementProvenance=/);
 assert.match(source,/planeConfirmationMode!==mode/);
 assert.match(source,/coplanarity:\{confirmed:/);
 assert.match(source,/operator-checkbox/);
 assert.match(source,/gateRepeatabilityComplete=true;\s+const anchor=gateRepeatabilityPose\.anchor/,
  'a failed registration must seal the three-frame series instead of accepting a fourth sample');
 assert.match(source,/imagesStored:false,deviceIdentifiersStored:false,independenceClaimed:false/);
 assert.match(source,/lensDistortionCorrection:'not-applied'/);
 assert.match(source,/rollingShutterCorrection:'not-applied'/);
 assert.match(source,/intrinsicsCalibration:'not-calibrated'/);
 assert.match(source,/Дисторсия объектива и rolling shutter не корректируются/);
});

test('camera gate registration activates a measured lintel only with explicit thickness and depth',()=>{
 const {elements,windowObject}=bootSimulator();
 elements.gateLintelEnabled.checked=true;
 elements.gateLintelAlignmentConfirmed.checked=true;
 elements.gateLintelFloorUncertainty.value='0.02';
 elements.gateLintelThickness.value='0.25';
 elements.gateLintelThicknessUncertainty.value='0.01';
 elements.gateLintelSpan.value='4.6';
 elements.gateLintelSpanUncertainty.value='0.1';
 elements.gateLintelDepth.value='0.45';
 elements.gateLintelDepthUncertainty.value='0.02';
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12
 });
 assert.equal(applied,true);
 assert.equal(elements.gateLintelEnabled.checked,true);
 assert.equal(elements.gateLintelClearHeight.value,'4.100');
 assert.equal(elements.gateLintelCameraHeightUncertainty.value,'0.120');
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
});

test('camera gate registration rejects a lintel without explicit alignment confirmation',()=>{
 const {elements,windowObject}=bootSimulator();
 elements.gateLintelEnabled.checked=true;
 elements.gateLintelFloorUncertainty.value='0.02';
 elements.gateLintelThickness.value='0.25';
 elements.gateLintelThicknessUncertainty.value='0.01';
 elements.gateLintelSpan.value='4.6';
 elements.gateLintelSpanUncertainty.value='0.1';
 elements.gateLintelDepth.value='0.45';
 elements.gateLintelDepthUncertainty.value='0.02';
 const before=elements.gateWidth.value;
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12
 });
 assert.equal(applied,false);
 assert.equal(elements.gateWidth.value,before);
});

test('camera gate registration rejects an enabled lintel without measured beam dimensions',()=>{
 const {elements,windowObject}=bootSimulator();
 elements.gateLintelEnabled.checked=true;
 elements.gateLintelAlignmentConfirmed.checked=true;
 const before=elements.gateWidth.value;
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:4.1,heightUncertaintyBound:0.12
 });
 assert.equal(applied,false);
 assert.equal(elements.gateWidth.value,before);
});

test('camera registration rejects invalid gate width without changing current map settings',()=>{
 const {elements,windowObject}=bootSimulator();
 const before=[elements.gateWidth.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value];
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:0.4,headingDeg:37
 });
 assert.equal(applied,false);
 assert.deepEqual(
  [elements.gateWidth.value,elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value],
  before
 );
 assert.notEqual(elements.gateEnabled.checked,true);
});

test('camera registration rejects an uncertainty envelope that collapses the gate opening atomically',()=>{
 const {elements,windowObject}=bootSimulator();
 const before=[
  elements.gateWidth.value,elements.gateWidthUncertainty.value,
  elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value
 ];
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:3.8
 });
 assert.equal(applied,false);
 assert.deepEqual([
  elements.gateWidth.value,elements.gateWidthUncertainty.value,
  elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value
 ],before);
 assert.notEqual(elements.gateEnabled.checked,true);
});

test('gate map and jamb dimension uncertainty settings are forwarded to both jamb polygons',()=>{
 const root=path.join(__dirname,'..');
 const source=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 assert.match(source,/widthUncertainty:cfg\.gateWidthUncertainty/);
 assert.match(source,/postWidthUncertainty:cfg\.gatePostWidthUncertainty/);
 assert.match(source,/depthUncertainty:cfg\.gateDepthUncertainty/);
 assert.match(source,/positionUncertainty:cfg\.gatePositionUncertainty/);
 assert.match(source,/headingUncertaintyDeg:cfg\.gateHeadingUncertaintyDeg/);
 assert.match(source,/gateUncertainty\.conservativePostWidth/);
 assert.match(source,/gateUncertainty\.conservativeDepth/);
});

test('camera registration rejects invalid manual gate pose uncertainty without partial mutation',()=>{
 const {elements,windowObject}=bootSimulator();
 const before=[
  elements.gateWidth.value,elements.gateWidthUncertainty.value,
  elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value
 ];
 elements.gateHeadingUncertaintyDeg.value='46';
 const applied=windowObject.TruckVisionApplyGateRegistration({
  centerX:14.5,centerY:-2.25,clearWidth:3.8,headingDeg:37,widthUncertaintyBound:0.08,
  clearHeight:3.8,heightUncertaintyBound:0.05
 });
 assert.equal(applied,false);
 assert.deepEqual([
  elements.gateWidth.value,elements.gateWidthUncertainty.value,
  elements.gateCenterX.value,elements.gateCenterY.value,elements.gateHeadingDeg.value
 ],before);
 assert.notEqual(elements.gateEnabled.checked,true);
});

test('ambiguous planner results preserve candidate states and simulator draws them without enabling playback',()=>{
 const root=path.join(__dirname,'..');
 const plannerSource=fs.readFileSync(path.join(root,'articulated-planner.js'),'utf8');
 const simulatorSource=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 assert.match(plannerSource,/candidateRoutes:candidates\.map\(\(candidate,index\)=>\(/);
 assert.match(plannerSource,/states:candidate\.states/);
 assert.match(simulatorSource,/alternativeRoutes=Array\.isArray\(result\.candidateRoutes\)/);
 assert.match(simulatorSource,/drawLine\(candidate\.states,colors\[index%colors\.length\],4,\[9,6\]\)/);
 assert.match(simulatorSource,/geometrySensitivity\.status==='nominal-ambiguous'/);
 assert.match(simulatorSource,/Совместная оболочка погрешности ворот не проверялась/);
 assert.match(simulatorSource,/if\(plannedRoute\.length<2\|\|!routeAssessment\)/);
});


function verifiedPoseSensitivityForTests(){
 return {
  ok:true,status:'stable-across-16-corners-plus-nominal',
  scenarioCount:17,cornerScenarioCount:16,scenariosEvaluated:17,
  minimumClearanceLowerBound:1,clearanceFailures:0,goalFailures:0,
  continuousBoundVerified:false,replanningIncluded:false,
  recommendationOptimizationIncluded:false,
  note:'synthetic worker evidence for simulator harness only'
 };
}

function perPartClearanceWorkerResult(){
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 const trajectoryClearance={
  statesAnalyzed:2,segmentsAnalyzed:1,distanceAlongRoute:1,
  parts:[
   {vehiclePart:'тягач',minimumSampledClearance:0.8,minimumClearanceLowerBound:0.7,
    limitingDetail:{kind:'segment-lower-bound',obstacleAtReference:'front pallet',distanceAlongRoute:0.4,gear:1}},
   {vehiclePart:'кабина',minimumSampledClearance:0.9,minimumClearanceLowerBound:0.8,
    limitingDetail:{kind:'segment-lower-bound',obstacleAtReference:'cab-side pallet',distanceAlongRoute:0.4,gear:1}},
   {vehiclePart:'полуприцеп',minimumSampledClearance:0.6,minimumClearanceLowerBound:0.5,
    limitingDetail:{kind:'segment-lower-bound',obstacleAtReference:'rear trailer pallet',distanceAlongRoute:0.7,gear:-1}}
  ],
  minimumClearanceLowerBound:0.5,limitingPart:'полуприцеп'
 };
 const recommendation={initialGear:1,firstTurn:'left',firstTurnGear:1,firstTurnDistance:0.4,tractorYawDirection:'left'};
 const jointUncertaintyCoverage={
  status:'not-applicable',evaluated:false,passed:null,minimumClearanceLowerBound:null,
  note:'Синтетический тест не включает одновременно активные диапазоны геометрии и исходной позы.'
 };
 return {
  ok:false,reason:'ambiguous-start',jointUncertaintyCoverage,
  jointRecommendationSensitivity:{
   ok:true,status:'not-applicable',stable:null,recommendation:null,
   note:'Совместное сравнение не требуется в этом тестовом сценарии.'
  },
  candidateRoutes:[{index:0,label:'проверенный тестовый вариант',cost:1,states,
   metrics:{minimumClearanceLowerBound:0.65,sweptClearanceDetail:null},
   trajectoryClearance,recommendation,initialPoseSensitivity:verifiedPoseSensitivityForTests(),
   jointUncertaintyCoverage}],
  candidateSummaries:[{label:'проверенный тестовый вариант',cost:1,initialGear:1,firstTurn:'left',
   firstTurnGear:1,tractorYawDirection:'left'}]
 };
}

function conservativeSelectionWorkerResult(){
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:11,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:22,y:0,psi:0,psiT:0,gear:1,steer:0}
 ];
 const jointUncertaintyCoverage={
  status:'not-applicable',evaluated:false,passed:null,
  minimumClearanceLowerBound:null,
  note:'Совместная проверка не требуется: активные границы геометрии и исходной позы одновременно не заданы.'
 };
 return {
  ok:false,
  reason:'uncertainty-sensitive-start',
  jointUncertaintyCoverage,
  conservativeCandidateRoutes:[
   {index:0,label:'проверенный резервный кандидат',cost:22,states,initialPoseSensitivity:verifiedPoseSensitivityForTests(),jointUncertaintyCoverage,metrics:{
    minimumClearanceLowerBound:1.2,
    sweptClearanceDetail:null
   }},
   {index:1,label:'второй резервный кандидат',cost:23,states:states.map(state=>({...state})),initialPoseSensitivity:verifiedPoseSensitivityForTests(),jointUncertaintyCoverage,metrics:{
    minimumClearanceLowerBound:1.1,
    sweptClearanceDetail:null
   }}
  ],
  sensitivity:{
   measurementUncertainty:0.15,
   nominalRequiredClearance:0.65,
   reserveRequiredClearance:0.95,
   comparison:{
    nominalAction:{initialGear:1,firstTurn:'left'},
    reserveAction:{initialGear:-1,firstTurn:'right'}
   }
  }
 };
}

function incompleteWheelSamplingWorkerResult(){
 const result=conservativeSelectionWorkerResult();
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.5,y:0,psi:0.1,psiT:0,gear:1,steer:0,stepDistance:0.5},
  {x:1,y:0,psi:0.2,psiT:0,gear:1,steer:0,stepDistance:0.5}
 ];
 return {
  ...result,
  conservativeCandidateRoutes:result.conservativeCandidateRoutes.map(candidate=>({
   ...candidate,states:states.map(state=>({...state}))
  }))
 };
}

function routeControlBoundaryWorkerResult(states){
 const result=conservativeSelectionWorkerResult();
 return {
  ...result,
  conservativeCandidateRoutes:result.conservativeCandidateRoutes.map(candidate=>({
   ...candidate,states:states.map(state=>({...state}))
  }))
 };
}

test('selected alternative displays per-part swept clearance, limiting obstacles and route segment direction',async()=>{
 const simulator=bootSimulator({workerResult:perPartClearanceWorkerResult()});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.children.length,1);
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/Зазоры по частям вдоль маршрута/);
 assert.match(elements.difficultyAdvice.textContent,/Ограничивающее колесо:/);
 assert.match(elements.difficultyAdvice.textContent,/промежуточная выборка/);
 assert.match(elements.difficultyAdvice.textContent,/тягач: 0\.70 м, препятствие у начала сегмента «front pallet»/);
 assert.match(elements.difficultyAdvice.textContent,/кабина: 0\.80 м, препятствие у начала сегмента «cab-side pallet»/);
 assert.match(elements.difficultyAdvice.textContent,/полуприцеп: 0\.50 м, препятствие у начала сегмента «rear trailer pallet»/);
 assert.match(elements.difficultyAdvice.textContent,/выборочные длины траекторий \(центр\/левое\/правое, м\)/);
 assert.match(elements.difficultyAdvice.textContent,/ось 1/);
 assert.match(elements.difficultyAdvice.textContent,/внутренняя сторона/);
 assert.match(elements.difficultyAdvice.textContent,/задний ход/);
 assert.match(elements.difficultyAdvice.textContent,/Автопроезд остаётся заблокирован/);
});

test('clearing the alternative-route placeholder clears the selected route instead of coercing an empty value to index zero',async()=>{
 const simulator=bootSimulator({workerResult:conservativeSelectionWorkerResult()});
 const {elements}=simulator;
 elements.goalX.value='22';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.style.display,'block');
 assert.equal(elements.alternativeRouteSelect.children.length,2);
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.routeAdvice.textContent,/Выбран вариант 1/);
 elements.alternativeRouteSelect.value='';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.routeAdvice.textContent,/Выбор альтернативной траектории снят/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Сначала нажмите «Построить путь»/);
});

test('invalid alternative-route indices fail closed and never keep a stale candidate',async()=>{
 const simulator=bootSimulator({workerResult:conservativeSelectionWorkerResult()});
 const {elements}=simulator;
 elements.goalX.value='22';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='99';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.routeAdvice.textContent,/такого варианта нет/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Сначала нажмите «Построить путь»/);
});

test('simulator applies measured mirror geometry and reports a mirror-side obstacle component',()=>{
 const {elements,windowObject}=bootSimulator();
 calibrateSyntheticClearanceGeometry(elements);
 elements.mirrorOutboard.value='0';
 // Keep the other mirror dimensions valid: zero mirrorLength is outside
 // the physical parameter range and would make apply() reject the whole form.
 elements.mirrorOutboardUncertainty.value='0';
 elements.mirrorLongitudinalUncertainty.value='0';
 elements.mirrorLengthUncertainty.value='0';
 elements.apply.onclick();
 assert.equal(elements.mirrorOutboard.value,'0');
 assert.match(elements.assistantAdvice.textContent,/Геометрия зеркал не задана/);
 elements.mirrorOutboard.value='0.45';
 elements.mirrorLongitudinal.value='3.00';
 elements.mirrorLength.value='0.80';
 elements.mirrorOutboardUncertainty.value='0.02';
 elements.mirrorLongitudinalUncertainty.value='0.02';
 elements.mirrorLengthUncertainty.value='0.02';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
 const frame=windowObject.TruckVisionSetPerceptionFrame({
  frameId:'mirror-calibration-smoke',
  timestamp:Date.now(),
  coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'left-mirror-post',type:'post',
   pose:{x:3,y:1.75,heading:0},
   dimensions:{length:0.2,width:0.2,height:1.0},
   confidence:0.99,source:'fused'
  }]
 });
 assert.equal(frame.ok,true);
 const diagnostics=windowObject.TruckVisionGetClearanceDiagnostics();
 assert.equal(diagnostics.uncertainty.mirror.enabled,true);
 assert.equal(diagnostics.parts[1].component,'левое зеркало');
 assert.match(elements.assistantAdvice.textContent,/левое зеркало/);
 const collisionFrame=windowObject.TruckVisionSetPerceptionFrame({
  frameId:'mirror-collision-smoke',
  timestamp:Date.now(),
  coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'left-mirror-contact',type:'post',
   pose:{x:3,y:1.45,heading:0},
   dimensions:{length:0.2,width:0.2,height:1.0},
   confidence:0.99,source:'fused'
  }]
 });
 assert.equal(collisionFrame.ok,true);
 assert.match(elements.assistantAdvice.textContent,/левое зеркало/);
 assert.match(elements.assistantAdvice.textContent,/пересекаются с препятствием/);
});


test('blank support-track defaults remain unmeasured and suspension requires explicit nominal inputs',()=>{
 const {elements}=bootSimulator();
 for(const key of ['tractorFrontTrack','tractorRearTrack','trailerTrack'])assert.equal(elements[key].value,'');
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/,
  'blank support tracks should remain optional for the preliminary 2D drawing model');
 const point={compression:0.03,rebound:0.03,uncertainty:0.005};
 const axle=()=>({left:{...point},right:{...point}});
 elements.suspensionTravel.value=JSON.stringify({
  tractor:{front:axle(),rear:axle()},
  trailer:{axle1:axle(),axle2:axle(),axle3:axle()}
 });
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры не применены/);
 assert.match(elements.routeAdvice.textContent,/tractorFrontTrack|tractorRearTrack|trailerTrack/);
 elements.tractorFrontTrack.value='2.05';
 elements.tractorRearTrack.value='2.05';
 elements.trailerTrack.value='2.79';
 elements.wheelbaseUncertainty.value='0.02';
 elements.tractorFrontTrackUncertainty.value='0.02';
 elements.tractorRearTrackUncertainty.value='0.02';
 elements.trailerTrackUncertainty.value='0.02';
 elements.trailerAxleSpacingUncertainty.value='0.02';
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/,
  'explicitly entered nominal tracks and positive support bounds should pass structural validation');
});

test('simulator exposes calibrated wheel tracks and invalidates a route when they change',()=>{
 const {elements}=bootSimulator();
 assert.equal(elements.tractorFrontTrack.value,'');
 assert.equal(elements.tractorSteeringTrack.value,'');
 assert.equal(elements.tractorRearTrack.value,'');
 assert.equal(elements.trailerTrack.value,'');
 assert.equal(elements.tireLength.value,'0.72');
 assert.equal(elements.tireWidth.value,'0.44');
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/,
  'an unmeasured steering pivot track may remain blank for the preliminary straight-ahead model');
 assert.equal(elements.steer.disabled,true);
 assert.equal(elements.left.disabled,true);
 assert.equal(elements.right.disabled,true);
 elements.tractorSteeringTrack.value='2.12';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
 assert.equal(elements.steer.disabled,false);
 assert.equal(elements.left.disabled,false);
 assert.equal(elements.right.disabled,false);
 elements.trailerTrack.value='2.65';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/Параметры модели изменены/);
});


test('live perception blocks route advice before unvalidated wheel-clearance diagnostics',async()=>{
 const simulator=bootSimulator({workerResult:perPartClearanceWorkerResult()});
 const {elements,windowObject}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 const p={
  wheelbase:3.8,hitchOffset:0.58,kingpinAxles:6.2,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.31,
  trailerTrack:2.70,trailerTireGroupWidth:0.82,
  tireLength:0.72,tireWidth:0.44
 };
 const firstAxle=physics.trailerAxlePoints({x:0,y:0,psi:0,psiT:0},p)[0];
 const frame=windowObject.TruckVisionSetPerceptionFrame({
  frameId:'wheel-clearance-smoke-001',
  timestamp:Date.now(),
  coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'outer-wheel-post',type:'post',
   pose:{x:firstAxle.x,y:1.35,heading:0},
   dimensions:{length:0.1,width:0.1,height:1.0},
   confidence:0.99,source:'fused'
  }]
 });
 assert.equal(frame.ok,true);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.match(elements.routeAdvice.textContent,/Рекомендация для реального движения заблокирована/);
 assert.match(elements.difficultyAdvice.textContent,/Сложность реального манёвра не оценивается/);
 assert.match(elements.difficultyAdvice.textContent,/отсутствует подтверждённая модель трёхосной тележки/);
 assert.equal(elements.alternativeRouteSelect.value,'');
});


test('route assessment withholds axle scrub totals when RK4 reconstruction is incomplete',async()=>{
 const incompletePhysics={
  ...physics,
  trailerAxleScrubExposure:()=>({
   integratedExposureComplete:false,
   maxAbsLateralVelocity:null,maxAbsLateralVelocityByAxle:null,
   maxAbsLateralVelocityUncertaintyBoundByAxle:null,
   cumulativeAbsoluteLateralTravelByAxle:null,
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:null,
   totalAbsoluteLateralTravel:null,maxAbsoluteLateralTravelByAxle:null,
   partialMaxAbsLateralVelocity:0.02,partialMaxAbsLateralVelocityByAxle:[0.02,0,0.02],
   partialTotalAbsoluteLateralTravel:0.01,partialCumulativeAbsoluteLateralTravelByAxle:[0.005,0,0.005],
   partialCumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[null,0,null],
   spacingUncertaintyStatus:'complete',uncertaintyScope:'test-only spacing bound',
   distanceMethod:'not-assessed',segmentsUsingStepDistance:0,segmentsUsingChordFallback:1,
   segmentsMissingStepDistance:1,segmentsMissingControlMetadata:0,segmentsWithoutKinematicEstimate:1,segmentsWithKinematicEstimate:0,
   segmentDiagnostics:[{segmentIndex:0,status:'missing-step-distance'}]
  })
 };
 const simulator=bootSimulator({workerResult:perPartClearanceWorkerResult(),physics:incompletePhysics});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/интегральный геометрический индикатор бокового перемещения трёхосной тележки не оценён полностью/);
 assert.match(elements.difficultyAdvice.textContent,/границы неопределённости интегрального бокового proxy не публикуются/);
 assert.match(elements.difficultyAdvice.textContent,/геометрический индикатор бокового перемещения трёхосной тележки не оценён полностью/);
 assert.doesNotMatch(elements.difficultyAdvice.textContent,/NaN|undefined|TypeError|Cannot read properties/);
});

test('route assessment withholds numeric clearance when coupling geometry bounds are missing',async()=>{
 const simulator=bootSimulator({workerResult:perPartClearanceWorkerResult()});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.hitchOffsetUncertainty.value='0';
 elements.apply.onclick();
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/hitchOffset/);
 assert.match(elements.difficultyAdvice.textContent,/минимальный эффективный зазор не определён/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд не запущен/);
});


test('route assessment labels default geometry preliminary and withholds wheel clearance without measured tracks',async()=>{
 const simulator=bootSimulator({workerResult:perPartClearanceWorkerResult()});
 const {elements}=simulator;
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/геометрия модели Volvo FH 4×2 и трёхосного полуприцепа предварительная/);
 assert.match(elements.difficultyAdvice.textContent,/Нулевой допуск означает «не задан», а не точность/);
 assert.match(elements.difficultyAdvice.textContent,/рекомендация стороны и направления начала манёвра не подтверждена/);
 assert.match(elements.difficultyAdvice.textContent,/Проверка геометрии для оценки зазора не выполнена/);
 assert.match(elements.difficultyAdvice.textContent,/минимальный эффективный зазор не определён/);
 assert.match(elements.difficultyAdvice.textContent,/tractorFrontTrackUncertainty/);
 assert.match(elements.difficultyAdvice.textContent,/hitchOffset/);
 assert.match(elements.routeAdvice.textContent,/Коридор не отрисован из-за неполной геометрической калибровки/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд не запущен/);
});

test('route assessment fails closed when per-wheel swept clearance cannot validate integration steps',async()=>{
 const simulator=bootSimulator({workerResult:conservativeSelectionWorkerResult()});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='22';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/Проверка отдельных колёс не подтверждена/);
 assert.match(elements.difficultyAdvice.textContent,/stepDistance/);
 assert.match(elements.difficultyAdvice.textContent,/Автопроезд остаётся заблокирован/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд не запущен: проверка отдельных колёс не завершена или не подтверждена/);
});


test('route assessment blocks virtual driving for incomplete wheel sampling even when the route reaches its goal',async()=>{
 const simulator=bootSimulator({workerResult:incompleteWheelSamplingWorkerResult()});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value=String(0.2*180/Math.PI);
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.match(elements.difficultyAdvice.textContent,/Промежуточная проверка не завершена на 2 сегментах/);
 assert.match(elements.difficultyAdvice.textContent,/Автопроезд остаётся заблокирован/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Автопроезд не запущен: проверка отдельных колёс не завершена или не подтверждена/);
});


test('simulator collision diagnostics use the current Ackermann steering angle for a protruding front tire',()=>{
 const {elements,windowObject}=bootSimulator();
 calibrateSyntheticClearanceGeometry(elements);
 elements.tractorFrontTrack.value='2.4';
 elements.tractorSteeringTrack.value='2.4';
 elements.tireLength.value='1.2';
 elements.tireWidth.value='0.8';
 elements.trailerTrack.value='2.5';
 elements.apply.onclick();
 elements.steer.value='35';
 elements.steer.oninput();
 const p={
  wheelbase:3.8,hitchOffset:0.58,kingpinAxles:6.2,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.31,
  tractorFrontTrack:2.4,tractorSteeringTrack:2.4,tractorRearTrack:2.05,
  trailerTrack:2.5,tireLength:1.2,tireWidth:0.8,footprintUncertainty:0.03
 };
 const wheel=physics.wheelFootprints({x:0,y:0,psi:0,psiT:0},p,35*Math.PI/180).find(item=>
  item.name==='левое переднее колесо тягача'
 );
 assert.ok(wheel);
 const corner=wheel.polygon[0];
 const frame=windowObject.TruckVisionSetPerceptionFrame({
  frameId:'ackermann-front-wheel-smoke-001',timestamp:Date.now(),
  coordinateFrame:'vehicle-local',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  objects:[{
   id:'steered-front-wheel-post',type:'post',
   pose:{x:corner.x,y:corner.y,heading:0},
   dimensions:{length:0.1,width:0.1,height:1.0},
   confidence:0.99,source:'fused'
  }]
 });
 assert.equal(frame.ok,true);
 const diagnostics=windowObject.TruckVisionGetClearanceDiagnostics();
 const tractor=diagnostics.parts.find(part=>part.vehiclePart==='тягач');
 assert.ok(tractor);
 assert.equal(tractor.component,'левое переднее колесо тягача');
});

test('route metrics does not count an unknown initial reverse selection as a transmission change',async()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.11,tireLength:0.72,tireWidth:0.44
 };
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:false,steerKnown:false,stepDistance:0
 };
 const steer=-0.16,step=0.5;
 const first=physics.rk4(start,-0.7,steer,step/0.7,p);
 const second=physics.rk4(first,-0.7,steer,step/0.7,p);
 const states=[
  start,
  {...first,gear:-1,steer,stepDistance:step},
  {...second,gear:-1,steer,stepDistance:step}
 ];
 const simulator=bootSimulator({workerResult:routeControlBoundaryWorkerResult(states)});
 const {elements}=simulator;
 elements.goalX.value=String(second.x);
 elements.goalY.value=String(second.y);
 elements.goalHeading.value=String(second.psi*180/Math.PI);
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 const advice=elements.difficultyAdvice.textContent;
 assert.match(advice,/Проверка зазора по контуру не подтверждена/);
 assert.match(advice,/tractorSteeringTrack/);
 assert.match(advice,/Автопроезд остаётся заблокирован/);
 assert.match(advice,/задний ход/);
 assert.equal(/переключений передачи: 1/.test(advice),false);
 assert.match(advice,/первое рулевое действие при начале маршрута/);
});

test('route metrics still counts a measured in-route forward-to-reverse gear change',async()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.11,tireLength:0.72,tireWidth:0.44
 };
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:true,steerKnown:true,stepDistance:0
 };
 const step=0.5;
 const forward=physics.rk4(start,0.7,0,step/0.7,p);
 const reverse=physics.rk4(forward,-0.7,0,step/0.7,p);
 const states=[
  start,
  {...forward,gear:1,steer:0,stepDistance:step},
  {...reverse,gear:-1,steer:0,stepDistance:step}
 ];
 const simulator=bootSimulator({workerResult:routeControlBoundaryWorkerResult(states)});
 const {elements}=simulator;
 elements.goalX.value=String(reverse.x);
 elements.goalY.value=String(reverse.y);
 elements.goalHeading.value=String(reverse.psi*180/Math.PI);
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 const advice=elements.difficultyAdvice.textContent;
 assert.match(advice,/переключений передачи: 1/);
 assert.equal(/первое рулевое действие при начале маршрута/.test(advice),false);
});

test('virtual playback stops at the last waypoint before a gear change and requires explicit confirmation',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const updateStart=source.indexOf('function updateRoutePlayback(){');
 const start=source.indexOf('const nextGearTransition=planner.nextGearTransitionBoundary',updateStart);
 const end=source.indexOf('let nearest=Infinity',start);
 assert.ok(updateStart>=0&&start>updateStart&&end>start);
 const preflight=source.slice(updateStart,start);
 assert.match(preflight,/routePlayback.currentGear!==1&&routePlayback.currentGear!==-1/,
  'unknown playback gear must be rejected before transition-boundary analysis');
 const block=source.slice(start,end);
 assert.match(block,/shiftBoundaryIndex/);
 assert.match(block,/index<shiftBoundaryIndex/);
 assert.match(block,/const gear=routePlayback\.currentGear/);
 assert.match(block,/nextGearTransition&&nextGearTransition.invalid/);
 assert.match(block,/const controlState=plannedRoute\[index\]/);
 assert.match(block,/controlState\.gear!==routePlayback\.currentGear/);
 assert.match(block,/controlState\.steerKnown===false/);
 const stopCheck=block.indexOf('if(Math.abs(speed)>0.02)');
 const hold=block.indexOf('routePlayback.awaitingGearConfirmation=true');
 assert.ok(stopCheck>=0&&hold>stopCheck);
 assert.match(block,/boundaryDistance<0\.025/);
 assert.match(block,/drive=0;braking=true/);
 assert.match(block,/routePlayback.pendingGear=nextGearTransition\.to/);
 assert.match(block,/routeConfirmGear/);
 assert.match(block,/длительность переключения не измеряются/);
 const targetStart=source.indexOf('let targetIndex=Math.min(plannedRoute.length-1,index+6,shiftBoundaryIndex)');
 assert.ok(targetStart>0,'look-ahead target must not cross the gear-change boundary');
 const confirmStart=source.indexOf("$('routeConfirmGear').onclick");
 const confirmEnd=source.indexOf("$('routeStop').onclick",confirmStart);
 assert.ok(confirmStart>=0&&confirmEnd>confirmStart);
 const confirmBlock=source.slice(confirmStart,confirmEnd);
 assert.match(confirmBlock,/routePlayback.currentGear=confirmedGear/);
 assert.match(confirmBlock,/routePlayback.awaitingGearConfirmation=false/);
 assert.match(confirmBlock,/Реальная передача, сцепление и время переключения не измеряются/);
 const pauseStart=source.indexOf("$('routePause').onclick");
 const pauseEnd=source.indexOf("$('routeConfirmGear').onclick",pauseStart);
 assert.ok(pauseStart>=0&&pauseEnd>pauseStart);
 assert.match(source.slice(pauseStart,pauseEnd),/routePlayback.awaitingGearConfirmation/);
 const startHandler=source.slice(source.indexOf("$('routeStart').onclick"),pauseStart);
 assert.match(startHandler,/invalidControlIndex/);
 assert.match(startHandler,/sample\.gearKnown===false/);
 assert.match(startHandler,/sample\.steerKnown===false/);
 assert.match(startHandler,/currentGear:initialPlaybackGear/);
 const controlValidationIndex=startHandler.indexOf('const invalidControlIndex');
 const resumeIndex=startHandler.indexOf('if(routePlayback.active&&routePlayback.paused)');
 assert.ok(controlValidationIndex>=0&&resumeIndex>controlValidationIndex,'route controls must be revalidated before playback resume');
 assert.match(startHandler,/routePlayback.awaitingGearConfirmation/);
});

test('virtual playback holds at the gear boundary until the explicit confirmation button is pressed',async()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerAxleSpacingUncertainty:0.02,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:true,steerKnown:true,stepDistance:0
 };
 const forwardStep=0.5,reverseStep=2.0;
 const forward=physics.rk4(start,0.7,0,forwardStep/0.7,p);
 const reverse=physics.rk4(forward,-0.7,0,reverseStep/0.7,p);
 const states=[
  start,
  {...forward,gear:1,steer:0,gearKnown:true,steerKnown:true,stepDistance:forwardStep},
  {...reverse,gear:-1,steer:0,gearKnown:true,steerKnown:true,stepDistance:reverseStep}
 ];
 const simulator=bootSimulator({workerResult:routeControlBoundaryWorkerResult(states)});
 const {elements,frames}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.trailerAxleSpacingUncertainty.value='0.02';
 elements.measurementUncertainty.value='0.05';
 elements.apply.onclick();
 elements.goalX.value=String(reverse.x);
 elements.goalY.value=String(reverse.y);
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 elements.alternativeRouteSelect.value='0';
 elements.alternativeRouteSelect.onchange();
 assert.equal(elements.routeStart.disabled,undefined);
 assert.equal(elements.difficultyAdvice.textContent.includes('Автопроезд остаётся заблокирован'),false,elements.difficultyAdvice.textContent);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Виртуальный автопроезд начат/);
 let timestamp=1000;
 for(let index=0;index<200&&elements.routeConfirmGear.hidden!==false;index++){
  const callback=frames.shift();
  assert.equal(typeof callback,'function');
  callback(timestamp);
  timestamp+=40;
 }
 assert.equal(elements.routeConfirmGear.hidden,false,'playback must stop at the exact gear boundary');
 assert.equal(elements.routeConfirmGear.disabled,false);
 assert.match(elements.routeAdvice.textContent,/Нажмите «Подтвердить виртуальное переключение»/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/Сначала подтвердите виртуальное переключение/);
 assert.equal(elements.routeConfirmGear.hidden,false);
 elements.routePause.onclick();
 assert.match(elements.routeAdvice.textContent,/ожидает отдельного подтверждения/);
 assert.equal(elements.routeConfirmGear.hidden,false);
 elements.routeConfirmGear.onclick();
 assert.equal(elements.routeConfirmGear.hidden,true);
 assert.equal(elements.routeConfirmGear.disabled,true);
 assert.match(elements.routeAdvice.textContent,/Виртуальное переключение подтверждено для симуляции/);
});


test('virtual playback blocks when initial pose uncertainty is not assessed even if the selected route is otherwise valid',async()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerAxleSpacingUncertainty:0.02,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,gearKnown:true,steerKnown:true,stepDistance:0};
 const forwardStep=0.5,reverseStep=2.0;
 const forward=physics.rk4(start,0.7,0,forwardStep/0.7,p);
 const reverse=physics.rk4(forward,-0.7,0,reverseStep/0.7,p);
 const states=[
  start,
  {...forward,gear:1,steer:0,gearKnown:true,steerKnown:true,stepDistance:forwardStep},
  {...reverse,gear:-1,steer:0,gearKnown:true,steerKnown:true,stepDistance:reverseStep}
 ];
 const result=routeControlBoundaryWorkerResult(states);
 result.conservativeCandidateRoutes=result.conservativeCandidateRoutes.map(candidate=>({
  ...candidate,initialPoseSensitivity:{
   ok:false,status:'not-assessed',reason:'missing-bounds',
   note:'initial pose bounds missing in test fixture'
  }
 }));
 const simulator=bootSimulator({workerResult:result});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.trailerAxleSpacingUncertainty.value='0.02';
 elements.measurementUncertainty.value='0.05';
 elements.apply.onclick();
 elements.goalX.value=String(reverse.x);
 elements.goalY.value=String(reverse.y);
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.children.length,0,
  'a candidate that failed initial-pose screening must not be offered for manual selection');
 assert.match(elements.routeAdvice.textContent,/исходной позы/);
 elements.routeStart.onclick();
 assert.match(elements.routeAdvice.textContent,/исходной позы/);
 assert.doesNotMatch(elements.routeAdvice.textContent,/Виртуальный автопроезд начат/);
});


test('per-axle uncertainty cannot be entered when the individual geometry field inherits a common value',()=>{
 const {elements}=bootSimulator();
 elements.trailerAxleSpacing12Uncertainty.value='0.02';
 elements.trailerAxle1TrackUncertainty.value='0.02';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/сначала задайте индивидуальное измеренное значение/);
 assert.match(elements.routeAdvice.textContent,/trailerAxleSpacing12/);
 assert.match(elements.routeAdvice.textContent,/trailerAxle1Track/);
});

test('camera obstacle vertical range is enabled only after a valid road-surface calibration is applied',()=>{
 const {elements,windowObject}=bootSimulator();
 const surface={
  originX:0,originY:0,originZ:0,gradeX:0.01,gradeY:-0.005,
  originZUncertainty:0.01,gradeXUncertainty:0.001,gradeYUncertainty:0.001,
  surfaceResidualUncertainty:0.01
 };
 elements.roadSurface.value=JSON.stringify(surface);
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/);
 const measurement={
  width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01,
  conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false
 };
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 elements.roadSurface.value='null';
 assert.equal(windowObject.TruckVisionAddCameraObstacle(
  measurement,{x:3,y:4},Math.PI/2,'Опорный столб',
  {positionX:0.1,positionY:0.15,headingDeg:2},repeatability,verticalMeasurement
 ),true);
 assert.match(windowObject.TruckVisionCameraObstacleVerticalStatus,/только по горизонтальной 2D-оболочке/);
 assert.equal(windowObject.TruckVisionClearCameraObstacles(),true);
 elements.roadSurface.value=JSON.stringify(surface);
 elements.apply.onclick();
 assert.equal(windowObject.TruckVisionAddCameraObstacle(
  measurement,{x:3,y:4},Math.PI/2,'Опорный столб',
  {positionX:0.1,positionY:0.15,headingDeg:2},repeatability,verticalMeasurement
 ),true);
 assert.match(windowObject.TruckVisionCameraObstacleVerticalStatus,/Вертикальный диапазон привязан к откалиброванной плоскости дороги/);
});


test('manual alternative is not offered when its joint geometry and pose screen is unevaluated',async()=>{
 const workerResult=perPartClearanceWorkerResult();
 const jointUncertaintyCoverage={
  status:'not-evaluated',evaluated:false,passed:false,
  activeParameterCount:2,parameterScenarioCount:4,poseScenarioCount:17,
  geometryScenarioCount:5,poseScenarioCountPerGeometry:17,
  plannedCrossProductScenarioCount:85,crossProductScenarioCount:0,
  reason:'joint-replay-budget-exceeded',
  note:'Совместная проверка не выполнена: превышен вычислительный бюджет.'
 };
 workerResult.jointUncertaintyCoverage=jointUncertaintyCoverage;
 workerResult.jointRecommendationSensitivity={
  ok:false,status:'not-assessed',stable:false,recommendation:null,
  reason:'joint-replay-budget-exceeded',
  note:'Сравнение первых действий не выполнено: превышен вычислительный бюджет.'
 };
 workerResult.candidateRoutes=workerResult.candidateRoutes.map(candidate=>({
  ...candidate,jointUncertaintyCoverage
 }));
 const simulator=bootSimulator({workerResult});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.children.length,0,
  'no candidate option should be added when joint evidence is incomplete');
 assert.equal(elements.alternativeRouteSelect.style.display,'none');
 assert.match(elements.routeAdvice.textContent,/ни один не имеет полной совместной проверки геометрии и исходной позы/);
 elements.routeStart.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Виртуальный автопроезд начат/);
});


test('simulator trusts stable joint re-optimization when fixed-candidate first actions differ',async()=>{
 const workerResult=perPartClearanceWorkerResult();
 const states=workerResult.candidateRoutes[0].states;
 const recommendation=workerResult.candidateRoutes[0].recommendation;
 const alternativeStates=states.map(state=>({...state,y:state.y+0.2,psi:state.psi+0.02,psiT:state.psiT+0.01}));
 const jointUncertaintyCoverage={
  status:'stable-across-sampled-joint-geometry-pose-scenarios',
  evaluated:true,passed:true,minimumClearanceLowerBound:0.5,
  note:'Синтетическая совместная проверка пройдена; это только тест интерфейса.'
 };
 const pose=verifiedPoseSensitivityForTests();
 const jointReplanSensitivity={
  ok:true,status:'stable-across-sampled-joint-reoptimized-scenarios',stable:true,
  recommendation,
  note:'Синтетическая повторная оптимизация подтвердила одинаковое первое действие.'
 };
 const candidate=(index,label,candidateStates,action)=>({
  index,label,cost:1+index*0.1,states:candidateStates,
  metrics:{minimumClearanceLowerBound:0.5,sweptClearanceDetail:null},
  trajectoryClearance:workerResult.candidateRoutes[0].trajectoryClearance,
  recommendation:action,initialPoseSensitivity:pose,
  jointUncertaintyCoverage,jointReplanSensitivity
 });
 workerResult.ok=true;
 delete workerResult.reason;
 workerResult.states=states;
 workerResult.initialPoseSensitivity=pose;
 workerResult.minimumClearanceLowerBound=0.5;
 workerResult.recommendation=recommendation;
 workerResult.recommendationComparison={
  ok:true,status:'preferred',recommendation,ambiguousFields:[]
 };
 workerResult.recommendationPoseSensitivity={
  ok:true,status:'stable',stable:true,recommendation,
  note:'Синтетическая pose-only проверка стабильна.'
 };
 workerResult.jointUncertaintyCoverage=jointUncertaintyCoverage;
 workerResult.jointReplanSensitivity=jointReplanSensitivity;
 workerResult.jointRecommendationSensitivity={
  ok:true,status:'changed',stable:false,recommendation:null,
  nominalAction:recommendation,
  changedScenarios:[{
   geometryScenario:'wheelbase-max',scenario:'corner-03',
   nominalAction:recommendation,
   scenarioAction:{...recommendation,firstTurn:'right',steeringWheelDirection:'right'}
  }],
  ambiguousScenarios:[],
  note:'Синтетический тест: первое действие меняется в одном совместном сценарии.'
 };
 workerResult.recommendationEvidence={
  status:'compared-different-action',
  selected:{index:0,label:'левый вариант',cost:1,action:{
   initialGear:1,firstTurn:'left',steeringWheelDirection:'left',firstTurnGear:1,
   tractorYawDirection:'left',firstTurnDistance:0.4
  }},
  alternative:{index:1,label:'правый вариант',cost:1.1,action:{
   initialGear:1,firstTurn:'right',steeringWheelDirection:'right',firstTurnGear:1,
   tractorYawDirection:'right',firstTurnDistance:0.4
  }},
  scoreDelta:0.1,
  componentDeltas:{pathLength:0.1,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposureComparison:{
   status:'diagnostic-only',
   selectedByAxle:[0.1,0.2,0.3],
   alternativeByAxle:[0.15,0.25,0.35],
   alternativeMinusSelectedByAxle:[0.05,0.05,0.05],
   selectedTotal:0.6,alternativeTotal:0.75,alternativeMinusSelectedTotal:0.15,
   spacingUncertaintyComparison:{
    status:'complete',
    perAxle:[0.1,0.2,0.3].map((value,index)=>({
     axleIndex:index+1,
     status:'selected-lower-within-spacing-bounds',
     selectedInterval:{lower:value-0.01,upper:value+0.01},
     alternativeInterval:{lower:value+0.04,upper:value+0.06}
    }))
   },
   includedInCandidateCost:false
  }
 };
 workerResult.candidateRoutes=[
  candidate(0,'левый вариант',states,recommendation),
  candidate(1,'правый вариант фиксированного сравнения',alternativeStates,{
   ...recommendation,firstTurn:'right',steeringWheelDirection:'right',
   tractorYawDirection:'right'
  })
 ];
 const simulator=bootSimulator({workerResult});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.children.length,0,
  'a stable joint re-optimization should supply one nominal first action instead of exposing fixed-candidate alternatives');
 assert.equal(elements.alternativeRouteSelect.style.display,'none');
 assert.match(elements.routeAdvice.textContent,/Начало манёвра:/);
 assert.match(elements.routeAdvice.textContent,/руль влево/);
 assert.match(elements.routeAdvice.textContent,/Отдельная геометрическая диагностика бокового перемещения трёх осей/);
 assert.match(elements.routeAdvice.textContent,/выбранный вариант 0\.60 м, альтернатива 0\.75 м/);
 assert.match(elements.routeAdvice.textContent,/0\.05\/0\.05\/0\.05 м/);
 assert.match(elements.routeAdvice.textContent,/интервал выбранного варианта ниже/);
 assert.match(elements.routeAdvice.textContent,/не фактическое скольжение шин/);
 assert.match(elements.difficultyAdvice.textContent,/Отдельная геометрическая диагностика бокового перемещения трёх осей/);
 assert.match(elements.routeAdvice.textContent,/Повторная оптимизация каждого совместного сценария/);
 assert.match(elements.routeAdvice.textContent,/первое действие меняется/);
 assert.match(elements.difficultyAdvice.textContent,/Сложность:/);
});


test('maneuver advice exposes spacing-bounded axle scrub intervals as a diagnostic, not a cost weight',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const plannerSource=fs.readFileSync(path.join(__dirname,'..','articulated-planner.js'),'utf8');
 assert.match(plannerSource,/axleScrubExposureComparison/);
 assert.match(plannerSource,/includedInCandidateCost:false/);
 assert.match(plannerSource,/conservative interval subtraction without exploiting correlation/);
 assert.match(source,/alternativeMinusSelectedByAxle/);
 assert.match(source,/Интервальное сравнение только по заданным допускам соседних межосевых расстояний/);
 assert.match(source,/не включена в эвристический балл/);
 assert.match(source,/не фактическое скольжение шин/);
});

test('simulator blocks the nominal route when stable first-action re-planning fails its fixed replay',async()=>{
 const workerResult=perPartClearanceWorkerResult();
 const candidate=workerResult.candidateRoutes[0];
 const action=candidate.recommendation;
 const pose=verifiedPoseSensitivityForTests();
 const failedReplay={
  status:'failed-in-sampled-joint-geometry-pose-scenarios',
  evaluated:true,passed:false,minimumClearanceLowerBound:0.12,
  completedCrossProductScenarioCount:85,plannedCrossProductScenarioCount:85,
  note:'Синтетический тест: фиксированный replay не прошёл в одном совместном сценарии.'
 };
 workerResult.ok=true;
 delete workerResult.reason;
 workerResult.states=candidate.states;
 workerResult.recommendation=action;
 workerResult.recommendationComparison={ok:true,status:'preferred',recommendation:action,ambiguousFields:[]};
 workerResult.recommendationPoseSensitivity={ok:true,status:'stable',stable:true,recommendation:action};
 workerResult.initialPoseSensitivity=pose;
 workerResult.jointUncertaintyCoverage=failedReplay;
 workerResult.jointRecommendationSensitivity={
  ok:true,status:'stable-across-sampled-joint-geometry-pose-recommendations',
  stable:true,recommendation:action,changedScenarios:[],ambiguousScenarios:[],
  note:'Синтетический тест: первое действие одинаково в конечных сценариях.'
 };
 workerResult.jointReplanSensitivity={
  ok:true,status:'stable-across-sampled-joint-reoptimized-scenarios',
  stable:true,recommendation:action,
  note:'Синтетический тест: первое действие устойчиво, но номинальный фиксированный replay не прошёл.'
 };
 workerResult.candidateRoutes=[{
  ...candidate,initialPoseSensitivity:pose,jointUncertaintyCoverage:failedReplay
 }];
 const simulator=bootSimulator({workerResult});
 const {elements}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 elements.goalX.value='1';
 elements.goalY.value='0';
 elements.goalHeading.value='0';
 await elements.planRoute.onclick();
 assert.equal(elements.alternativeRouteSelect.children.length,0,
  'a route with failed joint fixed replay must not be offered as a manually selectable candidate');
 assert.equal(elements.alternativeRouteSelect.style.display,'none');
 assert.match(elements.routeAdvice.textContent,/Маршрут и рекомендация заблокированы/);
 assert.match(elements.routeAdvice.textContent,/не прошла собственную совместную проверку/);
 assert.match(elements.difficultyAdvice.textContent,/непрерывная граница и не доказательство безопасности/);
 elements.routeStart.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Виртуальный автопроезд начат/);
});

test('maneuver advice exposes sampled per-axle scrub sensitivity without changing heuristic cost',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const plannerSource=fs.readFileSync(path.join(__dirname,'..','articulated-planner.js'),'utf8');
 assert.match(plannerSource,/axleScrubSensitivity:summarizeAxleScrubParameterSamples/);
 assert.match(source,/sampled-envelope-complete/);
 assert.match(source,/повторно оптимизированных маршрутов с тем же первым действием/);
 assert.match(source,/не непрерывная граница и не измерение скольжения шин/);
});

test('PWA v320 preserves control metadata and aligns planner resources',()=>{
 const root=path.join(__dirname,'..');
 const index=fs.readFileSync(path.join(root,'index.html'),'utf8');
 const app=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 const physicsSource=fs.readFileSync(path.join(root,'vehicle-physics.js'),'utf8');
 const plannerSource=fs.readFileSync(path.join(root,'articulated-planner.js'),'utf8');
 const plannerWorker=fs.readFileSync(path.join(root,'planner-worker.js'),'utf8');
 const serviceWorker=fs.readFileSync(path.join(root,'sw.js'),'utf8');
 assert.match(index,/vehicle-physics\.js\?v=20261202-03/);
 assert.match(index,/articulated-planner\.js\?v=20261202-03/);
 assert.match(plannerWorker,/vehicle-physics\.js\?v=20261202-03/);
 assert.match(plannerWorker,/articulated-planner\.js\?v=20261202-03/);
 assert.match(index,/truckvision\.js\?v=20261227-01/);
 assert.match(index,/sensor-perception\.js\?v=20261129-16/);
 assert.match(index,/camera-measure\.js\?v=20261229-01/);
 assert.match(index,/camera-geometry\.js\?v=20261202-01/);
 assert.match(index,/id="cameraGateCoplanarConfirmed"/);
 assert.match(index,/id="cameraObstacleCoplanarConfirmed"/);
 assert.match(index,/id="cameraGateIndependentCheckConfirmed"/);
 assert.match(index,/id="cameraObstacleIndependentCheckConfirmed"/);
 assert.match(index,/сверены отдельно рулеткой или лазерным дальномером/);
 assert.match(app,/planner-worker\.js\?v=20261202-02/);
 assert.match(plannerWorker,/articulated-planner\.js\?v=20261202-03/);
 assert.match(app,/trailerAxleClearances/);
 assert.match(app,/Минимальные нижние оценки по трём осям полуприцепа/);
 assert.match(app,/агрегация шинных оболочек/);
 assert.match(app,/wheelTrackSegmentsMissingControlMetadata/);
 assert.match(app,/частично не определена: передача отсутствует в/);
 assert.match(app,/передача и\/или угол руля отсутствуют в/);
 assert.match(app,/result.segmentsMissingControlMetadata>0/);
 assert.match(app,/undeterminedTurnSegments/);
 assert.match(app,/stationaryTurnSegments/);
 assert.match(app,/геометрия не позволяет классифицировать поворот в/);
 assert.match(app,/нет сегментов для классификации/);
 assert.match(app,/coplanarity\.confirmed!==true/);
 assert.match(app,/sample\.coplanarityConfirmed!==true/);
 assert.match(app,/горизонтальный зазор кабины не подтверждён/);
 assert.match(app,/горизонтальный зазор зеркал не подтверждён/);
 assert.ok(app.includes('planner.articulationExposure(path,{params:cfg})'));
 assert.match(app,/articulationBoundIncomplete/);
 assert.match(app,/articulationUpperBoundComplete/);
 assert.match(app,/Lipschitz-границе/);
 assert.match(app,/TruckVisionRouteControlMetadata=summarizeRouteControlMetadata/);
 assert.match(app,/сложность управления не оценена/);
 assert.match(app,/wheelClearance\.initialSteeringOrientationUnknown/);
 assert.match(app,/Исходная ориентация передних покрышек не подтверждена/);
 assert.match(physicsSource,/unknown-circumscribed-envelope/);
 assert.match(physicsSource,/orientation-independent-circumscribed-envelope/);
 assert.match(plannerSource,/moving per-part clearance analysis/);
 assert.match(plannerSource,/minimumClearanceLowerBound:Infinity/);
 assert.match(plannerSource,/segment-3d-distance-lower-bound/);
 assert.match(app,/комбинированной дистанции/);
 assert.match(plannerSource,/combined3D/);
 assert.match(app,/комбинированных 3D-нижних/);
 assert.match(plannerSource,/current\.gearKnown!==false/);
 assert.match(plannerSource,/current\.steerKnown!==false/);
 assert.equal(plannerSource.includes('current.gear??1'),false);
 assert.match(app,/moving-route-steering-unknown/);
 assert.match(app,/steeringOrientationWarning/);
 assert.match(app,/ориентация передних шин не подтверждена; показана описанная оболочка/);
 assert.match(app,/использована описанная оболочка/);
 assert.match(app,/steer:null,steerKnown:false/);
 assert.equal(app.includes('path[0]?.gear||1'),false);
 assert.equal(app.includes('Number.isFinite(q.steer)?q.steer:0'),false);
 assert.match(serviceWorker,/const CACHE = 'truckvision360-v320'/);
 assert.match(serviceWorker,/\.\/vehicle-physics\.js\?v=20261202-03/);
 assert.match(serviceWorker,/\.\/vehicle-physics\.js\?v=20261202-03/);
 assert.match(serviceWorker,/\.\/truckvision\.js\?v=20261227-01/);
 assert.match(serviceWorker,/\.\/articulated-planner\.js\?v=20261202-03/);
 assert.match(serviceWorker,/\.\/sensor-perception\.js\?v=20261129-16/);
 assert.match(serviceWorker,/\.\/camera-measure\.js\?v=20261229-01/);
 assert.match(serviceWorker,/\.\/camera-geometry\.js\?v=20261202-01/);
 assert.match(serviceWorker,/\.\/planner-worker\.js\?v=20261202-02/);
});

test('cab and mirror vertical-motion bounds are explicit PWA settings',()=>{
 const root=path.join(__dirname,'..');
 const index=fs.readFileSync(path.join(root,'index.html'),'utf8');
 const app=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 const physicsSource=fs.readFileSync(path.join(root,'vehicle-physics.js'),'utf8');
 assert.match(index,/id="cabMountVerticalTravel"/);
 assert.match(index,/id="mirrorVerticalDeflection"/);
 assert.match(index,/cabMountVerticalTravel/);
 assert.match(index,/mirrorVerticalDeflection/);
 assert.match(app,/cabMountVerticalTravel:null/);
 assert.match(app,/mirrorVerticalDeflection:null/);
 assert.match(app,/cabMountVerticalTravel','mirrorVerticalDeflection'/);
 assert.match(physicsSource,/applyCabAndMirrorVerticalMotion/);
 assert.match(physicsSource,/configured-relative-vertical-travel/);
 assert.match(physicsSource,/configured-relative-vertical-deflection/);
});

test('cab and mirror vertical-motion JSON settings are parsed and validated',()=>{
 const {elements,windowObject}=bootSimulator();
 elements.cabMountVerticalTravel.value=JSON.stringify({min:-0.02,max:0.03,uncertainty:0.005});
 elements.mirrorVerticalDeflection.value=JSON.stringify({
  left:{min:-0.01,max:0.02,uncertainty:0.005},
  right:{min:-0.015,max:0.02,uncertainty:0.006}
 });
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/);
 const vertical=windowObject.TruckVisionGetClearanceDiagnostics().verticalClearance;
 assert.equal(vertical.cabMountVerticalTravelConfigured,true);
 assert.equal(vertical.mirrorVerticalDeflectionConfigured,true);
 elements.cabMountVerticalTravel.value='{bad';
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/cabMountVerticalTravel: введите корректный JSON/);
});

test('stale live perception withholds numeric clearance even for known manual camera obstacles',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now,trackWorker:true});
 const {elements,windowObject}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 const measurement={
  width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01,
  conditioningWarning:false,shapeWarning:false,
  nonlinearSensitivityAvailable:true,nonlinearWarning:false
 };
 const readings=[
  {width:2,height:1,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:2.005,height:1.004,sigmaWidth:0.012,sigmaHeight:0.012},
  {width:1.998,height:0.998,sigmaWidth:0.011,sigmaHeight:0.011}
 ];
 const repeatability=cameraGeometry.summarizeRepeatability(readings,{widthTolerance:0.02,heightTolerance:0.02});
 const verticalMeasurement={
  height:2.5,heightUncertainty:0.03,baseDatumUncertainty:0.02,totalUncertainty:0.05,
  datum:'local-road-surface',source:'manual-independent-measurement',confirmed:true
 };
 assert.equal(windowObject.TruckVisionAddCameraObstacle(
  measurement,{x:0,y:0},0,'Известная камерная стойка',
  {positionX:0.1,positionY:0.15,headingDeg:2},repeatability,verticalMeasurement
 ),true,'a separately registered camera obstacle remains available for a known-object warning');

 const frame={
  frameId:'live-clearance-stale-001',timestamp:now,
  coordinateFrame:'vehicle-local',vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},trailerPose:{heading:0,headingUncertaintyDeg:0.2},objects:[]
 };
 assert.equal(windowObject.TruckVisionSetPerceptionFrame(frame).ok,true);
 simulator.advanceTime(perception.MAX_AGE_MS+1);
 await elements.planRoute.onclick();

 const diagnostics=windowObject.TruckVisionGetClearanceDiagnostics();
 assert.equal(diagnostics.scene.perceptionDataUnavailable,true);
 assert.equal(diagnostics.scene.collision,true,
  'a nominal intersection with a known manual obstacle may still be reported');
 assert.ok(Number.isNaN(diagnostics.scene.nearest.distance),
  'a partial set of known obstacles must not produce a numeric scene clearance');
 assert.ok(diagnostics.parts.every(part=>Number.isNaN(part.effective)),
  'per-part numeric clearances must be withheld while the live map is stale');
 assert.equal(diagnostics.cameraObstacles.length,1,
  'the manually registered obstacle remains available for a qualitative warning');
 assert.equal(elements.cockpitClearance.textContent,'—');
 assert.match(elements.cockpitNearest.textContent,/Свежая карта LiDAR\/камер недоступна/);
 assert.match(elements.assistantAdvice.textContent,/Свежая карта LiDAR\/камер недоступна/);
 assert.match(elements.cockpitStatus.textContent,/Данные датчиков устарели/);
});

test('live sensor frames synchronize the articulated start pose and identical refreshes avoid false route-preservation claims',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject}=simulator;
 const firstFrame={
  frameId:'pose-stream-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:4,y:-3,heading:0.2,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0.1,headingUncertaintyDeg:0.3},
  coverage:completeCoverage(now),objects:[]
 };
 const first=windowObject.TruckVisionSetPerceptionFrame(firstFrame);
 assert.equal(first.ok,true);
 assert.equal(first.updateAction,'initial-live-frame-route-invalidated');
 const pose=windowObject.TruckVisionGetArticulatedPoseDiagnostics();
 assert.ok(Math.abs(pose.simulatedPose.x-4)<1e-12);
 assert.ok(Math.abs(pose.simulatedPose.y+3)<1e-12);
 assert.ok(Math.abs(pose.simulatedPose.tractorHeading-0.2)<1e-12);
 assert.ok(Math.abs(pose.simulatedPose.trailerHeading-0.1)<1e-12);

 simulator.advanceTime(100);
 const refreshed=windowObject.TruckVisionSetPerceptionFrame({
  ...firstFrame,frameId:'pose-stream-002',timestamp:now+100,coverage:completeCoverage(now+100)
 });
 assert.equal(refreshed.ok,true);
 assert.equal(refreshed.routePreserved,false,'no route exists in this test, so the diagnostic must not claim one was preserved');
 assert.equal(refreshed.sceneUnchanged,true);
 assert.equal(refreshed.updateAction,'freshness-refreshed-no-route');

 const changedPose=windowObject.TruckVisionSetPerceptionFrame({
  ...firstFrame,frameId:'pose-stream-003',timestamp:now+200,
  vehiclePose:{...firstFrame.vehiclePose,x:4.5},
  coverage:completeCoverage(now+200)
 });
 assert.equal(changedPose.ok,true);
 assert.equal(changedPose.routePreserved,false);
 assert.equal(changedPose.updateAction,'vehicle-or-trailer-pose-changed-route-invalidated');
 const updated=windowObject.TruckVisionGetArticulatedPoseDiagnostics();
 assert.ok(Math.abs(updated.simulatedPose.x-4.5)<1e-12);
});

test('changing a declared sensor extrinsic invalidates the previous perception scene and route',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject}=simulator;
 const initial=completeCoverage(now);
 const firstFrame={
  frameId:'extrinsics-stream-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},coverage:initial,objects:[]
 };
 const first=windowObject.TruckVisionSetPerceptionFrame(firstFrame);
 assert.equal(first.ok,true);
 assert.equal(first.updateAction,'initial-live-frame-route-invalidated');

 simulator.advanceTime(100);
 const changed=completeCoverage(now+100);
 changed.sensorModels[0].extrinsics.position.x+=0.15;
 const second=windowObject.TruckVisionSetPerceptionFrame({
  ...firstFrame,frameId:'extrinsics-stream-002',timestamp:now+100,coverage:changed
 });
 assert.equal(second.ok,true);
 assert.equal(second.sceneUnchanged,false,'a changed sensor mounting position must alter the perception scene signature');
 assert.equal(second.updateAction,'coverage-or-obstacle-map-changed-route-invalidated');

 simulator.advanceTime(100);
 const changedFov=completeCoverage(now+200);
 changedFov.sensorModels[2].fieldOfView.horizontalDeg=85;
 changedFov.sensorModels[2].calibration.id='left-camera-recalibration';
 const third=windowObject.TruckVisionSetPerceptionFrame({
  ...firstFrame,frameId:'extrinsics-stream-003',timestamp:now+200,coverage:changedFov
 });
 assert.equal(third.ok,true);
 assert.equal(third.sceneUnchanged,false,'a changed FOV or calibration identity must invalidate the previous scene signature');
 assert.equal(third.updateAction,'coverage-or-obstacle-map-changed-route-invalidated');
});

test('live route range uses the direction-specific sectors around the tractor rear axle reference',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {elements,windowObject}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 const coverage=completeCoverage(now);
 coverage.sectors=[
  {...coverage.sectors[0],startDeg:0,endDeg:90,maxRangeM:60,sensorIds:['front-lidar']},
  {...coverage.sectors[0],startDeg:90,endDeg:270,maxRangeM:50,sensorIds:['rear-lidar','left-camera']},
  {...coverage.sectors[0],startDeg:270,endDeg:360,maxRangeM:60,sensorIds:['right-camera']}
 ];
 const frame={
  frameId:'directional-range-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage,objects:[]
 };
 assert.equal(windowObject.TruckVisionSetPerceptionFrame(frame).ok,true);
 const forward=Array.from({length:95},(_,i)=>({
  x:i*0.5,y:0,psi:0,psiT:0,steer:0
 }));
 const forwardResult=windowObject.TruckVisionAssessRouteCoverage(forward);
 assert.equal(forwardResult.passed,true,'the forward route should use the two 60 m sectors around 0°');
 assert.equal(forwardResult.sectorAware,true);
 assert.equal(forwardResult.rangeReferencePoint,'tractor-rear-axle');
 assert.equal(forwardResult.status,'within-declared-sector-ranges');
 assert.ok(forwardResult.sectorResults.some(s=>s.endDeg===90&&s.requiredRangeUpperBoundM>0));
 assert.equal(forwardResult.verifiedHardwareVisibility,false);
 assert.equal(forwardResult.nearFieldBlindZoneChecked,false);

 const weakBoundaryCoverage=completeCoverage(now+1);
 weakBoundaryCoverage.sectors=[
  {...weakBoundaryCoverage.sectors[0],startDeg:0,endDeg:90,maxRangeM:60,sensorIds:['front-lidar']},
  {...weakBoundaryCoverage.sectors[0],startDeg:90,endDeg:270,maxRangeM:50,sensorIds:['rear-lidar','left-camera']},
  {...weakBoundaryCoverage.sectors[0],startDeg:270,endDeg:360,maxRangeM:52,sensorIds:['right-camera']}
 ];
 simulator.advanceTime(1);
 assert.equal(windowObject.TruckVisionSetPerceptionFrame({
  ...frame,frameId:'directional-range-boundary-002',timestamp:now+1,coverage:weakBoundaryCoverage
 }).ok,true);
 const boundaryResult=windowObject.TruckVisionAssessRouteCoverage(forward);
 assert.equal(boundaryResult.passed,false,'bearing uncertainty at 0° must include the adjacent shorter sector');
 assert.equal(boundaryResult.sectorResults[2].passed,false);

 const reverse=Array.from({length:95},(_,i)=>({
  x:-i*0.5,y:0,psi:0,psiT:0,steer:0
 }));
 const reverseResult=windowObject.TruckVisionAssessRouteCoverage(reverse);
 assert.equal(reverseResult.passed,false,'the rearward route must use the shorter 50 m sector');
 assert.equal(reverseResult.status,'exceeds-declared-sector-range');
 assert.ok(reverseResult.limitingSector.marginM<0);
});

test('live route swept envelope is screened against the weakest declared radial range',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {elements,windowObject}=simulator;
 calibrateSyntheticClearanceGeometry(elements);
 const frame={
  frameId:'route-range-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:completeCoverage(now),objects:[]
 };
 assert.equal(windowObject.TruckVisionSetPerceptionFrame(frame).ok,true);
 const routeToTen=Array.from({length:21},(_,i)=>({
  x:i*0.5,y:0,psi:0,psiT:0,steer:0
 }));
 const within=windowObject.TruckVisionAssessRouteCoverage(routeToTen);
 assert.equal(within.passed,true);
 assert.equal(within.status,'within-declared-sector-ranges');
 assert.equal(within.verifiedHardwareVisibility,false);
 assert.ok(within.rangeUpperBoundM<=within.declaredMaximumRangeM);

 const routeToSixty=Array.from({length:121},(_,i)=>({
  x:i*0.5,y:0,psi:0,psiT:0,steer:0
 }));
 const outside=windowObject.TruckVisionAssessRouteCoverage(routeToSixty);
 assert.equal(outside.passed,false);
 assert.equal(outside.status,'exceeds-declared-sector-range');
 assert.ok(outside.rangeUpperBoundM>outside.declaredMaximumRangeM);

 const mismatchedStart=windowObject.TruckVisionAssessRouteCoverage(
  routeToTen.map(q=>({...q,x:q.x+1}))
 );
 assert.equal(mismatchedStart.status,'not-assessed');
 assert.equal(mismatchedStart.passed,false);
});


test('live coverage diagnostics expose horizontal and vertical FOV plus height-aware center-ray occlusion',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject,elements}=simulator;
 const frame={
  frameId:'sensor-fov-occlusion-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{
   x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2,
   verticalDatum:'map-ground',referenceHeightM:1,referenceHeightUncertaintyM:0.02,
   pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
  },
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:completeCoverage(now),
  objects:[
   {id:'fov-target',type:'pallet',pose:{x:10,y:0,heading:0},dimensions:{length:1,width:1},confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
    verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}},
   {id:'fov-blocker',type:'wall',pose:{x:6,y:0,heading:0},dimensions:{length:1,width:2},confidence:0.99,source:'fused',
    verticalRange:{zMin:2.9,zMax:3.2,uncertainty:0.05,reference:'map-ground'}}
  ]
 };
 const accepted=windowObject.TruckVisionSetPerceptionFrame(frame);
 assert.equal(accepted.ok,true);
 const diagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.equal(diagnostics.objectVisibility.physicalVisibilityVerified,false);
 assert.equal(diagnostics.objectVisibility.verticalFovAssessed,true);
 assert.equal(diagnostics.objectVisibility.possibleVerticalFovCount,2);
 assert.equal(diagnostics.objectVisibility.possiblePlanarOcclusionCount,1);
 assert.equal(diagnostics.objectVisibility.possible3dCenterRayOcclusionCount,1);
 const target=diagnostics.objectVisibility.objects.find(item=>item.id==='fov-target');
 assert.equal(target.status,'potentially-occluded-in-plan-view');
 assert.equal(target.verticalStatus,'possible-vertical-fov-overlap');
 assert.deepEqual(Array.from(target.potential3dCenterRayOccluders),['fov-blocker']);
 assert.match(elements.perceptionStatus.textContent,/вертикальный FOV: 2\/2/);
 assert.match(elements.perceptionStatus.textContent,/аппаратная видимость не подтверждена/);
});

test('changing the map-ground height or pitch datum invalidates the previous perception route',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject}=simulator;
 const base={
  frameId:'vertical-datum-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{
   x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2,
   verticalDatum:'map-ground',referenceHeightM:1,referenceHeightUncertaintyM:0.02,
   pitchDeg:0,rollDeg:0,attitudeUncertaintyDeg:0.2
  },
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:completeCoverage(now),
  objects:[{
   id:'vertical-target',type:'pallet',pose:{x:10,y:0,heading:0},dimensions:{length:1,width:1},
   confidence:0.98,source:'lidar',sensorIds:['front-lidar'],
   verticalRange:{zMin:1.8,zMax:2.2,uncertainty:0.05,reference:'map-ground'}
  }]
 };
 assert.equal(windowObject.TruckVisionSetPerceptionFrame(base).ok,true);
 const changed=windowObject.TruckVisionSetPerceptionFrame({
  ...base,frameId:'vertical-datum-002',timestamp:now+10,
  vehiclePose:{...base.vehiclePose,referenceHeightM:1.1,pitchDeg:1}
 });
 assert.equal(changed.ok,true);
 assert.equal(changed.updateAction,'pose-uncertainty-changed-route-invalidated');
 assert.equal(changed.routePreserved,false);
});

test('live perception exposes measured LiDAR ray evidence only as uncertain centerlines, not route free space',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject,elements}=simulator;
 const frame={
  frameId:'lidar-ray-evidence-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:completeCoverage(now),
  objects:[]
 };
 frame.coverage.rayEvidence=[{
  id:'front-ray-001',pulseId:'front-pulse-001',returnIndex:0,returnCount:1,sensorId:'front-lidar',timestamp:now,
  azimuthDeg:5,elevationDeg:0,rangeM:30,
  rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
  returnType:'no-return',measurementStatus:'valid',noReturnReason:'valid-no-return'
 }];
 const accepted=windowObject.TruckVisionSetPerceptionFrame(frame);
 assert.equal(accepted.ok,true);
 const diagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 const evidence=diagnostics.objectVisibility.lidarRayEvidence;
 assert.equal(evidence.status,'reported-rays-present');
 assert.equal(evidence.noReturnRayCount,1);
 assert.equal(evidence.freeSpaceAreaVerified,false);
 assert.equal(evidence.routeFreeSpaceVerified,false);
 assert.equal(evidence.rays[0].centerlineOnly,true);
 assert.equal(evidence.beamFootprintAssessed,true);
 assert.equal(evidence.beamEnvelopeVerified,false);
 assert.equal(evidence.pulseCount,1);
 assert.equal(evidence.multiReturnPulseCount,0);
 assert.ok(evidence.rays[0].beamFootprint.horizontalRadiusAtFarRangeM>0);
 assert.ok(evidence.rays[0].rearAxleRangeIntervalM[0]>evidence.rays[0].rangeIntervalM[0]);
 evidence.rays[0].beamFootprint.horizontalRadiusAtFarRangeM=-100;
 evidence.rays[0].rearAxleRangeIntervalM[0]=-100;
 const reread=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.ok(reread.objectVisibility.lidarRayEvidence.rays[0].rearAxleRangeIntervalM[0]>=0);
 assert.ok(reread.objectVisibility.lidarRayEvidence.rays[0].beamFootprint.horizontalRadiusAtFarRangeM>0);
 assert.match(elements.perceptionStatus.textContent,/оболочка пучка рассчитана/);
 assert.match(elements.perceptionStatus.textContent,/свободная площадь не подтверждена/);
 const model=diagnostics.sensorModels.find(item=>item.id==='front-lidar');
 model.beamModel.horizontalFullAngleDeg=99;
 assert.notEqual(windowObject.TruckVisionGetPerceptionCoverageDiagnostics().sensorModels.find(item=>item.id==='front-lidar').beamModel.horizontalFullAngleDeg,99);
 const nextTimestamp=now+10;
 const changedFrame={...frame,frameId:'lidar-ray-evidence-002',timestamp:nextTimestamp,coverage:completeCoverage(nextTimestamp)};
 changedFrame.coverage.sensorModels[0].beamModel.horizontalFullAngleDeg=0.4;
 changedFrame.coverage.rayEvidence=[{...frame.coverage.rayEvidence[0],timestamp:nextTimestamp}];
 const changed=windowObject.TruckVisionSetPerceptionFrame(changedFrame);
 assert.equal(changed.ok,true);
 assert.equal(changed.routePreserved,false);
 assert.equal(changed.updateAction,'coverage-or-obstacle-map-changed-route-invalidated');
});

test('live perception reports cross-scan discontinuity and defensively copies its history diagnostics',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject,elements}=simulator;
 const coverage=completeCoverage(now);
 coverage.sensorModels[0].scanModel={
  id:'front-scan-model',mode:'horizontal-sweep',coverageReference:'declared-horizontal-fov',
  maxAngularGapDeg:30,minimumAngularSamples:5,angularDedupToleranceDeg:0.01,
  rotationDirection:'increasing',maxScanDurationMs:500,maxInterPulseGapMs:100,
  maxInterScanGapMs:100,maxScanAgeMs:200,minAngularVelocityDegPerSec:0.1,
  maxAngularVelocityDegPerSec:10000,source:'measured',status:'declared'
 };
 const frame={
  frameId:'cross-scan-smoke-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage,objects:[]
 };
 coverage.rayEvidence=[-50,-25,0,25,50].map((azimuthDeg,index)=>({
  id:'cross-ray-'+index,pulseId:'cross-pulse-'+index,returnIndex:0,returnCount:1,
  sensorId:'front-lidar',timestamp:now-40+index*10,azimuthDeg,elevationDeg:0,
  rangeM:20,rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
  returnType:'hit',measurementStatus:'valid',scanId:'scan-current',
  scanPlaneId:'plane-0',scanOrdinal:12,scanSequenceIndex:index
 }));
 coverage.scanHistory={complete:true,previousScans:[{
  sensorId:'front-lidar',scanPlaneId:'plane-0',scanId:'scan-previous',scanOrdinal:10,
  firstTimestamp:now-250,lastTimestamp:now-200,pulseCount:5,
  firstSequenceIndex:0,lastSequenceIndex:4
 }]};
 const accepted=windowObject.TruckVisionSetPerceptionFrame(frame);
 assert.equal(accepted.ok,true);
 const diagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 const cross=diagnostics.objectVisibility.lidarRayEvidence.scanSampling.crossScanContinuity;
 assert.equal(cross.status,'inter-scan-discontinuity');
 assert.equal(cross.issueCount,1);
 assert.equal(cross.missingScanCount,1);
 assert.ok(elements.perceptionStatus.textContent.includes('межскановые несоответствия: 1'));
 cross.pairs[0].warnings.push('caller-mutation');
 const reread=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.equal(reread.objectVisibility.lidarRayEvidence.scanSampling.crossScanContinuity.pairs[0].warnings.includes('caller-mutation'),false);
 assert.equal(reread.objectVisibility.lidarRayEvidence.scanSampling.crossScanContinuity.scanContinuityVerified,false);
});


test('live route readiness is blocked when required LiDAR sensors are not synchronized',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject,elements}=simulator;
 const coverage=completeCoverage(now);
 const scanModel=id=>({
  id,mode:'horizontal-sweep',coverageReference:'declared-horizontal-fov',
  maxAngularGapDeg:30,minimumAngularSamples:5,angularDedupToleranceDeg:0.01,
  rotationDirection:'increasing',maxScanDurationMs:500,maxInterPulseGapMs:100,
  maxInterScanGapMs:100,maxScanAgeMs:200,minAngularVelocityDegPerSec:0.1,
  maxAngularVelocityDegPerSec:10000,source:'measured',status:'declared'
 });
 coverage.sensorModels.find(model=>model.id==='front-lidar').scanModel=scanModel('front-scan-model');
 coverage.sensorModels.find(model=>model.id==='rear-lidar').scanModel=scanModel('rear-scan-model');
 coverage.sensorModels.find(model=>model.id==='front-lidar').timestampUncertaintyMs=1;
 coverage.sensorModels.find(model=>model.id==='rear-lidar').timestampUncertaintyMs=1;
 const makeScan=(sensorId,scanId,offset)=>[-50,-25,0,25,50].map((azimuthDeg,index)=>({
  id:sensorId+'-ray-'+index,pulseId:sensorId+'-pulse-'+index,
  returnIndex:0,returnCount:1,sensorId,
  timestamp:now-40+index*10-offset,azimuthDeg,elevationDeg:0,
  rangeM:20,rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
  returnType:'hit',measurementStatus:'valid',
  scanId,scanPlaneId:'plane-0',scanOrdinal:12,scanSequenceIndex:index
 }));
 coverage.rayEvidence=[
  ...makeScan('front-lidar','front-current',10),
  ...makeScan('rear-lidar','rear-current',100)
 ];
 coverage.scanSynchronization={
  status:'declared',clockDomainId:'smoke-fusion-clock',
  timestampBasis:'unix-epoch-ms',
  frameTimestampUncertaintyMs:1,maxInterSensorSkewMs:25,maxInterPlaneSkewMs:15,
  requiredPlanes:[
   {sensorId:'front-lidar',scanPlaneId:'plane-0'},
   {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
  ]
 };
 const frame={
  frameId:'multi-sensor-sync-smoke-001',timestamp:now,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage,objects:[]
 };
 const accepted=windowObject.TruckVisionSetPerceptionFrame(frame);
 assert.equal(accepted.ok,true);
 const diagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 const sampling=diagnostics.objectVisibility.lidarRayEvidence.scanSampling;
 assert.equal(sampling.scanSynchronization.status,'inter-sensor-skew-exceeded');
 assert.equal(sampling.routeBlocking,true);
 assert.equal(accepted.routePreserved,false);
 assert.match(elements.perceptionStatus.textContent,/синхронизация LiDAR\/слоёв: inter-sensor-skew-exceeded/);
 assert.match(elements.perceptionStatus.textContent,/верхняя оценка рассогласования датчиков/);
 assert.match(elements.perceptionStatus.textContent,/оценка маршрута заблокирована/);
 const stream=windowObject.TruckVisionGetPerceptionStreamDiagnostics();
 assert.equal(stream.frameFresh,true);
 assert.equal(stream.dataQualityBlocked,true);
 const poseDiagnostics=windowObject.TruckVisionGetArticulatedPoseDiagnostics();
 assert.equal(poseDiagnostics.dataQualityBlocked,true);
 const clearance=windowObject.TruckVisionGetClearanceDiagnostics();
 assert.equal(clearance.scene.perceptionDataUnavailable,true);
 assert.equal(Number.isFinite(clearance.scene.nearest.distance),false);
 assert.ok(clearance.parts.every(part=>!Number.isFinite(part.distance)));
 assert.equal(clearance.parts[0].clearanceScope,'not-calculated');
 assert.match(elements.cockpitStatus.textContent,/числовые зазоры заблокированы/);
 await elements.planRoute.onclick();
 assert.match(elements.routeAdvice.textContent,/Расчёт заблокирован/);
 assert.match(elements.difficultyAdvice.textContent,/не подтверждена/);
 assert.equal(simulator.workerCreations,0,'planner must not run when required LiDAR timestamps exceed the declared skew');
});

test('a change from synchronized to unsynchronized LiDAR data invalidates the previous scene signature',()=>{
 const now=Date.now();
 const simulator=bootSimulator({now});
 const {windowObject}=simulator;
 const coverage=completeCoverage(now);
 const scanModel=id=>({
  id,mode:'horizontal-sweep',coverageReference:'declared-horizontal-fov',
  maxAngularGapDeg:30,minimumAngularSamples:5,angularDedupToleranceDeg:0.01,
  rotationDirection:'increasing',maxScanDurationMs:500,maxInterPulseGapMs:100,
  maxInterScanGapMs:100,maxScanAgeMs:200,minAngularVelocityDegPerSec:0.1,
  maxAngularVelocityDegPerSec:10000,source:'measured',status:'declared'
 });
 coverage.sensorModels.find(model=>model.id==='front-lidar').scanModel=scanModel('front-scan-model');
 coverage.sensorModels.find(model=>model.id==='rear-lidar').scanModel=scanModel('rear-scan-model');
 coverage.sensorModels.find(model=>model.id==='front-lidar').timestampUncertaintyMs=1;
 coverage.sensorModels.find(model=>model.id==='rear-lidar').timestampUncertaintyMs=1;
 coverage.scanSynchronization={
  status:'declared',clockDomainId:'smoke-fusion-clock',
  timestampBasis:'unix-epoch-ms',frameTimestampUncertaintyMs:1,maxInterSensorSkewMs:25,maxInterPlaneSkewMs:15,
  requiredPlanes:[
   {sensorId:'front-lidar',scanPlaneId:'plane-0'},
   {sensorId:'rear-lidar',scanPlaneId:'plane-0'}
  ]
 };
 const makeFrame=(frameId,timestamp,rearOffset)=>({
  frameId,timestamp,coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},
  coverage:{
   ...coverage,
   sensorModels:coverage.sensorModels.map(model=>({...model,timestamp})),
   sectors:coverage.sectors.map(sector=>({...sector,timestamp})),
   rayEvidence:[
    ...[-50,-25,0,25,50].map((azimuthDeg,index)=>({
     id:'front-'+frameId+'-'+index,pulseId:'front-'+frameId+'-pulse-'+index,
     returnIndex:0,returnCount:1,sensorId:'front-lidar',timestamp:timestamp-50+index*10,
     azimuthDeg,elevationDeg:0,rangeM:20,rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
     returnType:'hit',measurementStatus:'valid',scanId:'front-'+frameId,scanPlaneId:'plane-0',scanOrdinal:12,scanSequenceIndex:index
    })),
    ...[-50,-25,0,25,50].map((azimuthDeg,index)=>({
     id:'rear-'+frameId+'-'+index,pulseId:'rear-'+frameId+'-pulse-'+index,
     returnIndex:0,returnCount:1,sensorId:'rear-lidar',timestamp:timestamp-50+index*10-rearOffset,
     azimuthDeg,elevationDeg:0,rangeM:20,rangeUncertaintyM:0.05,angularUncertaintyDeg:0.2,
     returnType:'hit',measurementStatus:'valid',scanId:'rear-'+frameId,scanPlaneId:'plane-0',scanOrdinal:12,scanSequenceIndex:index
    }))
   ]
  },objects:[]
 });
 const first=windowObject.TruckVisionSetPerceptionFrame(makeFrame('sync-ok',now,10));
 assert.equal(first.ok,true);
 const second=windowObject.TruckVisionSetPerceptionFrame(makeFrame('sync-bad',now+10,90));
 assert.equal(second.ok,true);
 assert.equal(second.sceneUnchanged,false);
 assert.equal(second.updateAction,'coverage-or-obstacle-map-changed-route-invalidated');
 assert.equal(second.routePreserved,false);
 const diagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.equal(diagnostics.objectVisibility.lidarRayEvidence.scanSampling.routeBlocking,true);
 const recovered=windowObject.TruckVisionSetPerceptionFrame(makeFrame('sync-recovered',now+20,10));
 assert.equal(recovered.ok,true);
 assert.equal(recovered.sceneUnchanged,false);
 const stream=windowObject.TruckVisionGetPerceptionStreamDiagnostics();
 assert.equal(stream.dataQualityBlocked,false);
 const recoveredDiagnostics=windowObject.TruckVisionGetPerceptionCoverageDiagnostics();
 assert.equal(recoveredDiagnostics.objectVisibility.lidarRayEvidence.scanSampling.routeBlocking,false);
});

test('cab and mirror horizontal-motion bounds are explicit PWA settings',()=>{
 const root=path.join(__dirname,'..');
 const index=fs.readFileSync(path.join(root,'index.html'),'utf8');
 const app=fs.readFileSync(path.join(root,'truckvision.js'),'utf8');
 const physicsSource=fs.readFileSync(path.join(root,'vehicle-physics.js'),'utf8');
 assert.match(index,/id="cabMountHorizontalMotion"/);
 assert.match(index,/id="mirrorHorizontalDeflection"/);
 assert.match(app,/cabMountHorizontalMotion:null/);
 assert.match(app,/mirrorHorizontalDeflection:null/);
 assert.match(app,/cabMountHorizontalMotion','mirrorHorizontalDeflection'/);
 assert.match(physicsSource,/continuous-yaw-extrema-local-axis-aligned-bound/);
 assert.match(physicsSource,/bounded-composed-cab-and-mirror-motion-envelope/);
});

test('cab and mirror horizontal-motion JSON settings are parsed and validated',()=>{
 const {elements,windowObject}=bootSimulator();
 const axis=(min,max,uncertainty=0.005)=>({min,max,uncertainty});
 elements.cabMountHorizontalMotion.value=JSON.stringify({
  longitudinal:axis(-0.02,0.02),lateral:axis(-0.015,0.02),
  headingDeg:axis(-0.8,0.8,0.1)
 });
 const side=offset=>({
  longitudinal:axis(-0.01,0.01),lateral:axis(-offset,offset),
  headingDeg:axis(-0.5,0.5,0.1)
 });
 elements.mirrorHorizontalDeflection.value=JSON.stringify({
  left:side(0.02),right:side(0.03)
 });
 elements.apply.onclick();
 assert.doesNotMatch(elements.routeAdvice.textContent,/Параметры не применены/);
 const horizontal=windowObject.TruckVisionGetClearanceDiagnostics().horizontalClearance;
 assert.equal(horizontal.cabMountHorizontalMotionConfigured,true);
 assert.equal(horizontal.mirrorHorizontalDeflectionConfigured,true);
 elements.mirrorHorizontalDeflection.value=JSON.stringify({left:side(0.02)});
 elements.apply.onclick();
 assert.match(elements.routeAdvice.textContent,/mirrorHorizontalDeflection.right/);
});


test('route control metadata reports complete forward/reverse and steering metrics only from explicit controls',()=>{
 const simulator=bootSimulator();
 const summarize=simulator.windowObject.TruckVisionRouteControlMetadata;
 assert.equal(typeof summarize,'function');
 const result=summarize([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,gearKnown:false,steerKnown:false,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0.2,stepDistance:1},
  {x:2,y:0,psi:0,psiT:0,gear:-1,steer:0.2,stepDistance:1},
  {x:1,y:0,psi:0,psiT:0,gear:-1,steer:0.4,stepDistance:1}
 ]);
 assert.equal(result.complete,true);
 assert.equal(result.gearChanges,1);
 assert.equal(result.reverseDistance,2);
 assert.equal(result.reverseSegments,1);
 assert.equal(result.steeringChanges,1);
 assert.equal(result.initialSteeringActions,1);
 assert.equal(result.turns,3);
 assert.equal(result.initialGearKnown,false);
 assert.equal(result.initialSteeringKnown,false);
 assert.match(result.summary,/исходная передача не подтверждена/);
 assert.match(result.summary,/исходный угол руля не подтверждён/);
});

test('route control metadata withholds reverse metrics when gear is absent or marked unknown',()=>{
 const simulator=bootSimulator();
 const summarize=simulator.windowObject.TruckVisionRouteControlMetadata;
 const result=summarize([
  {x:0,y:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,gear:1,steer:0.2,stepDistance:1},
  {x:2,y:0,steer:0.2,stepDistance:1},
  {x:3,y:0,gear:-1,steer:0.2,gearKnown:false,stepDistance:1}
 ]);
 assert.equal(result.complete,false);
 assert.equal(result.gearComplete,false);
 assert.equal(result.missingGearStateCount,2);
 assert.equal(result.gearChanges,null);
 assert.equal(result.reverseDistance,null);
 assert.equal(result.reverseSegments,null);
 assert.equal(result.steeringComplete,true);
 assert.equal(result.steeringChanges,1);
 assert.equal(result.turns,null);
});

test('route control metadata withholds steering complexity when steer is absent, invalid or marked unknown',()=>{
 const simulator=bootSimulator();
 const summarize=simulator.windowObject.TruckVisionRouteControlMetadata;
 const missing=summarize([
  {x:0,y:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,gear:-1,stepDistance:1}
 ]);
 assert.equal(missing.gearComplete,true);
 assert.equal(missing.gearChanges,1);
 assert.equal(missing.steeringComplete,false);
 assert.equal(missing.missingSteeringStateCount,1);
 assert.equal(missing.steeringChanges,null);
 assert.equal(missing.turns,null);

 const invalid=summarize([
  {x:0,y:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,gear:0,steer:Infinity,stepDistance:1}
 ]);
 assert.equal(invalid.invalidGearStateCount,1);
 assert.equal(invalid.invalidSteeringStateCount,1);
 assert.equal(invalid.gearChanges,null);
 assert.equal(invalid.steeringChanges,null);

 const flaggedUnknown=summarize([
  {x:0,y:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,gear:-1,steer:0.2,gearKnown:false,steerKnown:false,stepDistance:1}
 ]);
 assert.equal(flaggedUnknown.missingGearStateCount,1);
 assert.equal(flaggedUnknown.missingSteeringStateCount,1);
 assert.equal(flaggedUnknown.complete,false);
});


test('route clearance advice discloses common tridem axle-spacing fallback assumptions',()=>{
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(source,/common-spacing-fallback-assumption/);
 assert.match(source,/допущение об общем шаге/);
 assert.match(source,/индивидуальные значения для указанных шагов не введены/);
 assert.match(source,/Проверьте именно указанные расстояния отдельно/);
});


test('PWA v320 exposes separate combined 3D and horizontal mirror trajectory clearance',()=>{
 const plannerSource=fs.readFileSync(path.join(__dirname,'..','articulated-planner.js'),'utf8');
 const appSource=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 const index=fs.readFileSync(path.join(__dirname,'..','index.html'),'utf8');
 const worker=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 const serviceWorker=fs.readFileSync(path.join(__dirname,'..','sw.js'),'utf8');
 assert.match(plannerSource,/minimumClearanceLowerBound:Infinity/);
 assert.match(plannerSource,/segment-3d-distance-lower-bound/);
 assert.match(plannerSource,/mirrorClearanceMethod/);
 assert.match(appSource,/function mirrorClearanceSummaryText/);
 assert.match(appSource,/комбинированной дистанции/);
 assert.match(plannerSource,/combined3D/);
 assert.match(appSource,/комбинированных 3D-нижних/);
 assert.match(appSource,/нижняя граница не подтверждает положительный зазор/);
 assert.match(index,/articulated-planner\.js\?v=20261202-03/);
 assert.match(index,/truckvision\.js\?v=20261227-01/);
 assert.match(worker,/articulated-planner\.js\?v=20261202-03/);
 assert.match(serviceWorker,/truckvision360-v320/);
});


test('parameter sensitivity exposes per-side mirror clearance and keeps missing geometry unassessed',()=>{
 const plannerSource=fs.readFileSync(path.join(__dirname,'..','articulated-planner.js'),'utf8');
 const appSource=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(plannerSource,/function selectedCandidateMirrorClearanceSample/);
 assert.match(plannerSource,/function summarizeMirrorClearanceParameterSamples/);
 assert.match(plannerSource,/mirrorClearanceSensitivity:mirrorSensitivity\(\)/);
 assert.match(plannerSource,/notConfiguredScenarioCount/);
 assert.match(appSource,/parameterMirrorNote/);
 assert.match(appSource,/геометрия зеркал отсутствовала в/);
 assert.match(appSource,/не считалась свободным зазором/);
});

test('parameter sensitivity exposes calibrated per-axle trailer clearance ranges',()=>{
 const plannerSource=fs.readFileSync(path.join(__dirname,'..','articulated-planner.js'),'utf8');
 const appSource=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(plannerSource,/function attachTrailerAxleClearanceSample/);
 assert.match(plannerSource,/function trailerAxleTireGroupCalibrationErrors/);
 assert.match(plannerSource,/function summarizeTrailerAxleClearanceParameterSamples/);
 assert.match(plannerSource,/trailerAxleClearanceSensitivity:trailerAxleClearanceSensitivity\(\)/);
 assert.match(plannerSource,/segmentsWithoutIntermediateKinematicSamples/);
 assert.match(plannerSource,/axleSpacingUncertaintySources/);
 assert.match(plannerSource,/verticalUnverifiedScenarioCount/);
 assert.match(appSource,/parameterTrailerAxleClearanceNote/);
 assert.match(appSource,/Вертикальное разделение не подтверждено/);
 assert.match(appSource,/общего резервного параметра; это допущение/);
 assert.match(appSource,/измеренная ширина групп шин каждой оси/);
 assert.match(appSource,/не непрерывная граница/);
});


test('disabling obstacle checks clears stale route advice and prevents live-scan planning',async()=>{
 const now=Date.now();
 const simulator=bootSimulator({now,trackWorker:true});
 const accepted=simulator.windowObject.TruckVisionSetPerceptionFrame({
  frameId:'live-obstacles-disabled-001',timestamp:now,
  coordinateFrame:'vehicle-local',
  vehiclePose:{x:0,y:0,heading:0,referencePoint:'tractor-rear-axle',positionUncertaintyM:0.02,headingUncertaintyDeg:0.2},
  trailerPose:{heading:0,headingUncertaintyDeg:0.2},objects:[]
 });
 assert.equal(accepted.ok,true);
 simulator.elements.obstaclesToggle.onclick();
 assert.match(simulator.elements.routeAdvice.textContent,/предыдущий маршрут удалён/);
 await simulator.elements.planRoute.onclick();
 assert.match(simulator.elements.routeAdvice.textContent,/включите «Препятствия»/);
 assert.equal(simulator.workerCreations,0,'planner must not run while obstacle checking is disabled');
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(source,/plannedRoute=\[\];alternativeRoutes=\[\];routeGoal=null;routeAssessment=null;/);
 assert.match(source,/Автопроезд остановлен: проверка препятствий отключена/);
});

test('articulation advisory bands classify inclusive boundaries and fail closed on unknown angles',()=>{
 const {windowObject}=bootSimulator();
 const classify=windowObject.TruckVisionClassifyArticulation;
 assert.equal(typeof classify,'function');
 const cases=[
  [0,'normal',false,false,false],
  [44.999,'normal',false,false,false],
  [45,'warning',true,false,false],
  [45.001,'warning',true,false,false],
  [54.999,'warning',true,false,false],
  [55,'stop',true,true,true],
  [55.001,'stop',true,true,true],
  [180,'stop',true,true,true],
  [-0.001,'unknown',false,false,true],
  [180.001,'unknown',false,false,true],
  [NaN,'unknown',false,false,true],
  [Infinity,'unknown',false,false,true]
 ];
 for(const [degrees,status,warning,stop,blocked] of cases){
  const result=classify(degrees);
  assert.equal(result.status,status,String(degrees));
  assert.equal(result.warning,warning,String(degrees));
  assert.equal(result.stop,stop,String(degrees));
  assert.equal(result.blocked,blocked,String(degrees));
 }
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(source,/const ARTICULATION_WARNING_DEG=45/);
 assert.match(source,/const ARTICULATION_STOP_DEMO_DEG=55/);
 assert.match(source,/const articulationClassification=classifyArticulationAngle\(maxBeta\)/);
 assert.match(source,/const articulationBlocked=articulationClassification\.blocked/);
 assert.match(source,/classifyArticulationAngle\(safety\.beta\)\.blocked/);
 assert.match(source,/classifyArticulationAngle\(routeAssessment\.maxBeta\)\.blocked/);
 assert.equal((source.match(/safety\.beta>=ARTICULATION_STOP_DEMO_DEG/g)||[]).length,0);
 assert.equal((source.match(/a\.beta>=ARTICULATION_(?:WARNING|STOP)_DEMO_DEG/g)||[]).length,0);
 assert.match(source,/угол сочленения достиг программного порога '\+ARTICULATION_STOP_DEMO_DEG/);
});;


test('articulation stop severity remains critical when obstacle checks are disabled or clearance data is unavailable',()=>{
 const {windowObject}=bootSimulator();
 const overlay=windowObject.TruckVisionArticulationAdviceOverlay;
 assert.equal(typeof overlay,'function');
 const disabled=overlay('Проверка препятствий отключена.','#ffd18b',55);
 assert.equal(disabled.status,'stop');
 assert.equal(disabled.color,'#ff8585');
 assert.match(disabled.message,/виртуальный автопроезд заблокирован/);
 const unknown=overlay('Нет свежей карты LiDAR/камер.','#ffd18b',NaN);
 assert.equal(unknown.status,'unknown');
 assert.equal(unknown.color,'#ff8585');
 assert.match(unknown.message,/угол сочленения не определён/i);
 const stopWithExistingAngle=overlay('Осторожно! Большой угол сочленения 55 градусов. Уменьшите угол складывания.','#ffd18b',55);
 assert.equal(stopWithExistingAngle.color,'#ff8585');
 assert.match(stopWithExistingAngle.message,/виртуальный автопроезд заблокирован/i);
 const unknownWithExistingAngle=overlay('Стоп! Угол сочленения не определён. Остановитесь.','#ffd18b',NaN);
 assert.equal(unknownWithExistingAngle.color,'#ff8585');
 assert.match(unknownWithExistingAngle.message,/виртуальный автопроезд заблокирован/i);
 const warning=overlay('Проверка препятствий отключена.','#83d6a8',45);
 assert.equal(warning.status,'warning');
 assert.equal(warning.color,'#ffd18b');
 const collision=overlay('Стоп! Расчётные контуры пересекаются.','#ff8585',45);
 assert.equal(collision.color,'#ff8585');
 const normal=overlay('Проверка препятствий отключена.','#83d6a8',44.999);
 assert.equal(normal.status,'normal');
 assert.equal(normal.color,'#83d6a8');
 const source=fs.readFileSync(path.join(__dirname,'..','truckvision.js'),'utf8');
 assert.match(source,/applyArticulationAdviceOverlay\(\s*message,color,Math\.abs\(norm\(state\.psi-state\.psiT\)\)\*180\/Math\.PI/);
});


test('iOS Home Screen camera flow avoids external sheets and script-opened windows',()=>{
 const html=fs.readFileSync(path.join(__dirname,'..','index.html'),'utf8');
 const anchors=[...html.matchAll(/<a\b[^>]*>/gi)].map(match=>match[0]);
 const externalSheetLinks=anchors.filter(anchor=>/\btarget\s*=\s*(["'])_blank\1/i.test(anchor));
 assert.deepEqual(externalSheetLinks,[],
  'avoid target=_blank sheets in the Home Screen PWA: WebKit may silently deny later getUserMedia requests after dismissing one');
 const runtimeFiles=['index.html','truckvision.js','camera-measure.js']
  .map(file=>({file,source:fs.readFileSync(path.join(__dirname,'..',file),'utf8')}));
 const scriptOpenedWindows=runtimeFiles.flatMap(({file,source})=>
  [...source.matchAll(/\b(?:window|globalThis)\s*\.\s*open\s*\(/gi)]
   .map(match=>({file,call:match[0]})));
 assert.deepEqual(scriptOpenedWindows,[],
  'do not open external in-app sheets from the Home Screen PWA; they can leave camera permission requests locked until force-quit');
});
