'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const physics=require('../vehicle-physics.js');

const params={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8};
const near=(actual,expected,tolerance=1e-10)=>
 assert.ok(Math.abs(actual-expected)<=tolerance,`${actual} is not within ${tolerance} of ${expected}`);

test('trailer dynamics status names the equivalent-axle approximation and never grants safety eligibility',()=>{
 const status=physics.trailerDynamicsModelStatus({
  kingpinAxles:8,trailerAxleSpacing12:1.3,trailerAxleSpacing23:1.3
 });
 assert.equal(status.model,'equivalent-single-axle-low-speed-kinematic');
 assert.equal(status.configuration,'unknown');
 assert.equal(status.configurationDeclared,false);
 assert.equal(status.axleGeometry,'three-geometric-axle-centres');
 assert.equal(status.yawConstraint,'single-effective-axle-no-slip');
 assert.equal(status.independentAxleYawConstraints,false);
 assert.equal(status.tireForceDynamics,false);
 assert.equal(status.safetyGradeEligible,false);
 assert.ok(status.limitations.length>=3);
});

test('declaring a trailer axle configuration is metadata, not calibration or safety approval',()=>{
 for(const configuration of ['fixed-bogie','self-steering','lift-axle']){
  const status=physics.trailerDynamicsModelStatus({trailerAxleConfiguration:configuration});
  assert.equal(status.configuration,configuration);
  assert.equal(status.configurationDeclared,true);
  assert.equal(status.safetyGradeEligible,false);
 }
 const unsupported=physics.trailerDynamicsModelStatus({trailerAxleConfiguration:'unknown-custom'});
 assert.equal(unsupported.configuration,'unknown');
 assert.equal(unsupported.configurationDeclared,false);
 assert.equal(unsupported.safetyGradeEligible,false);
});

test('trailer axle has zero lateral velocity for forward and reverse motion',()=>{
 for(const v of [4.2,-2.1]){
  const q={x:1,y:-2,psi:0.31,psiT:-0.22};
  const delta=0.14;
  const d=physics.derivative(q,v,delta,params);
  const hitchVx=v*Math.cos(q.psi)+params.hitchOffset*d.psi*Math.sin(q.psi);
  const hitchVy=v*Math.sin(q.psi)-params.hitchOffset*d.psi*Math.cos(q.psi);
  const lateralAtTrailerAxle=-Math.sin(q.psiT)*hitchVx+
   Math.cos(q.psiT)*hitchVy-params.kingpinAxles*d.psiT;
  near(lateralAtTrailerAxle,0,1e-10);
 }
});

test('straight forward and reverse motion preserve both headings',()=>{
 const q={x:2,y:3,psi:0.4,psiT:0.4};
 const forward=physics.derivative(q,2,0,params);
 const reverse=physics.derivative(q,-2,0,params);
 near(forward.x,2*Math.cos(0.4)); near(reverse.x,-2*Math.cos(0.4));
 near(forward.y,2*Math.sin(0.4)); near(reverse.y,-2*Math.sin(0.4));
 near(forward.psi,0); near(forward.psiT,0);
 near(reverse.psi,0); near(reverse.psiT,0);
});

test('RK4 integrates straight travel in both directions',()=>{
 const q={x:1,y:-1,psi:0,psiT:0};
 const f=physics.rk4(q,3,0,2,params);
 const r=physics.rk4(q,-3,0,2,params);
 near(f.x,7); near(f.y,-1); near(f.psi,0); near(f.psiT,0);
 near(r.x,-5); near(r.y,-1); near(r.psi,0); near(r.psiT,0);
});

test('angle normalization remains bounded across a full turn',()=>{
 const a=physics.norm(7*Math.PI);
 assert.ok(a>=-Math.PI&&a<=Math.PI);
 near(Math.abs(a),Math.PI);
});

test('tractor steering axle is one wheelbase ahead of rear-axle state reference',()=>{
 const q={x:4,y:-2,psi:Math.PI/2};
 const [front,rear]=physics.tractorAxlePoints(q,{wheelbase:3.8});
 near(front.x,4);
 near(front.y,1.8);
 near(rear.x,4);
 near(rear.y,-2);
 near(Math.hypot(front.x-rear.x,front.y-rear.y),3.8);
 assert.throws(()=>physics.tractorAxlePoints(q,{wheelbase:0}),/Параметры осей тягача/);
});

 
test('three trailer axle centers use the configured spacing around the equivalent group center',()=>{
 const p={...params,trailerAxleSpacing:1.3,trailerLength:13.6,trailerWidth:2.55};
 const q={x:4,y:-2,psi:0.28,psiT:-0.16};
 const points=physics.trailerAxlePoints(q,p);
 const center=physics.axlePoint(q,p);
 assert.equal(points.length,3);
 near(points[1].x,center.x);
 near(points[1].y,center.y);
 near(Math.hypot(points[0].x-points[1].x,points[0].y-points[1].y),1.3);
 near(Math.hypot(points[1].x-points[2].x,points[1].y-points[2].y),1.3);
});

test('three-axle lateral scrub proxy is zero straight and symmetric in forward and reverse turns',()=>{
 const q={x:0,y:0,psi:0.31,psiT:-0.12};
 const aligned={x:0,y:0,psi:0.31,psiT:0.31};
 for(const v of [3,-3]){
  const straight=physics.trailerAxleDiagnostics(aligned,v,0,{...params,trailerAxleSpacing:1.3});
  near(straight.maxAbsLateralVelocity,0);
  const turning=physics.trailerAxleDiagnostics(q,v,0.18,{...params,trailerAxleSpacing:1.3});
  assert.equal(turning.axles.length,3);
  near(turning.axles[1].lateralVelocity,0);
  near(turning.axles[0].lateralVelocity,-turning.axles[2].lateralVelocity);
  assert.ok(turning.maxAbsLateralVelocity>0);
 }
 const forward=physics.trailerAxleDiagnostics(q,3,0.18,{...params,trailerAxleSpacing:1.3});
 const reverse=physics.trailerAxleDiagnostics(q,-3,0.18,{...params,trailerAxleSpacing:1.3});
 near(forward.axles[0].lateralVelocity,-reverse.axles[0].lateralVelocity);
});

test('vehicle geometry validation accepts the documented Volvo and trailer baseline',()=>{
 const errors=physics.validateVehicleParams({
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 });
 assert.deepEqual(errors,[]);
});

test('vehicle geometry accepts two independent trailer axle spacings without a common fallback',()=>{
 const independent={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6
 };
 assert.deepEqual(physics.validateVehicleParams(independent),[]);

 const missingOne={...independent};
 delete missingOne.trailerAxleSpacing23;
 assert.ok(physics.validateVehicleParams(missingOne).some(message=>
  message.startsWith('trailerAxleSpacing:')
 ));
 const fallbackProvided={...missingOne,trailerAxleSpacing:1.3};
 assert.deepEqual(physics.validateVehicleParams(fallbackProvided),[]);

 const zeroOne={...independent,trailerAxleSpacing23:0};
 assert.ok(physics.validateVehicleParams(zeroOne).some(message=>
  message.startsWith('trailerAxleSpacing:')
 ));

 for(const invalidFallback of [0,6,NaN,Infinity]){
  const independentWithUnusedFallback={...independent,trailerAxleSpacing:invalidFallback};
  assert.deepEqual(physics.validateVehicleParams(independentWithUnusedFallback),[]);
  assert.deepEqual(physics.trailerAxleSpacings(independentWithUnusedFallback),[0.8,1.6]);
 }

 const missingOneWithInvalidFallback={...missingOne,trailerAxleSpacing:0};
 assert.ok(physics.validateVehicleParams(missingOneWithInvalidFallback).some(message=>
  message.startsWith('trailerAxleSpacing:')
 ));
 assert.throws(()=>physics.trailerAxleSpacings(missingOneWithInvalidFallback),/общий резервный шаг/i);
});

test('vehicle geometry validation rejects missing, non-finite and implausible dimensions',()=>{
 assert.ok(physics.validateVehicleParams(null).length>0);
 const errors=physics.validateVehicleParams({
  wheelbase:0,hitchOffset:-0.1,kingpinAxles:NaN,
  trailerLength:31,trailerWidth:0.5,trailerAxleSpacing:8
 });
 assert.equal(errors.length,7);
 assert.ok(errors.some(message=>message.startsWith('wheelbase:')));
 assert.ok(errors.some(message=>message.startsWith('kingpinAxles:')));
});

test('vehicle geometry rejects a kingpin front offset that leaves insufficient rear body',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:5,
  trailerWidth:2.55,trailerAxleSpacing:1.3,trailerKingpinToFront:4.6};
 const errors=physics.validateVehicleParams(p);
 assert.ok(errors.some(message=>message.includes('trailerKingpinToFront')));
});

test('vehicle geometry rejects a three-axle group extending beyond the trailer body',()=>{
 const base={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55};
 const tooWide={...base,trailerAxleSpacing:5};
 const tooFarRear={...base,kingpinAxles:12,trailerAxleSpacing:1.3};
 assert.ok(physics.validateVehicleParams(tooWide).some(message=>message.includes('положение оси 3')));
 assert.ok(physics.validateVehicleParams(tooFarRear).some(message=>message.includes('положение оси 3')));
});

test('vehicle geometry accepts a long trailer with a correspondingly rearward axle group',()=>{
 const errors=physics.validateVehicleParams({
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:25,
  trailerLength:30,trailerWidth:2.55,trailerAxleSpacing:1.3
 });
 assert.deepEqual(errors,[]);
});

test('three-axle scrub exposure is zero on a straight aligned path',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const path=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1},
  {x:2,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 const result=physics.trailerAxleScrubExposure(path,p,0.7);
 near(result.maxAbsLateralVelocity,0);
 near(result.totalAbsoluteLateralTravel,0);
 assert.deepEqual(result.cumulativeAbsoluteLateralTravelByAxle,[0,0,0]);
});

test('three-axle scrub exposure accumulates symmetric outer-axle geometric travel',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
 for(let i=0;i<30;i++){
  q=physics.rk4(q,0.7,0.18,0.1,p);
  path.push({...q,gear:1,steer:0.18,stepDistance:0.07});
 }
 const result=physics.trailerAxleScrubExposure(path,p,0.7);
 assert.ok(result.maxAbsLateralVelocity>0);
 assert.ok(result.totalAbsoluteLateralTravel>0);
 near(result.cumulativeAbsoluteLateralTravelByAxle[0],result.cumulativeAbsoluteLateralTravelByAxle[2],1e-9);
 near(result.cumulativeAbsoluteLateralTravelByAxle[1],0,1e-9);
 near(result.totalAbsoluteLateralTravel,result.cumulativeAbsoluteLateralTravelByAxle[0]*2,1e-9);
 const scaled=physics.trailerAxleScrubExposure(path,p,1.4);
 near(scaled.maxAbsLateralVelocity,result.maxAbsLateralVelocity*2,1e-9);
 near(scaled.totalAbsoluteLateralTravel,result.totalAbsoluteLateralTravel,1e-9);
 let reverseState={x:0,y:0,psi:0,psiT:0};
 const reversePath=[{...reverseState,gear:-1,steer:0.18,stepDistance:0}];
 for(let i=0;i<30;i++){
  reverseState=physics.rk4(reverseState,-0.7,0.18,0.1,p);
  reversePath.push({...reverseState,gear:-1,steer:0.18,stepDistance:0.07});
 }
 const reverse=physics.trailerAxleScrubExposure(reversePath,p,0.7);
 assert.ok(reverse.maxAbsLateralVelocity>0);
 assert.ok(reverse.totalAbsoluteLateralTravel>0);
 near(reverse.cumulativeAbsoluteLateralTravelByAxle[0],reverse.cumulativeAbsoluteLateralTravelByAxle[2],1e-9);
 assert.equal(result.model,'rigid-axle-group-kinematic-proxy');
});


test('three-axle scrub exposure reports peak lateral speed separately for each axle',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
 for(let i=0;i<20;i++){
  q=physics.rk4(q,0.7,0.18,0.1,p);
  path.push({...q,gear:1,steer:0.18,stepDistance:0.07});
 }
 const result=physics.trailerAxleScrubExposure(path,p,0.7);
 assert.equal(result.maxAbsLateralVelocityByAxle.length,3);
 assert.ok(result.maxAbsLateralVelocityByAxle[0]>0);
 near(result.maxAbsLateralVelocityByAxle[0],result.maxAbsLateralVelocityByAxle[2],1e-9);
 near(result.maxAbsLateralVelocityByAxle[1],0,1e-9);
 near(result.maxAbsLateralVelocity,Math.max(...result.maxAbsLateralVelocityByAxle),1e-12);
 assert.equal(result.integration,'rk4-reconstructed-composite-simpson-8-subintervals');
});

test('three-axle axle scrub diagnostic preserves asymmetric axle offsets and opposite lateral directions',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,
  trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6
 };
 const q={x:0,y:0,psi:0.2,psiT:0.05};
 const diagnostic=physics.trailerAxleDiagnostics(q,0.7,0.18,p);
 assert.equal(diagnostic.axles.length,3);
 near(diagnostic.axles[0].offsetFromGroupCenter,0.8);
 near(diagnostic.axles[1].offsetFromGroupCenter,0);
 near(diagnostic.axles[2].offsetFromGroupCenter,-1.6);
 near(diagnostic.axles[0].lateralVelocity,diagnostic.trailerYawRate*0.8);
 near(diagnostic.axles[2].lateralVelocity,diagnostic.trailerYawRate*-1.6);
 assert.ok(diagnostic.axles[0].lateralVelocity*diagnostic.axles[2].lateralVelocity<0);
 near(Math.abs(diagnostic.axles[2].lateralVelocity),2*Math.abs(diagnostic.axles[0].lateralVelocity));
});

test('three-axle scrub exposure requires a planner step distance and an RK4-consistent endpoint',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0};
 const stepDistance=1.0;
 const end=physics.rk4(start,0.7,0.18,stepDistance/0.7,p);
 const chord=Math.hypot(end.x-start.x,end.y-start.y);
 const missing=physics.trailerAxleScrubExposure([start,{...end,gear:1,steer:0.18,stepDistance:undefined}],p,0.7);
 assert.equal(missing.integratedExposureComplete,false);
 assert.equal(missing.distanceMethod,'not-assessed');
 assert.equal(missing.segmentsUsingChordFallback,0);
 assert.equal(missing.segmentsMissingStepDistance,1);
 assert.equal(missing.segmentsMissingControlMetadata,0);
 assert.equal(missing.totalAbsoluteLateralTravel,null);
 assert.equal(missing.partialTotalAbsoluteLateralTravel,0);
 const plannerPath=physics.trailerAxleScrubExposure([start,{...end,gear:1,steer:0.18,stepDistance}],p,0.7);
 assert.equal(plannerPath.integratedExposureComplete,true);
 assert.equal(plannerPath.distanceMethod,'rk4-reconstructed-planner-stepDistance');
 assert.equal(plannerPath.segmentsWithKinematicEstimate,1);
 assert.equal(plannerPath.segmentsWithoutKinematicEstimate,0);
 assert.ok(chord<stepDistance);
 assert.ok(Number.isFinite(plannerPath.totalAbsoluteLateralTravel));
 assert.ok(plannerPath.totalAbsoluteLateralTravel>0);
});

test('three-axle scrub exposure converts planner distance to RK4 elapsed time for non-default speed',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const nominalSpeed=0.5,stepDistance=0.8,steer=0.12;
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer,stepDistance:0};
 const end=physics.rk4(start,nominalSpeed,steer,stepDistance/nominalSpeed,p);
 const result=physics.trailerAxleScrubExposure([start,{...end,gear:1,steer,stepDistance}],p,nominalSpeed);
 assert.equal(result.integratedExposureComplete,true);
 assert.equal(result.segmentsWithKinematicEstimate,1);
 assert.equal(result.segmentsWithoutKinematicEstimate,0);
 const wrongEnd=physics.rk4(start,nominalSpeed,steer,stepDistance,p);
 const wrong=physics.trailerAxleScrubExposure([start,{...wrongEnd,gear:1,steer,stepDistance}],p,nominalSpeed);
 assert.equal(wrong.integratedExposureComplete,false);
 assert.equal(wrong.segmentDiagnostics[0].status,'kinematic-endpoint-mismatch');
});

test('three-axle scrub exposure uses signed reverse speed for axle lateral velocity',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:-1,steer:0.18,stepDistance:0};
 const stepDistance=0.5;
 const end=physics.rk4(start,-0.7,0.18,stepDistance/0.7,p);
 const result=physics.trailerAxleScrubExposure([start,{...end,gear:-1,steer:0.18,stepDistance}],p,0.7);
 const expectedFractions=[0,0.125,0.25,0.375,0.5,0.625,0.75,0.875,1];
 const expectedMax=Math.max(...expectedFractions.map(fraction=>{
  const state=physics.rk4(start,-0.7,0.18,stepDistance*fraction/0.7,p);
  const diagnostic=physics.trailerAxleDiagnostics(state,-0.7,0.18,p);
  return Math.max(...diagnostic.axles.map(axle=>Math.abs(axle.lateralVelocity)));
 }));
 assert.equal(result.integratedExposureComplete,true);
 assert.ok(Math.abs(result.maxAbsLateralVelocity-expectedMax)<1e-12);
});

test('three-axle scrub exposure does not infer omitted gear or steering controls',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const end=physics.rk4(start,1,0,1,p);
 const result=physics.trailerAxleScrubExposure([start,{...end,stepDistance:1}],p,0.7);
 assert.equal(result.integratedExposureComplete,false);
 assert.equal(result.totalAbsoluteLateralTravel,null);
 assert.equal(result.segmentsMissingControlMetadata,1);
 assert.equal(result.segmentDiagnostics[0].status,'missing-control-metadata');
 assert.deepEqual(result.segmentDiagnostics[0].missingControlFields,['gear','steer']);
});

test('three-axle scrub exposure withholds the full-route total when only a prefix reconstructs',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
 q=physics.rk4(q,0.7,0.18,0.1,p);
 path.push({...q,gear:1,steer:0.18,stepDistance:0.07});
 q=physics.rk4(q,0.7,0.18,0.1,p);
 path.push({...q,gear:1,steer:0.18});
 const result=physics.trailerAxleScrubExposure(path,p,0.7);
 assert.equal(result.integratedExposureComplete,false);
 assert.equal(result.segmentsWithKinematicEstimate,1);
 assert.equal(result.segmentsWithoutKinematicEstimate,1);
 assert.equal(result.segmentsMissingStepDistance,1);
 assert.equal(result.totalAbsoluteLateralTravel,null);
 assert.equal(result.cumulativeAbsoluteLateralTravelByAxle,null);
 assert.equal(result.maxAbsLateralVelocity,null);
 assert.equal(result.maxAbsLateralVelocityByAxle,null);
 assert.ok(result.partialMaxAbsLateralVelocity>0);
 assert.ok(result.partialTotalAbsoluteLateralTravel>0);
});

test('three-axle scrub exposure rejects inconsistent step distances and withholds mismatched RK4 totals',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0};
 const end={x:0.5,y:0.2,psi:0.4,psiT:0.25,gear:1,steer:0.18};
 assert.throws(()=>physics.trailerAxleScrubExposure([{...start,stepDistance:0.1}],p),/stepDistance/);
 assert.throws(()=>physics.trailerAxleScrubExposure([start,{...end,stepDistance:0.5}],p),/превышает stepDistance/);
 const mismatched=physics.trailerAxleScrubExposure([start,{...end,stepDistance:1.0}],p);
 assert.equal(mismatched.integratedExposureComplete,false);
 assert.equal(mismatched.segmentsWithoutKinematicEstimate,1);
 assert.equal(mismatched.segmentDiagnostics[0].status,'kinematic-endpoint-mismatch');
 assert.equal(mismatched.totalAbsoluteLateralTravel,null);
 assert.equal(mismatched.maxAbsLateralVelocity,null);
 assert.equal(mismatched.maxAbsLateralVelocityByAxle,null);
});

test('Simpson axle exposure converges on a coarse curved path against a fine reference',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const makePath=dt=>{
  let q={x:0,y:0,psi:0,psiT:0};
  const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
  for(let i=0;i<Math.round(3/dt);i++){
   q=physics.rk4(q,0.7,0.18,dt,p);
   path.push({...q,gear:1,steer:0.18,stepDistance:0.7*dt});
  }
  return path;
 };
 const coarse=physics.trailerAxleScrubExposure(makePath(0.5),p,0.7);
 const fine=physics.trailerAxleScrubExposure(makePath(0.01),p,0.7);
 assert.ok(Math.abs(coarse.totalAbsoluteLateralTravel-fine.totalAbsoluteLateralTravel)<1e-5,
  'coarse-segment Simpson integration should closely match the fine sampled reference');
});

test('three-axle scrub exposure rejects malformed route states and invalid speed',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 assert.throws(()=>physics.trailerAxleScrubExposure([{x:0,y:0,psi:0,psiT:0,gear:0}],p),/Передача/);
 assert.throws(()=>physics.trailerAxleScrubExposure([{x:0,y:0,psi:0,psiT:0}],p,0),/скорость/);
 assert.throws(()=>physics.trailerAxleScrubExposure([{x:0,y:0,psi:NaN,psiT:0}],p),/некорректные координаты/);
});


test('three-axle scrub exposure rejects an empty route instead of reporting zero exposure',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 assert.throws(()=>physics.trailerAxleScrubExposure([],p),/хотя бы одно состояние/);
});


test('three-axle scrub exposure rejects sparse route arrays',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 assert.throws(()=>physics.trailerAxleScrubExposure(new Array(1),p),/некорректные координаты/);
 assert.throws(()=>physics.trailerAxleScrubExposure([{x:0,y:0,psi:0,psiT:0},,],p),/некорректные координаты/);
});
 
test('RK4 trajectory converges under step refinement across steering reversals',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8};
 const integrate=dt=>{
  let q={x:0,y:0,psi:0.2,psiT:-0.15};
  const duration=10;
  const steps=Math.round(duration/dt);
  for(let i=0;i<steps;i++){
   const time=i*dt;
   const steer=time<3?0.55:(time<6?-0.5:0.4);
   q=physics.rk4(q,2,steer,dt,p);
  }
  return q;
 };
 const reference=integrate(0.002);
 const coarse=integrate(0.5);
 const refined=integrate(0.25);
 const stateError=q=>Math.hypot(
  q.x-reference.x,
  q.y-reference.y,
  physics.norm(q.psi-reference.psi),
  physics.norm(q.psiT-reference.psiT)
 );
 const coarseError=stateError(coarse);
 const refinedError=stateError(refined);
 assert.ok(coarseError>0);
 assert.ok(refinedError<coarseError/8,
  'halving the RK4 step should substantially reduce the trajectory error');
 assert.ok(refinedError<1e-6,
  'the refined trajectory should remain close to the fine-step reference');
});
 
test('longer kingpin-to-axle distance increases articulation for the same forward steering input',()=>{
 const base={wheelbase:3.8,hitchOffset:0.575};
 const articulationAfterTurn=kingpinAxles=>{
  let q={x:0,y:0,psi:0,psiT:0};
  const p={...base,kingpinAxles};
  const dt=0.02;
  for(let i=0;i<250;i++)q=physics.rk4(q,1,0.25,dt,p);
  return Math.abs(physics.norm(q.psi-q.psiT));
 };
 const short=articulationAfterTurn(6);
 const baseline=articulationAfterTurn(8);
 const long=articulationAfterTurn(10);
 assert.ok(short<baseline);
 assert.ok(baseline<long);
});
 
test('integrated equivalent axle center remains tangent to trailer heading across forward and reverse steering changes',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8};
 const cases=[
  {q:{x:1,y:-2,psi:0.31,psiT:-0.22},firstSteer:0.14,secondSteer:-0.22},
  {q:{x:-4,y:3,psi:2.8,psiT:-2.7},firstSteer:-0.3,secondSteer:0.35},
  {q:{x:0,y:0,psi:-1.1,psiT:0.7},firstSteer:0.28,secondSteer:-0.18}
 ];
 for(const speed of [0.7,-0.7]){
  for(const scenario of cases){
   const dt=0.01;
   const start=physics.axlePoint(scenario.q,p);
   const middle=physics.rk4(scenario.q,speed,scenario.firstSteer,dt/2,p);
   const end=physics.rk4(middle,speed,scenario.secondSteer,dt/2,p);
   const finish=physics.axlePoint(end,p);
   const dx=finish.x-start.x;
   const dy=finish.y-start.y;
   const midTrailerHeading=physics.norm(
    scenario.q.psiT+0.5*physics.norm(end.psiT-scenario.q.psiT)
   );
   const lateralDisplacement=-Math.sin(midTrailerHeading)*dx+
    Math.cos(midTrailerHeading)*dy;
   assert.ok(Math.hypot(dx,dy)>0);
   assert.ok(Math.abs(lateralDisplacement)<2e-7,
    'equivalent axle-center displacement should remain tangent to the trailer heading');
  }
 }
});

test('trailer body contour uses the measured kingpin-to-front offset and derives rear overhang',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,
  trailerWidth:2.55,trailerKingpinToFront:2.1,footprintUncertainty:0};
 const hitch=physics.hitchPoint(q,p);
 const polygon=physics.vehiclePolygons(q,p)[2];
 const xs=polygon.map(point=>point.x);
 near(Math.max(...xs),hitch.x+2.1);
 near(Math.min(...xs),hitch.x-(13.6-2.1));
});

test('bounded footprint uncertainty expands tractor, cab, and trailer contours outward',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55};
 const base=physics.vehiclePolygons(q,p);
 const expanded=physics.vehiclePolygons(q,{...p,footprintUncertainty:0.1});
 const width=poly=>Math.max(...poly.map(point=>point.y))-Math.min(...poly.map(point=>point.y));
 near(width(base[0]),2.55);
 near(width(expanded[0]),2.75);
 near(width(base[1]),2.25);
 near(width(expanded[1]),2.45);
 near(width(base[2]),2.55);
 near(width(expanded[2]),2.75);
 const xBounds=poly=>({
  min:Math.min(...poly.map(point=>point.x)),
  max:Math.max(...poly.map(point=>point.x))
 });
 const trailerBase=xBounds(base[2]);
 const trailerExpanded=xBounds(expanded[2]);
 near(trailerExpanded.min,trailerBase.min-0.1);
 near(trailerExpanded.max,trailerBase.max+0.1);
});

test('vehicle geometry rejects footprint uncertainty beyond its documented bound',()=>{
 const errors=physics.validateVehicleParams({
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,footprintUncertainty:1.01
 });
 assert.ok(errors.some(message=>message.includes('footprintUncertainty')));
});

test('optional mirror envelopes are symmetric and grouped with cab collision geometry',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const parts=physics.vehicleCollisionParts(q,p);
 assert.equal(parts.length,3);
 assert.equal(parts[1].vehiclePart,'кабина');
 assert.deepEqual(parts[1].components.map(component=>component.name),[
  'кабина','левое зеркало','правое зеркало'
 ]);
 const bounds=poly=>({
  minX:Math.min(...poly.map(point=>point.x)),
  maxX:Math.max(...poly.map(point=>point.x)),
  minY:Math.min(...poly.map(point=>point.y)),
  maxY:Math.max(...poly.map(point=>point.y))
 });
 const left=bounds(parts[1].components[1].polygon);
 const right=bounds(parts[1].components[2].polygon);
 near(left.minX,2.6);
 near(left.maxX,3.4);
 near(left.minY,1.125);
 near(left.maxY,1.575);
 near(right.minX,left.minX);
 near(right.maxX,left.maxX);
 near(right.minY,-left.maxY);
 near(right.maxY,-left.minY);
});

test('mirror collision geometry is explicitly disabled when no outward projection is configured',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const parts=physics.vehicleCollisionParts(q,p);
 assert.equal(parts[1].components.length,1);
 assert.equal(parts[1].components[0].name,'кабина');
});

test('vehicle geometry rejects a cab outside the tractor envelope and bounds mirrors by the outer tractor envelope',()=>{
 const base={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 const cabErrors=physics.validateVehicleParams({...base,cabOffset:4.8,cabFront:1.35,cabRear:0.9,cabWidth:2.25});
 assert.ok(cabErrors.some(message=>message.includes('Геометрия кабины выходит за пределы')));
 const mirrorBeyondCab=physics.validateVehicleParams({
  ...base,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:4.8,mirrorLength:0.2
 });
 assert.deepEqual(mirrorBeyondCab,[]);
 const mirrorBeyondTractor=physics.validateVehicleParams({
  ...base,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:5.0,mirrorLength:0.8
 });
 assert.ok(mirrorBeyondTractor.some(message=>message.includes('mirrorLongitudinal/mirrorLength')));
});


test('Ackermann steering gives the inner front wheel a larger angle for left and right turns',()=>{
 const p={wheelbase:3.8,tractorFrontTrack:2.05,tractorSteeringTrack:2.05};
 const straight=physics.frontWheelSteerAngles(0,p);
 near(straight.left,0);near(straight.right,0);
 const left=physics.frontWheelSteerAngles(0.3,p);
 assert.ok(left.left>left.right&&left.right>0);
 near(1/Math.tan(left.right)-1/Math.tan(left.left),2.05/3.8,1e-9);
 const right=physics.frontWheelSteerAngles(-0.3,p);
 assert.ok(right.left<0&&right.right<0);
 assert.ok(Math.abs(right.right)>Math.abs(right.left));
 near(1/Math.tan(Math.abs(right.left))-1/Math.tan(Math.abs(right.right)),2.05/3.8,1e-9);
});

test('Ackermann steering never substitutes front tire track or an illustrative default',()=>{
 const straight=physics.frontWheelSteerAngles(0,{wheelbase:3.8});
 near(straight.left,0);near(straight.right,0);
 assert.throws(
  ()=>physics.frontWheelSteerAngles(0.3,{wheelbase:3.8,tractorFrontTrack:2.05}),
  /измеренное tractorSteeringTrack/
 );
 assert.throws(
  ()=>physics.frontWheelSteerAngles(-0.3,{wheelbase:3.8}),
  /измеренное tractorSteeringTrack/
 );
 const measured=physics.frontWheelSteerAngles(0.3,{wheelbase:3.8,tractorSteeringTrack:2.12});
 assert.ok(measured.left>measured.right&&measured.right>0);
});

test('Ackermann steering rejects a turn radius that cannot fit inside half the steering track',()=>{
 const p={wheelbase:3.8,tractorSteeringTrack:2.4};
 const limitingSteer=Math.atan(3.8/1.2);
 assert.throws(()=>physics.frontWheelSteerAngles(limitingSteer,p),/Радиус поворота слишком мал/);
});

test('calibrated wheel footprints cover two tractor axles and all three trailer axles',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,
  tireLength:0.72,tireWidth:0.44
 };
 const q={x:4,y:-2,psi:Math.PI/2,psiT:Math.PI/2};
 const wheels=physics.wheelFootprints(q,p,0.18);
 const wheelsFromState=physics.wheelFootprints({...q,steer:0.18},p);
 assert.deepEqual(wheelsFromState,wheels);
 const steeringAngles=physics.frontWheelSteerAngles(0.18,p);
 assert.equal(wheels.length,10);
 assert.equal(wheels.filter(wheel=>wheel.vehiclePart==='тягач').length,4);
 assert.equal(wheels.filter(wheel=>wheel.vehiclePart==='полуприцеп').length,6);
 const frontLeft=wheels.find(wheel=>wheel.name==='левое переднее колесо тягача');
 assert.ok(frontLeft);
 near(frontLeft.center.x,4-2.05/2);
 near(frontLeft.center.y,1.8);
 near(frontLeft.heading,Math.PI/2+steeringAngles.left);
 const frontRight=wheels.find(wheel=>wheel.name==='правое переднее колесо тягача');
 assert.ok(frontRight);
 near(frontRight.heading,Math.PI/2+steeringAngles.right);
 assert.ok(steeringAngles.left>steeringAngles.right);
 const trailerLeft=wheels.find(wheel=>wheel.name==='левое колесо 1-й оси полуприцепа');
 assert.ok(trailerLeft);
 near(trailerLeft.heading,Math.PI/2);
 assert.equal(trailerLeft.polygon.length,4);
});

test('wheel footprints never infer straight-ahead steering when no confirmed angle is available',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,
  tireLength:0.72,tireWidth:0.44
 };
 const q={x:0,y:0,psi:0,psiT:0};
 assert.throws(
  ()=>physics.wheelFootprints(q,p),
  /должен быть явно задан и подтверждён/
 );
 assert.throws(
  ()=>physics.wheelFootprints({...q,steer:0.18,steerKnown:false},p),
  /должен быть явно задан и подтверждён/
 );
 const confirmed=physics.wheelFootprints({...q,steer:0,steerKnown:true},p);
 assert.equal(confirmed.length,10);
 const explicitOverride=physics.wheelFootprints(q,p,0);
 assert.equal(explicitOverride.length,10);
});

test('trailer tire footprints are part of the collision envelope beyond the cargo body',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const parts=physics.vehicleCollisionParts(q,p);
 const trailer=parts.find(part=>part.vehiclePart==='полуприцеп');
 assert.equal(trailer.components.length,7);
 assert.ok(trailer.components.some(component=>component.name==='левое колесо 1-й оси полуприцепа'));
 const leftWheel=physics.wheelFootprints(q,p,0).find(wheel=>wheel.name==='левое колесо 1-й оси полуприцепа');
 const outerY=Math.max(...leftWheel.polygon.map(point=>point.y));
 near(outerY,2.79/2+0.44/2);
 assert.ok(outerY>p.trailerWidth/2);
});

test('unconfigured rear and trailer tire groups explicitly use the single-tire fallback',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorRearTrack:2.05,trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const wheels=physics.wheelFootprints({x:0,y:0,psi:0,psiT:0},p,0);
 const rear=wheels.find(wheel=>wheel.name==='левое заднее колесо тягача');
 const trailer=wheels.find(wheel=>wheel.name==='левое колесо 1-й оси полуприцепа');
 assert.equal(rear.footprintModel,'single-tire-fallback');
 assert.equal(trailer.footprintModel,'single-tire-fallback');
 assert.equal(rear.groupWidthConfigured,false);
 assert.equal(trailer.groupWidthConfigured,false);
 near(rear.footprintWidth,0.44);
 near(trailer.footprintWidth,0.44);
});

test('configured dual-tire group envelopes span the measured outer width on each axle side',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorRearTrack:2.05,trailerTrack:2.79,tireLength:0.72,tireWidth:0.44,
  tractorRearTireGroupWidth:0.72,trailerTireGroupWidth:0.68
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const wheels=physics.wheelFootprints(q,p,0);
 const rear=wheels.find(wheel=>wheel.name==='левое заднее колесо тягача');
 const trailer=wheels.find(wheel=>wheel.name==='левое колесо 1-й оси полуприцепа');
 assert.equal(rear.footprintModel,'configured-axle-side-group-envelope');
 assert.equal(trailer.footprintModel,'configured-axle-side-group-envelope');
 assert.equal(rear.groupWidthConfigured,true);
 assert.equal(trailer.groupWidthConfigured,true);
 const trailerGroups=wheels.filter(wheel=>wheel.vehiclePart==='полуприцеп');
 assert.equal(trailerGroups.length,6);
 assert.ok(trailerGroups.every(wheel=>wheel.footprintWidth===0.68&&wheel.groupWidthConfigured));
 near(Math.max(...rear.polygon.map(point=>point.y))-Math.min(...rear.polygon.map(point=>point.y)),0.72);
 near(Math.max(...trailer.polygon.map(point=>point.y))-Math.min(...trailer.polygon.map(point=>point.y)),0.68);
 const parts=physics.vehicleCollisionParts(q,p);
 assert.ok(parts.find(part=>part.vehiclePart==='тягач').components.some(component=>component.name==='левое заднее колесо тягача'));
 assert.ok(parts.find(part=>part.vehiclePart==='полуприцеп').components.some(component=>component.name==='левое колесо 1-й оси полуприцепа'));
});

test('tire group calibration rejects widths smaller than one tire, overlapping pairs, and excessive trailer width',()=>{
 const base={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorRearTrack:2.05,trailerTrack:2.79,tireWidth:0.44
 };
 assert.ok(physics.validateVehicleParams({...base,tractorRearTireGroupWidth:0.4})
  .some(message=>message.includes('не может быть меньше ширины')));
 assert.ok(physics.validateVehicleParams({...base,tractorRearTrack:1.4,tractorRearTireGroupWidth:1.4})
  .some(message=>message.includes('группы шин перекрываются')));
 assert.ok(physics.validateVehicleParams({...base,trailerTireGroupWidth:0.8})
  .some(message=>message.includes('колёсные группы выходят')));
});

test('wheel calibration rejects an implausible track and tire-width combination',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  tractorFrontTrack:3.0,tireWidth:0.8
 };
 const errors=physics.validateVehicleParams(p);
 assert.ok(errors.some(message=>message.includes('tractorTrack/tireWidth')));
 assert.throws(()=>physics.wheelFootprints({x:0,y:0,psi:0,psiT:0},p),/Некорректные параметры колёс/);
});

test('trailer wheel trajectory diagnostics returns sampled centers for six axle-side groups and three axle centers',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const radius=12,offset=p.kingpinAxles+p.hitchOffset;
 const path=[];
 for(let i=0;i<=5;i++){
  const theta=i*0.05;
  const center={x:radius*Math.sin(theta),y:radius*(1-Math.cos(theta))};
  path.push({
   x:center.x+offset*Math.cos(theta),
   y:center.y+offset*Math.sin(theta),
   psi:theta,psiT:theta,gear:1,steer:0
  });
 }
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.samples,6);
 assert.equal(result.axles.length,3);
 assert.equal(result.segments.length,5);
 for(const axle of result.axles){
  assert.equal(axle.center.points.length,6);
  assert.equal(axle.left.points.length,6);
  assert.equal(axle.right.points.length,6);
  assert.ok(axle.center.sampledTravel>0);
  assert.ok(axle.left.sampledTravel>0);
  assert.ok(axle.right.sampledTravel>0);
 }
 near(result.axles[0].left.points[0].y,p.trailerTrack/2);
 near(result.axles[0].right.points[0].y,-p.trailerTrack/2);
 assert.equal(result.model,'single-equivalent-trailer-axle-group');
});

test('trailer wheel trajectory diagnostics integrates straight wheel paths from planner RK4 steps',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79
 };
 const step=0.5;
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0,stepDistance:0}];
 for(let i=0;i<4;i++){
  q=physics.rk4(q,0.7,0,step/0.7,p);
  path.push({...q,gear:1,steer:0,stepDistance:step});
 }
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.wheelTravelMethod,'rk4-reconstructed-composite-simpson-4-subintervals');
 assert.equal(result.segmentsWithKinematicEstimate,4);
 assert.equal(result.segmentsWithoutKinematicEstimate,0);
 near(result.totalRouteDistance,2,1e-9);
 for(const axle of result.axles){
  for(const track of [axle.center,axle.left,axle.right]){
   near(track.sampledTravel,2,1e-8);
   near(track.integratedTravelEstimate,2,1e-8);
   near(track.integratedTravelCoveredDistance,2,1e-9);
  }
 }
});

test('trailer wheel trajectory diagnostics estimates curved wheel arcs beyond endpoint chords',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79
 };
 const step=0.5;
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
 for(let i=0;i<6;i++){
  q=physics.rk4(q,0.7,0.18,step/0.7,p);
  path.push({...q,gear:1,steer:0.18,stepDistance:step});
 }
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.segmentsWithKinematicEstimate,6);
 assert.equal(result.segmentsWithoutKinematicEstimate,0);
 for(const axle of result.axles){
  for(const track of [axle.center,axle.left,axle.right]){
   assert.ok(track.integratedTravelEstimate>=track.sampledTravel-1e-7);
   near(track.integratedTravelCoveredDistance,3,1e-8);
  }
 }
 for(const segment of result.segments){
  assert.equal(segment.integrationStatus,'rk4-simpson-estimate');
  assert.ok(segment.endpointResidual.position<=result.kinematicEndpointTolerance.position);
  assert.ok(segment.axles.every(axle=>axle.integratedOuterMinusInner>0));
 }
});

test('trailer wheel trajectory diagnostics withholds integrated estimates when planner endpoints do not match RK4',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const path=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0},
  {x:0.5,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0.5}
 ];
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.segments[0].integrationStatus,'kinematic-endpoint-mismatch');
 assert.equal(result.segmentsWithKinematicEstimate,0);
 assert.equal(result.segmentsWithoutKinematicEstimate,1);
 assert.equal(result.axles[0].center.integratedTravelEstimate,null);
 assert.ok(result.segments[0].endpointResidual.position>result.kinematicEndpointTolerance.position);
});

test('trailer wheel trajectory diagnostics keeps chord-only fallback explicit when stepDistance is absent',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const path=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0}
 ];
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.distanceMethod,'chord-fallback');
 assert.equal(result.wheelTravelMethod,'sampled-chords-only');
 assert.equal(result.segments[0].integrationStatus,'step-distance-missing');
 assert.equal(result.axles[0].center.integratedTravelEstimate,null);
 near(result.axles[0].center.sampledTravel,1,1e-9);
});

test('trailer wheel paths identify inner and outer sides for forward and reverse turns',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79
 };
 const makeArc=(angles,gear)=>{
  const radius=12,offset=p.kingpinAxles+p.hitchOffset;
  return angles.map(theta=>{
   const center={x:radius*Math.sin(theta),y:radius*(1-Math.cos(theta))};
   return {
    x:center.x+offset*Math.cos(theta),
    y:center.y+offset*Math.sin(theta),
    psi:theta,psiT:theta,gear,steer:0
   };
  });
 };
 const forward=physics.trailerWheelTrajectoryDiagnostics(
  makeArc([0,0.05,0.1,0.15,0.2],1),p
 );
 for(const segment of forward.segments){
  assert.equal(segment.axles[0].turnDirection,'left');
  assert.equal(segment.axles[0].innerSide,'left');
  assert.equal(segment.axles[0].outerSide,'right');
  assert.ok(segment.axles.every(axle=>axle.outerMinusInner>0));
 }
 const reverse=physics.trailerWheelTrajectoryDiagnostics(
  makeArc([0,-0.05,-0.1,-0.15,-0.2],-1),p
 );
 for(const segment of reverse.segments){
  assert.equal(segment.axles[0].turnDirection,'right');
  assert.equal(segment.axles[0].innerSide,'left');
  assert.equal(segment.axles[0].outerSide,'right');
  assert.ok(segment.axles.every(axle=>axle.outerMinusInner>0));
 }
});

test('trailer wheel trajectory diagnostics withholds straight classification for small lateral micro-turns',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 const path=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:0.5,y:0.00001,psi:0,psiT:1e-9,gear:1,steer:0}
 ];
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 for(const segmentAxle of result.segments[0].axles){
  assert.equal(segmentAxle.turnDirection,'undetermined');
  assert.equal(segmentAxle.innerSide,null);
  assert.ok(Math.abs(segmentAxle.lateralChordDisplacement)>segmentAxle.straightLateralTolerance);
 }
});

test('trailer wheel trajectory diagnostics distinguishes a stationary segment from a straight drive',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 const result=physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0}
 ],p);
 assert.ok(result.segments[0].axles.every(axle=>
  axle.turnDirection==='stationary'&&axle.innerSide===null
 ));
});

test('trailer wheel trajectory diagnostics does not infer a turn from heading change without reference travel',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 const result=physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:0,y:0,psi:0,psiT:0.05,gear:1,steer:0}
 ],p);
 assert.ok(result.segments[0].axles.every(axle=>
  axle.referenceDistance===0&&
  axle.turnDirection==='undetermined'&&
  axle.innerSide===null
 ));
});

test('trailer wheel trajectory diagnostics rejects malformed and sparse route data',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 assert.throws(()=>physics.trailerWheelTrajectoryDiagnostics([],p),/хотя бы одно состояние/);
 assert.throws(()=>physics.trailerWheelTrajectoryDiagnostics(new Array(1),p),/некорректные координаты/);
 assert.throws(()=>physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,gear:0}
 ],p),/Передача/);
 assert.doesNotThrow(()=>physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,stepDistance:0}
 ],p));
 assert.throws(()=>physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,stepDistance:0.01}
 ],p),/stepDistance/);
 assert.throws(()=>physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0},
  {x:2,y:0,psi:0,psiT:0,stepDistance:1}
 ],p),/превышает stepDistance/);
});

test('trailer wheel trajectory diagnostics marks gear changes without hiding sampled geometry',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3
 };
 const path=[
  {x:0,y:0,psi:0,psiT:0,gear:1},
  {x:0.5,y:0,psi:0,psiT:0,gear:-1,stepDistance:0.5}
 ];
 const result=physics.trailerWheelTrajectoryDiagnostics(path,p);
 assert.equal(result.segments.length,1);
 assert.equal(result.segments[0].gear,-1);
 assert.equal(result.segments[0].gearChanged,true);
 assert.equal(result.segments[0].axles[0].turnDirection,'straight');
});



test('collision components use the calibrated steering angle for protruding front tires',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.4,tractorSteeringTrack:2.4,tractorRearTrack:2.05,trailerTrack:2.5,
  tireLength:1.2,tireWidth:0.8
 };
 assert.deepEqual(physics.validateVehicleParams(p),[]);
 const q={x:0,y:0,psi:0,psiT:0};
 const findLeftFront=groups=>groups[0].components.find(component=>
  component.name==='левое переднее колесо тягача'
 );
 const straight=findLeftFront(physics.vehicleCollisionParts(q,p,0));
 const steered=findLeftFront(physics.vehicleCollisionParts(q,p,0.6));
 const steeredFromState=findLeftFront(physics.vehicleCollisionParts({...q,steer:0.6},p));
 const expected=physics.wheelFootprints(q,p,0.6).find(wheel=>
  wheel.name==='левое переднее колесо тягача'
 );
 assert.ok(straight&&steered&&expected,'the outboard front tire must be a separate collision component');
 assert.notDeepEqual(steered.polygon,straight.polygon);
 assert.deepEqual(steered.polygon,expected.polygon);
 assert.deepEqual(steeredFromState.polygon,expected.polygon);
 assert.throws(()=>physics.vehicleCollisionParts(q,p,Math.PI/2),/Угол поворота колёс/);
});
 
test('trailer axle-specific tire group widths override the shared fallback independently',()=>{
 const p={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44,
  trailerTireGroupWidth:0.70,
  trailerAxle1TireGroupWidth:0.74,
  trailerAxle3TireGroupWidth:0.72
 };
 const q={x:0,y:0,psi:0,psiT:0,steer:0,steerKnown:true};
 const groups=physics.wheelFootprints(q,p);
 const widths=[1,2,3].map(axle=>{
  const group=groups.find(item=>item.vehiclePart==='полуприцеп'&&item.axleIndex===axle&&item.side==='left');
  assert.ok(group);
  return group.footprintWidth;
 });
 assert.deepEqual(widths,[0.74,0.70,0.72]);
 assert.equal(groups.filter(item=>item.vehiclePart==='полуприцеп').length,6);
 assert.ok(groups.filter(item=>item.vehiclePart==='полуприцеп').every(item=>
  item.footprintModel==='configured-axle-side-group-envelope'
 ));
});

test('trailer axle-specific tire group widths are range-checked against single tire width and track',()=>{
 const base={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireWidth:0.44
 };
 const tooNarrow=physics.validateVehicleParams({...base,trailerAxle2TireGroupWidth:0.4});
 assert.ok(tooNarrow.some(message=>message.includes('trailerAxle2TireGroupWidth')));
 const overlapping=physics.validateVehicleParams({...base,trailerTrack:1.2,trailerAxle3TireGroupWidth:1.2});
 assert.ok(overlapping.some(message=>message.includes('trailerAxle3TireGroupWidth')));
 const valid=physics.validateVehicleParams({...base,trailerTireGroupWidth:0.7,trailerAxle1TireGroupWidth:0.74});
 assert.deepEqual(valid,[]);
});
 
test('tire group uncertainty lower bounds stay above the maximum single tire width',()=>{
 const base={
  tireWidth:0.44,tireWidthUncertainty:0.05,
  tractorRearTireGroupWidth:0.72,tractorRearTireGroupWidthUncertainty:0.2,
  trailerTireGroupWidth:0.70,trailerTireGroupWidthUncertainty:0.2,
  trailerAxle1TireGroupWidth:0.72,trailerAxle1TireGroupWidthUncertainty:0.2
 };
 assert.deepEqual(physics.validateTireGroupWidthUncertainty(base),[]);
 const tooNarrow=physics.validateTireGroupWidthUncertainty({
  ...base,trailerAxle2TireGroupWidth:0.60,trailerAxle2TireGroupWidthUncertainty:0.15
 });
 assert.ok(tooNarrow.some(message=>message.includes('trailerAxle2TireGroupWidthUncertainty')));
 const missingNominal=physics.validateTireGroupWidthUncertainty({
  ...base,trailerAxle3TireGroupWidth:0,trailerAxle3TireGroupWidthUncertainty:0.1
 });
 assert.ok(missingNominal.some(message=>message.includes('trailerAxle3TireGroupWidthUncertainty')));
});

test('independent adjacent axle spacings preserve the middle axle reference',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.3,trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6
 };
 assert.deepEqual(physics.trailerAxleSpacings(p),[1.1,1.6]);
 assert.deepEqual(physics.trailerAxleOffsets(p),[1.1,0,-1.6]);
 const q={x:2,y:-1,psi:0.2,psiT:-0.3};
 const center=physics.axlePoint(q,p);
 const points=physics.trailerAxlePoints(q,p);
 near(Math.hypot(points[0].x-center.x,points[0].y-center.y),1.1);
 near(Math.hypot(points[2].x-center.x,points[2].y-center.y),1.6);
 near(physics.norm(Math.atan2(points[0].y-center.y,points[0].x-center.x)-q.psiT),0);
 near(physics.norm(Math.atan2(points[2].y-center.y,points[2].x-center.x)-q.psiT),Math.PI);
});

test('per-axle track overrides are used by each left and right wheel-group footprint',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.7,trailerAxleSpacing:1.3,
  trailerTrack:2.79,trailerAxle1Track:2.7,trailerAxle2Track:2.8,trailerAxle3Track:2.9,
  trailerAxle1TireGroupWidth:0.62,trailerAxle2TireGroupWidth:0.68,trailerAxle3TireGroupWidth:0.72
 };
 assert.deepEqual(physics.trailerAxleTracks(p),[2.7,2.8,2.9]);
 const q={x:0,y:0,psi:0,psiT:0};
 const wheels=physics.wheelFootprints(q,p,0);
 for(let index=1;index<=3;index++){
  const left=wheels.find(wheel=>wheel.name==='левое колесо '+index+'-й оси полуприцепа');
  const right=wheels.find(wheel=>wheel.name==='правое колесо '+index+'-й оси полуприцепа');
  assert.ok(left&&right);
  near(left.center.y-right.center.y,p['trailerAxle'+index+'Track']);
  near(Math.max(...left.polygon.map(point=>point.y))-Math.min(...left.polygon.map(point=>point.y)),
   p['trailerAxle'+index+'TireGroupWidth']);
 }
});

test('wheel trajectory diagnostics use the configured track of each axle independently',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,trailerAxle1Track:2.7,trailerAxle2Track:2.8,trailerAxle3Track:2.9
 };
 const result=physics.trailerWheelTrajectoryDiagnostics([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0}
 ],p);
 assert.equal(result.axles.length,3);
 for(let index=0;index<3;index++){
  const axle=result.axles[index];
  near(axle.left.points[0].y-axle.right.points[0].y,[2.7,2.8,2.9][index]);
 }
});

test('per-axle trailer spacing and track validation rejects invalid values and body-envelope violations',()=>{
 const base={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.3,trailerTrack:2.79,tireWidth:0.44
 };
 const shortSpacing=physics.validateVehicleParams({...base,trailerAxleSpacing12:0.2});
 assert.ok(shortSpacing.some(message=>message.includes('trailerAxleSpacing12')));
 const axleOutside=physics.validateVehicleParams({...base,trailerAxleSpacing23:5});
 assert.ok(axleOutside.some(message=>message.includes('положение оси 3')));
 const narrowTrack=physics.validateVehicleParams({...base,trailerAxle2Track:0.8});
 assert.ok(narrowTrack.some(message=>message.includes('trailerAxle2Track')));
 const excessiveOuter=physics.validateVehicleParams({...base,trailerAxle3Track:3.2});
 assert.ok(excessiveOuter.some(message=>message.includes('trailerAxle3Track')));
});

test('zero per-axle values inherit common spacing and track settings',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.4,trailerAxleSpacing12:0,trailerAxleSpacing23:0,
  trailerTrack:2.85,trailerAxle1Track:0,trailerAxle2Track:0,trailerAxle3Track:0
 };
 assert.deepEqual(physics.trailerAxleSpacings(p),[1.4,1.4]);
 assert.deepEqual(physics.trailerAxleOffsets(p),[1.4,0,-1.4]);
 assert.deepEqual(physics.trailerAxleTracks(p),[2.85,2.85,2.85]);
});

test('trailer axle spacing helpers reject an implicit nominal fallback',()=>{
 assert.throws(
  ()=>physics.trailerAxleSpacings({trailerAxleSpacing12:1.1}),
  /Невозможно определить шаги трёхосной тележки/
 );
 assert.throws(
  ()=>physics.trailerAxleOffsets({trailerAxleSpacing12:1.1}),
  /Невозможно определить шаги трёхосной тележки/
 );
 assert.deepEqual(physics.trailerAxleSpacings({trailerAxleSpacing:1.3}),[1.3,1.3]);
 assert.deepEqual(physics.trailerAxleSpacings({
  trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6
 }),[0.8,1.6]);
 assert.deepEqual(physics.trailerAxleSpacings({
  trailerAxleSpacing:0,trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6
 }),[1.1,1.6]);
});


test('asymmetric axle spacings produce asymmetric rigid-group scrub diagnostics',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6
 };
 const diagnostic=physics.trailerAxleDiagnostics(
  {x:0,y:0,psi:0.3,psiT:0},1,0.18,p
 );
 assert.ok(Math.abs(diagnostic.axles[0].lateralVelocity)>0);
 near(
  Math.abs(diagnostic.axles[2].lateralVelocity)/Math.abs(diagnostic.axles[0].lateralVelocity),
  1.6/1.1,1e-9
 );
});

test('asymmetric axle-spacing tolerances propagate independently to lateral-velocity bounds',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.02,
  trailerAxleSpacing23Uncertainty:0.05
 };
 const diagnostic=physics.trailerAxleDiagnostics(
  {x:0,y:0,psi:0.3,psiT:0},1,0.18,p
 );
 const yawRate=Math.abs(diagnostic.trailerYawRate);
 assert.equal(diagnostic.spacingUncertaintyStatus,'complete');
 assert.equal(diagnostic.axles[0].uncertaintySource,'individual-spacing');
 assert.equal(diagnostic.axles[2].uncertaintySource,'individual-spacing');
 near(diagnostic.axles[0].offsetUncertaintyBound,0.02,1e-12);
 near(diagnostic.axles[2].offsetUncertaintyBound,0.05,1e-12);
 near(diagnostic.axles[0].lateralVelocityUncertaintyBound,yawRate*0.02,1e-12);
 near(diagnostic.axles[2].lateralVelocityUncertaintyBound,yawRate*0.05,1e-12);
 near(
  diagnostic.axles[0].lateralVelocityLowerBound,
  diagnostic.axles[0].lateralVelocity-yawRate*0.02,1e-12
 );
 near(
  diagnostic.axles[2].lateralVelocityUpperBound,
  diagnostic.axles[2].lateralVelocity+yawRate*0.05,1e-12
 );
 assert.equal(diagnostic.axles[1].uncertaintyStatus,'reference-axis');
 assert.match(diagnostic.uncertaintyScope,/yaw-rate.*excluded/);
});

test('common axle-spacing tolerance is used only for an axle inherited from the fallback',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.04,
  trailerAxleSpacing12:1.1,trailerAxleSpacing12Uncertainty:0.02
 };
 const diagnostic=physics.trailerAxleDiagnostics(
  {x:0,y:0,psi:0.3,psiT:0},1,0.18,p
 );
 assert.equal(diagnostic.axles[0].uncertaintySource,'individual-spacing');
 assert.equal(diagnostic.axles[2].uncertaintySource,'common-fallback');
 near(diagnostic.axles[0].offsetUncertaintyBound,0.02,1e-12);
 near(diagnostic.axles[2].offsetUncertaintyBound,0.04,1e-12);
});

test('missing axle-spacing tolerance is reported as unbounded instead of zero',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6
 };
 const diagnostic=physics.trailerAxleDiagnostics(
  {x:0,y:0,psi:0.3,psiT:0},1,0.18,p
 );
 assert.equal(diagnostic.spacingUncertaintyStatus,'incomplete');
 assert.equal(diagnostic.axles[0].offsetUncertaintyBound,null);
 assert.equal(diagnostic.axles[0].lateralVelocityUncertaintyBound,null);
 assert.equal(diagnostic.axles[0].lateralVelocityLowerBound,null);
 assert.equal(diagnostic.axles[1].lateralVelocityUncertaintyBound,0);
 assert.equal(diagnostic.axles[2].lateralVelocityUncertaintyBound,null);
});

test('trajectory scrub exposure integrates spacing-only uncertainty bounds and preserves missing bounds',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:1.1,trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.02,
  trailerAxleSpacing23Uncertainty:0.05
 };
 const start={x:0,y:0,psi:0,psiT:0};
 const end=physics.rk4(start,0.7,0.18,0.5/0.7,p);
 const path=[
  {...start,gear:1,steer:0.18,stepDistance:0},
  {...end,gear:1,steer:0.18,stepDistance:0.5}
 ];
 const bounded=physics.trailerAxleScrubExposure(path,p,0.7);
 assert.equal(bounded.spacingUncertaintyStatus,'complete');
 assert.ok(bounded.maxAbsLateralVelocityUncertaintyBoundByAxle[0]>0);
 assert.equal(bounded.maxAbsLateralVelocityUncertaintyBoundByAxle[1],0);
 assert.ok(bounded.maxAbsLateralVelocityUncertaintyBoundByAxle[2]>0);
 assert.ok(bounded.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle[0]>0);
 assert.equal(bounded.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle[1],0);
 assert.ok(bounded.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle[2]>0);

 const unbounded={...p};
 delete unbounded.trailerAxleSpacing12Uncertainty;
 delete unbounded.trailerAxleSpacing23Uncertainty;
 const incomplete=physics.trailerAxleScrubExposure(path,unbounded,0.7);
 assert.equal(incomplete.spacingUncertaintyStatus,'incomplete');
 assert.equal(incomplete.maxAbsLateralVelocityUncertaintyBoundByAxle[0],null);
 assert.equal(incomplete.maxAbsLateralVelocityUncertaintyBoundByAxle[1],0);
 assert.equal(incomplete.maxAbsLateralVelocityUncertaintyBoundByAxle[2],null);
});


const tirePathParams={
 wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
 trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
 tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.11,
 tireLength:0.72,tireWidth:0.32,
 tractorRearTireCenterSpacing:0.36,
 trailerAxle1TireCenterSpacing:0.36,
 trailerAxle2TireCenterSpacing:0.36,
 trailerAxle3TireCenterSpacing:0.36
};
const makeTirePath=(gear,steer,steps=4,stepDistance=0.25)=>{
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear,steer,stepDistance:0}];
 for(let i=0;i<steps;i++){
  q=physics.rk4(q,gear*0.7,steer,stepDistance/0.7,tirePathParams);
  path.push({...q,gear,steer,stepDistance});
 }
 return path;
};

test('per-tire trajectory diagnostics integrate all 18 calibrated tire centers on a straight route',()=>{
 const result=physics.wheelTireTrajectoryDiagnostics(makeTirePath(1,0),tirePathParams);
 assert.equal(result.tires.length,18);
 assert.equal(result.integratedTravelComplete,true);
 assert.equal(result.segmentsWithKinematicEstimate,4);
 assert.equal(result.segmentsWithoutKinematicEstimate,0);
 for(const tire of result.tires){
  near(tire.sampledTravel,1,1e-8);
  near(tire.integratedTravelEstimate,1,1e-8);
  assert.equal(tire.points.length,5);
 }
 near(result.totalIntegratedTireTravel,18,1e-8);
 assert.equal(result.tires.filter(tire=>tire.pairPosition==='outer').length,8);
 assert.equal(result.tires.filter(tire=>tire.pairPosition==='inner').length,8);
 assert.ok(result.longestIntegratedTire);
 assert.equal(result.integration,'rk4-reconstructed-composite-simpson-4-subintervals');
});

test('per-tire path estimates distinguish inner and outer tires during a forward turn',()=>{
 const result=physics.wheelTireTrajectoryDiagnostics(makeTirePath(1,0.28,30,0.1),tirePathParams);
 assert.equal(result.integratedTravelComplete,true);
 const outer=result.tires.find(tire=>
  tire.vehiclePart==='полуприцеп'&&tire.axleIndex===2&&tire.side==='right'&&tire.pairPosition==='outer'
 );
 const inner=result.tires.find(tire=>
  tire.vehiclePart==='полуприцеп'&&tire.axleIndex===2&&tire.side==='right'&&tire.pairPosition==='inner'
 );
 assert.ok(outer&&inner);
 assert.ok(Math.abs(outer.integratedTravelEstimate-inner.integratedTravelEstimate)>1e-5);
 assert.ok(result.maxSegmentRefinementDelta>=0);
 assert.ok(Number.isFinite(outer.refinementIndicatorTotal));
});

test('per-tire trajectory diagnostics support reverse motion and retain positive traveled lengths',()=>{
 const result=physics.wheelTireTrajectoryDiagnostics(makeTirePath(-1,-0.22,12,0.1),tirePathParams);
 assert.equal(result.integratedTravelComplete,true);
 assert.equal(result.segmentsWithKinematicEstimate,12);
 assert.ok(result.tires.every(tire=>tire.integratedTravelEstimate>0));
 assert.ok(result.tires.every(tire=>tire.points.every(point=>point.gear===-1)));
});

test('per-tire sampled chords remain available but integrated estimates are withheld without stepDistance',()=>{
 const q0={x:0,y:0,psi:0,psiT:0};
 const q1=physics.rk4(q0,0.7,0.18,1/0.7,tirePathParams);
 const result=physics.wheelTireTrajectoryDiagnostics([
  {...q0,gear:1,steer:0.18},
  {...q1,gear:1,steer:0.18}
 ],tirePathParams);
 assert.equal(result.distanceMethod,'chord-fallback');
 assert.equal(result.segmentsWithoutKinematicEstimate,1);
 assert.equal(result.integratedTravelComplete,false);
 assert.ok(result.tires.every(tire=>tire.sampledTravel>0));
 assert.ok(result.tires.every(tire=>tire.integratedTravelEstimate===null));
});

test('per-tire integrated estimates are withheld when RK4 endpoint reconstruction mismatches',()=>{
 const q0={x:0,y:0,psi:0,psiT:0};
 const q1=physics.rk4(q0,0.7,0.12,0.1/0.7,tirePathParams);
 q1.psiT+=0.02;
 const result=physics.wheelTireTrajectoryDiagnostics([
  {...q0,gear:1,steer:0.12,stepDistance:0},
  {...q1,gear:1,steer:0.12,stepDistance:0.1}
 ],tirePathParams);
 assert.equal(result.segmentsWithoutKinematicEstimate,1);
 assert.equal(result.integratedTravelComplete,false);
 assert.ok(result.tires.every(tire=>tire.integratedTravelEstimate===null));
 assert.equal(result.segmentDiagnostics.length,1);
 assert.ok(result.segmentDiagnostics[0].endpointResidual.trailerHeading>1e-6);
});


test('coarse per-tire Simpson path estimates converge toward a dense RK4 reference',()=>{
 const coarse=physics.wheelTireTrajectoryDiagnostics(makeTirePath(1,0.28,30,0.1),tirePathParams);
 const fine=physics.wheelTireTrajectoryDiagnostics(makeTirePath(1,0.28,300,0.01),tirePathParams);
 assert.equal(coarse.integratedTravelComplete,true);
 assert.equal(fine.integratedTravelComplete,true);
 const fineByName=new Map(fine.tires.map(tire=>[tire.name,tire.integratedTravelEstimate]));
 const errors=coarse.tires.map(tire=>Math.abs(
  tire.integratedTravelEstimate-fineByName.get(tire.name)
 ));
 assert.ok(errors.every(Number.isFinite));
 assert.ok(Math.max(...errors)<1e-6,'refined route sampling should closely match each tire-center path integral');
});


test('per-tire trajectory diagnostics preserve independent spacing and track geometry for all three trailer axles',()=>{
 const p={
  ...tirePathParams,
  trailerAxleSpacing12:1.1,
  trailerAxleSpacing23:1.6,
  trailerAxle1Track:2.2,
  trailerAxle2Track:2.5,
  trailerAxle3Track:2.8
 };
 assert.deepEqual(physics.validateVehicleParams(p),[]);
 let q={x:0,y:0,psi:0,psiT:0};
 const steer=0.22,stepDistance=0.15,steps=8;
 const path=[{...q,gear:1,steer,stepDistance:0}];
 for(let index=0;index<steps;index++){
  q=physics.rk4(q,0.7,steer,stepDistance/0.7,p);
  path.push({...q,gear:1,steer,stepDistance});
 }
 const result=physics.wheelTireTrajectoryDiagnostics(path,p);
 assert.equal(result.tires.length,18);
 assert.equal(result.integratedTravelComplete,true);
 assert.equal(result.segmentsWithKinematicEstimate,steps);
 assert.equal(result.segmentsWithoutKinematicEstimate,0);
 const expectedTracks=[p.trailerAxle1Track,p.trailerAxle2Track,p.trailerAxle3Track];
 const expectedPairSpacings=[
  p.trailerAxle1TireCenterSpacing,
  p.trailerAxle2TireCenterSpacing,
  p.trailerAxle3TireCenterSpacing
 ];
 for(let sampleIndex=0;sampleIndex<path.length;sampleIndex++){
  const state=path[sampleIndex];
  const centers=physics.trailerAxlePoints(state,p);
  near(Math.hypot(centers[0].x-centers[1].x,centers[0].y-centers[1].y),1.1,1e-9);
  near(Math.hypot(centers[1].x-centers[2].x,centers[1].y-centers[2].y),1.6,1e-9);
  for(let axleIndex=0;axleIndex<3;axleIndex++){
   const track=expectedTracks[axleIndex];
   const pairSpacing=expectedPairSpacings[axleIndex];
   const center=centers[axleIndex];
   for(const side of ['left','right']){
    const sideSign=side==='left'?1:-1;
    for(const pairPosition of ['outer','inner']){
     const tire=result.tires.find(item=>
      item.vehiclePart==='полуприцеп'&&
      item.axleIndex===axleIndex+1&&
      item.side===side&&
      item.pairPosition===pairPosition
     );
     assert.ok(tire,'missing '+side+' '+pairPosition+' tire on trailer axle '+(axleIndex+1));
     const point=tire.points[sampleIndex];
     assert.ok(point,'missing path sample for '+tire.name);
     const dx=point.x-center.x,dy=point.y-center.y;
     const longitudinal=dx*Math.cos(state.psiT)+dy*Math.sin(state.psiT);
     const lateral=-dx*Math.sin(state.psiT)+dy*Math.cos(state.psiT);
     const pairSign=pairPosition==='outer'?sideSign:-sideSign;
     const expectedLateral=sideSign*track/2+pairSign*pairSpacing/2;
     assert.ok(Math.abs(longitudinal)<1e-8,
      'tire center must remain on its axle transverse line: '+tire.name);
     assert.ok(Math.abs(lateral-expectedLateral)<1e-8,
      'per-axle track and dual-tire spacing must be preserved: '+JSON.stringify({
       tire:tire.name,expectedLateral,lateral,track,pairSpacing
      }));
    }
   }
  }
 }
 assert.ok(result.tires.every(tire=>
  Number.isFinite(tire.integratedTravelEstimate)&&tire.integratedTravelEstimate>0
 ));
});
 
test('bounded planar road surface computes elevation extrema across a component footprint',()=>{
 const polygon=[
  {x:10,y:0},{x:12,y:0},{x:12,y:2},{x:10,y:2}
 ];
 const surface={
  originX:0,originY:0,originZ:0,gradeX:0.1,gradeY:0.05,
  originZUncertainty:0.01,gradeXUncertainty:0.001,gradeYUncertainty:0.002,
  surfaceResidualUncertainty:0.01
 };
 const elevation=physics.roadSurfaceElevationRange(polygon,surface);
 assert.equal(elevation.status,'configured-planar-surface-with-bounds');
 near(elevation.min,0.97,1e-12);
 near(elevation.max,1.336,1e-12);
 const shifted=physics.verticalRangeOnRoadSurface({min:2,max:3},polygon,surface);
 near(shifted.min,2.97,1e-12);
 near(shifted.max,4.336,1e-12);
 assert.equal(shifted.roadSurfaceStatus,'configured-planar-surface-with-bounds');
});

test('missing road-surface calibration provides no vertical datum',()=>{
 const polygon=[{x:0,y:0},{x:1,y:0},{x:1,y:1},{x:0,y:1}];
 assert.equal(physics.roadSurfaceElevationRange(polygon,null),null);
 assert.equal(physics.verticalRangeOnRoadSurface({min:0.2,max:0.8},polygon,null),null);
});


test('road-surface uncertainty bounds must be explicit and positive',()=>{
 const valid={originX:0,originY:0,originZ:0,gradeX:0,gradeY:0,
  originZUncertainty:0.001,gradeXUncertainty:0.0001,gradeYUncertainty:0.0001,surfaceResidualUncertainty:0.001};
 assert.deepEqual(physics.validateRoadSurface(valid),[]);
 for(const key of ['originZUncertainty','gradeXUncertainty','gradeYUncertainty','surfaceResidualUncertainty']){
  assert.ok(physics.validateRoadSurface({...valid,[key]:0}).some(error=>error.includes(key)),key+' must reject zero');
  const missing={...valid};delete missing[key];
  assert.ok(physics.validateRoadSurface(missing).some(error=>error.includes(key)),key+' must reject missing bounds');
 }
});

test('road-surface calibration rejects missing uncertainty bounds and excessive grades',()=>{
 const incomplete={originX:0,originY:0,originZ:0,gradeX:0,gradeY:0};
 assert.ok(physics.validateRoadSurface(incomplete).some(error=>error.includes('originZUncertainty')));
 const steep={
  originX:0,originY:0,originZ:0,gradeX:0.3,gradeY:0,
  originZUncertainty:0.001,gradeXUncertainty:0.0001,gradeYUncertainty:0.0001,surfaceResidualUncertainty:0.001
 };
 assert.ok(physics.validateRoadSurface(steep).some(error=>error.includes('gradeX')));
 assert.deepEqual(physics.validateRoadSurface(null),[]);
});


function makeSuspensionTravelPoint(compression=0.03,rebound=0.03,uncertainty=0.005){
 return {compression,rebound,uncertainty};
}
function makeSuspensionTravelConfig(point=makeSuspensionTravelPoint()){
 const axle=()=>({left:{...point},right:{...point}});
 return {
  tractor:{front:axle(),rear:axle()},
  trailer:{axle1:axle(),axle2:axle(),axle3:axle()}
 };
}
const suspensionGeometryParams={
 wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
 trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
 tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.11,
 wheelbaseUncertainty:0.02,tractorFrontTrackUncertainty:0.02,
 tractorRearTrackUncertainty:0.02,trailerAxleSpacingUncertainty:0.02,
 trailerTrackUncertainty:0.02
};

test('suspension travel requires every axle side and explicit compression, rebound, and uncertainty',()=>{
 const incomplete=makeSuspensionTravelConfig();
 delete incomplete.trailer.axle3.right;
 assert.ok(physics.validateSuspensionTravel(incomplete,suspensionGeometryParams).some(
  error=>error.includes('trailer.axle3.right')
 ));
 const missingBound=makeSuspensionTravelConfig();
 delete missingBound.tractor.front.left.uncertainty;
 assert.ok(physics.validateVehicleParams({
  ...suspensionGeometryParams,suspensionTravel:missingBound
 }).some(error=>error.includes('uncertainty')));
 assert.deepEqual(physics.validateSuspensionTravel(null,suspensionGeometryParams),[]);
 const zeroGeometry={...suspensionGeometryParams,wheelbaseUncertainty:0};
 assert.ok(physics.validateSuspensionTravel(makeSuspensionTravelConfig(),zeroGeometry)
  .some(error=>error.includes('wheelbaseUncertainty')));
});

test('suspension travel requires explicit measured support geometry instead of nominal track fallbacks',()=>{
 const config=makeSuspensionTravelConfig();
 assert.ok(physics.validateSuspensionTravel(config,null).some(error=>error.includes('параметров автопоезда')));
 const missingFront={...suspensionGeometryParams};delete missingFront.tractorFrontTrack;
 assert.ok(physics.validateSuspensionTravel(config,missingFront).some(error=>error.includes('tractorFrontTrack')));
 const missingRear={...suspensionGeometryParams};delete missingRear.tractorRearTrack;
 assert.ok(physics.validateSuspensionTravel(config,missingRear).some(error=>error.includes('tractorRearTrack')));
 const missingCommon={...suspensionGeometryParams};delete missingCommon.trailerTrack;
 assert.ok(physics.validateSuspensionTravel(config,missingCommon).some(error=>error.includes('trailerTrack')));
 const individualTracks={...suspensionGeometryParams};
 delete individualTracks.trailerTrack;
 delete individualTracks.trailerTrackUncertainty;
 for(let index=1;index<=3;index++){
  individualTracks['trailerAxle'+index+'Track']=2.1+index*0.01;
  individualTracks['trailerAxle'+index+'TrackUncertainty']=0.02;
 }
 assert.deepEqual(physics.validateSuspensionTravel(config,individualTracks),[]);
});

test('suspension travel does not treat invalid individual axle tracks as missing common fallbacks',()=>{
 const config=makeSuspensionTravelConfig();
 const negative={...suspensionGeometryParams,trailerAxle1Track:-0.2};
 assert.ok(physics.validateSuspensionTravel(config,negative).some(
  error=>error.includes('trailerAxle1Track')&&error.includes('некорректно')
 ));
 const nonFinite={...suspensionGeometryParams,trailerAxle2Track:NaN};
 assert.ok(physics.validateSuspensionTravel(config,nonFinite).some(
  error=>error.includes('trailerAxle2Track')&&error.includes('некорректно')
 ));
});

test('suspension travel rejects support-geometry uncertainty intervals outside physical model limits',()=>{
 const config=makeSuspensionTravelConfig();
 const badTractorTrack={
  ...suspensionGeometryParams,tractorFrontTrackUncertainty:1.1
 };
 assert.ok(physics.validateSuspensionTravel(config,badTractorTrack).some(
  error=>error.includes('tractorFrontTrack')&&error.includes('интервал')
 ));
 const badAxleSpacing={
  ...suspensionGeometryParams,trailerAxleSpacingUncertainty:1.1
 };
 assert.ok(physics.validateSuspensionTravel(config,badAxleSpacing).some(
  error=>error.includes('trailerAxleSpacing')&&error.includes('интервал')
 ));
});

test('suspension displacement fails with a clear geometry error when support measurements are absent',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const polygon=physics.vehiclePolygons(q,suspensionGeometryParams)[0];
 const config=makeSuspensionTravelConfig();
 assert.throws(
  ()=>physics.suspensionTravelDisplacementRange(polygon,q,{suspensionTravel:config},'tractor'),
  /kingpinAxles|wheelbase|trailerAxleSpacing/
 );
});

test('suspension travel reports missing axle spacing fallback without throwing',()=>{
 const incomplete={...suspensionGeometryParams};
 delete incomplete.trailerAxleSpacing;
 const errors=physics.validateSuspensionTravel(makeSuspensionTravelConfig(),incomplete);
 assert.ok(errors.some(error=>
  error.startsWith('suspensionTravel.trailer:')&&error.includes('общий шаг как резервное значение')
 ));
});

test('bounded rigid-plane suspension envelope includes heave pitch and roll over tractor body corners',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const polygon=physics.vehiclePolygons(q,suspensionGeometryParams)[0];
 const config=makeSuspensionTravelConfig();
 config.tractor.front.left.compression=0.06;
 config.tractor.front.right.rebound=0.07;
 const range=physics.suspensionTravelDisplacementRange(
  polygon,q,{...suspensionGeometryParams,suspensionTravel:config},'tractor'
 );
 assert.equal(range.status,'bounded-rigid-plane-support-envelope');
 assert.equal(range.model,'independent-support-intervals-linearized-rigid-plane');
 assert.ok(range.min<0);
 assert.ok(range.max>0);
 assert.ok(range.max-range.min>0.1,'independent support travel should widen the body envelope');
});

test('independent trailer axle support intervals produce different vertical envelopes',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const polygon=physics.vehiclePolygons(q,suspensionGeometryParams)[2];
 const first=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0,0,0.001));
 first.trailer.axle1.left.compression=0.06;
 const third=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0,0,0.001));
 third.trailer.axle3.left.compression=0.06;
 const firstRange=physics.suspensionTravelDisplacementRange(
  polygon,q,{...suspensionGeometryParams,suspensionTravel:first},'trailer'
 );
 const thirdRange=physics.suspensionTravelDisplacementRange(
  polygon,q,{...suspensionGeometryParams,suspensionTravel:third},'trailer'
 );
 assert.ok(Math.abs(firstRange.min-thirdRange.min)>1e-5||
  Math.abs(firstRange.max-thirdRange.max)>1e-5,
 'moving a different axle support must change the trailer-body interval');
});

test('tridem suspension validation checks adjacent axle pitch, not only the outer-axle secant',()=>{
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.001,0.001,0.001));
 for(const axleKey of ['axle1','axle3']){
  for(const side of ['left','right']){
   config.trailer[axleKey][side]={compression:0.25,rebound:0,uncertainty:0.05};
  }
 }
 for(const side of ['left','right']){
  config.trailer.axle2[side]={compression:0,rebound:0.25,uncertainty:0.05};
 }
 const errors=physics.validateSuspensionTravel(config,suspensionGeometryParams);
 assert.ok(errors.some(error=>error.includes('наклон опорной плоскости превышает 0,25')),
  'adjacent axle support intervals can exceed the linearized slope limit while the outer secant remains below it');
});

test('tridem pitch validation uses separate uncertain adjacent axle spacings',()=>{
 const geometry={
  ...suspensionGeometryParams,
  trailerAxleSpacing12:0.9,
  trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.03,
  trailerAxleSpacing23Uncertainty:0.05
 };
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.001,0.001,0.001));
 for(const axleKey of ['axle1','axle3']){
  for(const side of ['left','right']){
   config.trailer[axleKey][side]={compression:0.10,rebound:0,uncertainty:0.01};
  }
 }
 for(const side of ['left','right']){
  config.trailer.axle2[side]={compression:0,rebound:0.10,uncertainty:0.01};
 }
 const errors=physics.validateSuspensionTravel(config,geometry);
 assert.ok(errors.some(error=>error.includes('наклон опорной плоскости превышает 0,25')),
  'the shorter 1–2 lower-bound spacing must govern its own adjacent pitch interval');
});

test('tridem suspension vertical envelope includes intermediate-axle pitch extremes',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.001,0.001,0.001));
 for(const axleKey of ['axle1','axle3']){
  for(const side of ['left','right']){
   config.trailer[axleKey][side]={compression:0.10,rebound:0,uncertainty:0.01};
  }
 }
 for(const side of ['left','right']){
  config.trailer.axle2[side]={compression:0,rebound:0.10,uncertainty:0.01};
 }
 assert.deepEqual(physics.validateSuspensionTravel(config,suspensionGeometryParams),[]);
 const origin=physics.axlePoint(q,suspensionGeometryParams);
 const polygon=[
  {x:origin.x-5,y:origin.y-1},
  {x:origin.x+5,y:origin.y-1},
  {x:origin.x+5,y:origin.y+1},
  {x:origin.x-5,y:origin.y+1}
 ];
 const range=physics.suspensionTravelDisplacementRange(
  polygon,q,{...suspensionGeometryParams,suspensionTravel:config},'trailer'
 );
 assert.equal(range.status,'bounded-rigid-plane-support-envelope');
 assert.ok(range.max>0.9,'the adjacent axle pair must contribute its pitch extreme at the forward footprint corner');
 assert.ok(range.min< -0.9,'the adjacent axle pair must contribute its pitch extreme at the rear footprint corner');
});

test('tractor and trailer body vertical profiles require bounded suspension travel',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const profiles={
  'tractor-body':{zMin:0.8,zMax:1.2,uncertaintyMargin:0.02},
  'trailer-body':{zMin:0.9,zMax:1.3,uncertaintyMargin:0.02}
 };
 const unconfigured={...suspensionGeometryParams,vehicleVerticalProfiles:profiles};
 const unconfiguredParts=physics.vehicleCollisionParts(q,unconfigured,0,true);
 const tractorBody=unconfiguredParts[0].components.find(component=>component.name==='основной контур тягача');
 const trailerBody=unconfiguredParts[2].components.find(component=>component.name==='кузов полуприцепа');
 assert.equal(tractorBody.verticalRange,null,'a static tractor-body profile is not a suspension motion envelope');
 assert.equal(trailerBody.verticalRange,null,'a static trailer-body profile is not a suspension motion envelope');
 const status=physics.vehicleGeometryCalibrationStatus(unconfigured);
 assert.equal(status.status,'preliminary');
 assert.ok(status.missingBounds.some(item=>item.parameter==='suspensionTravel'));

 const measured={...unconfigured,suspensionTravel:makeSuspensionTravelConfig()};
 const measuredParts=physics.vehicleCollisionParts(q,measured,0,true);
 const measuredTractor=measuredParts[0].components.find(component=>component.name==='основной контур тягача');
 const measuredTrailer=measuredParts[2].components.find(component=>component.name==='кузов полуприцепа');
 assert.equal(measuredTractor.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.equal(measuredTrailer.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');

 const envelope={
  name:'Body-mounted bracket',anchor:'tractor-front-axle',
  longitudinalOffset:0,lateralOffset:0,length:0.4,width:0.2,
  headingOffsetDeg:0,uncertaintyMargin:0.01,
  zMin:1,zMax:1.5,verticalUncertaintyMargin:0.02,
  suspensionAttachment:'tractor-body'
 };
 const unboundedAttachment=physics.auxiliaryEnvelopePolygons(q,{
  ...unconfigured,auxiliaryEnvelopes:[envelope]
 })[0];
 assert.equal(unboundedAttachment.verticalRange,null,
  'a body-mounted auxiliary envelope must not retain its static height without chassis suspension bounds');
 const boundedAttachment=physics.auxiliaryEnvelopePolygons(q,{
  ...measured,auxiliaryEnvelopes:[envelope]
 })[0];
 assert.equal(boundedAttachment.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 const auxiliaryOnlyStatus=physics.vehicleGeometryCalibrationStatus({
  ...suspensionGeometryParams,auxiliaryEnvelopes:[envelope]
 });
 assert.ok(auxiliaryOnlyStatus.missingBounds.some(item=>item.parameter==='suspensionTravel'),
  'body-mounted auxiliary profiles must require suspension bounds in the calibration summary');
});

test('cab and mirror vertical clearance requires independent mount-motion bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.03,0.04,0.005));
 const p={
  ...suspensionGeometryParams,suspensionTravel:config,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  vehicleVerticalProfiles:{
   'tractor-body':{zMin:0.8,zMax:1.2,uncertaintyMargin:0.02},
   'tractor-cab':{zMin:1.8,zMax:2.2,uncertaintyMargin:0.02},
   'trailer-body':{zMin:1,zMax:4,uncertaintyMargin:0.02},
   'mirror':{zMin:2.1,zMax:2.4,uncertaintyMargin:0.02},
   'tractor-front-wheel':{zMin:0,zMax:0.9,uncertaintyMargin:0.02}
  }
 };
 const parts=physics.vehicleCollisionParts(q,p,0,true);
 const tractorBody=parts[0].components.find(component=>component.name==='основной контур тягача');
 const cab=parts[1].components.find(component=>component.name==='кабина');
 const trailer=parts[2].components.find(component=>component.name==='кузов полуприцепа');
 const mirrors=parts[1].components.filter(component=>component.name.includes('зеркало'));
 assert.equal(tractorBody.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.ok(tractorBody.verticalRange.min<0.8&&tractorBody.verticalRange.max>1.2);
 assert.equal(cab.verticalRange,null,'chassis suspension alone must not stand in for independent cab mounts');
 assert.equal(trailer.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.ok(trailer.verticalRange.min<1&&trailer.verticalRange.max>4);
 assert.equal(mirrors.length,2);
 assert.ok(mirrors.every(mirror=>mirror.verticalRange===null),
  'mirror arms need their own vertical-deflection bounds');
 const frontWheel=physics.wheelFootprints(q,p,0).find(wheel=>
  wheel.vehiclePart==='тягач'&&wheel.axleIndex===1
 );
 assert.deepEqual(frontWheel.verticalRange,{min:-0.02,max:0.92});

 const measured={
  ...p,
  cabMountVerticalTravel:{min:-0.03,max:0.04,uncertainty:0.005},
  mirrorVerticalDeflection:{
   left:{min:-0.01,max:0.02,uncertainty:0.004},
   right:{min:-0.02,max:0.015,uncertainty:0.006}
  }
 };
 const measuredParts=physics.vehicleCollisionParts(q,measured,0,true);
 const measuredCab=measuredParts[1].components.find(component=>component.name==='кабина');
 const measuredMirrors=measuredParts[1].components.filter(component=>component.name.includes('зеркало'));
 assert.equal(measuredCab.verticalRange.cabMountStatus,'configured-relative-vertical-travel');
 assert.equal(measuredCab.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.ok(measuredCab.verticalRange.min<1.8&&measuredCab.verticalRange.max>2.2);
 assert.deepEqual(measuredMirrors.map(mirror=>mirror.sideKey),['left','right']);
 assert.ok(measuredMirrors.every(mirror=>
  mirror.verticalRange&&mirror.verticalRange.mirrorDeflectionStatus==='configured-relative-vertical-deflection'
 ));
 assert.ok(measuredMirrors[0].verticalRange.min>measuredMirrors[1].verticalRange.min);

 const invalidCab={...measured,cabMountVerticalTravel:{min:0.1,max:-0.1,uncertainty:0.01}};
 assert.ok(physics.validateVehicleParams(invalidCab).some(error=>error.includes('cabMountVerticalTravel')));
 const incompleteMirrors={...measured,mirrorVerticalDeflection:{left:measured.mirrorVerticalDeflection.left}};
 assert.ok(physics.validateVehicleParams(incompleteMirrors).some(error=>error.includes('mirrorVerticalDeflection.right')));
});

test('auxiliary envelopes move with suspension only when body attachment is explicit',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.02,0.05,0.005));
 const base={
  ...suspensionGeometryParams,suspensionTravel:config,
  auxiliaryEnvelopes:[{
   name:'Frame bracket',anchor:'tractor-front-axle',
   longitudinalOffset:0,lateralOffset:0,length:0.4,width:0.2,
   headingOffsetDeg:0,uncertaintyMargin:0.01,zMin:1,zMax:1.5,verticalUncertaintyMargin:0.02
  }]
 };
 const axleMounted=physics.auxiliaryEnvelopePolygons(q,base)[0];
 const bodyMounted=physics.auxiliaryEnvelopePolygons(q,{
  ...base,auxiliaryEnvelopes:[{...base.auxiliaryEnvelopes[0],suspensionAttachment:'tractor-body'}]
 })[0];
 assert.deepEqual(axleMounted.verticalRange,{min:0.98,max:1.52});
 assert.equal(bodyMounted.verticalRange.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.ok(bodyMounted.verticalRange.max>axleMounted.verticalRange.max);
 const mismatched=[{...base.auxiliaryEnvelopes[0],suspensionAttachment:'tractor-body',anchor:'trailer-axle-1'}];
 assert.ok(physics.validateAuxiliaryEnvelopes(mismatched).some(error=>error.includes('tractor-body')));
});

test('suspension travel rejects derived pitch or roll slopes outside the linearized model bound',()=>{
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0,0,0.001));
 config.trailer.axle1.left.compression=0.25;
 config.trailer.axle1.right.rebound=0.25;
 config.trailer.axle1.left.uncertainty=0.05;
 config.trailer.axle1.right.uncertainty=0.05;
 const errors=physics.validateSuspensionTravel(config,suspensionGeometryParams);
 assert.ok(errors.some(error=>error.includes('превышает 0,25')));
});

test('vehicle geometry calibration status treats zero uncertainty as unbounded, not exact',()=>{
 const nominal={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.3,trailerAxleSpacing12:0,trailerAxleSpacing23:0,
  tractorSteeringTrack:2.05,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,
  trailerAxle1Track:0,trailerAxle2Track:0,trailerAxle3Track:0,
  tireLength:0.72,tireWidth:0.44,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  tractorFrontOverhang:5,tractorRearOverhang:1.2,tractorBodyWidth:2.55,
  mirrorOutboard:0,mirrorLongitudinal:3.0,mirrorLength:0.8,vehicleFootprintUncertainty:0.03,
  wheelbaseUncertainty:0,hitchOffsetUncertainty:0,kingpinAxlesUncertainty:0,
  trailerLengthUncertainty:0,trailerKingpinToFrontUncertainty:0,trailerWidthUncertainty:0,trailerAxleSpacingUncertainty:0,
  tractorSteeringTrackUncertainty:0,tractorFrontTrackUncertainty:0,tractorRearTrackUncertainty:0,
  trailerTrackUncertainty:0,tireLengthUncertainty:0,tireWidthUncertainty:0,
  cabOffsetUncertainty:0,cabFrontUncertainty:0,cabRearUncertainty:0,cabWidthUncertainty:0,
  tractorFrontOverhangUncertainty:0,tractorRearOverhangUncertainty:0,tractorBodyWidthUncertainty:0
 };
 const status=physics.vehicleGeometryCalibrationStatus(nominal);
 assert.equal(status.status,'preliminary');
 assert.equal(status.positiveBoundsPresent,false);
 assert.equal(status.measurementProvenanceVerified,false);
 assert.ok(status.missingBounds.some(item=>item.parameter==='wheelbase'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='hitchOffset'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='tractorSteeringTrack'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='tractorFrontOverhang'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='tractorRearOverhang'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='tractorBodyWidth'));
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='trailerAxleSpacing12Uncertainty'));
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='trailerAxleSpacing23Uncertainty'));
 const missingCommonSpacing={...nominal};delete missingCommonSpacing.trailerAxleSpacing;
 const missingCommonStatus=physics.vehicleGeometryCalibrationStatus(missingCommonSpacing);
 assert.ok(missingCommonStatus.missingBounds.some(item=>item.parameter==='trailerAxleSpacing12'));
 assert.ok(missingCommonStatus.missingBounds.some(item=>item.parameter==='trailerAxleSpacing23'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='trailerTrack'));
});

test('vehicle geometry calibration status accepts explicit bounds and checks enabled mirror/individual axle geometry',()=>{
 const params={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.3,trailerAxleSpacing12:0,trailerAxleSpacing23:0,
  tractorSteeringTrack:2.05,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,
  trailerAxle1Track:0,trailerAxle2Track:0,trailerAxle3Track:0,
  tireLength:0.72,tireWidth:0.44,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  tractorFrontOverhang:5,tractorRearOverhang:1.2,tractorBodyWidth:2.55,
  mirrorOutboard:0,mirrorLongitudinal:3.0,mirrorLength:0.8,vehicleFootprintUncertainty:0.03,
  cabMountHorizontalMotion:{
   longitudinal:{min:-0.01,max:0.01,uncertainty:0.002},
   lateral:{min:-0.01,max:0.01,uncertainty:0.002},
   headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
  },
  mirrorHorizontalDeflection:{
   left:{
    longitudinal:{min:-0.01,max:0.01,uncertainty:0.003},
    lateral:{min:-0.02,max:0.02,uncertainty:0.004},
    headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
   },
   right:{
    longitudinal:{min:-0.01,max:0.01,uncertainty:0.003},
    lateral:{min:-0.02,max:0.02,uncertainty:0.004},
    headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
   }
  },
  wheelbaseUncertainty:0.02,hitchOffsetUncertainty:0.02,kingpinAxlesUncertainty:0.05,
  trailerLengthUncertainty:0.03,trailerKingpinToFrontUncertainty:0.02,trailerWidthUncertainty:0.02,trailerAxleSpacingUncertainty:0.01,
  tractorSteeringTrackUncertainty:0.01,tractorFrontTrackUncertainty:0.01,tractorRearTrackUncertainty:0.01,
  trailerTrackUncertainty:0.02,tireLengthUncertainty:0.01,tireWidthUncertainty:0.01,
  cabOffsetUncertainty:0.02,cabFrontUncertainty:0.02,cabRearUncertainty:0.02,cabWidthUncertainty:0.02,
  tractorFrontOverhangUncertainty:0.02,tractorRearOverhangUncertainty:0.02,tractorBodyWidthUncertainty:0.02
 };
 let status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'preliminary',
  'a shared demo fallback must not be accepted as two independently measured tridem axle gaps');
 assert.ok(status.missingBounds.some(item=>item.parameter==='trailerAxleSpacing12'));
 assert.ok(status.missingBounds.some(item=>item.parameter==='trailerAxleSpacing23'));
 params.trailerAxleSpacing12=1.25;
 params.trailerAxleSpacing23=1.35;
 params.trailerAxleSpacing12Uncertainty=0.01;
 params.trailerAxleSpacing23Uncertainty=0.01;
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'positive-bounds-present');
 assert.equal(status.missingBounds.length,0);
 assert.equal(status.missingBounds.some(item=>item.parameter==='tractorSteeringTrack'),false);
 for(const key of ['tractorFrontOverhang','tractorRearOverhang','tractorBodyWidth']){
  const missingNominal={...params};
  delete missingNominal[key];
  const uncalibrated=physics.vehicleGeometryCalibrationStatus(missingNominal);
  assert.equal(uncalibrated.status,'preliminary',key);
  assert.ok(uncalibrated.missingBounds.some(item=>item.parameter===key),key);
 }
 delete params.trailerAxleSpacing12Uncertainty;
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='trailerAxleSpacing12Uncertainty'));
 params.trailerAxleSpacing12Uncertainty=0.01;
 params.trailerAxle1Track=2.8;
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='trailerAxle1TrackUncertainty'));
 params.trailerAxle1TrackUncertainty=0.02;
 params.mirrorOutboard=0.4;
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='mirrorOutboardUncertainty'));
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='mirrorLongitudinalUncertainty'));
 assert.ok(status.missingBounds.some(item=>item.uncertainty==='mirrorLengthUncertainty'));
 params.mirrorOutboardUncertainty=0.02;
 params.mirrorLongitudinalUncertainty=0.02;
 params.mirrorLengthUncertainty=0.02;
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'positive-bounds-present');

 const measuredEnvelope={
  name:'Measured frame bracket',anchor:'tractor-front-axle',
  longitudinalOffset:0,lateralOffset:0.2,length:0.4,width:0.2,
  headingOffsetDeg:0,uncertaintyMargin:0.03
 };
 params.auxiliaryEnvelopes=[measuredEnvelope];
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'positive-bounds-present');
 params.auxiliaryEnvelopes=[{...measuredEnvelope,uncertaintyMargin:0}];
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'preliminary');
 assert.ok(status.missingBounds.some(item=>item.parameter==='auxiliaryEnvelopes[0].uncertaintyMargin'));
 params.auxiliaryEnvelopes=[{...measuredEnvelope,zMin:0.5,zMax:1.0}];
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'preliminary');
 assert.ok(status.missingBounds.some(item=>item.parameter==='auxiliaryEnvelopes[0].verticalUncertaintyMargin'));
 params.auxiliaryEnvelopes=[{...measuredEnvelope,zMin:0.5,zMax:1.0,verticalUncertaintyMargin:0.02}];
 status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'positive-bounds-present');

 const invalidIndividualSpacing={...params,trailerAxleSpacing12:0.1};
 status=physics.vehicleGeometryCalibrationStatus(invalidIndividualSpacing);
 assert.equal(status.status,'preliminary');
 assert.ok(status.missingBounds.some(item=>
  item.parameter==='trailerAxleSpacing12'
 ));
});


test('tractor outer envelope uses configurable measured front, rear, and width dimensions',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  tractorFrontOverhang:6.1,tractorRearOverhang:1.6,tractorBodyWidth:2.8,
  footprintUncertainty:0.1
 };
 const polygon=physics.vehiclePolygons(q,p)[0];
 const xs=polygon.map(point=>point.x),ys=polygon.map(point=>point.y);
 near(Math.max(...xs),6.2);
 near(Math.min(...xs),-1.7);
 near(Math.max(...ys)-Math.min(...ys),3.0);
});

test('cab and mirror packaging validation follows the configured tractor outer envelope',()=>{
 const base={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontOverhang:6.0,tractorRearOverhang:1.5,tractorBodyWidth:2.8,
  cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25
 };
 const validMirror=physics.validateVehicleParams({
  ...base,mirrorOutboard:0.45,mirrorLongitudinal:5.5,mirrorLength:0.8
 });
 assert.deepEqual(validMirror,[]);
 const mirrorOutside=physics.validateVehicleParams({
  ...base,mirrorOutboard:0.45,mirrorLongitudinal:6.0,mirrorLength:0.8
 });
 assert.ok(mirrorOutside.some(message=>message.includes('mirrorLongitudinal/mirrorLength')));
 const cabOutside=physics.validateVehicleParams({...base,tractorFrontOverhang:3.0});
 assert.ok(cabOutside.some(message=>message.includes('Геометрия кабины выходит')));
 const cabTooWide=physics.validateVehicleParams({...base,tractorBodyWidth:2.2});
 assert.ok(cabTooWide.some(message=>message.includes('Геометрия кабины выходит')));
});

test('tractor outer envelope is used to classify wheels and auxiliary parts outside the chassis body',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontOverhang:4.0,tractorRearOverhang:1.0,tractorBodyWidth:2.3,
  cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25
 };
 const parts=physics.vehicleCollisionParts(q,p);
 const tractor=parts.find(part=>part.vehiclePart==='тягач');
 assert.ok(tractor.components.some(component=>component.name==='левое переднее колесо тягача'));
});


test('auxiliary envelopes require explicit local offsets and a positive combined uncertainty margin',()=>{
 const valid={
  name:'Measured bumper bracket',anchor:'tractor-front-axle',
  longitudinalOffset:1.2,lateralOffset:0.8,length:0.4,width:0.25,
  headingOffsetDeg:0,uncertaintyMargin:0.001
 };
 assert.deepEqual(physics.validateAuxiliaryEnvelopes([valid]),[]);
 const requiredFields=[
  ['longitudinalOffset','продольное смещение'],
  ['lateralOffset','поперечное смещение'],
  ['headingOffsetDeg','угловое смещение']
 ];
 for(const [key,message] of requiredFields){
  const missing={...valid};delete missing[key];
  assert.ok(physics.validateAuxiliaryEnvelopes([missing]).some(error=>error.includes(message)),key);
 }
 for(const margin of [undefined,0,0.0005,-0.01,1.01]){
  const candidate={...valid};
  if(margin===undefined)delete candidate.uncertaintyMargin;
  else candidate.uncertaintyMargin=margin;
  assert.ok(physics.validateAuxiliaryEnvelopes([candidate]).some(error=>error.includes('неопределённости')),String(margin));
 }
});

test('public trailer axle diagnostics rejects invalid kinematic inputs instead of returning NaN',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerAxleSpacing:1.3};
 const q={x:0,y:0,psi:0.2,psiT:0.05};
 const valid=physics.trailerAxleDiagnostics(q,0.7,0.18,p);
 assert.ok(Number.isFinite(valid.trailerYawRate));
 assert.ok(valid.axles.every(axle=>Number.isFinite(axle.lateralVelocity)));
 assert.equal(valid.spacingUncertaintyStatus,'incomplete');

 assert.throws(
  ()=>physics.trailerAxleDiagnostics(q,0.7,0.18,{...p,wheelbase:0}),
  /wheelbase: кинематический параметр/
 );
 assert.throws(
  ()=>physics.trailerAxleDiagnostics({...q,psi:NaN},0.7,0.18,p),
  /Состояние автопоезда/
 );
 assert.throws(
  ()=>physics.trailerAxleDiagnostics(q,NaN,0.18,p),
  /Скорость для диагностики/
 );
 assert.throws(
  ()=>physics.trailerAxleDiagnostics(q,0.7,Math.PI/2,p),
  /Угол рулевого воздействия/
 );
 assert.throws(
  ()=>physics.trailerAxleDiagnostics(q,0.7,0.18,{...p,trailerAxleSpacing12:0.2}),
  /Некорректные шаги осей/
 );
});



test('outer trailer wheel footprints include independent axle-spacing position bounds',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:0,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.1,trailerAxleSpacing23Uncertainty:0.05,
  tractorSteeringTrack:2.05,tractorFrontTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.11,tireLength:0.72,tireWidth:0.44,footprintUncertainty:0.03
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const wheels=physics.wheelFootprints(q,p,0);
 const find=(axleIndex)=>wheels.find(wheel=>
  wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===axleIndex&&wheel.side==='left'
 );
 const first=find(1),middle=find(2),third=find(3);
 assert.equal(first.axleSpacingUncertaintyBound,0.1);
 assert.equal(first.axleSpacingUncertaintyStatus,'bounded');
 assert.equal(middle.axleSpacingUncertaintyBound,0);
 assert.equal(middle.axleSpacingUncertaintyStatus,'reference-axis');
 assert.equal(third.axleSpacingUncertaintyBound,0.05);
 assert.equal(third.axleSpacingUncertaintyStatus,'bounded');
 const halfLength=(wheel)=>Math.max(...wheel.polygon.map(point=>point.x))-wheel.center.x;
 near(halfLength(first),0.36+0.03+0.1,1e-9);
 near(halfLength(middle),0.36+0.03,1e-9);
 near(halfLength(third),0.36+0.03+0.05,1e-9);
});

test('missing axle-spacing tolerance stays explicitly unbounded and invalid active tolerances are rejected',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:0,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6,
  tractorSteeringTrack:2.05,tractorFrontTrack:2.05,tractorRearTrack:2.05,
  trailerTrack:2.11,tireLength:0.72,tireWidth:0.44,footprintUncertainty:0.03
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const first=physics.wheelFootprints(q,p,0).find(wheel=>
  wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===1&&wheel.side==='left'
 );
 assert.equal(first.axleSpacingUncertaintyBound,null);
 assert.equal(first.axleSpacingUncertaintyStatus,'missing');
 assert.ok(physics.validateVehicleParams({...p,trailerAxleSpacing12Uncertainty:2.1})
  .some(message=>message.includes('trailerAxleSpacing12Uncertainty')));
 assert.ok(physics.validateVehicleParams({...p,trailerAxleSpacing12Uncertainty:0.6})
  .some(message=>message.includes('весь интервал')));
 const upperInterval={...p,trailerAxleSpacing12:4.9,trailerAxleSpacing12Uncertainty:0.2};
 assert.ok(physics.validateVehicleParams(upperInterval)
  .some(message=>message.includes('весь интервал')));
 const inactiveFallbackTolerance={...p,trailerAxleSpacingUncertainty:NaN};
 assert.deepEqual(physics.validateVehicleParams(inactiveFallbackTolerance),[]);
 assert.deepEqual(physics.trailerAxleSpacingUncertaintyInfo(inactiveFallbackTolerance).bounds,[null,null]);
});


test('axle-mounted auxiliary envelopes expand in both local axes for rotated anchors',()=>{
 const base={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:0,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.1,trailerAxleSpacing23Uncertainty:0.05,
  footprintUncertainty:0.03,
  auxiliaryEnvelopes:[{
   name:'brake chamber',anchor:'trailer-axle-1',
   length:0.6,width:0.3,longitudinalOffset:0,lateralOffset:0,
   headingOffsetDeg:90,uncertaintyMargin:0.01
  }]
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const bounded=physics.auxiliaryEnvelopePolygons(q,base)[0];
 const nominal=physics.auxiliaryEnvelopePolygons(q,{
  ...base,trailerAxleSpacing12Uncertainty:0,trailerAxleSpacing23Uncertainty:0
 })[0];
 const extent=(polygon,key)=>Math.max(...polygon.map(point=>point[key]))-
  Math.min(...polygon.map(point=>point[key]));
 assert.equal(bounded.anchorPositionUncertaintyBound,0.1);
 assert.equal(bounded.anchorPositionUncertaintyStatus,'bounded');
 assert.throws(()=>physics.auxiliaryEnvelopePolygons(q,{
  ...base,trailerAxleSpacing12Uncertainty:2.1
 }),/Некорректная геометрия дополнительных оболочек/);
 near(extent(bounded.polygon,'x')-extent(nominal.polygon,'x'),0.2,1e-9);
 near(extent(bounded.polygon,'y')-extent(nominal.polygon,'y'),0.2,1e-9);
});
 
test('vehicle parameter uncertainty bounds include tractor front overhang, rear overhang, and body width',()=>{
 const bounds=physics.vehicleParameterBoundsFromUncertainties({
  tractorFrontOverhang:5,tractorFrontOverhangUncertainty:0.2,
  tractorRearOverhang:1.2,tractorRearOverhangUncertainty:0.1,
  tractorBodyWidth:2.55,tractorBodyWidthUncertainty:0.05
 });
 near(bounds.tractorFrontOverhang.min,4.8);
 near(bounds.tractorFrontOverhang.max,5.2);
 near(bounds.tractorRearOverhang.min,1.1);
 near(bounds.tractorRearOverhang.max,1.3);
 near(bounds.tractorBodyWidth.min,2.5);
 near(bounds.tractorBodyWidth.max,2.6);
});

test('vehicle parameter bounds preserve hitch, kingpin, trailer front offset and independent tri-axle tolerances',()=>{
 const bounds=physics.vehicleParameterBoundsFromUncertainties({
  hitchOffset:0.575,hitchOffsetUncertainty:0.02,
  kingpinAxles:8,kingpinAxlesUncertainty:0.1,
  trailerKingpinToFront:1.5,trailerKingpinToFrontUncertainty:0.03,
  trailerAxleSpacing:1.3,
  trailerAxleSpacing12:0.8,trailerAxleSpacing12Uncertainty:0.02,
  trailerAxleSpacing23:1.6,trailerAxleSpacing23Uncertainty:0.04
 });
 near(bounds.hitchOffset.min,0.555);
 near(bounds.hitchOffset.max,0.595);
 near(bounds.kingpinAxles.min,7.9);
 near(bounds.kingpinAxles.max,8.1);
 near(bounds.trailerKingpinToFront.min,1.47);
 near(bounds.trailerKingpinToFront.max,1.53);
 near(bounds.trailerAxleSpacing12.min,0.78);
 near(bounds.trailerAxleSpacing12.max,0.82);
 near(bounds.trailerAxleSpacing23.min,1.56);
 near(bounds.trailerAxleSpacing23.max,1.64);
 assert.equal(Object.prototype.hasOwnProperty.call(bounds,'trailerAxleSpacing'),false,
  'measured individual 1–2 and 2–3 spacings must not be replaced by the common fallback');
});

test('zero nominal mirror projection uses a nonnegative one-sided uncertainty interval',()=>{
 const bounds=physics.vehicleParameterBoundsFromUncertainties({
  mirrorOutboard:0,mirrorOutboardUncertainty:0.15
 });
 assert.equal(bounds.mirrorOutboard.min,0);
 near(bounds.mirrorOutboard.max,0.15);
});

test('vehicle parameter uncertainty bounds ignore an unused common axle-spacing fallback',()=>{
 const bounds=physics.vehicleParameterBoundsFromUncertainties({
  trailerAxleSpacing:0,
  trailerAxleSpacingUncertainty:0.2,
  trailerAxleSpacing12:0.8,
  trailerAxleSpacing23:1.6
 });
 assert.equal(Object.prototype.hasOwnProperty.call(bounds,'trailerAxleSpacing'),false);
});


test('vehicle parameter bounds and tire-group validation ignore an unused common trailer fallback',()=>{
 const params={
  tireWidth:0.44,tireWidthUncertainty:0.02,
  trailerTireGroupWidthUncertainty:0.02,
  trailerAxle1TireGroupWidth:0.82,trailerAxle1TireGroupWidthUncertainty:0.02,
  trailerAxle2TireGroupWidth:0.84,trailerAxle2TireGroupWidthUncertainty:0.02,
  trailerAxle3TireCenterSpacing:0.60,trailerAxle3TireCenterSpacingUncertainty:0.02
 };
 const bounds=physics.vehicleParameterBoundsFromUncertainties(params);
 assert.equal(Object.prototype.hasOwnProperty.call(bounds,'trailerTireGroupWidth'),false);
 assert.deepEqual(physics.validateTireGroupWidthUncertainty(params),[]);
 const invalidInactive={...params,trailerTireGroupWidthUncertainty:-0.01};
 assert.match(physics.validateTireGroupWidthUncertainty(invalidInactive).join(' '),/конечным неотрицательным числом/);
});

test('vehicle parameter uncertainty bounds reject invalid or unmeasured active dimensions',()=>{
 assert.throws(()=>physics.vehicleParameterBoundsFromUncertainties({
  tractorFrontOverhang:5,tractorFrontOverhangUncertainty:-0.1
 }),/неотрицательным числом/);
 assert.throws(()=>physics.vehicleParameterBoundsFromUncertainties({
  trailerAxle1Track:0,trailerAxle1TrackUncertainty:0.1
 }),/положительное измеренное значение/);
 assert.throws(()=>physics.vehicleParameterBoundsFromUncertainties({
  tractorFrontOverhang:5,tractorFrontOverhangUncertainty:5
 }),/погрешность нельзя молча обрезать/);
});


test('wheel-clearance calibration requires measured positive bounds for tractor and each trailer axle track',()=>{
 const base={
  tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,
  tractorSteeringTrack:2.12
 };
 const uncalibrated=physics.wheelClearanceGeometryStatus(base,[{steer:0}]);
 assert.equal(uncalibrated.status,'incomplete');
 assert.ok(uncalibrated.errors.some(error=>error.includes('tractorFrontTrackUncertainty')));
 assert.ok(uncalibrated.errors.some(error=>error.includes('tractorRearTrackUncertainty')));
 assert.ok(uncalibrated.errors.some(error=>error.includes('trailerTrackUncertainty')));
 const calibrated={
  ...base,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerTrackUncertainty:0.03
 };
 const straight=physics.wheelClearanceGeometryStatus(calibrated,[{steer:0}]);
 assert.equal(straight.status,'bounded-operator-inputs',JSON.stringify(straight));
 assert.equal(straight.steeringGeometryRequired,false);
 const turning=physics.wheelClearanceGeometryStatus({
  ...calibrated,tractorSteeringTrackUncertainty:0.02
 },[{steer:0.2}]);
 assert.equal(turning.status,'bounded-operator-inputs',JSON.stringify(turning));
 assert.equal(turning.steeringGeometryRequired,true);
 const turningWithoutBound={...calibrated};
 delete turningWithoutBound.tractorSteeringTrackUncertainty;
 const unboundedTurn=physics.wheelClearanceGeometryStatus(turningWithoutBound,[{steer:0.2}]);
 assert.equal(unboundedTurn.status,'incomplete');
 assert.ok(unboundedTurn.errors.some(error=>error.includes('tractorSteeringTrackUncertainty')));
 const individual={
  ...calibrated,
  trailerAxle1Track:2.76,trailerAxle1TrackUncertainty:0.02,
  trailerAxle2Track:2.79,trailerAxle2TrackUncertainty:0.02,
  trailerAxle3Track:2.82,trailerAxle3TrackUncertainty:0.02
 };
 delete individual.trailerTrack;
 delete individual.trailerTrackUncertainty;
 const perAxle=physics.wheelClearanceGeometryStatus(individual,[{steer:0}]);
 assert.equal(perAxle.status,'bounded-operator-inputs',JSON.stringify(perAxle));
 const invalid={...calibrated,tractorFrontTrackUncertainty:2};
 const invalidStatus=physics.wheelClearanceGeometryStatus(invalid,[{steer:0}]);
 assert.equal(invalidStatus.status,'incomplete');
 assert.ok(invalidStatus.errors.some(error=>error.includes('tractorFrontTrackUncertainty')));
});


test('obstacle-clearance geometry requires bounded tractor, fifth-wheel, kingpin and trailer envelope measurements',()=>{
 const calibrated={
  wheelbase:3.8,wheelbaseUncertainty:0.03,
  hitchOffset:0.58,hitchOffsetUncertainty:0.02,
  kingpinAxles:6.2,kingpinAxlesUncertainty:0.05,
  trailerKingpinToFront:1.5,trailerKingpinToFrontUncertainty:0.03,
  trailerLength:13.6,trailerLengthUncertainty:0.05,
  trailerWidth:2.55,trailerWidthUncertainty:0.02,
  trailerAxleSpacing:1.31,trailerAxleSpacing12:1.25,trailerAxleSpacing23:1.35,
  trailerAxleSpacing12Uncertainty:0.01,trailerAxleSpacing23Uncertainty:0.01,
  trailerAxleSpacingUncertainty:0.02,
  tractorFrontOverhang:5.1,tractorFrontOverhangUncertainty:0.05,
  tractorRearOverhang:1.2,tractorRearOverhangUncertainty:0.05,
  tractorBodyWidth:2.55,tractorBodyWidthUncertainty:0.03,
  cabOffset:0.35,cabOffsetUncertainty:0.02,
  cabFront:1.35,cabFrontUncertainty:0.03,
  cabRear:1.05,cabRearUncertainty:0.03,
  cabWidth:2.5,cabWidthUncertainty:0.02,
  tireLength:0.72,tireLengthUncertainty:0.02,
  tireWidth:0.44,tireWidthUncertainty:0.02,
  tractorRearTireGroupWidth:0.82,tractorRearTireGroupWidthUncertainty:0.02,
  trailerTireGroupWidth:0.82,trailerTireGroupWidthUncertainty:0.02,
  mirrorOutboard:0.35,mirrorOutboardUncertainty:0.02,
  mirrorLongitudinal:3.0,mirrorLongitudinalUncertainty:0.02,
  mirrorLength:0.8,mirrorLengthUncertainty:0.02,
  cabMountHorizontalMotion:{
   longitudinal:{min:-0.02,max:0.02,uncertainty:0.005},
   lateral:{min:-0.02,max:0.02,uncertainty:0.005},
   headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
  },
  mirrorHorizontalDeflection:{
   left:{
    longitudinal:{min:-0.01,max:0.01,uncertainty:0.003},
    lateral:{min:-0.02,max:0.02,uncertainty:0.004},
    headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
   },
   right:{
    longitudinal:{min:-0.01,max:0.01,uncertainty:0.003},
    lateral:{min:-0.02,max:0.02,uncertainty:0.004},
    headingDeg:{min:-0.5,max:0.5,uncertainty:0.1}
   }
  },
  vehicleFootprintUncertainty:0.05,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.02,
  tractorRearTrack:2.05,tractorRearTrackUncertainty:0.02,
  trailerTrack:2.70,trailerTrackUncertainty:0.03,
  tractorSteeringTrack:2.12,tractorSteeringTrackUncertainty:0.02
 };
 const straight=physics.obstacleClearanceGeometryStatus(calibrated,[{steer:0}]);
 assert.equal(straight.status,'bounded-operator-inputs',JSON.stringify(straight));
 assert.equal(straight.measurementProvenanceVerified,false);
 const missingHitch={...calibrated};delete missingHitch.hitchOffsetUncertainty;
 const hitchStatus=physics.obstacleClearanceGeometryStatus(missingHitch,[{steer:0}]);
 assert.equal(hitchStatus.status,'incomplete');
 assert.match(hitchStatus.errors.join(' '),/hitchOffset/);
 const missingKingpin={...calibrated};delete missingKingpin.kingpinAxlesUncertainty;
 const kingpinStatus=physics.obstacleClearanceGeometryStatus(missingKingpin,[{steer:0}]);
 assert.equal(kingpinStatus.status,'incomplete');
 assert.match(kingpinStatus.errors.join(' '),/kingpinAxles/);
 const missingAxleSpacing={...calibrated};delete missingAxleSpacing.trailerAxleSpacing12Uncertainty;
 const spacingStatus=physics.obstacleClearanceGeometryStatus(missingAxleSpacing,[{steer:0}]);
 assert.equal(spacingStatus.status,'incomplete');
 assert.match(spacingStatus.errors.join(' '),/trailerAxleSpacing12/);
 const missingBodyBound={...calibrated};delete missingBodyBound.tractorBodyWidthUncertainty;
 const bodyStatus=physics.obstacleClearanceGeometryStatus(missingBodyBound,[{steer:0}]);
 assert.equal(bodyStatus.status,'incomplete');
 assert.match(bodyStatus.errors.join(' '),/tractorBodyWidth/);
 const missingRearDual={...calibrated};
 delete missingRearDual.tractorRearTireGroupWidth;
 delete missingRearDual.tractorRearTireGroupWidthUncertainty;
 const rearDualStatus=physics.obstacleClearanceGeometryStatus(missingRearDual,[{steer:0}]);
 assert.equal(rearDualStatus.status,'incomplete');
 assert.match(rearDualStatus.errors.join(' '),/Сдвоенная группа задней оси тягача/);
 const missingTrailerDual={...calibrated};
 delete missingTrailerDual.trailerTireGroupWidth;
 delete missingTrailerDual.trailerTireGroupWidthUncertainty;
 const trailerDualStatus=physics.obstacleClearanceGeometryStatus(missingTrailerDual,[{steer:0}]);
 assert.equal(trailerDualStatus.status,'incomplete');
 assert.match(trailerDualStatus.errors.join(' '),/Сдвоенная группа шин 1-й оси полуприцепа/);
 const missingMirror={...calibrated};
 delete missingMirror.mirrorOutboard;
 delete missingMirror.mirrorOutboardUncertainty;
 const mirrorStatus=physics.obstacleClearanceGeometryStatus(missingMirror,[{steer:0}]);
 assert.equal(mirrorStatus.status,'incomplete');
 assert.match(mirrorStatus.errors.join(' '),/mirrorOutboard/);
 const missingCabMotion={...calibrated};
 delete missingCabMotion.cabMountHorizontalMotion;
 const cabMotionStatus=physics.obstacleClearanceGeometryStatus(missingCabMotion,[{steer:0}]);
 assert.equal(cabMotionStatus.status,'incomplete');
 assert.match(cabMotionStatus.errors.join(' '),/cabMountHorizontalMotion/);
 const missingMirrorMotion={...calibrated};
 delete missingMirrorMotion.mirrorHorizontalDeflection;
 const mirrorMotionStatus=physics.obstacleClearanceGeometryStatus(missingMirrorMotion,[{steer:0}]);
 assert.equal(mirrorMotionStatus.status,'incomplete');
 assert.match(mirrorMotionStatus.errors.join(' '),/mirrorHorizontalDeflection/);
 const individualTrailerGroups={
  ...calibrated,
  trailerAxle1TireGroupWidth:0.82,trailerAxle1TireGroupWidthUncertainty:0.02,
  trailerAxle2TireGroupWidth:0.84,trailerAxle2TireGroupWidthUncertainty:0.02,
  trailerAxle3TireCenterSpacing:0.60,trailerAxle3TireCenterSpacingUncertainty:0.02
 };
 delete individualTrailerGroups.trailerTireGroupWidthUncertainty;
 const individualGroupStatus=physics.obstacleClearanceGeometryStatus(individualTrailerGroups,[{steer:0}]);
 assert.equal(individualGroupStatus.status,'bounded-operator-inputs',JSON.stringify(individualGroupStatus));
 const turning=physics.obstacleClearanceGeometryStatus({
  ...calibrated,tractorSteeringTrack:2.12,tractorSteeringTrackUncertainty:0.02
 },[{steer:0.2}]);
 assert.equal(turning.status,'bounded-operator-inputs',JSON.stringify(turning));
 const unboundedTurning={...calibrated,tractorSteeringTrack:2.12};
 delete unboundedTurning.tractorSteeringTrackUncertainty;
 const turningStatus=physics.obstacleClearanceGeometryStatus(unboundedTurning,[{steer:0.2}]);
 assert.equal(turningStatus.status,'incomplete');
 assert.match(turningStatus.errors.join(' '),/tractorSteeringTrackUncertainty/);
});

test('front-wheel Ackermann headings preserve the requested bicycle turn radius',()=>{
 const p={wheelbase:3.8,tractorSteeringTrack:2.05};
 const steer=0.24;
 const angles=physics.frontWheelSteerAngles(steer,p);
 const centerRadius=p.wheelbase/Math.tan(steer);
 const halfTrack=p.tractorSteeringTrack/2;
 assert.ok(angles.left>angles.right&&angles.right>0,
  'left wheel must be the inner wheel on a positive/left turn');
 near(p.wheelbase/Math.tan(angles.left),centerRadius-halfTrack);
 near(p.wheelbase/Math.tan(angles.right),centerRadius+halfTrack);
 const negative=physics.frontWheelSteerAngles(-steer,p);
 near(negative.left,-angles.right);
 near(negative.right,-angles.left);
});

test('straight steering does not require steering-pivot track, but a turn does',()=>{
 assert.deepEqual(physics.frontWheelSteerAngles(0,{wheelbase:3.8}),{left:0,right:0});
 assert.throws(
  ()=>physics.frontWheelSteerAngles(0.1,{wheelbase:3.8}),
  /измеренное tractorSteeringTrack/
 );
});

test('Ackermann conversion rejects a turn radius that collapses inside half the steering track',()=>{
 const p={wheelbase:3.8,tractorSteeringTrack:2.05};
 const impossibleSteer=Math.atan(p.wheelbase/(p.tractorSteeringTrack/2));
 assert.throws(
  ()=>physics.frontWheelSteerAngles(impossibleSteer,p),
  /Радиус поворота слишком мал/
 );
});


test('bounded suspension envelope contains sampled feasible rigid-plane poses across support-geometry bounds',()=>{
 let seed=0x51a7c3d9;
 const random=()=>{
  seed=(Math.imul(seed,1664525)+1013904223)>>>0;
  return seed/0x100000000;
 };
 const signed=bound=>(random()*2-1)*bound;
 const point=(compression,rebound,uncertainty)=>({compression,rebound,uncertainty});
 const axle=(left,right)=>({left,right});
 const suspensionTravel={
  tractor:{
   front:axle(point(0.12,0.16,0.01),point(0.14,0.13,0.008)),
   rear:axle(point(0.13,0.15,0.009),point(0.11,0.17,0.01))
  },
  trailer:{
   // This sampled rigid-plane property test uses bounded travel intervals
   // inside the linearized small-slope domain; separate tests reject wider
   // independent support intervals that exceed the configured slope limit.
   axle1:axle(point(0.04,0.04,0.005),point(0.04,0.04,0.005)),
   axle2:axle(point(0.04,0.04,0.005),point(0.04,0.04,0.005)),
   axle3:axle(point(0.04,0.04,0.005),point(0.04,0.04,0.005))
  }
 };
 const p={
  wheelbase:3.8,wheelbaseUncertainty:0.03,
  hitchOffset:0.575,hitchOffsetUncertainty:0.02,
  kingpinAxles:8,kingpinAxlesUncertainty:0.03,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:1.3,trailerAxleSpacing12Uncertainty:0.03,
  trailerAxleSpacing23:1.45,trailerAxleSpacing23Uncertainty:0.04,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.03,
  tractorRearTrack:2.04,tractorRearTrackUncertainty:0.025,
  trailerAxle1Track:2.11,trailerAxle1TrackUncertainty:0.025,
  trailerAxle2Track:2.10,trailerAxle2TrackUncertainty:0.02,
  trailerAxle3Track:2.12,trailerAxle3TrackUncertainty:0.03,
  cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  footprintUncertainty:0.02,
  suspensionTravel
 };
 const q={x:4.2,y:-3.1,psi:0.37,psiT:-0.22};
 assert.deepEqual(physics.validateSuspensionTravel(suspensionTravel,p),[]);
 const bodyPolygons=physics.vehiclePolygons(q,p);
 // Cab and mirrors have independent mounts; this rigid-plane property test
 // intentionally covers only the chassis and the trailer body.
 const tractorPolygons=[{name:'tractor chassis',polygon:bodyPolygons[0]}];
 for(const vehiclePart of ['tractor','trailer']){
  const envelopes=vehiclePart==='tractor'?tractorPolygons:[{name:'trailer body',polygon:bodyPolygons[2]}];
  const origin=vehiclePart==='tractor'?q:physics.axlePoint(q,p);
  const heading=vehiclePart==='tractor'?q.psi:q.psiT;
  const c=Math.cos(heading),s=Math.sin(heading);
  for(let sample=0;sample<160;sample++){
   let supports;
   let xCenter;
   if(vehiclePart==='tractor'){
    const wheelbase=p.wheelbase+signed(p.wheelbaseUncertainty);
    const frontTrack=p.tractorFrontTrack+signed(p.tractorFrontTrackUncertainty);
    const rearTrack=p.tractorRearTrack+signed(p.tractorRearTrackUncertainty);
    supports=[
     {key:'front',x:wheelbase,track:frontTrack},
     {key:'rear',x:0,track:rearTrack}
    ];
   }else{
    const spacing12=p.trailerAxleSpacing12+signed(p.trailerAxleSpacing12Uncertainty);
    const spacing23=p.trailerAxleSpacing23+signed(p.trailerAxleSpacing23Uncertainty);
    supports=[
     {key:'axle1',x:spacing12,track:p.trailerAxle1Track+signed(p.trailerAxle1TrackUncertainty)},
     {key:'axle2',x:0,track:p.trailerAxle2Track+signed(p.trailerAxle2TrackUncertainty)},
     {key:'axle3',x:-spacing23,track:p.trailerAxle3Track+signed(p.trailerAxle3TrackUncertainty)}
    ];
   }
   xCenter=supports.reduce((sum,support)=>sum+support.x,0)/supports.length;
   const heave=signed(0.012);
   const pitch=signed(0.006);
   const roll=signed(0.012);
   for(const support of supports){
    for(const side of ['left','right']){
     const y=(side==='left'?1:-1)*support.track/2;
     const displacement=heave+pitch*(support.x-xCenter)+roll*y;
     const limit=suspensionTravel[vehiclePart][support.key][side];
     assert.ok(displacement>=-(limit.compression+limit.uncertainty)-1e-12,
      vehiclePart+' support '+support.key+'.'+side+' sampled below its declared compression interval');
     assert.ok(displacement<=limit.rebound+limit.uncertainty+1e-12,
      vehiclePart+' support '+support.key+'.'+side+' sampled above its declared rebound interval');
    }
   }
   for(const envelope of envelopes){
    const range=physics.suspensionTravelDisplacementRange(envelope.polygon,q,p,vehiclePart);
    assert.equal(range.status,'bounded-rigid-plane-support-envelope',envelope.name);
    for(const worldPoint of envelope.polygon){
     const dx=worldPoint.x-origin.x,dy=worldPoint.y-origin.y;
     const localX=dx*c+dy*s;
     const localY=-dx*s+dy*c;
     const displacement=heave+pitch*(localX-xCenter)+roll*localY;
     assert.ok(displacement>=range.min-1e-10&&displacement<=range.max+1e-10,
      vehiclePart+' '+envelope.name+' corner displacement escaped the calculated suspension envelope');
    }
   }
  }
 }
});

function horizontalMotionAxis(min,max,uncertainty=0.005){
 return {min,max,uncertainty};
}
function cabHorizontalMotionConfig(){
 return {
  longitudinal:horizontalMotionAxis(-0.02,0.03),
  lateral:horizontalMotionAxis(-0.015,0.02),
  headingDeg:horizontalMotionAxis(-0.8,1.1,0.1)
 };
}
function mirrorHorizontalMotionConfig(longitudinal,lateral,headingDeg){
 return {longitudinal,lateral,headingDeg};
}

test('continuous horizontal rigid-component envelope contains sampled translations and yaw rotations',()=>{
 const origin={x:3.2,y:-1.4};
 const heading=0.37;
 const c=Math.cos(heading),s=Math.sin(heading);
 const toWorld=(x,y)=>({x:origin.x+x*c-y*s,y:origin.y+x*s+y*c});
 const localPolygon=[{x:1.1,y:0.7},{x:-0.9,y:0.7},{x:-0.9,y:-0.6},{x:1.1,y:-0.6}];
 const polygon=localPolygon.map(point=>toWorld(point.x,point.y));
 const config={
  longitudinal:horizontalMotionAxis(-0.03,0.04,0.006),
  lateral:horizontalMotionAxis(-0.02,0.025,0.004),
  headingDeg:horizontalMotionAxis(-1.2,1.7,0.15)
 };
 const result=physics.horizontalMotionEnvelope(polygon,origin,heading,config,'test component');
 assert.equal(result.status,'bounded-rigid-component-motion-envelope');
 assert.equal(result.model,'continuous-yaw-extrema-local-axis-aligned-bound');
 const envelopeLocal=result.polygon.map(point=>{
  const dx=point.x-origin.x,dy=point.y-origin.y;
  return {x:dx*c+dy*s,y:-dx*s+dy*c};
 });
 const bounds={
  minX:Math.min(...envelopeLocal.map(point=>point.x)),
  maxX:Math.max(...envelopeLocal.map(point=>point.x)),
  minY:Math.min(...envelopeLocal.map(point=>point.y)),
  maxY:Math.max(...envelopeLocal.map(point=>point.y))
 };
 const angleMin=(config.headingDeg.min-config.headingDeg.uncertainty)*Math.PI/180;
 const angleMax=(config.headingDeg.max+config.headingDeg.uncertainty)*Math.PI/180;
 const dxValues=[config.longitudinal.min-config.longitudinal.uncertainty,config.longitudinal.max+config.longitudinal.uncertainty];
 const dyValues=[config.lateral.min-config.lateral.uncertainty,config.lateral.max+config.lateral.uncertainty];
 for(let step=0;step<=400;step++){
  const angle=angleMin+(angleMax-angleMin)*step/400;
  const ca=Math.cos(angle),sa=Math.sin(angle);
  for(const point of localPolygon){
   const rotated={x:point.x*ca-point.y*sa,y:point.x*sa+point.y*ca};
   for(const dx of dxValues)for(const dy of dyValues){
    const x=rotated.x+dx,y=rotated.y+dy;
    assert.ok(x>=bounds.minX-1e-10&&x<=bounds.maxX+1e-10,
     'sampled longitudinal vertex escaped the continuous-yaw envelope');
    assert.ok(y>=bounds.minY-1e-10&&y<=bounds.maxY+1e-10,
     'sampled lateral vertex escaped the continuous-yaw envelope');
   }
  }
 }
});

test('cab and left/right mirrors use independent composed horizontal motion bounds',()=>{
 const q={x:0,y:0,psi:0.31,psiT:-0.12};
 const cabMotion=cabHorizontalMotionConfig();
 const mirrorMotion={
  left:mirrorHorizontalMotionConfig(
   horizontalMotionAxis(-0.01,0.02,0.003),
   horizontalMotionAxis(-0.03,0.01,0.004),
   horizontalMotionAxis(-1.5,0.5,0.1)
  ),
  right:mirrorHorizontalMotionConfig(
   horizontalMotionAxis(-0.02,0.01,0.003),
   horizontalMotionAxis(-0.01,0.04,0.004),
   horizontalMotionAxis(-0.4,1.2,0.1)
  )
 };
 const p={
  ...suspensionGeometryParams,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  cabMountHorizontalMotion:cabMotion,
  mirrorHorizontalDeflection:mirrorMotion
 };
 const parts=physics.vehicleCollisionParts(q,p,0,true);
 const cab=parts[1].components.find(component=>component.name==='кабина');
 const mirrors=parts[1].components.filter(component=>component.name.includes('зеркало'));
 const nominalCab=physics.vehiclePolygons(q,p)[1];
 assert.equal(cab.horizontalMotionStatus,'bounded-rigid-component-motion-envelope');
 assert.equal(mirrors.length,2);
 assert.ok(mirrors.every(mirror=>mirror.horizontalMotionStatus==='bounded-composed-cab-and-mirror-motion-envelope'));
 const width=polygon=>{
  const c=Math.cos(q.psi),s=Math.sin(q.psi);
  const lateral=polygon.map(point=>-point.x*s+point.y*c);
  return Math.max(...lateral)-Math.min(...lateral);
 };
 assert.ok(width(cab.polygon)>width(nominalCab));
 assert.notDeepEqual(mirrors[0].polygon,mirrors[1].polygon,
  'left and right mirror mount intervals must remain independent');
});

test('horizontal cab and mirror motion bounds are validated and missing bounds remain unassessed',()=>{
 const cab=cabHorizontalMotionConfig();
 assert.deepEqual(physics.validateCabMirrorHorizontalMotion({cabMountHorizontalMotion:cab}),[]);
 const invalid={...cab,headingDeg:horizontalMotionAxis(4,-4,0.1)};
 assert.ok(physics.validateCabMirrorHorizontalMotion({cabMountHorizontalMotion:invalid})
  .some(error=>error.includes('headingDeg')));
 const incompleteMirrors={
  cabMountHorizontalMotion:cab,
  mirrorHorizontalDeflection:{left:cab}
 };
 assert.ok(physics.validateCabMirrorHorizontalMotion(incompleteMirrors)
  .some(error=>error.includes('mirrorHorizontalDeflection.right')));
 const q={x:0,y:0,psi:0,psiT:0};
 const p={...suspensionGeometryParams,mirrorOutboard:0.45,mirrorLongitudinal:3,mirrorLength:0.8};
 const parts=physics.vehicleCollisionParts(q,p,0,true);
 const cabPart=parts[1].components.find(component=>component.name==='кабина');
 const mirrors=parts[1].components.filter(component=>component.name.includes('зеркало'));
 assert.equal(cabPart.horizontalMotionStatus,'not-assessed');
 assert.ok(mirrors.every(mirror=>mirror.horizontalMotionStatus==='not-assessed'));
 const calibration=physics.vehicleGeometryCalibrationStatus(p);
 assert.ok(calibration.missingBounds.some(item=>item.parameter==='cabMountHorizontalMotion'));
 assert.ok(calibration.missingBounds.some(item=>item.parameter==='mirrorHorizontalDeflection'));
});

test('composed mirror-local then cab-mount envelopes contain nested rigid transforms',()=>{
 const q={x:0.4,y:-0.7,psi:0.31,psiT:-0.12};
 const cabOffset=2.1,cabWidth=2.25,outboard=0.45,mirrorLongitudinal=3.0,mirrorLength=0.8;
 const cabMotion=cabHorizontalMotionConfig();
 const mirrorMotion=mirrorHorizontalMotionConfig(
  horizontalMotionAxis(-0.01,0.02,0.003),
  horizontalMotionAxis(-0.03,0.01,0.004),
  horizontalMotionAxis(-1.5,0.5,0.1)
 );
 const p={
  ...suspensionGeometryParams,cabOffset,cabWidth,mirrorOutboard:outboard,
  mirrorLongitudinal,mirrorLength,
  cabMountHorizontalMotion:cabMotion,
  mirrorHorizontalDeflection:{left:mirrorMotion,right:mirrorMotion}
 };
 const envelope=physics.mirrorPolygons(q,p)[0].polygon;
 const c=Math.cos(q.psi),s=Math.sin(q.psi);
 const cabReference={x:q.x+cabOffset*c,y:q.y+cabOffset*s};
 const envelopeLocal=envelope.map(point=>{
  const dx=point.x-cabReference.x,dy=point.y-cabReference.y;
  return {x:dx*c+dy*s,y:-dx*s+dy*c};
 });
 const bounds={
  minX:Math.min(...envelopeLocal.map(point=>point.x)),
  maxX:Math.max(...envelopeLocal.map(point=>point.x)),
  minY:Math.min(...envelopeLocal.map(point=>point.y)),
  maxY:Math.max(...envelopeLocal.map(point=>point.y))
 };
 const mirrorCenter={x:mirrorLongitudinal-cabOffset,y:cabWidth/2+outboard/2};
 const basePolygon=[
  {x:mirrorCenter.x+mirrorLength/2,y:mirrorCenter.y+outboard/2},
  {x:mirrorCenter.x-mirrorLength/2,y:mirrorCenter.y+outboard/2},
  {x:mirrorCenter.x-mirrorLength/2,y:mirrorCenter.y-outboard/2},
  {x:mirrorCenter.x+mirrorLength/2,y:mirrorCenter.y-outboard/2}
 ];
 const interval=(config,key)=>[
  config[key].min-config[key].uncertainty,
  config[key].max+config[key].uncertainty
 ];
 const cabDx=interval(cabMotion,'longitudinal'),cabDy=interval(cabMotion,'lateral');
 const mirrorDx=interval(mirrorMotion,'longitudinal'),mirrorDy=interval(mirrorMotion,'lateral');
 const cabAngle=interval(cabMotion,'headingDeg').map(value=>value*Math.PI/180);
 const mirrorAngle=interval(mirrorMotion,'headingDeg').map(value=>value*Math.PI/180);
 for(let ci=0;ci<=10;ci++){
  const thetaCab=cabAngle[0]+(cabAngle[1]-cabAngle[0])*ci/10;
  const cc=Math.cos(thetaCab),cs=Math.sin(thetaCab);
  for(let mi=0;mi<=10;mi++){
   const thetaMirror=mirrorAngle[0]+(mirrorAngle[1]-mirrorAngle[0])*mi/10;
   const mc=Math.cos(thetaMirror),ms=Math.sin(thetaMirror);
   for(const dcx of cabDx)for(const dcy of cabDy)
    for(const dmx of mirrorDx)for(const dmy of mirrorDy)
     for(const point of basePolygon){
      const rx=point.x-mirrorCenter.x,ry=point.y-mirrorCenter.y;
      const mirrorX=mirrorCenter.x+dmx+rx*mc-ry*ms;
      const mirrorY=mirrorCenter.y+dmy+rx*ms+ry*mc;
      const x=dcx+mirrorX*cc-mirrorY*cs;
      const y=dcy+mirrorX*cs+mirrorY*cc;
      assert.ok(x>=bounds.minX-1e-9&&x<=bounds.maxX+1e-9,
       'nested longitudinal mirror/cab transform escaped the envelope');
      assert.ok(y>=bounds.minY-1e-9&&y<=bounds.maxY+1e-9,
       'nested lateral mirror/cab transform escaped the envelope');
     }
  }
 }
});

test('trailer wheel diagnostics withhold kinematic estimates and side classification when route controls are missing',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const stepDistance=0.5,steer=0.18;
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer,stepDistance:0};
 const end=physics.rk4(start,0.7,steer,stepDistance/0.7,p);
 const missingGear=physics.trailerWheelTrajectoryDiagnostics([
  start,{...end,gear:undefined,steer,stepDistance}
 ],p);
 assert.equal(missingGear.segmentsMissingControlMetadata,1);
 assert.equal(missingGear.segments[0].integrationStatus,'control-metadata-missing');
 assert.deepEqual(missingGear.segments[0].missingControlFields,['gear']);
 assert.equal(missingGear.segments[0].controlMetadataComplete,false);
 assert.equal(missingGear.segments[0].gear,null);
 assert.equal(missingGear.segments[0].gearChanged,null);
 assert.equal(missingGear.segments[0].axles[0].innerSide,null);
 assert.equal(missingGear.segmentsWithoutKinematicEstimate,1);
 assert.equal(missingGear.axles[0].center.integratedTravelEstimate,null);
 assert.ok(missingGear.axles[0].center.sampledTravel>0);

 const missingSteer=physics.trailerWheelTrajectoryDiagnostics([
  start,{...end,gear:1,steer:undefined,stepDistance}
 ],p);
 assert.equal(missingSteer.segmentsMissingControlMetadata,1);
 assert.equal(missingSteer.segments[0].integrationStatus,'control-metadata-missing');
 assert.deepEqual(missingSteer.segments[0].missingControlFields,['steer']);
 assert.notEqual(missingSteer.segments[0].turnDirection,'straight');
 assert.equal(
  missingSteer.segments[0].axles[0].innerSide,
  missingSteer.segments[0].turnDirection==='left'?'left':'right'
 );
 assert.equal(missingSteer.axles[0].center.integratedTravelEstimate,null);
});

test('per-tire diagnostics never assume forward gear and require steering for front tire orientation',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,tractorSteeringTrack:2.05};
 const stepDistance=0.5,steer=0.18;
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer,stepDistance:0};
 const end=physics.rk4(start,0.7,steer,stepDistance/0.7,p);
 const missingGear=physics.wheelTireTrajectoryDiagnostics([
  start,{...end,gear:undefined,steer,stepDistance}
 ],p);
 assert.equal(missingGear.segmentsMissingControlMetadata,1);
 assert.equal(missingGear.segmentDiagnostics[0].integrationStatus,'control-metadata-missing');
 assert.deepEqual(missingGear.segmentDiagnostics[0].missingControlFields,['gear']);
 assert.equal(missingGear.integratedTravelComplete,false);
 assert.equal(missingGear.segmentsWithoutKinematicEstimate,1);
 assert.ok(missingGear.tires.every(tire=>tire.integratedTravelEstimate===null));
 assert.ok(missingGear.tires.every(tire=>tire.points[1].gear===null));
 assert.ok(missingGear.tires.every(tire=>tire.sampledTravel>0));

 assert.throws(()=>physics.wheelTireTrajectoryDiagnostics([
  start,{...end,gear:1,steer:undefined,stepDistance}
 ],p),/Угол руля .* не подтверждён/);
});


test('three-axle scrub exposure treats explicit unknown control flags as missing even when stale numeric values are present',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,gearKnown:false,steerKnown:false,stepDistance:0};
 const end=physics.rk4(start,0.7,0.18,0.5/0.7,p);
 const result=physics.trailerAxleScrubExposure([
  start,{...end,gear:1,steer:0.18,gearKnown:false,steerKnown:false,stepDistance:0.5}
 ],p,0.7);
 assert.equal(result.segmentsMissingControlMetadata,1);
 assert.equal(result.segmentsWithoutKinematicEstimate,1);
 assert.equal(result.integratedExposureComplete,false);
 assert.equal(result.totalAbsoluteLateralTravel,null);
 assert.deepEqual(result.segmentDiagnostics[0].missingControlFields,['gear','steer']);
});

test('trailer wheel diagnostics respects gearKnown and steerKnown flags even when values are present',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0};
 const end=physics.rk4(start,0.7,0.18,0.5/0.7,p);
 const unknownGear=physics.trailerWheelTrajectoryDiagnostics([
  start,{...end,gear:1,steer:0.18,gearKnown:false,stepDistance:0.5}
 ],p);
 assert.deepEqual(unknownGear.segments[0].missingControlFields,['gear']);
 assert.equal(unknownGear.segments[0].gear,null);
 assert.equal(unknownGear.segments[0].axles[0].innerSide,null);
 assert.equal(unknownGear.segments[0].integrationStatus,'control-metadata-missing');
 assert.equal(unknownGear.axles[0].center.integratedTravelEstimate,null);

 const unknownSteer=physics.trailerWheelTrajectoryDiagnostics([
  start,{...end,gear:1,steer:0.18,steerKnown:false,stepDistance:0.5}
 ],p);
 assert.deepEqual(unknownSteer.segments[0].missingControlFields,['steer']);
 assert.equal(unknownSteer.segments[0].integrationStatus,'control-metadata-missing');
 assert.equal(unknownSteer.axles[0].center.integratedTravelEstimate,null);
});

test('per-tire diagnostics rejects unknown steering and withholds integration for gear marked unknown',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.11
 };
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0};
 const end=physics.rk4(start,0.7,0.18,0.5/0.7,p);
 const unknownGear=physics.wheelTireTrajectoryDiagnostics([
  start,{...end,gear:1,steer:0.18,gearKnown:false,stepDistance:0.5}
 ],p);
 assert.equal(unknownGear.segmentsMissingControlMetadata,1);
 assert.deepEqual(unknownGear.segmentDiagnostics[0].missingControlFields,['gear']);
 assert.equal(unknownGear.integratedTravelComplete,false);
 assert.ok(unknownGear.tires.every(tire=>tire.integratedTravelEstimate===null));
 assert.ok(unknownGear.tires.every(tire=>tire.points[1].gear===null));

 assert.throws(()=>physics.wheelTireTrajectoryDiagnostics([
  {...start,steerKnown:false},{...end,gear:1,steer:0.18,stepDistance:0.5}
 ],p),/не подтверждён/);
});

test('wheel footprint helper does not silently use zero steering when the state marks steering unknown',()=>{
 const p={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3};
 assert.throws(()=>physics.wheelFootprints({
  x:0,y:0,psi:0,psiT:0,steer:0,steerKnown:false
 },p),/явно задан и подтверждён/);
});

 
test('vehicle collision parts use a circumscribed front-tire envelope when steering is unknown',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontOverhang:4.0,tractorRearOverhang:1.0,tractorBodyWidth:2.3,
  tractorFrontTrack:2.05,tractorSteeringTrack:2.05,tireLength:0.72,tireWidth:0.44
 };
 const unknown={x:0,y:0,psi:0,psiT:0,steer:0,steerKnown:false};
 const groups=physics.vehicleCollisionParts(unknown,p);
 assert.equal(groups[0].steeringOrientationStatus,'unknown-circumscribed-envelope');
 const front=groups[0].components.find(component=>component.name==='левое переднее колесо тягача');
 assert.ok(front);
 assert.equal(front.steeringOrientationKnown,false);
 assert.equal(front.steeringOrientationModel,'orientation-independent-circumscribed-envelope');
 assert.equal(front.polygon.length,16);
 const radius=Math.max(...front.polygon.map(point=>Math.hypot(point.x-front.center.x,point.y-front.center.y)));
 const source=physics.wheelFootprints({...unknown,steerKnown:true},p,0)
  .find(wheel=>wheel.name==='левое переднее колесо тягача');
 const sourceRadius=Math.max(...source.polygon.map(point=>Math.hypot(point.x-source.center.x,point.y-source.center.y)));
 assert.ok(radius>=sourceRadius/Math.cos(Math.PI/16)-1e-9);
 const confirmed=physics.vehicleCollisionParts({...unknown,steerKnown:true},p);
 assert.equal(confirmed[0].steeringOrientationStatus,'confirmed-state-steering');
 const explicit=physics.vehicleCollisionParts(unknown,p,0.2);
 assert.equal(explicit[0].steeringOrientationStatus,'explicit-steering-override');
});


test('trailer equivalent-axle no-slip invariant holds across articulation, steering, speed and geometry bounds',()=>{
 const geometryCases=[
  {wheelbase:3.4,hitchOffset:0.45,kingpinAxles:6.5},
  {wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8},
  {wheelbase:4.2,hitchOffset:0.9,kingpinAxles:10}
 ];
 const articulationAngles=[-1.0,-0.5,0,0.5,1.0];
 const speeds=[-4,-0.7,0.7,4];
 const steeringAngles=[-0.35,-0.12,0,0.12,0.35];
 let checked=0;
 for(const geometry of geometryCases){
  for(const beta of articulationAngles){
   for(const speed of speeds){
    for(const steer of steeringAngles){
     const psi=0.37;
     const q={x:1.2,y:-0.8,psi,psiT:physics.norm(psi-beta)};
     const d=physics.derivative(q,speed,steer,geometry);
     const hitchVx=d.x+geometry.hitchOffset*d.psi*Math.sin(q.psi);
     const hitchVy=d.y-geometry.hitchOffset*d.psi*Math.cos(q.psi);
     const lateralAtEquivalentAxle=
      -Math.sin(q.psiT)*hitchVx+
       Math.cos(q.psiT)*hitchVy-
       geometry.kingpinAxles*d.psiT;
     assert.ok(
      Number.isFinite(lateralAtEquivalentAxle),
      JSON.stringify({geometry,beta,speed,steer,lateralAtEquivalentAxle})
     );
     assert.ok(
      Math.abs(lateralAtEquivalentAxle)<1e-9,
      'equivalent axle lateral velocity must remain zero: '+
       JSON.stringify({geometry,beta,speed,steer,lateralAtEquivalentAxle})
     );
     checked++;
    }
   }
  }
 }
 assert.equal(checked,300);
});

test('vehicle geometry calibration status rejects truthy but invalid vertical and suspension envelopes',()=>{
 const params={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  mirrorOutboard:0.4,
  vehicleVerticalProfiles:{
   'tractor-cab':{zMin:3.2,zMax:2.8,uncertaintyMargin:0.02},
   mirror:{zMin:0,zMax:3.5,uncertaintyMargin:0.02}
  },
  suspensionTravel:{},
  cabMountVerticalTravel:{},
  mirrorVerticalDeflection:{},
  cabMountHorizontalMotion:{},
  mirrorHorizontalDeflection:{}
 };
 const status=physics.vehicleGeometryCalibrationStatus(params);
 assert.equal(status.status,'preliminary');
 assert.equal(status.positiveBoundsPresent,false);
 for(const parameter of [
  'vehicleVerticalProfiles','suspensionTravel',
  'cabMirrorVerticalMotion','cabMirrorHorizontalMotion'
 ]){
  assert.ok(status.configurationErrors.some(item=>item.parameter===parameter),
   parameter+' must report its malformed configured envelope');
  assert.ok(status.missingBounds.some(item=>item.parameter===parameter+'-configuration'),
   parameter+' must prevent a positive calibration status');
 }
 assert.equal(status.measurementProvenanceVerified,false);
});

test('asymmetric left-right tractor support travel remains bounded at both cab-side corners',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.001,0.001,0.001));
 for(const side of ['left','right']){
  config.tractor.front[side]={compression:0,rebound:0,uncertainty:0.001};
  config.tractor.rear[side]={compression:0,rebound:0,uncertainty:0.001};
 }
 // Deliberately asymmetric front support travel: left compression and
 // right rebound must widen opposite sides of the rigid-plane envelope.
 config.tractor.front.left={compression:0.06,rebound:0,uncertainty:0.005};
 config.tractor.front.right={compression:0,rebound:0.07,uncertainty:0.005};
 const p={...suspensionGeometryParams,suspensionTravel:config};
 assert.deepEqual(physics.validateSuspensionTravel(config,p),[]);
 const leftCorner=[
  {x:1.0,y:1.05},{x:1.2,y:1.05},{x:1.2,y:1.2},{x:1.0,y:1.2}
 ];
 const rightCorner=leftCorner.map(point=>({x:point.x,y:-point.y}));
 const left=physics.suspensionTravelDisplacementRange(leftCorner,q,p,'tractor');
 const right=physics.suspensionTravelDisplacementRange(rightCorner,q,p,'tractor');
 assert.ok(left.min<right.min,
  'left-side compression must be represented in the left-side lower envelope');
 assert.ok(right.max>left.max,
  'right-side rebound must be represented in the right-side upper envelope');
 assert.equal(left.status,'bounded-rigid-plane-support-envelope');
 assert.equal(right.status,'bounded-rigid-plane-support-envelope');
});

test('combined asymmetric tractor roll and pitch stays bounded at cab footprint corners',()=>{
 const q={x:0,y:0,psi:0.08,psiT:0.08};
 const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.001,0.001,0.001));
 for(const axle of ['front','rear']){
  for(const side of ['left','right']){
   config.tractor[axle][side]={compression:0,rebound:0,uncertainty:0.001};
  }
 }
 // Independent four-corner support intervals create both longitudinal pitch
 // and lateral roll; values are synthetic and intentionally modest.
 config.tractor.front.left={compression:0.03,rebound:0,uncertainty:0.003};
 config.tractor.rear.left={compression:0,rebound:0.012,uncertainty:0.003};
 config.tractor.front.right={compression:0,rebound:0.025,uncertainty:0.003};
 config.tractor.rear.right={compression:0.014,rebound:0,uncertainty:0.003};
 const p={...suspensionGeometryParams,suspensionTravel:config};
 assert.deepEqual(physics.validateSuspensionTravel(config,p),[]);
 const footprint=[
  {x:1.0,y:1.05},{x:1.2,y:1.05},
  {x:1.2,y:-1.05},{x:1.0,y:-1.05}
 ];
 const range=physics.suspensionTravelDisplacementRange(footprint,q,p,'tractor');
 assert.ok(range&&Number.isFinite(range.min)&&Number.isFinite(range.max));
 assert.ok(range.min<range.max,'combined roll/pitch must produce a non-zero bounded interval');
 assert.equal(range.status,'bounded-rigid-plane-support-envelope');
 assert.equal(range.model,'independent-support-intervals-linearized-rigid-plane');
});


test('each tridem axle left-side support travel contributes to the trailer-body vertical envelope',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const baseline=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0,0,0.001));
 const baseParams={...suspensionGeometryParams,suspensionTravel:baseline};
 const polygon=physics.vehiclePolygons(q,suspensionGeometryParams)[2];
 const baseRange=physics.suspensionTravelDisplacementRange(polygon,q,baseParams,'trailer');
 for(const axleKey of ['axle1','axle2','axle3']){
  const config=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0,0,0.001));
  config.trailer[axleKey].left.compression=0.06;
  const params={...suspensionGeometryParams,suspensionTravel:config};
  const range=physics.suspensionTravelDisplacementRange(polygon,q,params,'trailer');
  assert.ok(range.min<baseRange.min||range.max>baseRange.max,
   axleKey+' left-side travel must widen the trailer envelope relative to the neutral supports');
  assert.equal(range.status,'bounded-rigid-plane-support-envelope');
 }
});


test('cab and each mirror contain composed suspension, cab-mount, and local vertical travel bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const suspension=makeSuspensionTravelConfig(makeSuspensionTravelPoint(0.02,0.03,0.004));
 const params={
  ...suspensionGeometryParams,suspensionTravel:suspension,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  vehicleVerticalProfiles:{
   'tractor-body':{zMin:0.8,zMax:1.2,uncertaintyMargin:0.02},
   'tractor-cab':{zMin:1.8,zMax:2.2,uncertaintyMargin:0.02},
   'mirror':{zMin:2.1,zMax:2.4,uncertaintyMargin:0.02}
  },
  cabMountVerticalTravel:{min:-0.03,max:0.04,uncertainty:0.005},
  mirrorVerticalDeflection:{
   left:{min:-0.01,max:0.02,uncertainty:0.004},
   right:{min:-0.02,max:0.015,uncertainty:0.006}
  }
 };
 assert.deepEqual(physics.validateVehicleParams(params),[]);
 const parts=physics.vehicleCollisionParts(q,params,0,true);
 const cab=parts[1].components.find(component=>component.name==='кабина');
 const mirrors=parts[1].components.filter(component=>component.name.includes('зеркало'));
 assert.equal(mirrors.length,2);
 assert.ok(cab.verticalRange&&Number.isFinite(cab.verticalRange.min)&&Number.isFinite(cab.verticalRange.max));
 const cabLow=params.cabMountVerticalTravel.min-params.cabMountVerticalTravel.uncertainty;
 const cabHigh=params.cabMountVerticalTravel.max+params.cabMountVerticalTravel.uncertainty;
 assert.ok(cab.verticalRange.min<1.8+cabLow);
 assert.ok(cab.verticalRange.max>2.2+cabHigh);
 for(const mirror of mirrors){
  const local=params.mirrorVerticalDeflection[mirror.sideKey];
  const localLow=local.min-local.uncertainty;
  const localHigh=local.max+local.uncertainty;
  assert.ok(mirror.verticalRange.suspensionDisplacement.min<=cab.verticalRange.suspensionDisplacement.min&&
   mirror.verticalRange.suspensionDisplacement.max>=cab.verticalRange.suspensionDisplacement.max,
   mirror.sideKey+' mirror suspension interval must conservatively contain the cab interval');
  assert.deepEqual(mirror.verticalRange.cabMountDisplacement,cab.verticalRange.cabMountDisplacement,
   mirror.sideKey+' mirror must inherit the cab-mount interval');
  assert.deepEqual(mirror.verticalRange.mirrorDeflection,{min:localLow,max:localHigh},
   mirror.sideKey+' mirror must retain its own local deflection interval');
  assert.ok(Number.isFinite(mirror.verticalRange.min)&&Number.isFinite(mirror.verticalRange.max));
  assert.equal(mirror.verticalRange.mirrorDeflectionStatus,'configured-relative-vertical-deflection');
 }
 assert.ok(mirrors[0].verticalRange.min>mirrors[1].verticalRange.min,
  'independent left/right mirror intervals must remain distinguishable');
});


test('three trailer axle centers preserve independently measured asymmetric adjacent spacings',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6};
 const q={x:4,y:-2,psi:0.28,psiT:Math.PI/2};
 const points=physics.trailerAxlePoints(q,p);
 const reference=physics.axlePoint(q,p);
 const longitudinalProjection=point=>
  (point.x-reference.x)*Math.cos(q.psiT)+(point.y-reference.y)*Math.sin(q.psiT);
 assert.equal(points.length,3);
 near(longitudinalProjection(points[0]),0.8);
 near(longitudinalProjection(points[1]),0);
 near(longitudinalProjection(points[2]),-1.6);
 near(Math.hypot(points[0].x-points[1].x,points[0].y-points[1].y),0.8);
 near(Math.hypot(points[1].x-points[2].x,points[1].y-points[2].y),1.6);
});

test('three trailer axles retain independently measured track and dual-tire center spacing',()=>{
 const p={...params,trailerWidth:2.55,trailerTrack:2.4,
  trailerAxle1Track:2.1,trailerAxle2Track:2.2,trailerAxle3Track:2.3,
  tireWidth:0.4,trailerAxle1TireCenterSpacing:0.65,
  trailerAxle2TireCenterSpacing:0.7,trailerAxle3TireCenterSpacing:0.75};
 assert.deepEqual(physics.trailerAxleTracks(p),[2.1,2.2,2.3]);
 assert.deepEqual(physics.trailerAxleTireCenterSpacings(p),[0.65,0.7,0.75]);
 assert.deepEqual(physics.trailerAxleTireGroupWidths(p),[1.05,1.1,1.15]);
});

test('three trailer axle centers are invariant under global translation and rotation',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6};
 const q={x:4.2,y:-1.7,psi:0.31,psiT:-0.42};
 const translation={x:-3.4,y:5.1},rotation=0.73;
 const original=physics.trailerAxlePoints(q,p);
 const transformedState={
  x:translation.x+q.x*Math.cos(rotation)-q.y*Math.sin(rotation),
  y:translation.y+q.x*Math.sin(rotation)+q.y*Math.cos(rotation),
  psi:q.psi+rotation,psiT:q.psiT+rotation
 };
 const transformed=physics.trailerAxlePoints(transformedState,p);
 assert.equal(transformed.length,original.length);
 for(let i=0;i<original.length;i++){
  const expected={
   x:translation.x+original[i].x*Math.cos(rotation)-original[i].y*Math.sin(rotation),
   y:translation.y+original[i].x*Math.sin(rotation)+original[i].y*Math.cos(rotation)
  };
  near(transformed[i].x,expected.x,1e-10);
  near(transformed[i].y,expected.y,1e-10);
 }
});

test('tridem dual-tire footprints preserve each axle measured pair spacing and tire width',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.2,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6,
  trailerTrack:2.4,trailerAxle1Track:2.1,trailerAxle2Track:2.2,trailerAxle3Track:2.3,
  tireWidth:0.4,trailerAxle1TireCenterSpacing:0.65,
  trailerAxle2TireCenterSpacing:0.70,trailerAxle3TireCenterSpacing:0.75};
 const q={x:0,y:0,psi:0,psiT:0};
 const wheels=physics.wheelFootprints(q,p,0);
 for(let axleIndex=1;axleIndex<=3;axleIndex++){
  const pair=wheels.filter(wheel=>wheel.vehiclePart==='полуприцеп'&&
   wheel.axleIndex===axleIndex&&wheel.side==='left');
  assert.equal(pair.length,2,'each tridem axle must expose two left-side tire footprints');
  const outer=pair.find(wheel=>wheel.pairPosition==='outer');
  const inner=pair.find(wheel=>wheel.pairPosition==='inner');
  assert.ok(outer&&inner,'dual tire pair must retain inner and outer identity');
  near(Math.hypot(outer.center.x-inner.center.x,outer.center.y-inner.center.y),
   p['trailerAxle'+axleIndex+'TireCenterSpacing']);
  assert.equal(outer.footprintWidth,p.tireWidth);
  assert.equal(inner.footprintWidth,p.tireWidth);
  assert.equal(outer.pairCenterSpacing,p['trailerAxle'+axleIndex+'TireCenterSpacing']);
  assert.equal(inner.pairCenterSpacing,p['trailerAxle'+axleIndex+'TireCenterSpacing']);
 }
});


test('tridem dual-tire wheel centers and footprint polygons are invariant under global rigid transform',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing:1.2,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6,
  trailerTrack:2.4,trailerAxle1Track:2.1,trailerAxle2Track:2.2,trailerAxle3Track:2.3,
  tireLength:0.72,tireWidth:0.4,
  trailerAxle1TireCenterSpacing:0.65,
  trailerAxle2TireCenterSpacing:0.70,
  trailerAxle3TireCenterSpacing:0.75};
 const q={x:4.2,y:-1.7,psi:0.31,psiT:-0.42};
 const translation={x:-3.4,y:5.1},rotation=0.73;
 const transform=point=>({
  x:translation.x+point.x*Math.cos(rotation)-point.y*Math.sin(rotation),
  y:translation.y+point.x*Math.sin(rotation)+point.y*Math.cos(rotation)
 });
 const transformedState={
  x:transform(q).x,y:transform(q).y,
  psi:q.psi+rotation,psiT:q.psiT+rotation
 };
 const original=physics.wheelFootprints(q,p,0)
  .filter(wheel=>wheel.vehiclePart==='полуприцеп');
 const transformed=physics.wheelFootprints(transformedState,p,0)
  .filter(wheel=>wheel.vehiclePart==='полуприцеп');
 assert.equal(transformed.length,original.length);
 assert.ok(original.length>0);
 for(let index=0;index<original.length;index++){
  const before=original[index],after=transformed[index];
  assert.equal(after.axleIndex,before.axleIndex);
  assert.equal(after.side,before.side);
  assert.equal(after.pairPosition,before.pairPosition);
  const expectedCenter=transform(before.center);
  near(after.center.x,expectedCenter.x,1e-10);
  near(after.center.y,expectedCenter.y,1e-10);
  assert.equal(after.polygon.length,before.polygon.length);
  for(let corner=0;corner<before.polygon.length;corner++){
   const expectedCorner=transform(before.polygon[corner]);
   near(after.polygon[corner].x,expectedCorner.x,1e-10);
   near(after.polygon[corner].y,expectedCorner.y,1e-10);
  }
 }
 for(let axleIndex=1;axleIndex<=3;axleIndex++){
  assert.ok(original.some(wheel=>wheel.axleIndex===axleIndex),
   'each trailer axle must contribute wheel footprints');
 }
});


test('asymmetric tridem scrub exposure preserves the measured 1:2 outer-axle spacing ratio',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,
  trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6
 };
 let q={x:0,y:0,psi:0,psiT:0};
 const path=[{...q,gear:1,steer:0.18,stepDistance:0}];
 for(let i=0;i<30;i++){
  q=physics.rk4(q,0.7,0.18,0.1,p);
  path.push({...q,gear:1,steer:0.18,stepDistance:0.07});
 }
 const result=physics.trailerAxleScrubExposure(path,p,0.7);
 assert.equal(result.cumulativeAbsoluteLateralTravelByAxle.length,3);
 assert.ok(result.cumulativeAbsoluteLateralTravelByAxle[0]>0);
 near(result.cumulativeAbsoluteLateralTravelByAxle[1],0,1e-9);
 near(result.cumulativeAbsoluteLateralTravelByAxle[2],
  2*result.cumulativeAbsoluteLateralTravelByAxle[0],1e-8);
 assert.equal(result.model,'rigid-axle-group-kinematic-proxy');
});


test('RK4 articulated-state integration converges as the time step is refined',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6};
 const initial={x:0,y:0,psi:0.24,psiT:-0.08};
 const speed=1.1,steer=0.16,totalTime=4;
 const integrate=dt=>{
  const steps=Math.round(totalTime/dt);
  assert.ok(Math.abs(steps*dt-totalTime)<1e-12);
  let state={...initial};
  for(let i=0;i<steps;i++)state=physics.rk4(state,speed,steer,dt,p);
  return state;
 };
 const reference=integrate(0.00625);
 const error=state=>Math.hypot(
  state.x-reference.x,state.y-reference.y,
  physics.norm(state.psi-reference.psi),
  physics.norm(state.psiT-reference.psiT)
 );
 const coarse=error(integrate(0.2));
 const medium=error(integrate(0.1));
 const fine=error(integrate(0.05));
 assert.ok(coarse>medium,`0.2s error ${coarse} should exceed 0.1s error ${medium}`);
 assert.ok(medium>fine,`0.1s error ${medium} should exceed 0.05s error ${fine}`);
 for(const ratio of [coarse/medium,medium/fine]){
  assert.ok(ratio>8&&ratio<24,`RK4 refinement ratio ${ratio} should be near fourth-order value 16`);
 }
 assert.ok(fine>0);
});

test('RK4 articulated-state integration converges during reverse motion',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6};
 const initial={x:0.4,y:-0.2,psi:-0.18,psiT:0.11};
 const speed=-0.8,steer=-0.12,totalTime=3.2;
 const integrate=dt=>{
  const steps=Math.round(totalTime/dt);
  assert.ok(Math.abs(steps*dt-totalTime)<1e-12);
  let state={...initial};
  for(let i=0;i<steps;i++)state=physics.rk4(state,speed,steer,dt,p);
  return state;
 };
 const reference=integrate(0.00625);
 const error=state=>Math.hypot(
  state.x-reference.x,state.y-reference.y,
  physics.norm(state.psi-reference.psi),
  physics.norm(state.psiT-reference.psiT)
 );
 const coarse=error(integrate(0.2));
 const medium=error(integrate(0.1));
 const fine=error(integrate(0.05));
 assert.ok(coarse>medium,`reverse 0.2s error ${coarse} should exceed 0.1s error ${medium}`);
 assert.ok(medium>fine,`reverse 0.1s error ${medium} should exceed 0.05s error ${fine}`);
 for(const ratio of [coarse/medium,medium/fine]){
  assert.ok(ratio>8&&ratio<24,`reverse RK4 refinement ratio ${ratio} should be near fourth-order value 16`);
 }
 assert.ok(fine>0);
});


test('three-axle trailer dynamics status never equates geometric axle centres with independent yaw constraints',()=>{
 const configurations=[undefined,'fixed-bogie','self-steering','lift-axle','unknown-custom'];
 for(const configuration of configurations){
  const candidate=configuration===undefined?params:{...params,trailerAxleConfiguration:configuration};
  const status=physics.trailerDynamicsModelStatus(candidate);
  assert.equal(status.model,'equivalent-single-axle-low-speed-kinematic');
  assert.equal(status.axleGeometry,'three-geometric-axle-centres');
  assert.equal(status.yawConstraint,'single-effective-axle-no-slip');
  assert.equal(status.independentAxleYawConstraints,false);
  assert.equal(status.tireForceDynamics,false);
  assert.equal(status.safetyGradeEligible,false);
  assert.ok(status.limitations.some(item=>item.includes('three axle centres')));
  assert.ok(status.limitations.some(item=>item.includes('tire deformation')));
  if(configuration==='fixed-bogie'||configuration==='self-steering'||configuration==='lift-axle'){
   assert.equal(status.configuration,configuration);
   assert.equal(status.configurationDeclared,true);
  }else{
   assert.equal(status.configuration,'unknown');
   assert.equal(status.configurationDeclared,false);
  }
 }
});
