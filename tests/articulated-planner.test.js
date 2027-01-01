'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const physics=require('../vehicle-physics.js');
const planner=require('../articulated-planner.js');
const params={wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerKingpinToFront:1.5,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,tractorSteeringTrack:2.05,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.11,tireLength:0.72,tireWidth:0.44};
const integrate=(q,v,steer,dt,p)=>physics.rk4(q,v,steer,dt,p);
const flatRoadSurface={
 originX:0,originY:0,originZ:0,gradeX:0,gradeY:0,
 originZUncertainty:0.001,gradeXUncertainty:0.0001,gradeYUncertainty:0.0001,
 surfaceResidualUncertainty:0.001
};
test('safety-grade recommendation eligibility fails closed for unknown and declared but unvalidated trailer configurations',()=>{
 for(const configuration of [undefined,'unknown-custom','fixed-bogie','self-steering','lift-axle']){
  const candidateParams=configuration===undefined?params:{...params,trailerAxleConfiguration:configuration};
  const eligibility=planner.validateSafetyGradeEligibility(candidateParams);
  assert.equal(eligibility.eligible,false,JSON.stringify({configuration,eligibility}));
  assert.equal(eligibility.reason,'trailer-dynamics-not-safety-validated');
 }
});
test('planner rejects explicit safety-grade requests while retaining diagnostic planning by default',()=>{
 const base={start:{x:0,y:0,psi:0,psiT:0},goal:{x:3,y:0},params,obstacles:[],integrate,maxExpansions:1000};
 const blocked=planner.plan({...base,requireSafetyGrade:true});
 assert.equal(blocked.ok,false);
 assert.equal(blocked.reason,'invalid-input');
 assert.equal(blocked.expanded,0);
 assert.ok(blocked.errors.some(message=>message.includes('Рекомендация заблокирована')));
 const diagnostic=planner.plan(base);
 assert.equal(diagnostic.ok,true,JSON.stringify(diagnostic));
 assert.equal(planner.validatePlanOptions({...base,requireSafetyGrade:'yes'}).some(message=>message.includes('requireSafetyGrade')),true);
});

test('vertical obstacles require an explicit positive uncertainty instead of an implicit zero',()=>{
 const obstacle={name:'manual beam',x:1,y:0,w:0.2,h:0.2,zMin:2,zMax:2.5};
 assert.ok(planner.validateObstacles([obstacle]).some(message=>message.includes('zUncertainty')));
 assert.ok(planner.validateObstacles([{...obstacle,zUncertainty:0}]).some(message=>message.includes('zUncertainty')));
 assert.ok(planner.validateObstacles([{...obstacle,zUncertainty:0.0005}]).some(message=>message.includes('zUncertainty')));
 assert.equal(planner.validateObstacles([{...obstacle,zUncertainty:0.001}]).length,0);
 assert.ok(planner.validateObstacles([{...obstacle,zUncertainty:2.001}]).length>0);
 assert.throws(()=>planner.createClearanceChecker([obstacle],params),/zUncertainty/);
});
test('articulated planner reaches a clear goal in open space',()=>{
 const result=planner.plan({start:{x:0,y:0,psi:0,psiT:0},goal:{x:7,y:0},params,obstacles:[],integrate,maxExpansions:5000});
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.states.length>10);
 assert.ok(Math.hypot(result.states.at(-1).x-7,result.states.at(-1).y)<0.9);
 assert.equal(result.trajectoryClearance.parts.length,3);
 assert.equal(result.states[0].stepDistance,0);
 assert.ok(result.states.slice(1).every(state=>Number.isFinite(state.stepDistance)&&state.stepDistance>0));
 const scrub=physics.trailerAxleScrubExposure(result.states,params,0.7);
 assert.equal(scrub.integratedExposureComplete,true,JSON.stringify(scrub.segmentDiagnostics));
 assert.equal(scrub.segmentsWithKinematicEstimate,result.states.length-1);
 assert.equal(scrub.segmentsWithoutKinematicEstimate,0);
 assert.equal(scrub.distanceMethod,'rk4-reconstructed-planner-stepDistance');
});
test('articulated planner satisfies the requested terminal tractor heading and trailer alignment',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:2,y:0,heading:0},
  params,obstacles:[],integrate,
  maxExpansions:1000,
  positionTolerance:0.9,
  headingTolerance:5*Math.PI/180,
  maxTerminalArticulation:5*Math.PI/180
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.terminalErrors.position<=0.9);
 assert.ok(result.terminalErrors.headingError<=5*Math.PI/180);
 assert.ok(result.terminalErrors.articulation<=5*Math.PI/180);
});

test('articulated planner reports an expansion limit instead of claiming no route before search exhaustion',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:0.5,y:0,heading:Math.PI},
  params,obstacles:[],integrate,
  maxExpansions:1,
  headingTolerance:5*Math.PI/180,
  maxTerminalArticulation:5*Math.PI/180
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'search-limit');
 assert.equal(result.searchLimitReached,true);
 assert.equal(result.searchExhausted,false);
 assert.ok(result.headingError>Math.PI-1e-9);
});

test('articulated planner routes the complete trailer around an obstacle',()=>{
 const obstacles=[{x:20,y:0,w:1.2,h:1.2,name:'test pallet'}];
 const result=planner.plan({start:{x:0,y:0,psi:0,psiT:0},goal:{x:40,y:0},params,obstacles,integrate,maxExpansions:24000,bounds:{minX:-18,maxX:50,minY:-16,maxY:16}});
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.minimumClearanceLowerBound>=0.30-1e-6,'swept lower bound must preserve the requested clearance');
 assert.ok(result.minimumClearance>=result.minimumClearanceLowerBound-1e-6,'sampled clearance must not be below its conservative lower bound');
 for(const q of result.states.slice(1)){
  assert.ok(planner.clearance(q,obstacles,params).distance>=0.30-1e-6,'vehicle footprint must remain clear');
 }
});

test('articulated planner can select reverse gear and reports progress',()=>{
 const progress=[];
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:-3,y:0},
  params,
  obstacles:[],
  integrate,
  maxExpansions:5000,
  onProgress:p=>progress.push(p.expanded)
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.states.some((q,i)=>i>0&&q.gear===-1),'reverse motion should be represented in the route');
 assert.ok(progress.length>0,'planner should report progress');
 assert.ok(progress.every((n,i)=>i===0||n>progress[i-1]),'progress counters should increase');
 const scrub=physics.trailerAxleScrubExposure(result.states,params,0.7);
 assert.equal(scrub.integratedExposureComplete,true,JSON.stringify(scrub.segmentDiagnostics));
 assert.equal(scrub.segmentsWithKinematicEstimate,result.states.length-1);
 assert.equal(scrub.segmentsWithoutKinematicEstimate,0);
 assert.equal(scrub.distanceMethod,'rk4-reconstructed-planner-stepDistance');
});
 
test('planner and simulator use exactly the same articulated collision geometry',()=>{
 const q={x:3.2,y:-1.7,psi:0.28,psiT:-0.19};
 assert.deepEqual(planner.polygons(q,params),physics.vehiclePolygons(q,params));
 const hitch=physics.hitchPoint(q,params);
 const axle=physics.axlePoint(q,params);
 assert.ok(Math.hypot(hitch.x-(q.x-params.hitchOffset*Math.cos(q.psi)),hitch.y-(q.y-params.hitchOffset*Math.sin(q.psi)))<1e-10);
 assert.ok(Math.hypot(axle.x-(hitch.x-params.kingpinAxles*Math.cos(q.psiT)),axle.y-(hitch.y-params.kingpinAxles*Math.sin(q.psiT)))<1e-10);
});

test('prepared clearance checker matches direct collision-distance queries',()=>{
 const q={x:2.3,y:1.1,psi:-0.17,psiT:0.09};
 const obstacles=[
  {x:7,y:3,w:1.2,h:1.2,name:'A'},
  {x:-4,y:-2,w:0.8,h:2.0,name:'B'}
 ];
 const check=planner.createClearanceChecker(obstacles,params);
 assert.deepEqual(check(q),planner.clearance(q,obstacles,params));
});

test('clearance checker reports independent minima for tractor, cab and trailer',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacles=[
  {x:6.3,y:0,w:1,h:1,name:'front tractor pallet'},
  {x:-13.65,y:0,w:1,h:1,name:'rear trailer pallet'}
 ];
 const result=planner.createClearanceChecker(obstacles,params)(q);
 assert.equal(result.perPart.length,3);
 assert.equal(result.perPart[0].vehiclePart,'тягач');
 assert.equal(result.perPart[0].obstacle,'front tractor pallet');
 assert.equal(result.perPart[2].vehiclePart,'полуприцеп');
 assert.equal(result.perPart[2].obstacle,'rear trailer pallet');
 assert.ok(result.perPart[2].distance<result.perPart[0].distance);
});

test('trajectory clearance attributes sampled and swept lower bounds to each vehicle part and route segment',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05},
  {x:0.10,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 const obstacles=[
  {x:6.3,y:0,w:1,h:1,name:'front tractor pallet'},
  {x:-13.65,y:0,w:1,h:1,name:'rear trailer pallet'}
 ];
 const result=planner.analyzeTrajectoryClearance(states,obstacles,params);
 assert.equal(result.statesAnalyzed,3);
 assert.equal(result.segmentsAnalyzed,2);
 assert.ok(Math.abs(result.distanceAlongRoute-0.1)<1e-10);
 const tractor=result.parts[0],cab=result.parts[1],trailer=result.parts[2];
 assert.equal(tractor.minimumSampledDetail.obstacle,'front tractor pallet');
 assert.equal(trailer.minimumSampledDetail.obstacle,'rear trailer pallet');
 assert.ok(tractor.minimumClearanceLowerBound<=tractor.minimumSampledClearance);
 assert.ok(trailer.minimumClearanceLowerBound<=trailer.minimumSampledClearance);
 assert.equal(trailer.limitingDetail.kind,'segment-lower-bound');
 assert.equal(trailer.limitingDetail.gear,1);
 assert.equal(trailer.limitingDetail.vehiclePart,'полуприцеп');
 assert.equal(result.limitingPart,'полуприцеп');
 assert.ok(result.minimumClearanceLowerBound<=trailer.minimumClearanceLowerBound+1e-9);
 assert.ok(cab.minimumClearanceLowerBound>=tractor.minimumClearanceLowerBound);
});

test('reverse trajectory clearance preserves reverse gear in each articulated swept segment',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:-0.05,y:0,psi:0,psiT:0,gear:-1,steer:0,stepDistance:0.05},
  {x:-0.10,y:0,psi:0,psiT:0,gear:-1,steer:0,stepDistance:0.05}
 ];
 const obstacles=[
  {x:6.3,y:0,w:1,h:1,name:'front tractor pallet'},
  {x:-13.65,y:0,w:1,h:1,name:'rear trailer pallet'}
 ];
 const result=planner.analyzeTrajectoryClearance(states,obstacles,params);
 assert.equal(result.statesAnalyzed,3);
 assert.equal(result.segmentsAnalyzed,2);
 assert.ok(Math.abs(result.distanceAlongRoute-0.1)<1e-10);
 const trailer=result.parts[2];
 assert.ok(trailer.minimumClearanceLowerBound<=trailer.minimumSampledClearance);
 assert.equal(trailer.limitingDetail.kind,'segment-lower-bound');
 assert.equal(trailer.limitingDetail.gear,-1);
 assert.equal(trailer.limitingDetail.vehiclePart,'полуприцеп');
 assert.equal(result.limitingPart,'полуприцеп');
});

test('per-part trajectory clearance rejects missing or invalid moving controls but allows an unknown initial pose',()=>{
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const next={x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05};
 const invalidGear={...next,gear:0};
 const invalidSteer={...next,steer:Math.PI/2};
 const missingGearEnd={...next,gearKnown:false};
 const missingSteerEnd={...next,steerKnown:false};
 assert.throws(()=>planner.analyzeTrajectoryClearance([start,invalidGear],[],params),/invalid or missing gear/);
 assert.throws(()=>planner.analyzeTrajectoryClearance([start,invalidSteer],[],params),/steering angle/);
 assert.throws(()=>planner.analyzeTrajectoryClearance([start,missingGearEnd],[],params),/invalid or missing gear/);
 assert.throws(()=>planner.analyzeTrajectoryClearance([start,missingSteerEnd],[],params),/steering angle/);

 const unknownInitial={...start,gearKnown:false,steerKnown:false};
 const initialResult=planner.analyzeTrajectoryClearance([unknownInitial,next],[],params);
 assert.equal(initialResult.initialSteeringOrientationStatus,'unknown-circumscribed-envelope');
 const checkerResult=planner.createClearanceChecker([],params)(unknownInitial);
 assert.equal(checkerResult.steeringOrientationStatus,'unknown-circumscribed-envelope');
});

test('per-part trajectory clearance rejects a chord longer than the declared integration distance',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.2,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 assert.throws(
  ()=>planner.analyzeTrajectoryClearance(states,[{x:6.3,y:0,w:1,h:1}],params),
  /moves farther than its integration stepDistance/
 );
});

test('per-part trajectory clearance fails closed when an integration step distance is missing',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0}
 ];
 assert.throws(
  ()=>planner.analyzeTrajectoryClearance(states,[{x:6.3,y:0,w:1,h:1}],params),
  /stepDistance/
 );
});

test('clearance checker identifies whether the tractor or trailer is nearest to an obstacle',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const rear=planner.clearance(q,[{x:-13.5,y:0,w:1,h:1,name:'rear pallet'}],params);
 assert.equal(rear.vehiclePart,'полуприцеп');
 assert.equal(rear.obstacle,'rear pallet');
 assert.equal(rear.bodyIndex,2);
 const front=planner.clearance(q,[{x:6.5,y:0,w:1,h:1,name:'front pallet'}],params);
 assert.equal(front.vehiclePart,'тягач');
 assert.equal(front.obstacle,'front pallet');
 assert.equal(front.bodyIndex,0);
});

test('gate helper creates two oriented convex jamb polygons with the requested clear opening',()=>{
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2
 });
 assert.equal(gate.length,2);
 assert.deepEqual(gate.map(item=>item.name),['Левый косяк ворот','Правый косяк ворот']);
 assert.equal(planner.validateObstacles(gate).length,0);
 const u={x:Math.cos(Math.PI/2),y:Math.sin(Math.PI/2)};
 const projections=gate.map(item=>item.polygon.map(point=>point.x*u.x+point.y*u.y));
 const leftInside=Math.max(...projections[0]);
 const rightInside=Math.min(...projections[1]);
 const expectedOpening=4-gate[0].gateUncertainty.widthUncertainty-2*gate[0].gateUncertainty.totalInflation;
 assert.ok(Math.abs((rightInside-leftInside)-expectedOpening)<1e-9,'inside faces must preserve the measured clear width after uncertainty inflation');
});

test('gate width uncertainty narrows the opening and map pose uncertainty expands both jambs',()=>{
 const nominal=planner.createGateObstacles({
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.001,postWidthUncertainty:0.01,depthUncertainty:0.02,
  positionUncertainty:0.001,headingUncertaintyDeg:0.001
 });
 const widthBound=planner.createGateObstacles({
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.2,postWidthUncertainty:0.01,depthUncertainty:0.02,
  positionUncertainty:0.001,headingUncertaintyDeg:0.001
 });
 const axis={x:Math.cos(Math.PI/2),y:Math.sin(Math.PI/2)};
 const opening=items=>{
  const projections=items.map(item=>item.polygon.map(point=>point.x*axis.x+point.y*axis.y));
  return Math.min(...projections[1])-Math.max(...projections[0]);
 };
 assert.ok(Math.abs(opening(widthBound)-(3.8-2*widthBound[0].gateUncertainty.totalInflation))<1e-9);
 assert.equal(widthBound[0].gateUncertainty.conservativeClearWidth,3.8);
 const poseBound=planner.createGateObstacles({
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.2,postWidthUncertainty:0.01,depthUncertainty:0.02,
  positionUncertainty:0.1,headingUncertaintyDeg:2
 });
 assert.equal(planner.validateObstacles(poseBound).length,0);
 const maxRadius=items=>Math.max(...items.flatMap(item=>item.polygon.map(point=>Math.hypot(point.x-10,point.y+2))));
 assert.ok(maxRadius(poseBound)>maxRadius(widthBound));
 assert.ok(poseBound[0].gateUncertainty.totalInflation>0);
 assert.ok(poseBound[0].gateUncertainty.headingInflation>0);
 assert.ok(poseBound[0].gateUncertainty.positionInflation>0);
});

test('gate jamb envelopes cover every extreme position across the full clear-width interval',()=>{
 const spec={
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.2,postWidthUncertainty:0.01,depthUncertainty:0.02,
  positionUncertainty:0.05,headingUncertaintyDeg:1
 };
 const envelope=planner.createGateObstacles(spec);
 const contains=(polygon,point)=>{
  let sign=0;
  for(let i=0;i<polygon.length;i++){
   const a=polygon[i],b=polygon[(i+1)%polygon.length];
   const cross=(b.x-a.x)*(point.y-a.y)-(b.y-a.y)*(point.x-a.x);
   if(Math.abs(cross)<=1e-8)continue;
   const next=Math.sign(cross);
   if(sign&&next!==sign)return false;
   sign=next;
  }
  return true;
 };
 const actualJamb=(side,width,postWidth,depth,dx,dy,headingDeltaDeg)=>{
  const heading=spec.heading+headingDeltaDeg*Math.PI/180;
  const ux=Math.cos(heading),uy=Math.sin(heading),nx=-uy,ny=ux;
  const halfOffset=width/2+postWidth/2;
  const cx=spec.centerX+dx+side*halfOffset*ux;
  const cy=spec.centerY+dy+side*halfOffset*uy;
  const point=(along,across)=>({x:cx+along*ux+across*nx,y:cy+along*uy+across*ny});
  return [
   point(-postWidth/2,-depth/2),point(postWidth/2,-depth/2),
   point(postWidth/2,depth/2),point(-postWidth/2,depth/2)
  ];
 };
 for(const width of [spec.clearWidth-spec.widthUncertainty,spec.clearWidth+spec.widthUncertainty]){
  for(const postWidth of [spec.postWidth-spec.postWidthUncertainty,spec.postWidth+spec.postWidthUncertainty]){
   for(const depth of [spec.depth-spec.depthUncertainty,spec.depth+spec.depthUncertainty]){
    for(const dx of [-spec.positionUncertainty,spec.positionUncertainty]){
     for(const dy of [-spec.positionUncertainty,spec.positionUncertainty]){
      for(const headingDelta of [-spec.headingUncertaintyDeg,spec.headingUncertaintyDeg]){
       for(const side of [-1,1]){
        const actual=actualJamb(side,width,postWidth,depth,dx,dy,headingDelta);
        const obstacle=envelope[side===-1?0:1];
        for(const vertex of actual){
         assert.ok(contains(obstacle.polygon,vertex),
          'the conservative jamb must contain every vertex from an admissible width, size, position, and heading extreme');
        }
       }
      }
     }
    }
   }
  }
 }
});
 
test('gate jamb thickness and depth bounds expand the obstacle envelope conservatively',()=>{
 const base={
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.1,positionUncertainty:0.01,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,depthUncertainty:0.02
 };
 const nominal=planner.createGateObstacles(base);
 const expanded=planner.createGateObstacles({...base,postWidthUncertainty:0.1,depthUncertainty:0.2});
 const along={x:0,y:1},across={x:-1,y:0};
 const span=(items,axis)=>{
  const values=items[0].polygon.map(point=>point.x*axis.x+point.y*axis.y);
  return Math.max(...values)-Math.min(...values);
 };
 for(const items of [nominal,expanded]){
  const uncertainty=items[0].gateUncertainty;
  assert.ok(Math.abs(span(items,along)-(uncertainty.conservativeJambEnvelopeWidth+2*uncertainty.totalInflation))<1e-8);
  assert.ok(Math.abs(span(items,across)-(uncertainty.conservativeDepth+2*uncertainty.totalInflation))<1e-8);
  assert.equal(uncertainty.conservativeClearWidth,3.9);
 }
 assert.ok(span(expanded,along)>span(nominal,along));
 assert.ok(span(expanded,across)>span(nominal,across));
 assert.equal(expanded[0].gateUncertainty.postWidthUncertainty,0.1);
 assert.equal(expanded[0].gateUncertainty.depthUncertainty,0.2);
});

test('gate obstacle uncertainty rejects missing, zero and excessive jamb dimension bounds',()=>{
 const base={
  centerX:0,centerY:0,clearWidth:3,postWidth:0.2,depth:0.6,heading:0,
  widthUncertainty:0.01,positionUncertainty:0.01,headingUncertaintyDeg:0.1,
  postWidthUncertainty:0.01,depthUncertainty:0.02
 };
 const {postWidthUncertainty,...withoutPostWidth}=base;
 const {depthUncertainty,...withoutDepth}=base;
 assert.throws(()=>planner.createGateObstacles(withoutPostWidth));
 assert.throws(()=>planner.createGateObstacles(withoutDepth));
 assert.throws(()=>planner.createGateObstacles({...base,postWidthUncertainty:0}));
 assert.throws(()=>planner.createGateObstacles({...base,depthUncertainty:0}));
 assert.throws(()=>planner.createGateObstacles({...base,postWidthUncertainty:0.0005}));
 assert.throws(()=>planner.createGateObstacles({...base,postWidthUncertainty:1.01}));
 assert.throws(()=>planner.createGateObstacles({...base,depthUncertainty:2.01}));
 assert.throws(()=>planner.createGateObstacles({...base,widthUncertainty:0}));
 assert.throws(()=>planner.createGateObstacles({...base,positionUncertainty:0}));
 assert.throws(()=>planner.createGateObstacles({...base,headingUncertaintyDeg:0}));
 assert.throws(()=>planner.createGateObstacles({...base,widthUncertainty:3}));
 assert.throws(()=>planner.createGateObstacles({...base,positionUncertainty:-0.01}));
 assert.throws(()=>planner.createGateObstacles({...base,headingUncertaintyDeg:46}));
 assert.throws(()=>planner.createGateObstacles({...base,postWidth:5.5,postWidthUncertainty:1}));
 assert.throws(()=>planner.createGateObstacles({...base,depth:10.5,depthUncertainty:2}));
});

test('gate helper adds an oriented vertical lintel prism with measured dimensions and uncertainty',()=>{
 const gate=planner.createGateObstacles({
  centerX:10,centerY:-2,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.1,postWidthUncertainty:0.01,depthUncertainty:0.02,
  positionUncertainty:0.05,headingUncertaintyDeg:1,
  lintel:{
   clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,
   span:4.6,spanUncertainty:0.1,
   depth:0.45,depthUncertainty:0.02
  }
 });
 assert.equal(gate.length,3);
 const beam=gate[2];
 assert.equal(beam.name,'Верхняя перемычка ворот');
 assert.equal(beam.kind,'gate-lintel');
 assert.equal(beam.nominalPolygon,undefined,'the inflated polygon must remain the active map/collision contour');
 assert.equal(beam.zMin,3.8);
 assert.equal(beam.zMax,4.05);
 assert.ok(Math.abs(beam.zUncertainty-0.06)<1e-12);
 assert.equal(planner.validateObstacles(gate).length,0);
 const along={x:Math.cos(Math.PI/2),y:Math.sin(Math.PI/2)};
 const across={x:-along.y,y:along.x};
 const alongValues=beam.polygon.map(point=>point.x*along.x+point.y*along.y);
 const acrossValues=beam.polygon.map(point=>point.x*across.x+point.y*across.y);
 assert.ok(Math.max(...alongValues)-Math.min(...alongValues)>=4.5);
 assert.ok(Math.max(...alongValues)-Math.min(...alongValues)>=4.7);
 assert.ok(Math.max(...acrossValues)-Math.min(...acrossValues)>=0.47);
});

test('gate helper rejects incomplete or physically inconsistent lintel measurements',()=>{
 const base={centerX:0,centerY:0,clearWidth:4,postWidth:0.2,depth:0.6,heading:0};
 assert.throws(()=>planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,...base,lintel:{clearHeight:3.8}}),/верхней перемычки/);
 const validLintel={
  clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
  thickness:0.2,thicknessUncertainty:0.01,span:4.4,spanUncertainty:0.1,
  depth:0.4,depthUncertainty:0.01
 };
 for(const field of ['clearHeightUncertainty','floorDatumUncertainty','thicknessUncertainty','spanUncertainty','depthUncertainty']){
  assert.throws(()=>planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,...base,lintel:{...validLintel,[field]:0}}),/верхней перемычки/);
 }
 assert.throws(()=>planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,...base,lintel:{
  clearHeight:3.8,clearHeightUncertainty:0,floorDatumUncertainty:0,
  thickness:0.2,thicknessUncertainty:0,span:4.4,spanUncertainty:0.1,depth:0.4,depthUncertainty:0
 }}),/верхней перемычки/);
 assert.throws(()=>planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,...base,lintel:{
  clearHeight:0.6,clearHeightUncertainty:1,floorDatumUncertainty:0.001,
  thickness:0.2,thicknessUncertainty:0.001,span:4.4,spanUncertainty:0.1,depth:0.4,depthUncertainty:0.001
 }}),/вертикальные или горизонтальные границы/);
});

test('vertical gate lintel clearance uses chassis and independent cab-mount travel bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const baseProfiles={
  'tractor-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'tractor-cab':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'trailer-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'mirror':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'tractor-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
 };
 const axle=()=>({left:{compression:0.03,rebound:0.04,uncertainty:0.005},right:{compression:0.03,rebound:0.04,uncertainty:0.005}});
 const suspensionTravel={
  tractor:{front:axle(),rear:axle()},
  trailer:{axle1:axle(),axle2:axle(),axle3:axle()}
 };
 const calibratedGeometry={
  ...params,wheelbaseUncertainty:0.02,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.02,
  tractorRearTrack:2.05,tractorRearTrackUncertainty:0.02,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  trailerTrack:2.11,trailerTrackUncertainty:0.02,
  suspensionTravel,
  cabMountVerticalTravel:{min:-0.01,max:0.01,uncertainty:0.005}
 };
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:8,postWidth:0.2,depth:8,heading:0,
  lintel:{
   clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,
   span:8.01,spanUncertainty:0.01,depth:8,depthUncertainty:0.01
  }
 });
 const separated=planner.createClearanceChecker([gate[2]],{
  ...calibratedGeometry,roadSurface:flatRoadSurface,vehicleVerticalProfiles:baseProfiles
 })(q);
 const cabSeparated=separated.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabSeparated);
 assert.ok(cabSeparated.verticalEvaluatedObstacleCount>0);
 assert.equal(cabSeparated.verticalUnverifiedObstacleCount,0);
 assert.equal(cabSeparated.verticalStatus,'vertical-separated');
 assert.ok(cabSeparated.verticalGap>0);
 const overlapProfiles={
  ...baseProfiles,
  'tractor-cab':{zMin:0,zMax:4.0,uncertaintyMargin:0.02}
 };
 const overlap=planner.createClearanceChecker([gate[2]],{
  ...calibratedGeometry,roadSurface:flatRoadSurface,vehicleVerticalProfiles:overlapProfiles
 })(q);
 const cabOverlap=overlap.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabOverlap);
 assert.equal(cabOverlap.verticalStatus,'vertical-overlap');
 assert.equal(cabOverlap.distance,0);
});

test('gate lintel never claims vertical separation for a cab with unmeasured independent mount travel',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const axle=()=>({left:{compression:0.03,rebound:0.04,uncertainty:0.005},right:{compression:0.03,rebound:0.04,uncertainty:0.005}});
 const suspensionTravel={tractor:{front:axle(),rear:axle()},trailer:{axle1:axle(),axle2:axle(),axle3:axle()}};
 const geometry={
  ...params,wheelbaseUncertainty:0.02,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.02,
  tractorRearTrack:2.05,tractorRearTrackUncertainty:0.02,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  trailerTrack:2.11,trailerTrackUncertainty:0.02,
  suspensionTravel
 };
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:8,postWidth:0.2,depth:8,heading:0,
  lintel:{clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,span:8.01,spanUncertainty:0.01,depth:8,depthUncertainty:0.01}
 });
 const profiles={
  'tractor-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'tractor-cab':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'trailer-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02}
 };
 const result=planner.createClearanceChecker([gate[2]],{
  ...geometry,roadSurface:flatRoadSurface,vehicleVerticalProfiles:profiles
 })(q);
 const cab=result.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cab);
 assert.ok(cab.verticalUnverifiedObstacleCount>0);
 assert.equal(cab.verticalStatus,'vehicle-height-unverified');
 assert.equal(cab.distance,0);
});

test('gate lintel requires separate left and right mirror deflection bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const axle=()=>({left:{compression:0.03,rebound:0.04,uncertainty:0.005},right:{compression:0.03,rebound:0.04,uncertainty:0.005}});
 const geometry={
  ...params,wheelbaseUncertainty:0.02,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.02,
  tractorRearTrack:2.05,tractorRearTrackUncertainty:0.02,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  trailerTrack:2.11,trailerTrackUncertainty:0.02,
  suspensionTravel:{tractor:{front:axle(),rear:axle()},trailer:{axle1:axle(),axle2:axle(),axle3:axle()}},
  cabMountVerticalTravel:{min:-0.01,max:0.01,uncertainty:0.005},
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:8,postWidth:0.2,depth:8,heading:0,
  lintel:{clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,span:8.01,spanUncertainty:0.01,depth:8,depthUncertainty:0.01}
 });
 const profiles={
  'tractor-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'tractor-cab':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'trailer-body':{zMin:0,zMax:3.5,uncertaintyMargin:0.02},
  'mirror':{zMin:0,zMax:3.5,uncertaintyMargin:0.02}
 };
 const unbounded=planner.createClearanceChecker([gate[2]],{
  ...geometry,roadSurface:flatRoadSurface,vehicleVerticalProfiles:profiles
 })(q).perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(unbounded);
 assert.ok(unbounded.verticalUnverifiedObstacleCount>0);
 assert.equal(unbounded.verticalStatus,'vehicle-height-unverified');
 assert.equal(unbounded.distance,0);
 const bounded=planner.createClearanceChecker([gate[2]],{
  ...geometry,roadSurface:flatRoadSurface,vehicleVerticalProfiles:profiles,
  mirrorVerticalDeflection:{
   left:{min:-0.01,max:0.01,uncertainty:0.005},
   right:{min:-0.02,max:0.015,uncertainty:0.006}
  }
 })(q).perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(bounded);
 assert.equal(bounded.verticalUnverifiedObstacleCount,0);
 assert.ok(bounded.verticalEvaluatedObstacleCount>0);
 assert.equal(bounded.verticalStatus,'vertical-separated');
 assert.ok(bounded.verticalGap>0);
});

test('gate lintel never claims vertical separation when vehicle height profiles are missing',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:8,postWidth:0.2,depth:8,heading:0,
  lintel:{
   clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,
   span:8.01,spanUncertainty:0.01,depth:8,depthUncertainty:0.01
  }
 });
 const result=planner.createClearanceChecker([gate[2]],{...params,roadSurface:flatRoadSurface})(q);
 const cab=result.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cab);
 assert.ok(cab.verticalUnverifiedObstacleCount>0);
 assert.equal(cab.verticalStatus,'vehicle-height-unverified');
 assert.equal(cab.distance,0);
});

test('all vertical obstacles including gate lintels remain horizontal-only without a calibrated road surface',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:8,postWidth:0.2,depth:8,heading:0,
  lintel:{
   clearHeight:3.8,clearHeightUncertainty:0.03,floorDatumUncertainty:0.02,
   thickness:0.25,thicknessUncertainty:0.01,
   span:8.01,spanUncertainty:0.01,depth:8,depthUncertainty:0.01
  }
 });
 const obstacle=[gate[2]];
 const profiles={
  'tractor-body':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'tractor-cab':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-body':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'mirror':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'tractor-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
 };
 const result=planner.createClearanceChecker(obstacle,{...params,vehicleVerticalProfiles:profiles})(q);
 const cab=result.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cab);
 assert.equal(cab.verticalStatus,'road-surface-unverified');
 assert.equal(cab.roadSurfaceStatus,'road-surface-unverified-horizontal-only');
 assert.equal(cab.verticalEvaluatedObstacleCount,0);
 assert.ok(cab.verticalUnverifiedObstacleCount>0);
 assert.equal(cab.distance,0);
 const wheelProfiles={
  'tractor-front-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'tractor-rear-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-axle-1-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-axle-2-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
  'trailer-axle-3-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
 };
 const wheelResult=planner.analyzeWheelTrajectoryClearance(
  [{...q,gear:1,steer:0,stepDistance:0}],obstacle,
  {...params,vehicleVerticalProfiles:wheelProfiles}
 );
 assert.equal(wheelResult.roadSurfaceStatus,'road-surface-unverified-horizontal-only');
 assert.equal(wheelResult.verticalEvaluatedChecks,0);
 assert.ok(wheelResult.verticalUnverifiedChecks>0);
});

test('oriented gate jamb polygons participate in whole-vehicle clearance',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const narrow=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:3,postWidth:0.2,depth:0.6,heading:Math.PI/2
 });
 const wide=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:4,postWidth:0.2,depth:0.6,heading:Math.PI/2
 });
 const narrowClearance=planner.clearance(q,narrow,params).distance;
 const wideClearance=planner.clearance(q,wide,params).distance;
 assert.ok(narrowClearance>0.20&&narrowClearance<0.225,'uncertainty must conservatively reduce the nominal 3 m opening clearance');
 assert.ok(wideClearance>0.70&&wideClearance<0.725,'uncertainty must conservatively reduce the nominal 4 m opening clearance');
 assert.ok(wideClearance>narrowClearance);
});

test('convex polygon inflation is finite, outward and rejects concave geometry',()=>{
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:0,centerY:0,clearWidth:4,postWidth:0.2,depth:0.6,heading:0.37
 });
 const original=gate[0].polygon;
 const expanded=planner.inflateConvexPolygon(original,0.1);
 assert.equal(expanded.length,4);
 assert.ok(planner.validateObstacles([{polygon:expanded}]).length===0);
 const bounds=points=>({
  minX:Math.min(...points.map(point=>point.x)),
  maxX:Math.max(...points.map(point=>point.x)),
  minY:Math.min(...points.map(point=>point.y)),
  maxY:Math.max(...points.map(point=>point.y))
 });
 const before=bounds(original),after=bounds(expanded);
 assert.ok(after.minX<before.minX&&after.maxX>before.maxX);
 assert.ok(after.minY<before.minY&&after.maxY>before.maxY);
 const concave=[{x:0,y:0},{x:2,y:0},{x:1,y:0.5},{x:2,y:2},{x:0,y:2}];
 assert.ok(planner.validateObstacles([{polygon:concave}]).length>0);
 const star=Array.from({length:5},(_,index)=>{
  const vertex=(index*2)%5;
  const angle=-Math.PI/2+2*Math.PI*vertex/5;
  return {x:Math.cos(angle),y:Math.sin(angle)};
 });
 assert.ok(planner.validateObstacles([{polygon:star}]).length>0,'self-intersecting star polygons must not be accepted as collision obstacles');
});

test('planner routes the full articulated vehicle through an oriented polygon gate',()=>{
 const gate=planner.createGateObstacles({widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  centerX:12,centerY:0,clearWidth:6,postWidth:0.25,depth:0.6,heading:Math.PI/2
 });
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:25,y:0},
  params,obstacles:gate,integrate,
  maxExpansions:5000,minClearance:0.30,
  bounds:{minX:-18,maxX:32,minY:-12,maxY:12}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.minimumClearanceLowerBound>=0.30-1e-6);
 for(const q of result.states.slice(1)){
  assert.ok(planner.clearance(q,gate,params).distance>=0.30-1e-6,
   'tractor, cab and trailer contours must clear both oriented gate jambs');
 }
});

test('articulated planner passes through a two-pallet clearance gate',()=>{
 const obstacles=[
  {x:12,y:3,w:1.2,h:2,name:'upper pallet'},
  {x:12,y:-3,w:1.2,h:2,name:'lower pallet'}
 ];
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:25,y:0},
  params,obstacles,integrate,
  maxExpansions:5000,
  minClearance:0.30,
  bounds:{minX:-18,maxX:32,minY:-12,maxY:12}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(result.minimumClearanceLowerBound>=0.30-1e-6,'continuous-step bound must preserve the gate clearance');
 assert.ok(result.minimumClearanceDetail,'route should expose the nearest sampled clearance detail');
 assert.ok(result.minimumClearanceDetail.vehiclePart);
 assert.ok(result.minimumClearanceDetail.obstacle);
 assert.ok(result.minimumClearanceDetail.state);
 assert.ok(result.sweptClearanceDetail,'route should identify the segment responsible for its lower bound');
 assert.ok(Number.isFinite(result.sweptClearanceDetail.lowerBound));
 for(const q of result.states.slice(1)){
  assert.ok(planner.clearance(q,obstacles,params).distance>=0.30-1e-6,'entire articulated footprint must clear both pallets');
 }
});

test('articulated planner rejects an initial tractor or trailer collision',()=>{
 const obstacles=[{x:0,y:0,w:1,h:1,name:'blocking pallet'}];
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:8,y:0},
  params,obstacles,integrate,
  maxExpansions:1000
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'start-collision');
});


test('swept displacement bound covers every tractor, cab and trailer vertex in forward and reverse steps',()=>{
 const cases=[
  {q:{x:0,y:0,psi:0.2,psiT:-0.4},steer:Math.PI/7,gear:1},
  {q:{x:1,y:-2,psi:-0.3,psiT:0.55},steer:-Math.PI/7,gear:-1},
  {q:{x:-3,y:1,psi:1.1,psiT:-0.1},steer:0.24,gear:1}
 ];
 for(const item of cases){
  const globalRate=planner.sweptDisplacementPerMeter(item.steer,params);
  const rate=planner.sweptDisplacementPerMeter(item.steer,params,item.q,0.05);
  assert.ok(rate<=globalRate+1e-9,'local articulation bound should not exceed the all-angle bound');
  const initial=planner.polygons(item.q,params);
  for(let sample=1;sample<=8;sample++){
   const distance=0.05*sample/8;
   const next=physics.rk4(item.q,item.gear*0.7,item.steer,distance/0.7,params);
   const moved=planner.polygons(next,params);
   for(let body=0;body<initial.length;body++)for(let vertex=0;vertex<initial[body].length;vertex++){
    const a=initial[body][vertex],b=moved[body][vertex];
    const displacement=Math.hypot(b.x-a.x,b.y-a.y);
    assert.ok(displacement<=rate*distance+1e-8,
     'swept bound must cover every body vertex between sampled poses');
   }
  }
 }
});

test('swept displacement bound rejects missing or incomplete vehicle geometry',()=>{
 assert.throws(()=>planner.sweptDisplacementPerMeter(0,null),/missing/i);
 assert.throws(()=>planner.sweptDisplacementRatesPerMeter(0,null),/missing/i);
 assert.throws(()=>planner.sweptDisplacementPerMeter(0,{...params,kingpinAxles:0}),/invalid/i);
 assert.throws(()=>planner.sweptDisplacementPerMeter(0,params,null,0),/positive/i);
});

test('planner rejects a start position already inside the requested clearance reserve',()=>{
 const obstacles=[{x:6,y:0,w:1,h:1,name:'nearby pallet'}];
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:8,y:0},
  params,obstacles,integrate,
  minClearance:0.65,
  maxExpansions:1000
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'start-clearance-insufficient');
 assert.ok(result.startClearance<result.requiredClearance);
});

test('planner adaptively shortens reverse steps near the requested clearance reserve',()=>{
 const obstacles=[{x:5.82,y:0,w:1,h:1,name:'front pallet'}];
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:-2,y:0},
  params,obstacles,integrate,
  minClearance:0.30,
  maxExpansions:5000,
  bounds:{minX:-18,maxX:18,minY:-12,maxY:12}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.ok(Math.hypot(result.states[1].x-result.states[0].x,result.states[1].y-result.states[0].y)<0.05,
  'the first step should be shorter than the normal 0.05 m step near the clearance reserve');
 assert.ok(result.minimumClearanceLowerBound>=0.30-1e-6);
 assert.ok(result.states.some((q,i)=>i>0&&q.gear===-1),'the route should use reverse to move away from the obstacle');
});

test('start recommendation identifies the first steering side after a straight lead-in',()=>{
 const states=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.2,y:0,gear:1,steer:0},
  {x:0.4,y:0,gear:1,steer:0.12},
  {x:0.6,y:0.02,gear:1,steer:0.12}
 ];
 const result=planner.recommendStart(states);
 assert.equal(result.ok,true);
 assert.equal(result.initialGear,1);
 assert.equal(result.firstTurn,'left');
 assert.equal(result.steeringWheelDirection,'left');
 assert.equal(result.firstTurnGear,1);
 assert.equal(result.tractorYawDirection,'left');
 assert.equal(result.firstTurnAfterGearChange,false);
 assert.ok(Math.abs(result.firstTurnDistance-0.4)<1e-9);
});

test('start recommendation keeps steering-wheel direction explicit during reverse',()=>{
 const result=planner.recommendStart([
  {x:0,y:0,gear:1,steer:0},
  {x:-0.1,y:0,gear:-1,steer:-0.16},
  {x:-0.2,y:-0.01,gear:-1,steer:-0.16}
 ]);
 assert.equal(result.initialGear,-1);
 assert.equal(result.firstTurn,'right');
 assert.equal(result.steeringWheelDirection,'right');
 assert.equal(result.firstTurnGear,-1);
 assert.equal(result.tractorYawDirection,'left');
 assert.equal(result.firstTurnAfterGearChange,false);
});

test('start recommendation reports a turn that begins after a gear change',()=>{
 const result=planner.recommendStart([
  {x:0,y:0,gear:1,steer:0},
  {x:0.3,y:0,gear:1,steer:0},
  {x:0.3,y:0,gear:-1,steer:0},
  {x:0.2,y:0,gear:-1,steer:0.12}
 ]);
 assert.equal(result.initialGear,1);
 assert.equal(result.firstTurn,'left');
 assert.equal(result.firstTurnGear,-1);
 assert.equal(result.tractorYawDirection,'right');
 assert.equal(result.firstTurnAfterGearChange,true);
 assert.ok(Math.abs(result.firstTurnDistance-0.4)<1e-9);
});

test('start recommendation reports straight travel when no steering input is planned',()=>{
 const result=planner.recommendStart([
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0},
  {x:1,y:0,gear:1,steer:0}
 ]);
 assert.equal(result.initialGear,1);
 assert.equal(result.firstTurn,null);
 assert.equal(result.firstTurnDistance,null);
});

test('start recommendation rejects a route without movement samples',()=>{
 assert.equal(planner.recommendStart([{x:0,y:0}]).reason,'route-too-short');
});


test('start recommendation rejects missing or invalid gear instead of assuming forward',()=>{
 const base=[{x:0,y:0,gear:1,steer:0},{x:0.5,y:0,gear:1,steer:0.12}];
 const missing=base.map(state=>({...state}));
 delete missing[1].gear;
 assert.equal(planner.recommendStart(missing).reason,'invalid-route-gear');
 for(const gear of [0,2,'1',NaN]){
  const states=base.map(state=>({...state,gear}));
  assert.equal(planner.recommendStart(states).reason,'invalid-route-gear');
 }
});

test('start recommendation rejects missing or non-finite steering instead of assuming straight',()=>{
 const base=[{x:0,y:0,gear:1,steer:0},{x:0.5,y:0,gear:1,steer:0.12}];
 const missing=base.map(state=>({...state}));
 delete missing[1].steer;
 assert.equal(planner.recommendStart(missing).reason,'invalid-route-steering');
 for(const steer of [NaN,Infinity,'0.12',null]){
  const states=base.map(state=>({...state,steer}));
  assert.equal(planner.recommendStart(states).reason,'invalid-route-steering');
 }
});

test('start recommendation validates all later controls even after the first significant turn',()=>{
 const invalidGear=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0.12},
  {x:1,y:0,gear:0,steer:0}
 ];
 const invalidSteering=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0.12},
  {x:1,y:0,gear:1,steer:NaN}
 ];
 assert.deepEqual(planner.recommendStart(invalidGear),{ok:false,reason:'invalid-route-gear',index:2});
 assert.deepEqual(planner.recommendStart(invalidSteering),{ok:false,reason:'invalid-route-steering',index:2});
});

test('candidate comparison rejects a route with incomplete first-action controls',()=>{
 const states=[{x:0,y:0,gear:1,steer:0},{x:0.5,y:0,gear:1}];
 const result=planner.compareStartCandidates([{states,cost:1}]);
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-candidate-route');
});

test('start recommendation ignores zero and invalid steering thresholds',()=>{
 const states=[{x:0,y:0,gear:1,steer:0},{x:0.5,y:0,gear:1,steer:0}];
 assert.equal(planner.recommendStart(states,{steeringThreshold:0}).firstTurn,null);
 assert.equal(planner.recommendStart(states,{steeringThreshold:-1}).firstTurn,null);
});

test('planner rejects a three-axle group that extends beyond the trailer body before search',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:5,y:0},
  params:{...params,trailerAxleSpacing:5},obstacles:[],integrate,
  maxExpansions:100
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
 assert.equal(result.expanded,0);
 assert.ok(result.errors.some(message=>message.includes('trailerAxleSpacing')));
});

test('planner rejects invalid vehicle geometry before collision checking or search',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:5,y:0},
  params:{...params,trailerWidth:NaN},obstacles:[],integrate,
  maxExpansions:1000
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
 assert.equal(result.expanded,0);
 assert.ok(result.errors.some(message=>message.includes('trailerWidth')));
});

test('planner rejects malformed start states and zero-size obstacles',()=>{
 const badStart=planner.plan({
  start:{x:0,y:0,psi:Infinity,psiT:0},goal:{x:5,y:0},
  params,obstacles:[],integrate,maxExpansions:1000
 });
 assert.equal(badStart.reason,'invalid-input');
 assert.ok(badStart.errors.some(message=>message.includes('Начальное состояние')));
 const badObstacle=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:5,y:0},
  params,obstacles:[{x:2,y:0,w:0,h:1}],integrate,maxExpansions:1000
 });
 assert.equal(badObstacle.reason,'invalid-input');
 assert.ok(badObstacle.errors.some(message=>message.includes('положительные ширину/высоту')));
});

test('direct clearance checks fail closed for malformed obstacles',()=>{
 assert.throws(()=>planner.createClearanceChecker([{x:1,y:2,w:1,h:0}],params),/Некорректные препятствия/);
});


test('swept displacement bound remains conservative across articulation extrema, angle wrap and both gears',()=>{
 const betaValues=[
  -2.8,
  -Math.PI/2-0.02,
  -Math.PI/2,
  -Math.PI/2+0.02,
  -0.02,
  0.02,
  Math.PI/2-0.02,
  Math.PI/2,
  Math.PI/2+0.02,
  2.8
 ];
 const steeringValues=[-Math.PI/7,-0.24,0,0.24,Math.PI/7];
 const maxDistance=0.05;
 for(const beta of betaValues)for(const steer of steeringValues)for(const gear of [-1,1]){
  const q={x:0.7,y:-1.2,psi:3.05,psiT:3.05-beta};
  const rate=planner.sweptDisplacementPerMeter(steer,params,q,maxDistance);
  const initial=planner.polygons(q,params);
  for(let sample=1;sample<=40;sample++){
   const distance=maxDistance*sample/40;
   const next=physics.rk4(q,gear*0.7,steer,distance/0.7,params);
   const moved=planner.polygons(next,params);
   for(let body=0;body<initial.length;body++)for(let vertex=0;vertex<initial[body].length;vertex++){
    const a=initial[body][vertex],b=moved[body][vertex];
    const displacement=Math.hypot(b.x-a.x,b.y-a.y);
    assert.ok(displacement<=rate*distance+1e-8,
     `swept bound underestimates body ${body+1} vertex ${vertex+1} at beta=${beta}, steer=${steer}, gear=${gear}, distance=${distance}`);
   }
  }
 }
});

test('swept bound uses the exact axle-centered trailer corner radius across long kingpin offsets',()=>{
 const configurations=[
  params,
  {...params,kingpinAxles:25,trailerLength:30,trailerWidth:2.55},
  {...params,kingpinAxles:27,trailerLength:30,trailerWidth:5},
  {...params,trailerAxleSpacing:0,trailerAxleSpacing12:0.8,trailerAxleSpacing23:1.6}
 ];
 const betaValues=[-2.9,-Math.PI/2,-0.3,0.2,Math.PI/2,2.9];
 const steeringValues=[-Math.PI/7,0,Math.PI/7];
 for(const p of configurations){
  for(const steer of steeringValues){
   const yaw=Math.abs(Math.tan(steer)/p.wheelbase);
   const a=p.hitchOffset*yaw;
   const trailerKingpinToFront=p.trailerKingpinToFront??1.5;
   const front=p.kingpinAxles+trailerKingpinToFront;
   const rear=p.kingpinAxles-(p.trailerLength-trailerKingpinToFront);
   const trailerTrack=p.trailerTrack??(p.trailerWidth+0.24);
   const tireWidth=p.tireWidth??0.44;
   const tireHalfLength=(p.tireLength??0.72)/2;
   const wheelLongitudinals=physics.trailerAxleOffsets(p)
    .flatMap(offset=>[offset-tireHalfLength,offset+tireHalfLength]);
   const halfWidth=Math.max(p.trailerWidth/2,(trailerTrack+tireWidth)/2);
   let trailerRate=0;
   for(const coupling of [-a,a]){
    for(const longitudinal of [front,rear,...wheelLongitudinals]){
     for(const lateral of [-halfWidth,halfWidth]){
      const m11=1+coupling*lateral/p.kingpinAxles;
      const m12=coupling-lateral/p.kingpinAxles;
      const m21=-coupling*longitudinal/p.kingpinAxles;
      const m22=longitudinal/p.kingpinAxles;
      const c1=m11*m11+m21*m21;
      const c2=m12*m12+m22*m22;
      const cross=m11*m12+m21*m22;
      const lambda=0.5*(c1+c2+Math.hypot(c1-c2,2*cross));
      trailerRate=Math.max(trailerRate,Math.sqrt(Math.max(0,lambda)));
     }
    }
   }
   const expected=Math.max(
    1+Math.hypot(5,2.55/2)*yaw,
    1+(2.1+Math.hypot(1.35,2.25/2))*yaw,
    trailerRate
   );
   for(const beta of betaValues){
    for(const gear of [-1,1]){
     const q={x:0.7,y:-1.2,psi:3.05,psiT:3.05-beta};
     const rate=planner.sweptDisplacementPerMeter(steer,p,q,0.05);
     assert.ok(Math.abs(rate-expected)<1e-10,
      'swept rate should equal the maximum spectral bound for all accepted body corners');
     const initial=planner.polygons(q,p);
     for(let sample=1;sample<=20;sample++){
      const distance=0.05*sample/20;
      const next=physics.rk4(q,gear*0.7,steer,distance/0.7,p);
      const moved=planner.polygons(next,p);
      for(let body=0;body<initial.length;body++)for(let vertex=0;vertex<initial[body].length;vertex++){
       const from=initial[body][vertex],to=moved[body][vertex];
       const displacement=Math.hypot(to.x-from.x,to.y-from.y);
       assert.ok(displacement<=rate*distance+1e-7,
        `swept bound underestimates body ${body+1} vertex ${vertex+1} for kingpinAxles=${p.kingpinAxles}, beta=${beta}, steer=${steer}, gear=${gear}`);
      }
     }
    }
   }
  }
 }
});


test('route segment distance prefers integrated path length and validates the coordinate chord',()=>{
 const curved=planner.routeSegmentDistance(
  {x:0,y:0},{x:0.5,y:0.5,stepDistance:1},1,'test'
 );
 assert.equal(curved.source,'integration-stepDistance');
 assert.equal(curved.distance,1);
 assert.ok(Math.abs(curved.chordSpacing-Math.hypot(0.5,0.5))<1e-12);
 const fallback=planner.routeSegmentDistance({x:0,y:0},{x:0.5,y:0.5},1,'test');
 assert.equal(fallback.source,'coordinate-chord-fallback');
 assert.equal(fallback.distance,fallback.chordSpacing);
 assert.throws(()=>planner.routeSegmentDistance(
  {x:0,y:0},{x:0.2,y:0,stepDistance:0.1},1,'test'
 ),/moves farther than its integration stepDistance/);
});

test('articulation exposure locates the peak angle and cumulative route distance',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0},
  {x:1,y:0,psi:0.2,psiT:0.1,gear:1,steer:0.1},
  {x:3,y:0,psi:Math.PI/3,psiT:0,gear:-1,steer:-0.12},
  {x:4,y:0,psi:0.3,psiT:0.2,gear:-1,steer:0}
 ]);
 assert.equal(result.stateIndex,2);
 assert.equal(result.segmentIndex,1);
 assert.equal(result.gear,-1);
 assert.ok(Math.abs(result.maxAngleDegrees-60)<1e-9);
 assert.ok(Math.abs(result.distanceAlongRoute-3)<1e-9);
 assert.equal(result.distanceSource,'coordinate-chord-fallback');
 assert.equal(result.stepDistanceSegmentCount,0);
 assert.equal(result.chordFallbackSegmentCount,3);
 assert.ok(Math.abs(result.maxSampleChordSpacing-2)<1e-12);
 assert.deepEqual(result.state,{x:3,y:0,psi:Math.PI/3,psiT:0,gear:-1,steer:-0.12,gearKnown:true,steerKnown:true});
 assert.equal(result.sampleCount,4);
 assert.ok(Math.abs(result.maxSampleSpacing-2)<1e-12);
 assert.ok(result.maxAdjacentAngleChangeDegrees>50);
 const expectedPerMeter=Math.abs(Math.atan2(Math.sin(0.1-Math.PI/3),Math.cos(0.1-Math.PI/3)))*180/Math.PI;
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDegrees-expectedPerMeter)<1e-9);
 assert.equal(result.maxSampledAngleChangePerMeterSegmentIndex,2);
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDistanceAlongRoute-3.5)<1e-12);
 assert.equal(result.zeroDistanceAngleChangeCount,0);
 assert.equal(result.samplingMethod,'discrete-route-states');
 assert.equal(result.continuousPeakVerified,false);
});

test('articulation peak does not invent gear or steering for an unknown initial pose',()=>{
 const result=planner.articulationExposure([{
  x:0,y:0,psi:0.6,psiT:0,gear:1,gearKnown:false,steer:0,steerKnown:false
 }]);
 assert.equal(result.gear,null);
 assert.equal(result.gearKnown,false);
 assert.equal(result.steerKnown,false);
 assert.equal(result.state.gear,null);
 assert.equal(result.state.steer,null);
 assert.equal(result.state.gearKnown,false);
 assert.equal(result.state.steerKnown,false);
});

test('articulation exposure reports maximum sampled angle change per metre on the tightest segment',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0},
  {x:2,y:0,psi:0.1,psiT:0},
  {x:3,y:0,psi:0.3,psiT:0}
 ]);
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDegrees-(0.2*180/Math.PI))<1e-9);
 assert.equal(result.maxSampledAngleChangePerMeterSegmentIndex,1);
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDistanceAlongRoute-2.5)<1e-12);
 assert.equal(result.zeroDistanceAngleChangeCount,0);
});

test('articulation exposure uses planner stepDistance instead of the shorter coordinate chord',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0,stepDistance:0},
  {x:0.5,y:0.5,psi:0.2,psiT:0,stepDistance:1.0},
  {x:0.7,y:1.0,psi:0.4,psiT:0,stepDistance:0.6}
 ]);
 const angleChangeDegrees=0.2*180/Math.PI;
 assert.equal(result.distanceSource,'integration-stepDistance');
 assert.equal(result.stepDistanceSegmentCount,2);
 assert.equal(result.chordFallbackSegmentCount,0);
 assert.ok(Math.abs(result.distanceAlongRoute-1.6)<1e-12);
 assert.ok(Math.abs(result.maxSampleSpacing-1.0)<1e-12);
 assert.ok(Math.abs(result.maxSampleChordSpacing-Math.hypot(0.5,0.5))<1e-12);
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDegrees-angleChangeDegrees/0.6)<1e-9);
 assert.equal(result.maxSampledAngleChangePerMeterSegmentIndex,1);
 assert.ok(Math.abs(result.maxSampledAngleChangePerMeterDistanceAlongRoute-1.3)<1e-12);
});

test('start recommendation reports first-turn distance using planner stepDistance',()=>{
 const result=planner.recommendStart([
  {x:0,y:0,gear:1,steer:0,stepDistance:0},
  {x:0.5,y:0.5,gear:1,steer:0,stepDistance:1.0},
  {x:0.7,y:1.0,gear:1,steer:0.12,stepDistance:0.6}
 ]);
 assert.equal(result.ok,true);
 assert.equal(result.firstTurn,'left');
 assert.ok(Math.abs(result.firstTurnDistance-1.6)<1e-12);
});

test('articulation exposure rejects an integration stepDistance shorter than its coordinate chord',()=>{
 assert.throws(()=>planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0,stepDistance:0},
  {x:0.2,y:0,psi:0.1,psiT:0,stepDistance:0.1}
 ]),/moves farther than its integration stepDistance/);
});

test('articulation exposure flags angle jumps with no translation and does not invent a per-metre rate',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0},
  {x:0,y:0,psi:0.2,psiT:0}
 ]);
 assert.equal(result.maxSampledAngleChangePerMeterDegrees,null);
 assert.equal(result.maxSampledAngleChangePerMeterSegmentIndex,null);
 assert.equal(result.zeroDistanceAngleChangeCount,1);
});

test('articulation exposure reports zero spacing for a single sampled state',()=>{
 const result=planner.articulationExposure([
  {x:1,y:2,psi:0.2,psiT:0.1,gear:1}
 ]);
 assert.equal(result.sampleCount,1);
 assert.equal(result.maxSampleSpacing,0);
 assert.equal(result.maxAdjacentAngleChangeDegrees,0);
 assert.equal(result.maxSampledAngleChangePerMeterDegrees,null);
 assert.equal(result.maxSampledAngleChangePerMeterSegmentIndex,null);
 assert.equal(result.zeroDistanceAngleChangeCount,0);
 assert.equal(result.distanceSource,'no-segments');
 assert.equal(result.stepDistanceSegmentCount,0);
 assert.equal(result.chordFallbackSegmentCount,0);
 assert.equal(result.continuousPeakVerified,false);
});

test('articulation exposure uses wrapped angular difference near plus and minus pi',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:Math.PI-0.01,psiT:-Math.PI+0.02,gear:1}
 ]);
 assert.ok(Math.abs(result.maxAngleRadians-0.03)<1e-9);
 assert.ok(Math.abs(result.maxAngleDegrees-0.03*180/Math.PI)<1e-9);
});

test('articulation exposure rejects malformed route states',()=>{
 assert.throws(()=>planner.articulationExposure([]),/Route states/);
 assert.throws(()=>planner.articulationExposure([{x:0,y:0,psi:NaN,psiT:0}]),/invalid coordinates/);
});


test('start recommendation mirrors steering side and tractor yaw on a mirrored route',()=>{
 const route=[
  {x:0,y:0,psi:0,psiT:0,gear:-1,steer:0},
  {x:-0.4,y:0.02,psi:-0.04,psiT:-0.01,gear:-1,steer:0.12},
  {x:-0.8,y:0.10,psi:-0.08,psiT:-0.02,gear:-1,steer:0.12}
 ];
 const mirrored=route.map(state=>({
  ...state,y:-state.y,psi:-state.psi,psiT:-state.psiT,steer:-state.steer
 }));
 const originalAdvice=planner.recommendStart(route);
 const mirroredAdvice=planner.recommendStart(mirrored);
 assert.equal(originalAdvice.firstTurn,'left');
 assert.equal(mirroredAdvice.firstTurn,'right');
 assert.equal(originalAdvice.tractorYawDirection,'right');
 assert.equal(mirroredAdvice.tractorYawDirection,'left');
 assert.equal(originalAdvice.initialGear,mirroredAdvice.initialGear);
 assert.ok(Math.abs(originalAdvice.firstTurnDistance-mirroredAdvice.firstTurnDistance)<1e-12);
});

test('near-equal candidate routes with opposite first turns produce no preferred side',()=>{
 const left=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0.01,gear:1,steer:0.12}
 ];
 const right=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:-0.01,gear:1,steer:-0.12}
 ];
 const result=planner.compareStartCandidates([
  {states:left,cost:10,label:'влево'},
  {states:right,cost:10.1,label:'вправо'}
 ],{costTolerance:0.25});
 assert.equal(result.ok,true);
 assert.equal(result.status,'ambiguous');
 assert.equal(result.recommendation,null);
 assert.ok(result.ambiguousFields.includes('firstTurn'));
 assert.equal(result.candidatesCompared,2);
});

test('candidate comparison selects a side only when the alternative is outside the cost tolerance',()=>{
 const left=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0.01,gear:1,steer:0.12}
 ];
 const right=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:-0.01,gear:1,steer:-0.12}
 ];
 const result=planner.compareStartCandidates([
  {states:left,cost:10,label:'влево'},
  {states:right,cost:10.5,label:'вправо'}
 ],{costTolerance:0.25});
 assert.equal(result.ok,true);
 assert.equal(result.status,'preferred');
 assert.equal(result.recommendation.firstTurn,'left');
 assert.deepEqual(result.ambiguousFields,[]);
});

test('candidate comparison labels a single route as unverified against alternatives',()=>{
 const states=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0.12}
 ];
 const result=planner.compareStartCandidates([{states,cost:5}]);
 assert.equal(result.ok,true);
 assert.equal(result.status,'single-candidate');
 assert.equal(result.recommendation.firstTurn,'left');
 assert.equal(result.candidatesCompared,1);
});

test('candidate comparison rejects invalid candidate costs and routes',()=>{
 const states=[{x:0,y:0,gear:1,steer:0},{x:0.5,y:0,gear:1,steer:0.12}];
 assert.equal(planner.compareStartCandidates([{states,cost:NaN}]).reason,'invalid-candidate-cost');
 assert.equal(planner.compareStartCandidates([{states:[{x:0,y:0}],cost:1}]).reason,'invalid-candidate-route');
});


test('planner enforces a constrained initial gear and steering side',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.12,0.05/0.7,params);
 const result=planner.plan({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,maxExpansions:300,
  positionTolerance:0.001,headingTolerance:0.001,
  maxTerminalArticulation:0.5,
  firstActionConstraint:{initialGear:1,firstTurn:'left'}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 const advice=planner.recommendStart(result.states);
 assert.equal(advice.initialGear,1);
 assert.equal(advice.firstTurn,'left');
});

test('planner rejects malformed first-action constraints',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:3,y:0},
  params,obstacles:[],integrate,maxExpansions:100,
  firstActionConstraint:{initialGear:0,firstTurn:'straight'}
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
 assert.ok(result.errors.some(message=>message.includes('Ограничение первого действия')));
});

test('multi-start planner searches a free route and four constrained first actions',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.12,0.05/0.7,params);
 const result=planner.planAlternatives({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  maxExpansions:1200,alternativeMaxExpansions:1200,
  positionTolerance:0.1,headingTolerance:0.04,
  maxTerminalArticulation:0.5
 });
 assert.equal(result.candidatesAttempted,5);
 assert.ok(result.candidatesFound>=1,JSON.stringify(result));
 assert.ok(result.candidateSummaries.some(candidate=>candidate.label==='вперёд, руль влево'),
  'the matching constrained forward-left route should be found');
 assert.ok(result.candidateSummaries.every(candidate=>Number.isFinite(candidate.cost)));
 assert.ok(result.candidateSummaries.every(candidate=>
  candidate.axleScrubExposure&&candidate.axleScrubExposure.includedInCandidateCost===false
 ));
 assert.ok(result.candidateSummaries.every(candidate=>
  Math.abs(candidate.cost-Object.values(candidate.scoreComponents).reduce((sum,value)=>sum+value,0))<1e-7
 ),'the geometric axle scrub diagnostic must not change the existing heuristic cost');
 assert.ok(result.candidateSummaries.every(candidate=>candidate.steeringWheelDirection===candidate.firstTurn));
 assert.ok(Array.isArray(result.candidateRoutes),'all successful or ambiguous searches must retain candidate trajectories for pose screening');
 assert.equal(result.candidateRoutes.length,result.candidatesFound);
 assert.ok(result.candidateRoutes.every(candidate=>
  Array.isArray(candidate.states)&&candidate.states.length>=2&&
  Number.isFinite(candidate.metrics?.pathLength)&&Number.isFinite(candidate.metrics?.gearChanges)&&
  candidate.metrics?.axleScrubExposure&&
  candidate.metrics.axleScrubExposure.includedInCandidateCost===false&&
  candidate.recommendation
 ));
 assert.ok(result.candidateRoutes.every(candidate=>{
  const exposure=candidate.metrics.axleScrubExposure;
  return exposure.status==='complete'?
   Array.isArray(exposure.cumulativeAbsoluteLateralTravelByAxle)&&
    exposure.cumulativeAbsoluteLateralTravelByAxle.length===3&&
    exposure.cumulativeAbsoluteLateralTravelByAxle.every(Number.isFinite):
   exposure.status==='incomplete'||exposure.status==='not-assessed';
 }));
 if(result.ok){
  assert.ok(['single-candidate','preferred'].includes(result.status));
  assert.ok(result.states.length>1);
  assert.ok(result.recommendation);
  assert.ok(result.recommendationEvidence?.axleScrubExposureComparison);
  assert.equal(result.trajectoryClearance.parts.length,3);
 }else{
  assert.equal(result.reason,'ambiguous-start');
  assert.equal(result.comparison.recommendation,null);
  assert.ok(result.candidateRoutes.every(candidate=>candidate.trajectoryClearance?.parts?.length===3),
   'ambiguous alternatives must retain their per-part trajectory diagnostics');
 }
});

test('start-action evidence compares axle scrub per axle without changing the candidate cost',()=>{
 const components={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const selected={
  cost:10,initialGear:1,firstTurn:'left',steeringWheelDirection:'left',
  firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:0.5,
  scoreComponents:{...components},
  axleScrubExposure:{status:'complete',includedInCandidateCost:false,
   cumulativeAbsoluteLateralTravelByAxle:[1.2,0.8,1.4]}
 };
 const alternative={
  cost:11,initialGear:-1,firstTurn:'right',steeringWheelDirection:'right',
  firstTurnGear:-1,tractorYawDirection:'left',firstTurnDistance:0.7,
  scoreComponents:{pathLength:11,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',includedInCandidateCost:false,
   cumulativeAbsoluteLateralTravelByAxle:[1.0,0.9,1.1]}
 };
 const result=planner.explainStartActionComparison([selected,alternative],0);
 assert.equal(result.ok,true);
 assert.equal(result.axleScrubExposureComparison.status,'diagnostic-only');
 const deltas=result.axleScrubExposureComparison.alternativeMinusSelectedByAxle;
 assert.ok(Math.abs(deltas[0]+0.2)<1e-12);
 assert.ok(Math.abs(deltas[1]-0.1)<1e-12);
 assert.ok(Math.abs(deltas[2]+0.3)<1e-12);
 assert.equal(result.axleScrubExposureComparison.includedInCandidateCost,false);
 assert.equal(result.scoreDelta,1);
});

test('scrub spacing intervals classify only separations that remain disjoint',()=>{
 const components={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const selected={
  cost:10,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
  scoreComponents:{...components},
  axleScrubExposure:{status:'complete',includedInCandidateCost:false,
   cumulativeAbsoluteLateralTravelByAxle:[1.2,0.8,1.4],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.05,0,0.10]}
 };
 const alternative={
  cost:11,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',
  scoreComponents:{pathLength:11,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',includedInCandidateCost:false,
   cumulativeAbsoluteLateralTravelByAxle:[1.0,0.9,1.1],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.02,0,0.05]}
 };
 const result=planner.explainStartActionComparison([selected,alternative],0);
 const comparison=result.axleScrubExposureComparison.spacingUncertaintyComparison;
 assert.equal(comparison.status,'complete');
 assert.deepEqual(comparison.perAxle.map(item=>item.status),[
  'alternative-lower-within-spacing-bounds',
  'selected-lower-within-spacing-bounds',
  'alternative-lower-within-spacing-bounds'
 ]);
 assert.ok(comparison.perAxle[0].alternativeMinusSelectedInterval.upper<0);
 assert.ok(comparison.perAxle[1].alternativeMinusSelectedInterval.lower>0);
 assert.equal(result.axleScrubExposureComparison.includedInCandidateCost,false);
 assert.equal(result.scoreDelta,1);
});

test('scrub spacing interval comparison reports overlap instead of a winner',()=>{
 const components={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const selected={
  cost:10,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
  scoreComponents:{...components},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:[1,1,1],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.1,0,0.1]}
 };
 const alternative={
  cost:11,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',
  scoreComponents:{pathLength:11,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:[1.05,1,0.95],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.1,0,0.1]}
 };
 const result=planner.explainStartActionComparison([selected,alternative],0);
 const comparison=result.axleScrubExposureComparison.spacingUncertaintyComparison;
 assert.equal(comparison.status,'complete');
 assert.ok(comparison.perAxle.every(item=>item.status==='ordering-overlaps-within-spacing-bounds'));
});

test('scrub spacing interval comparison remains partial when an axle bound is missing',()=>{
 const components={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const selected={
  cost:10,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
  scoreComponents:{...components},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:[1,1,1],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.1,0,null]}
 };
 const alternative={
  cost:11,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',
  scoreComponents:{pathLength:11,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:[1.1,1.1,1.1],
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.1,0,0.1]}
 };
 const result=planner.explainStartActionComparison([selected,alternative],0);
 const comparison=result.axleScrubExposureComparison.spacingUncertaintyComparison;
 assert.equal(comparison.status,'partial');
 assert.equal(comparison.perAxle[0].status,'ordering-overlaps-within-spacing-bounds');
 assert.equal(comparison.perAxle[1].status,'selected-lower-within-spacing-bounds');
 assert.equal(comparison.perAxle[2].status,'not-assessed');
});

test('scrub spacing comparison is not-assessed when no axle has a declared bound',()=>{
 const make=(cost,gear,turn,values)=>({
  cost,initialGear:gear,firstTurn:turn,firstTurnGear:gear,tractorYawDirection:'left',
  scoreComponents:{pathLength:cost,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:values,
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[null,null,null]}
 });
 const result=planner.explainStartActionComparison([
  make(10,1,'left',[1,1,1]),
  make(11,-1,'right',[1.1,1.1,1.1])
 ],0);
 assert.equal(result.axleScrubExposureComparison.spacingUncertaintyComparison.status,'not-assessed');
 assert.equal(result.axleScrubExposureComparison.spacingUncertaintyComparison.reason,'spacing-uncertainty-bound-missing');
});

test('invalid negative scrub spacing uncertainty never produces a comparison',()=>{
 const components={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const make=(cost,gear,turn,values,bounds)=>({
  cost,initialGear:gear,firstTurn:turn,firstTurnGear:gear,tractorYawDirection:'left',
  scoreComponents:{pathLength:cost,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'complete',cumulativeAbsoluteLateralTravelByAxle:values,
   cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:bounds}
 });
 const result=planner.explainStartActionComparison([
  make(10,1,'left',[1,1,1],[0.1,0,-0.1]),
  make(11,-1,'right',[1,1,1],[0.1,0,0.1])
 ],0);
 assert.equal(result.axleScrubExposureComparison.spacingUncertaintyComparison.status,'not-assessed');
 assert.equal(result.axleScrubExposureComparison.spacingUncertaintyComparison.reason,'invalid-spacing-uncertainty-bound');
});

test('scrub comparison stays not-assessed when either candidate is incomplete',()=>{
 const base={pathLength:10,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0};
 const selected={
  cost:10,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
  scoreComponents:{...base},
  axleScrubExposure:{status:'complete',includedInCandidateCost:false,
   cumulativeAbsoluteLateralTravelByAxle:[1,1,1]}
 };
 const alternative={
  cost:11,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',
  scoreComponents:{pathLength:11,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
  axleScrubExposure:{status:'incomplete',includedInCandidateCost:false}
 };
 const result=planner.explainStartActionComparison([selected,alternative],0);
 assert.equal(result.ok,true);
 assert.equal(result.axleScrubExposureComparison.status,'not-assessed');
 assert.equal(result.axleScrubExposureComparison.selectedStatus,'complete');
 assert.equal(result.axleScrubExposureComparison.alternativeStatus,'incomplete');
 assert.equal(result.axleScrubExposureComparison.includedInCandidateCost,false);
 assert.equal(result.axleScrubExposureComparison.alternativeMinusSelectedByAxle,undefined);
});

test('multi-start planner rejects an invalid per-candidate expansion budget',()=>{
 const result=planner.planAlternatives({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[],integrate,alternativeMaxExpansions:0
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
});


test('recommendation sensitivity detects a changed initial action across clearance scenarios',()=>{
 const nominal={
  ok:true,recommendation:{initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left'}
 };
 const reserve={
  ok:true,recommendation:{initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left'}
 };
 const result=planner.compareRecommendationSensitivity(nominal,reserve);
 assert.equal(result.ok,true);
 assert.equal(result.status,'changed');
 assert.equal(result.stable,false);
 assert.ok(result.changedFields.includes('initialGear'));
 assert.ok(result.changedFields.includes('firstTurn'));
});
 
test('recommendation sensitivity reports which obstacle limits each selected scenario',()=>{
 const nominal={
  ok:true,
  recommendation:{initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left'},
  minimumClearanceLowerBound:0.42,
  minimumClearanceDetail:{
   distance:0.48,obstacle:'столб у левого косяка',
   vehiclePart:'тягач',component:'левое переднее колесо тягача'
  },
  sweptClearanceDetail:{
   kind:'segment-lower-bound',lowerBound:0.42,
   referenceObstacle:'столб у левого косяка',referenceVehiclePart:'тягач'
  }
 };
 const envelope={
  ok:true,
  recommendation:{initialGear:1,firstTurn:'right',firstTurnGear:1,tractorYawDirection:'right'},
  minimumClearanceLowerBound:0.31,
  minimumClearanceDetail:{
   distance:0.36,obstacle:'правый столб',
   vehiclePart:'полуприцеп',component:'правое колесо 3-й оси полуприцепа'
  },
  sweptClearanceDetail:{
   kind:'segment-lower-bound',lowerBound:0.31,
   referenceObstacle:'правый столб',referenceVehiclePart:'полуприцеп'
  }
 };
 const result=planner.compareRecommendationSensitivity(nominal,envelope);
 assert.equal(result.status,'changed');
 assert.equal(result.clearanceEvidence.limitingObstacleChanged,true);
 assert.equal(result.clearanceEvidence.limitingVehiclePartChanged,true);
 assert.equal(result.clearanceEvidence.nominal.limitingObstacle,'столб у левого косяка');
 assert.equal(result.clearanceEvidence.nominal.limitingVehiclePart,'тягач');
 assert.equal(result.clearanceEvidence.nominal.minimumClearanceLowerBound,0.42);
 assert.equal(result.clearanceEvidence.nominal.sampled.component,'левое переднее колесо тягача');
 assert.equal(result.clearanceEvidence.reserve.limitingObstacle,'правый столб');
 assert.equal(result.clearanceEvidence.reserve.limitingVehiclePart,'полуприцеп');
 assert.equal(result.clearanceEvidence.reserve.minimumClearanceLowerBound,0.31);
 assert.equal(result.clearanceEvidence.reserve.swept.kind,'segment-lower-bound');
});

test('recommendation sensitivity reports a stable action without claiming global optimality',()=>{
 const action={initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left'};
 const result=planner.compareRecommendationSensitivity(
  {ok:true,recommendation:action,status:'single-candidate'},
  {ok:true,recommendation:{...action},status:'preferred'}
 );
 assert.equal(result.ok,true);
 assert.equal(result.status,'stable');
 assert.equal(result.stable,true);
 assert.deepEqual(result.changedFields,[]);
});
 
test('recommendation sensitivity blocks a materially different first-turn lead-in distance',()=>{
 const nominal={
  ok:true,recommendation:{
   initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
   firstTurnAfterGearChange:false,firstTurnDistance:0.45
  }
 };
 const envelope={
  ok:true,recommendation:{
   initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
   firstTurnAfterGearChange:false,firstTurnDistance:0.90
  }
 };
 const result=planner.compareRecommendationSensitivity(nominal,envelope);
 assert.equal(result.ok,true);
 assert.equal(result.status,'changed');
 assert.ok(result.changedFields.includes('firstTurnDistance'));
 assert.equal(result.firstTurnDistanceTolerance,0.25);
});

test('recommendation sensitivity ignores small first-turn distance variation within tolerance',()=>{
 const action={
  initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',
  firstTurnAfterGearChange:false,firstTurnDistance:0.45
 };
 const result=planner.compareRecommendationSensitivity(
  {ok:true,recommendation:action},
  {ok:true,recommendation:{...action,firstTurnDistance:0.60}}
 );
 assert.equal(result.status,'stable');
 assert.deepEqual(result.changedFields,[]);
});

test('near-equal routes with materially different turn lead-in distances are ambiguous',()=>{
 const earlyTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.45,y:0,gear:1,steer:0.12},
  {x:0.9,y:0.02,gear:1,steer:0.12}
 ];
 const delayedTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.3,y:0,gear:1,steer:0},
  {x:0.6,y:0,gear:1,steer:0},
  {x:0.9,y:0.02,gear:1,steer:0.12},
  {x:1.2,y:0.05,gear:1,steer:0.12}
 ];
 const result=planner.compareStartCandidates([
  {states:earlyTurn,cost:10,label:'ранний поворот'},
  {states:delayedTurn,cost:10.1,label:'поздний поворот'}
 ],{costTolerance:0.25});
 assert.equal(result.ok,true);
 assert.equal(result.status,'ambiguous');
 assert.equal(result.recommendation,null);
 assert.ok(result.ambiguousFields.includes('firstTurnDistance'));
 assert.ok(result.bestCandidate.firstTurnDistance<0.5);
 assert.ok(result.comparableAlternatives[0].firstTurnDistance>0.8);
});

test('uncertainty-aware alternatives add twice the per-side reserve to required clearance',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const result=planner.planAlternativesWithReserve({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,
  minClearance:0.30,measurementUncertainty:0.10
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.requiredClearance,0.50);
 assert.equal(result.sensitivity.status,'stable-start-action');
 assert.equal(result.sensitivity.nominalRequiredClearance,0.30);
 assert.equal(result.sensitivity.reserveRequiredClearance,0.50);
 assert.equal(result.sensitivity.comparison.stable,true);
});
 
test('uncertainty-aware alternatives reject a route that only meets the nominal clearance',()=>{
 const obstacle={x:2,y:2,w:1,h:0.5,name:'near-side wall'};
 const start={x:0,y:0,psi:0,psiT:0};
 const initialClearance=planner.clearance(start,[obstacle],params).distance;
 assert.ok(initialClearance>0.30&&initialClearance<0.50,
  'test obstacle must leave a nominal but not uncertainty-adjusted starting gap');
 const result=planner.planAlternativesWithReserve({
  start,goal:{x:2,y:0},params,obstacles:[obstacle],integrate,
  alternativeMaxExpansions:1200,maxExpansions:1200,
  minClearance:0.30,measurementUncertainty:0.10,
  bounds:{minX:-18,maxX:18,minY:-12,maxY:12}
 });
 assert.equal(result.ok,false,JSON.stringify(result));
 assert.equal(result.reason,'uncertainty-no-route');
 assert.equal(result.sensitivity.status,'no-route-under-reserve');
 assert.equal(result.requiredClearance,0.50);
});
 
test('uncertainty-aware alternatives reject negative or excessive uncertainty',()=>{
 const base={
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[],integrate,alternativeMaxExpansions:100
 };
 assert.equal(planner.planAlternativesWithReserve({...base,measurementUncertainty:-0.01}).reason,'invalid-input');
 assert.equal(planner.planAlternativesWithReserve({...base,measurementUncertainty:5.1}).reason,'invalid-input');
});

test('geometry uncertainty planning uses expanded obstacle and vehicle envelopes',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const result=planner.planAlternativesWithGeometryUncertainty({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  maxExpansions:1200,alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0.05,
  obstacleSizeUncertainty:0.02,
  vehicleFootprintUncertainty:0.03
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.geometrySensitivity.status,'stable-within-bounded-envelope');
 assert.ok(Math.abs(result.geometrySensitivity.obstacleExpansionPerSide-0.06)<1e-12);
 assert.equal(result.geometrySensitivity.footprintExpansionPerEdge,0.03);
 assert.equal(result.geometrySensitivity.kinematicParameterUncertaintyIncluded,false);
});

test('geometry uncertainty envelope rejects a nominal route with insufficient expanded starting clearance',()=>{
 const obstacle={x:2,y:2,w:1,h:0.5,name:'near-side wall'};
 const start={x:0,y:0,psi:0,psiT:0};
 const initial=planner.clearance(start,[obstacle],params).distance;
 assert.ok(initial>0.30&&initial<0.50);
 const result=planner.planAlternativesWithGeometryUncertainty({
  start,goal:{x:2,y:0},params,obstacles:[obstacle],integrate,
  maxExpansions:1200,alternativeMaxExpansions:1200,
  minClearance:0.30,measurementUncertainty:0,costTolerance:0,
  obstaclePositionUncertainty:0.15,
  obstacleSizeUncertainty:0.10,
  vehicleFootprintUncertainty:0.10,
  bounds:{minX:-18,maxX:18,minY:-12,maxY:12}
 });
 assert.equal(result.ok,false,JSON.stringify(result));
 assert.equal(result.reason,'geometry-envelope-no-route');
 assert.equal(result.geometrySensitivity.status,'no-route-under-envelope');
});

test('geometry uncertainty planning rejects invalid bounds and does not mutate inputs',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 const obstacle={x:8,y:4,w:1,h:1,name:'fixture'};
 const obstacleCopy={...obstacle};
 const paramsCopy={...params};
 const base={start,goal:{x:3,y:0},params,obstacles:[obstacle],integrate,alternativeMaxExpansions:100};
 assert.equal(planner.planAlternativesWithGeometryUncertainty({...base,obstaclePositionUncertainty:-0.01}).reason,'invalid-input');
 assert.equal(planner.planAlternativesWithGeometryUncertainty({...base,vehicleFootprintUncertainty:1.1}).reason,'invalid-input');
 assert.deepEqual(obstacle,obstacleCopy);
 assert.deepEqual(params,paramsCopy);
});

test('swept point-displacement bound grows with the outward footprint envelope',()=>{
 const nominal=planner.sweptDisplacementPerMeter(0.2,params);
 const expanded=planner.sweptDisplacementPerMeter(0.2,{...params,footprintUncertainty:0.15});
 assert.ok(expanded>nominal,`expanded bound ${expanded} must exceed nominal ${nominal}`);
});


test('swept displacement bound contains every body-corner displacement across articulation and reverse motion',()=>{
 const distance=0.05;
 const expandedParams={...params,footprintUncertainty:0.15};
 const articulationAngles=Array.from({length:25},(_,index)=>-Math.PI+2*Math.PI*index/24);
 const steeringAngles=[-0.55,-0.30,0,0.30,0.55];
 let checkedCorners=0;
 for(const beta of articulationAngles){
  for(const steer of steeringAngles){
   for(const gear of [-1,1]){
    const start={x:0,y:0,psi:beta,psiT:0};
    const bound=planner.sweptDisplacementPerMeter(steer,expandedParams,start,distance);
    const finish=physics.rk4(start,gear,steer,distance,expandedParams);
    const before=physics.vehiclePolygons(start,expandedParams);
    const after=physics.vehiclePolygons(finish,expandedParams);
    for(let body=0;body<before.length;body++){
     for(let corner=0;corner<before[body].length;corner++){
      const displacement=Math.hypot(
       after[body][corner].x-before[body][corner].x,
       after[body][corner].y-before[body][corner].y
      );
      assert.ok(
       displacement<=bound*distance+1e-9,
       'body '+body+' corner '+corner+' displacement '+displacement+
        ' exceeded bound '+(bound*distance)+' at beta '+beta+
        ', steer '+steer+', gear '+gear
      );
      checkedCorners++;
     }
    }
   }
  }
 }
 assert.equal(checkedCorners,25*5*2*3*4);
});


test('vehicle parameter bounds evaluate all endpoint combinations for one active parameter',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const originalParams={...params};
 const bounds={wheelbase:{min:3.7999,max:3.8}};
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:bounds
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.parameterSensitivity.status,'stable-across-joint-endpoint-combinations');
 assert.equal(result.parameterSensitivity.coverage,'full-endpoint-combinations');
 assert.equal(result.parameterSensitivity.testedScenarioCount,3);
 assert.equal(result.parameterSensitivity.scenarioCount,3);
 assert.equal(result.parameterSensitivity.midpointScenarioCount,1);
 assert.equal(result.parameterSensitivity.testedMidpointScenarioCount,1);
 assert.equal(result.parameterSensitivity.interiorCoverage,'one-factor-midpoints');
 const midpoint=result.parameterSensitivity.completedScenarios.find(s=>s.kind==='one-factor-midpoint');
 assert.ok(midpoint,'the interval midpoint should be tested separately');
 assert.equal(midpoint.endpointSides.wheelbase,'midpoint');
 assert.ok(Math.abs(midpoint.parameterValues.wheelbase-3.79995)<1e-10);
 assert.equal(result.parameterSensitivity.allParameterCombinationsEvaluated,true);
 assert.equal(result.parameterSensitivity.pairwiseEndpointCoverage,false);
 const axleClearance=result.parameterSensitivity.trailerAxleClearanceSensitivity;
 assert.equal(axleClearance.status,'no-obstacles');
 assert.equal(axleClearance.sampleCount,4);
 assert.ok(axleClearance.perAxle.every(axle=>
  axle.status==='not-assessed'&&axle.reason==='no-obstacles'
 ));
 assert.deepEqual(params,originalParams);
 assert.deepEqual(bounds,{wheelbase:{min:3.7999,max:3.8}});
});

test('vehicle parameter bounds pairwise covering array includes per-axle spacing, track and tire-group widths',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 const calibratedParams={
  ...params,trailerAxleSpacing12:1.3,trailerAxle2Track:2.11,
  trailerAxle1TireGroupWidth:0.5,trailerAxle2TireGroupWidth:0.5,trailerAxle3TireGroupWidth:0.5
 };
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,calibratedParams);
 const bounds={
  wheelbase:{min:3.799,max:3.801},
  hitchOffset:{min:0.574,max:0.576},
  kingpinAxles:{min:7.999,max:8.001},
  trailerLength:{min:13.599,max:13.601},
  trailerWidth:{min:2.549,max:2.551},
  trailerAxleSpacing:{min:1.299,max:1.301},
  trailerAxleSpacing12:{min:1.299,max:1.301},
  trailerAxle2Track:{min:2.109,max:2.111},
  trailerAxle1TireGroupWidth:{min:0.499,max:0.501},
  trailerAxle2TireGroupWidth:{min:0.499,max:0.501},
  trailerAxle3TireGroupWidth:{min:0.499,max:0.501},
  tractorSteeringTrack:{min:2.049,max:2.051}
 };
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params:calibratedParams,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:bounds
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 const sensitivity=result.parameterSensitivity;
 assert.equal(sensitivity.status,'stable-across-pairwise-endpoint-scenarios');
 assert.equal(sensitivity.coverage,'pairwise-endpoint-covering-array');
 assert.equal(sensitivity.testedScenarioCount,17);
 assert.equal(sensitivity.scenarioCount,17);
 assert.equal(sensitivity.midpointScenarioCount,0);
 assert.equal(sensitivity.testedMidpointScenarioCount,0);
 assert.equal(sensitivity.interiorCoverage,'one-factor-midpoints');
 assert.equal(sensitivity.allParameterCombinationsEvaluated,false);
 assert.equal(sensitivity.pairwiseEndpointCoverage,true);
 const scrubSensitivity=sensitivity.axleScrubSensitivity;
 assert.equal(scrubSensitivity.model,'reoptimized-selected-candidate-per-scenario');
 assert.equal(scrubSensitivity.coverage,'pairwise-endpoint-covering-array');
 assert.equal(scrubSensitivity.sampleCount,sensitivity.testedScenarioCount+1);
 assert.equal(scrubSensitivity.expectedSampleCount,sensitivity.scenarioCount+1);
 assert.equal(scrubSensitivity.includedInCandidateCost,false);
 assert.equal(scrubSensitivity.perAxle.length,3);
 assert.ok(['sampled-envelope-complete','partial','not-assessed'].includes(scrubSensitivity.status));
 assert.ok(scrubSensitivity.perAxle.every(axle=>axle.status==='not-assessed'||
  (Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)&&axle.minimum<=axle.maximum)));
 const keys=Object.keys(bounds);
 const expected=['max/max','max/min','min/max','min/min'];
 for(let i=0;i<keys.length;i++)for(let j=i+1;j<keys.length;j++){
  const observed=new Set(sensitivity.completedScenarios.map(s=>
   s.endpointSides[keys[i]]+'/'+s.endpointSides[keys[j]]
  ));
  assert.deepEqual([...observed].sort(),expected);
 }
});

test('pairwise endpoint generator covers all pairs for nineteen cab, mirror, tire and track dimensions',()=>{
 const rows=planner.parameterEndpointVectors(19);
 assert.equal(rows.length,33);
 assert.ok(rows.some(row=>row.every(value=>value===1)),'joint all-high endpoint should be included');
 const expected=['0/0','0/1','1/0','1/1'];
 for(let i=0;i<19;i++)for(let j=i+1;j<19;j++){
  const observed=new Set(rows.map(row=>row[i]+'/'+row[j]));
  assert.deepEqual([...observed].sort(),expected,'pair '+i+'/'+j);
 }
 const maximum=planner.parameterEndpointVectors(31);
 assert.equal(maximum.length,33);
 for(let i=0;i<31;i++)for(let j=i+1;j<31;j++){
  const observed=new Set(maximum.map(row=>row[i]+'/'+row[j]));
  assert.deepEqual([...observed].sort(),expected,'maximum pair '+i+'/'+j);
 }
 assert.throws(()=>planner.parameterEndpointVectors(32),/от 0 до 31/);
});

test('vehicle parameter bounds accept a calibrated front tire track interval',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{tractorFrontTrack:{min:2.049,max:2.051}}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.parameterSensitivity.activeParameterCount,1);
 assert.equal(result.parameterSensitivity.testedScenarioCount,2);
 assert.equal(result.parameterSensitivity.testedMidpointScenarioCount,0);
 assert.equal(result.parameterSensitivity.coverage,'full-endpoint-combinations');
});

test('vehicle parameter bounds include combined 3D and horizontal mirror ranges from a zero nominal width',()=>{
 const geometryParams={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,geometryParams);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params:geometryParams,obstacles:[{x:25,y:15,w:0.1,h:0.1,name:'distant mirror reference'}],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{mirrorOutboard:{min:0,max:0.02}}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.parameterSensitivity.activeParameterCount,1);
 assert.equal(result.parameterSensitivity.testedScenarioCount,3);
 assert.equal(result.parameterSensitivity.testedMidpointScenarioCount,1);
 assert.equal(result.parameterSensitivity.coverage,'full-endpoint-combinations');
 assert.equal(result.parameterSensitivity.suppliedBounds.mirrorOutboard.min,0);
 assert.equal(result.parameterSensitivity.suppliedBounds.mirrorOutboard.max,0.02);
 const axleClearance=result.parameterSensitivity.trailerAxleClearanceSensitivity;
 assert.equal(axleClearance.status,'not-assessed');
 assert.equal(axleClearance.incompleteScenarioCount,4);
 assert.ok(axleClearance.perAxle.every(axle=>
  axle.status==='not-assessed'&&axle.reason==='incomplete-or-missing'
 ));
 const mirrorSensitivity=result.parameterSensitivity.mirrorClearanceSensitivity;
 assert.equal(mirrorSensitivity.status,'partial');
 assert.equal(mirrorSensitivity.notConfiguredScenarioCount,2);
 assert.equal(mirrorSensitivity.noObstacleScenarioCount,0);
 assert.equal(mirrorSensitivity.comparableSampleCount,2);
 assert.equal(mirrorSensitivity.perSide.length,2);
 assert.ok(mirrorSensitivity.perSide.every(side=>
  side.status==='sampled'&&Number.isFinite(side.minimum)&&Number.isFinite(side.maximum)&&side.minimum<=side.maximum&&
  Number.isFinite(side.combined3D?.minimum)&&Number.isFinite(side.combined3D?.maximum)&&
  side.combined3D.minimum<=side.combined3D.maximum&&
  Number.isFinite(side.horizontal?.minimum)&&Number.isFinite(side.horizontal?.maximum)&&
  side.horizontal.minimum<=side.horizontal.maximum
 ));
 assert.ok(mirrorSensitivity.perSide.every(side=>
  Math.abs(side.combined3D.minimum-side.horizontal.minimum)<1e-12&&
  Math.abs(side.combined3D.maximum-side.horizontal.maximum)<1e-12
 ));
});

test('vehicle parameter bounds report per-axle clearances and disclose a common axle-spacing fallback',()=>{
 const geometryParams={
  ...params,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerTrackUncertainty:0.03,
  tractorSteeringTrackUncertainty:0.02,
  trailerAxle1TireGroupWidth:0.72,trailerAxle2TireGroupWidth:0.72,trailerAxle3TireGroupWidth:0.72,
  trailerAxle1TireGroupWidthUncertainty:0.02,
  trailerAxle2TireGroupWidthUncertainty:0.02,
  trailerAxle3TireGroupWidthUncertainty:0.02
 };
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,geometryParams);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params:geometryParams,
  obstacles:[{x:25,y:15,w:0.2,h:0.2,zMin:0,zMax:1,zUncertainty:0.01,name:'axle clearance sensitivity reference'}],
  integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{trailerAxleSpacing:{min:1.299,max:1.301}}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 const sensitivity=result.parameterSensitivity.trailerAxleClearanceSensitivity;
 assert.equal(sensitivity.status,'sampled-envelope-complete',JSON.stringify(sensitivity));
 assert.equal(sensitivity.sampleCount,3);
 assert.equal(sensitivity.expectedSampleCount,3);
 assert.equal(sensitivity.fullyComparableSampleCount,3);
 assert.equal(sensitivity.includedInCandidateCost,false);
 assert.equal(sensitivity.verticalUnverifiedScenarioCount,3);
 assert.ok(sensitivity.roadSurfaceStatuses.includes('road-surface-unverified-horizontal-only'));
 assert.equal(sensitivity.perAxle.length,3);
 assert.ok(sensitivity.perAxle[0].axleSpacingUncertaintySources.includes('common-fallback'));
 assert.ok(sensitivity.perAxle[2].axleSpacingUncertaintySources.includes('common-fallback'));
 assert.ok(sensitivity.perAxle[1].axleSpacingUncertaintySources.includes('equivalent-center'));
 assert.ok(sensitivity.perAxle.every(axle=>
  axle.status==='sampled'&&Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)&&
  axle.minimum<=axle.maximum&&
  Number.isFinite(axle.left.minimum)&&Number.isFinite(axle.left.maximum)&&
  axle.left.minimum<=axle.left.maximum&&
  Number.isFinite(axle.right.minimum)&&Number.isFinite(axle.right.maximum)&&
  axle.right.minimum<=axle.right.maximum&&axle.sampleCount===3
 ));
});


test('kingpin-to-tridem-centre distance is included in per-axle clearance sensitivity',()=>{
 const geometryParams={
  ...params,
  kingpinAxlesUncertainty:0.001,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerTrackUncertainty:0.03,
  tractorSteeringTrackUncertainty:0.02,
  trailerAxle1TireGroupWidth:0.72,trailerAxle2TireGroupWidth:0.72,trailerAxle3TireGroupWidth:0.72,
  trailerAxle1TireGroupWidthUncertainty:0.02,
  trailerAxle2TireGroupWidthUncertainty:0.02,
  trailerAxle3TireGroupWidthUncertainty:0.02
 };
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,geometryParams);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params:geometryParams,
  obstacles:[{x:-8.575,y:2.5,w:0.2,h:0.2,zMin:0,zMax:1,zUncertainty:0.01,name:'kingpin distance sensitivity reference'}],
  integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{kingpinAxles:{min:7.999,max:8.001}}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 const sensitivity=result.parameterSensitivity.trailerAxleClearanceSensitivity;
 assert.equal(sensitivity.status,'sampled-envelope-complete',JSON.stringify(sensitivity));
 assert.equal(sensitivity.coverage,'full-endpoint-combinations');
 assert.equal(sensitivity.sampleCount,3);
 assert.equal(sensitivity.expectedSampleCount,3);
 assert.equal(sensitivity.fullyComparableSampleCount,3);
 assert.equal(sensitivity.includedInCandidateCost,false);
 assert.deepEqual(result.parameterSensitivity.suppliedBounds.kingpinAxles,{min:7.999,max:8.001});
 assert.equal(sensitivity.perAxle.length,3);
 assert.ok(sensitivity.perAxle.every(axle=>
  axle.status==='sampled'&&axle.sampleCount===3&&
  Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)&&axle.minimum<=axle.maximum
 ));
 assert.ok(sensitivity.perAxle.some(axle=>axle.span>1e-10),
  'changing kingpin-to-tridem-centre distance should affect at least one sampled axle clearance');
});


test('joint hitch offset and kingpin distance bounds cover all endpoint combinations and per-axle clearances',()=>{
 const geometryParams={
  ...params,
  hitchOffsetUncertainty:0.002,
  kingpinAxlesUncertainty:0.002,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerTrackUncertainty:0.03,
  tractorSteeringTrackUncertainty:0.02,
  trailerAxle1TireGroupWidth:0.72,trailerAxle2TireGroupWidth:0.72,trailerAxle3TireGroupWidth:0.72,
  trailerAxle1TireGroupWidthUncertainty:0.02,
  trailerAxle2TireGroupWidthUncertainty:0.02,
  trailerAxle3TireGroupWidthUncertainty:0.02
 };
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,geometryParams);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params:geometryParams,
  obstacles:[{x:-8.575,y:2.5,w:0.2,h:0.2,zMin:0,zMax:1,zUncertainty:0.01,name:'joint hitch and kingpin sensitivity reference'}],
  integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{
   hitchOffset:{min:0.574,max:0.577},
   kingpinAxles:{min:7.999,max:8.002}
  }
 });
 assert.equal(result.ok,true,JSON.stringify(result.parameterSensitivity||result));
 const sensitivity=result.parameterSensitivity;
 assert.equal(sensitivity.status,'stable-across-joint-endpoint-combinations');
 assert.equal(sensitivity.coverage,'full-endpoint-combinations');
 assert.equal(sensitivity.interiorCoverage,'one-factor-midpoints');
 assert.equal(sensitivity.activeParameterCount,2);
 assert.equal(sensitivity.allParameterCombinationsEvaluated,true);
 assert.equal(sensitivity.pairwiseEndpointCoverage,true);
 assert.equal(sensitivity.scenarioCount,6);
 assert.equal(sensitivity.testedScenarioCount,6);
 assert.equal(sensitivity.midpointScenarioCount,2);
 assert.equal(sensitivity.testedMidpointScenarioCount,2);
 assert.deepEqual(sensitivity.suppliedBounds.hitchOffset,{min:0.574,max:0.577});
 assert.deepEqual(sensitivity.suppliedBounds.kingpinAxles,{min:7.999,max:8.002});
 const endpointScenarios=sensitivity.completedScenarios.filter(item=>item.kind==='endpoint-combination');
 assert.equal(endpointScenarios.length,4);
 const combinations=new Set(endpointScenarios.map(item=>
  item.parameterValues.hitchOffset.toFixed(3)+'|'+item.parameterValues.kingpinAxles.toFixed(3)
 ));
 assert.deepEqual([...combinations].sort(),[
  '0.574|7.999','0.574|8.002','0.577|7.999','0.577|8.002'
 ]);
 const midpointScenarios=sensitivity.completedScenarios.filter(item=>item.kind==='one-factor-midpoint');
 assert.equal(midpointScenarios.length,2);
 assert.ok(midpointScenarios.some(item=>Math.abs(item.parameterValues.hitchOffset-0.5755)<1e-12));
 assert.ok(midpointScenarios.some(item=>Math.abs(item.parameterValues.kingpinAxles-8.0005)<1e-12));
 const axleSensitivity=sensitivity.trailerAxleClearanceSensitivity;
 assert.equal(axleSensitivity.status,'sampled-envelope-complete',JSON.stringify(axleSensitivity));
 assert.equal(axleSensitivity.sampleCount,7);
 assert.equal(axleSensitivity.expectedSampleCount,7);
 assert.equal(axleSensitivity.fullyComparableSampleCount,7);
 assert.equal(axleSensitivity.includedInCandidateCost,false);
 assert.equal(axleSensitivity.perAxle.length,3);
 assert.ok(axleSensitivity.perAxle.every(axle=>
  axle.status==='sampled'&&axle.sampleCount===7&&
  Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)&&axle.minimum<=axle.maximum&&
  Number.isFinite(axle.left.minimum)&&Number.isFinite(axle.left.maximum)&&axle.left.minimum<=axle.left.maximum&&
  Number.isFinite(axle.right.minimum)&&Number.isFinite(axle.right.maximum)&&axle.right.minimum<=axle.right.maximum
 ));
 assert.ok(axleSensitivity.perAxle.some(axle=>axle.span>1e-10),
  'joint hitch and kingpin bounds should affect at least one sampled axle clearance');
});

test('vehicle parameter bounds accept all nineteen truck cab, mirror, tire and trailer dimensions',()=>{
 const geometryParams={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const halfWidths={
  wheelbase:0.01,hitchOffset:0.005,kingpinAxles:0.05,trailerLength:0.05,
  trailerWidth:0.01,trailerAxleSpacing:0.01,tractorSteeringTrack:0.01,
  tractorFrontTrack:0.01,tractorRearTrack:0.01,trailerTrack:0.01,
  tireLength:0.01,tireWidth:0.01,cabOffset:0.01,cabFront:0.01,
  cabRear:0.01,cabWidth:0.01,mirrorOutboard:0.02,
  mirrorLongitudinal:0.01,mirrorLength:0.01
 };
 const limits=physics.VEHICLE_PARAMETER_LIMITS;
 const bounds=Object.fromEntries(Object.entries(halfWidths).map(([key,halfWidth])=>[
  key,{
   min:Math.max(limits[key].min,geometryParams[key]-halfWidth),
   max:Math.min(limits[key].max,geometryParams[key]+halfWidth)
  }
 ]));
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:100,y:0},
  params:geometryParams,obstacles:[],integrate,
  maxExpansions:1,alternativeMaxExpansions:1,
  measurementUncertainty:0,obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,vehicleFootprintUncertainty:0,
  vehicleParameterBounds:bounds
 });
 assert.equal(Object.keys(bounds).length,19);
 assert.ok(result.parameterSensitivity,JSON.stringify(result));
 assert.equal(result.parameterSensitivity.activeParameterCount,19);
 assert.equal(result.parameterSensitivity.coverage,'pairwise-endpoint-covering-array');
 assert.equal(result.parameterSensitivity.pairwiseEndpointCoverage,true);
 assert.equal(result.parameterSensitivity.allParameterCombinationsEvaluated,false);
});

test('vehicle parameter bounds reject a physically invalid joint endpoint combination',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,
  vehicleParameterBounds:{
   kingpinAxles:{min:8,max:10.2},
   trailerLength:{min:12.9,max:13.6}
  }
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'parameter-scenario-unavailable');
 assert.equal(result.parameterSensitivity.status,'joint-scenario-invalid');
 assert.equal(result.parameterSensitivity.failedScenario,'совместная комбинация 02/4');
 assert.deepEqual(result.parameterSensitivity.failedParameters.map(item=>item.key),['kingpinAxles','trailerLength']);
 assert.ok(result.parameterSensitivity.validationErrors.length>0);
});

test('vehicle parameter bounds report not-varied instead of implying zero physical uncertainty',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[],integrate,
  alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,
  vehicleParameterBounds:{wheelbase:{min:3.8,max:3.8},trailerKingpinToFront:{min:1.5,max:1.5}}
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.parameterSensitivity.status,'not-varied');
 assert.equal(result.parameterSensitivity.testedScenarioCount,0);
 assert.equal(result.parameterSensitivity.kinematicParameterUncertaintyIncluded,false);
});

test('vehicle parameter bounds reject unknown, inverted, out-of-range, and non-containing intervals',()=>{
 const base={
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[],integrate,alternativeMaxExpansions:100
 };
 for(const bounds of [
  {unknown:{min:0,max:1}},
  {wheelbase:{min:4,max:3}},
  {wheelbase:{min:0,max:3.8}},
  {hitchOffset:{min:-0.1,max:0.575}},
  {kingpinAxles:{min:7,max:7.5}},
  {trailerAxleSpacing:{min:0.2,max:1.3}},
  {tractorSteeringTrack:{min:0.9,max:2.05}}
 ]){
  const result=planner.planAlternativesWithVehicleParameterBounds({
   ...base,vehicleParameterBounds:bounds
  });
  assert.equal(result.ok,false,JSON.stringify({bounds,result}));
  assert.equal(result.reason,'invalid-input');
 }
});


test('gate uncertainty compares nominal and joint width-centre-heading envelopes',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 const goal={x:7,y:0};
 const gateGeometry={
  centerX:3.5,centerY:0,clearWidth:8,postWidth:0.25,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.4,positionUncertainty:0.1,headingUncertaintyDeg:1,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02
 };
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start,goal,params,integrate,
  obstacles:planner.createGateObstacles(gateGeometry),
  gateGeometry,
  alternativeMaxExpansions:3500,
  costTolerance:0.0001,
  positionTolerance:0.9,
  maxTerminalArticulation:12*Math.PI/180,minClearance:0.3,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.geometrySensitivity.status,'stable-within-bounded-envelope');
 const gate=result.geometrySensitivity.gateGeometryUncertainty;
 assert.equal(gate.enabled,true);
 assert.equal(gate.nominalClearWidth,8);
 assert.equal(gate.conservativeClearWidth,7.6);
 assert.equal(gate.widthUncertainty,0.4);
 assert.equal(gate.nominalPostWidth,0.25);
 assert.equal(gate.conservativePostWidth,0.26);
 assert.equal(gate.postWidthUncertainty,0.01);
 assert.equal(gate.nominalDepth,0.6);
 assert.equal(gate.conservativeDepth,0.62);
 assert.equal(gate.depthUncertainty,0.02);
 assert.match(gate.model,/jamb thickness\/depth expansion/);
 assert.equal(gate.positionUncertaintyPerAxis,0.1);
 assert.equal(gate.headingUncertaintyDeg,1);
 assert.equal(result.geometrySensitivity.comparison.status,'stable');
 assert.ok(result.geometrySensitivity.nominalCandidatesFound>=1);
 assert.ok(result.geometrySensitivity.envelopeCandidatesFound>=1);
});

test('gate uncertainty rejects an invalid joint envelope before changing route options',()=>{
 const gateGeometry={
  centerX:2,centerY:0,clearWidth:3,postWidth:0.25,depth:0.6,heading:Math.PI/2,
  widthUncertainty:3,positionUncertainty:0.1,headingUncertaintyDeg:1,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02
 };
 const obstacles=planner.createGateObstacles({
  ...gateGeometry,widthUncertainty:0.001,positionUncertainty:0.001,headingUncertaintyDeg:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02
 });
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:4,y:0,heading:0},
  params,integrate,obstacles,gateGeometry,
  alternativeMaxExpansions:100
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
 assert.match(result.errors.join(' '),/неопределённости|границы/);
});


test('ambiguous nominal gate route does not claim the uncertainty envelope was checked',()=>{
 const gateGeometry={
  centerX:3.5,centerY:0,clearWidth:8,postWidth:0.25,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.4,positionUncertainty:0.1,headingUncertaintyDeg:1,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02
 };
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:7,y:0},params,integrate,
  obstacles:planner.createGateObstacles(gateGeometry),gateGeometry,
  alternativeMaxExpansions:3500,costTolerance:0.25,
  positionTolerance:0.9,maxTerminalArticulation:12*Math.PI/180,minClearance:0.3,
  measurementUncertainty:0,obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,vehicleFootprintUncertainty:0
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'ambiguous-start');
 assert.equal(result.geometrySensitivity.status,'nominal-ambiguous');
 assert.equal(result.geometrySensitivity.envelopeEvaluated,false);
 assert.equal(result.geometrySensitivity.gateGeometryUncertainty.enabled,true);
});

test('clearance checker attributes an outboard obstacle to the configured left mirror',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacle={x:3,y:1.75,w:0.2,h:0.2,name:'mirror-side post'};
 const withMirrors={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const result=planner.clearance(q,[obstacle],withMirrors);
 assert.equal(result.vehiclePart,'кабина');
 assert.equal(result.component,'левое зеркало');
 assert.ok(Math.abs(result.distance-0.075)<1e-9);
 const withoutMirrors=planner.clearance(q,[obstacle],params);
 assert.ok(withoutMirrors.distance>result.distance);
});

test('trajectory clearance keeps the mirror component in the limiting cab detail',()=>{
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const p={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const result=planner.analyzeTrajectoryClearance([q],[
  {x:3,y:1.75,w:0.2,h:0.2,name:'mirror-side post'}
 ],p);
 assert.equal(result.parts[1].minimumSampledDetail.component,'левое зеркало');
 assert.equal(result.parts[1].minimumSampledDetail.obstacle,'mirror-side post');
});

test('swept displacement bound grows to include configured mirror corners',()=>{
 const base=planner.sweptDisplacementRatesPerMeter(0.25,params);
 const withMirrors=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.9,mirrorLongitudinal:3.0,mirrorLength:0.8
 });
 assert.ok(withMirrors.cab>base.cab);
 assert.equal(withMirrors.tractor,base.tractor);
 assert.equal(withMirrors.trailer,base.trailer);
});

test('swept cab rate includes bounded horizontal cab and nested mirror envelopes',()=>{
 const q={x:0.4,y:-0.7,psi:0.31,psiT:-0.12};
 const base={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  footprintUncertainty:0.02
 };
 const axis=(min,max,uncertainty)=>({min,max,uncertainty});
 const cabMotion={
  longitudinal:axis(-0.12,0.12,0.01),
  lateral:axis(-0.15,0.15,0.01),
  headingDeg:axis(-4,4,0.2)
 };
 const nominalRate=planner.sweptDisplacementRatesPerMeter(0.25,base,q,0.05);
 const cabBounded={...base,cabMountHorizontalMotion:cabMotion};
 const cabRate=planner.sweptDisplacementRatesPerMeter(0.25,cabBounded,q,0.05);
 assert.ok(cabRate.cab>nominalRate.cab,
  'cab translation and yaw intervals must enlarge the cab swept-rate radius');

 const mirrorBase={
  ...cabBounded,mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const mirrorBaseRate=planner.sweptDisplacementRatesPerMeter(0.25,mirrorBase,q,0.05);
 const mirrorMotion={
  left:{
   longitudinal:axis(-0.03,0.03,0.003),
   lateral:axis(-0.05,0.05,0.004),
   headingDeg:axis(-2,2,0.1)
  },
  right:{
   longitudinal:axis(-0.02,0.02,0.003),
   lateral:axis(-0.04,0.04,0.004),
   headingDeg:axis(-1.5,1.5,0.1)
  }
 };
 const mirrorBounded={...mirrorBase,mirrorHorizontalDeflection:mirrorMotion};
 const mirrorRate=planner.sweptDisplacementRatesPerMeter(0.25,mirrorBounded,q,0.05);
 assert.ok(mirrorRate.cab>mirrorBaseRate.cab,
  'independent mirror-bracket intervals must enlarge the cab-group swept rate');

 const cabGroup=physics.vehicleCollisionParts(q,mirrorBounded,0,true)
  .find(group=>group.vehiclePart==='кабина');
 const maxEnvelopeRadius=Math.max(...cabGroup.components.flatMap(component=>
  component.polygon.map(point=>Math.hypot(point.x-q.x,point.y-q.y))
 ));
 const requiredRate=(1+maxEnvelopeRadius*Math.abs(Math.tan(0.25)/mirrorBounded.wheelbase))*
  mirrorRate.roadSurfaceRateScale;
 assert.ok(mirrorRate.cab>=requiredRate-1e-10,
  'swept cab rate must cover every vertex of the same expanded cab/mirror polygons used for collision checks');
});

test('public swept-rate and scalar APIs use the bounded cab/mirror envelope',()=>{
 const q={x:0.4,y:-0.7,psi:0.31,psiT:-0.12};
 const p={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  cabMountHorizontalMotion:{
   longitudinal:{min:-0.12,max:0.12,uncertainty:0.01},
   lateral:{min:-0.15,max:0.15,uncertainty:0.01},
   headingDeg:{min:-4,max:4,uncertainty:0.2}
  },
  mirrorHorizontalDeflection:{
   left:{
    longitudinal:{min:-0.03,max:0.03,uncertainty:0.003},
    lateral:{min:-0.05,max:0.05,uncertainty:0.004},
    headingDeg:{min:-2,max:2,uncertainty:0.1}
   },
   right:{
    longitudinal:{min:-0.02,max:0.02,uncertainty:0.003},
    lateral:{min:-0.04,max:0.04,uncertainty:0.004},
    headingDeg:{min:-1.5,max:1.5,uncertainty:0.1}
   }
  }
 };
 const cabGroup=physics.vehicleCollisionParts(q,p,0,true).find(group=>group.vehiclePart==='кабина');
 const radius=Math.max(...cabGroup.components.flatMap(component=>
  component.polygon.map(point=>Math.hypot(point.x-q.x,point.y-q.y))
 ));
 const rates=planner.sweptDisplacementRatesPerMeter(0.25,p,q,0.05);
 const scalar=planner.sweptDisplacementPerMeter(0.25,p,q,0.05);
 const requiredCabRate=(1+radius*Math.abs(Math.tan(0.25)/p.wheelbase))*rates.roadSurfaceRateScale;
 assert.ok(rates.cab>=requiredCabRate-1e-10);
 assert.equal(scalar,Math.max(rates.tractor,rates.cab,rates.trailer));
});


test('trailer swept displacement bound follows the measured kingpin-to-front offset',()=>{
 const base=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,trailerLength:13.6,trailerKingpinToFront:1.5
 });
 const longerFront=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,trailerLength:13.6,trailerKingpinToFront:2.5
 });
 assert.ok(longerFront.trailer>base.trailer,
  'a longer measured front overhang must enlarge the trailer swept envelope');
 assert.equal(longerFront.tractor,base.tractor);
 assert.equal(longerFront.cab,base.cab);
});

test('trailer swept displacement bound includes the outboard tire track',()=>{
 const narrow=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,trailerTrack:2.0,tireWidth:0.3
 });
 const wide=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,trailerTrack:2.79,tireWidth:0.44
 });
 assert.ok(wide.trailer>narrow.trailer);
 assert.equal(wide.tractor,narrow.tractor);
 assert.equal(wide.cab,narrow.cab);
});

test('clearance checker identifies an outboard trailer tire as the limiting component',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const p={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const axle=physics.axlePoint(q,p);
 const firstAxle=physics.trailerAxlePoints(q,p)[0];
 const obstacle={x:firstAxle.x,y:1.66,w:0.1,h:0.1,name:'outer trailer post'};
 const result=planner.clearance(q,[obstacle],p);
 assert.equal(result.vehiclePart,'полуприцеп');
 assert.equal(result.component,'левое колесо 1-й оси полуприцепа');
 assert.equal(result.obstacle,'outer trailer post');
 assert.ok(result.distance<0.05);
 assert.ok(axle.x<firstAxle.x);
});


test('tractor swept displacement bound includes wider calibrated tire tracks',()=>{
 const narrow=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,wheelbase:5.0,tractorFrontTrack:2.05,tractorRearTrack:2.05,tireWidth:0.44
 });
 const wide=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,wheelbase:5.0,tractorFrontTrack:2.7,tractorRearTrack:2.7,tireWidth:0.44
 });
 assert.ok(wide.tractor>narrow.tractor);
 assert.equal(wide.cab,narrow.cab);
 assert.equal(wide.trailer,narrow.trailer);
});


test('per-wheel trajectory clearance identifies the limiting outboard trailer tire',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const firstAxle=physics.trailerAxlePoints(q,p)[0];
 const obstacle={x:firstAxle.x,y:1.66,w:0.1,h:0.1,name:'outer trailer post'};
 const result=planner.analyzeWheelTrajectoryClearance([q],[obstacle],p);
 assert.equal(result.wheels.length,10);
 assert.equal(result.limitingWheel.name,'левое колесо 1-й оси полуприцепа');
 assert.equal(result.limitingWheel.limitingDetail.obstacle,'outer trailer post');
 assert.ok(result.limitingWheel.minimumSampledPolygonClearance<0.05);
 assert.ok(result.minimumClearanceLowerBound<=result.limitingWheel.minimumSampledEnvelopeClearance+1e-9);
 assert.match(result.envelope,/circumscribed/);
});

test('per-axle trailer clearance summary aggregates tire lower bounds and identifies the limiting side',()=>{
 const p={
  ...params,
  trailerAxleSpacing12:1.2,trailerAxleSpacing23:1.4,
  trailerAxleSpacing12Uncertainty:0.02,trailerAxleSpacing23Uncertainty:0.03
 };
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const footprints=physics.wheelFootprints(q,p,0);
 const offsets=[0.7,0.9,1.1];
 const obstacles=offsets.map((offset,index)=>{
  const target=footprints.find(wheel=>
   wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===index+1&&wheel.side==='left'
  );
  assert.ok(target,'missing left tire footprint for trailer axle '+(index+1));
  return {
   x:target.center.x-0.05,y:target.center.y+offset,w:0.1,h:0.1,
   name:'axle '+(index+1)+' marker'
  };
 });
 const result=planner.analyzeWheelTrajectoryClearance([q],obstacles,p);
 assert.equal(result.trailerAxleClearanceStatus,'computed');
 assert.equal(result.trailerAxleClearances.length,3);
 const [first,second,third]=result.trailerAxleClearances;
 assert.ok(first.wheelCount>=2);
 assert.equal(first.status,'computed');
 assert.equal(first.limitingWheelName,'левое колесо 1-й оси полуприцепа');
 assert.equal(first.limitingObstacle,'axle 1 marker');
 assert.equal(first.leftMinimumClearanceLowerBound,first.minimumClearanceLowerBound);
 assert.ok(first.minimumClearanceLowerBound<second.minimumClearanceLowerBound);
 assert.ok(second.minimumClearanceLowerBound<third.minimumClearanceLowerBound);
 assert.equal(first.axleSpacingUncertaintySource,'individual-spacing');
 assert.equal(first.axleSpacingUncertaintyStatus,'bounded');
 assert.equal(second.axleSpacingUncertaintyStatus,'reference-axis');
 assert.equal(third.axleSpacingUncertaintySource,'individual-spacing');
 assert.equal(third.axleSpacingUncertaintyStatus,'bounded');
});

test('per-axle trailer clearance summary marks missing outer axle-spacing bounds as conditional',()=>{
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const firstAxle=physics.trailerAxlePoints(q,params)[0];
 const obstacle={x:firstAxle.x,y:1.7,w:0.1,h:0.1,name:'conditional axle marker'};
 const result=planner.analyzeWheelTrajectoryClearance([q],[obstacle],params);
 assert.equal(result.trailerAxleClearanceStatus,'conditional');
 assert.equal(result.trailerAxleClearances[0].status,'conditional-on-nominal-axle-position');
 assert.equal(result.trailerAxleClearances[1].status,'computed');
 assert.equal(result.trailerAxleClearances[2].status,'conditional-on-nominal-axle-position');
});

test('per-axle trailer clearance summary distinguishes an empty obstacle set',()=>{
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const result=planner.analyzeWheelTrajectoryClearance([q],[],params);
 assert.equal(result.trailerAxleClearanceStatus,'no-obstacles');
 assert.equal(result.trailerAxleClearances.length,3);
 assert.ok(result.trailerAxleClearances.every(axle=>axle.status==='no-obstacles'));
 assert.ok(result.trailerAxleClearances.every(axle=>axle.minimumClearanceLowerBound===Infinity));
});

test('per-wheel clearance expands sampled and circumscribed envelopes for configured dual-tire groups',()=>{
 const base={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const firstAxle=physics.trailerAxlePoints(q,base)[0];
 const obstacle={x:firstAxle.x,y:1.92,w:0.1,h:0.1,name:'dual tire outer edge'};
 const single=planner.analyzeWheelTrajectoryClearance([q],[obstacle],base);
 const dual=planner.analyzeWheelTrajectoryClearance([q],[obstacle],{
  ...base,tractorRearTireGroupWidth:0.72,trailerTireGroupWidth:0.72
 });
 const singleWheel=single.wheels.find(item=>item.name==='левое колесо 1-й оси полуприцепа');
 const dualWheel=dual.wheels.find(item=>item.name==='левое колесо 1-й оси полуприцепа');
 assert.ok(singleWheel&&dualWheel);
 assert.equal(singleWheel.footprintModel,'single-tire-fallback');
 assert.equal(dualWheel.footprintModel,'configured-axle-side-group-envelope');
 assert.equal(dualWheel.footprintWidth,0.72);
 assert.ok(dualWheel.minimumSampledPolygonClearance<singleWheel.minimumSampledPolygonClearance);
 assert.ok(dualWheel.minimumSampledEnvelopeClearance<singleWheel.minimumSampledEnvelopeClearance);
 assert.ok(dualWheel.minimumClearanceLowerBound<singleWheel.minimumClearanceLowerBound);
});

test('trailer swept displacement rate includes the configured tire-group outer width',()=>{
 const base={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const single=planner.sweptDisplacementRatesPerMeter(0.2,base);
 const dual=planner.sweptDisplacementRatesPerMeter(0.2,{
  ...base,tractorRearTireGroupWidth:0.72,trailerTireGroupWidth:0.72
 });
 assert.ok(dual.trailer>single.trailer);
 assert.ok(dual.tractor>=single.tractor);
});

test('per-wheel trajectory clearance applies a segment lower bound between sampled poses',()=>{
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const next={x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.1};
 const obstacle={x:4.55,y:1.025,w:0.2,h:0.2,name:'front wheel post'};
 const result=planner.analyzeWheelTrajectoryClearance([start,next],[obstacle],{
  ...params,tractorFrontTrack:2.05,tireLength:0.72,tireWidth:0.44
 });
 const wheel=result.wheels.find(item=>item.name==='левое переднее колесо тягача');
 assert.ok(wheel);
 assert.equal(wheel.limitingDetail.kind,'segment-circumscribed-envelope-lower-bound');
 assert.ok(wheel.minimumClearanceLowerBound<=wheel.minimumSampledEnvelopeClearance+1e-9);
 assert.equal(wheel.limitingDetail.obstacleAtReference,'front wheel post');
});

test('per-wheel clearance adaptively samples long RK4 segments and tightens interval lower bounds',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const stepDistance=2;
 const steer=0.25;
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer,stepDistance:0};
 const middle=physics.rk4(start,0.7,steer,stepDistance*0.5/0.7,p);
 const end=physics.rk4(start,0.7,steer,stepDistance/0.7,p);
 const target=physics.wheelFootprints(middle,p,steer).find(wheel=>
  wheel.name==='левое колесо 1-й оси полуприцепа'
 );
 assert.ok(target);
 const obstacle={x:target.center.x-0.04,y:target.center.y-0.04,w:0.08,h:0.08,name:'mid-segment tire post'};
 const result=planner.analyzeWheelTrajectoryClearance([
  start,{...end,gear:1,steer,stepDistance}
 ],[obstacle],p);
 const wheel=result.wheels.find(item=>item.name===target.name);
 const segment=result.segmentDiagnostics[0];
 assert.equal(result.segmentsWithIntermediateKinematicSamples,1);
 assert.equal(result.segmentsWithoutIntermediateKinematicSamples,0);
 assert.ok(segment.intervalCount>4);
 assert.equal(result.intermediateSamplesAnalyzed,segment.intervalCount-1);
 assert.equal(segment.sampleFractions.length,segment.intervalCount-1);
 assert.ok(segment.sampleFractions.some(fraction=>Math.abs(fraction-0.5)<=0.5/segment.intervalCount));
 assert.equal(segment.status,'rk4-adaptive-intermediate-samples');
 assert.ok(segment.maxWheelCenterDisplacementPerInterval<=
  result.targetMaxWheelCenterDisplacementPerInterval+1e-9||segment.adaptiveCapReached);
 assert.equal(wheel.minimumIntermediatePolygonDetail.obstacle,'mid-segment tire post');
 assert.ok(wheel.minimumIntermediatePolygonClearance<=1e-9);
 assert.ok(wheel.minimumIntermediateEnvelopeClearance<wheel.minimumSampledEnvelopeClearance);
 assert.ok(result.minimumClearanceLowerBound<=wheel.minimumIntermediateEnvelopeClearance+1e-9);
 const detail=wheel.limitingDetail;
 assert.equal(detail.kind,'adaptive-segment-circumscribed-envelope-lower-bound');
 const expected=detail.referenceDistance-
  detail.displacementRate*detail.stepDistance/(2*detail.intervalCount);
 assert.ok(Math.abs(detail.lowerBound-expected)<1e-9);
 assert.ok(detail.lowerBound>
  detail.referenceDistance-detail.displacementRate*detail.stepDistance);
});

test('per-wheel clearance reports when adaptive RK4 sampling reaches its interval cap',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const stepDistance=10;
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const end=physics.rk4(start,0.7,0,stepDistance/0.7,p);
 const obstacle={x:30,y:30,w:0.1,h:0.1,name:'distant cap-test obstacle'};
 const result=planner.analyzeWheelTrajectoryClearance([
  start,{...end,gear:1,steer:0,stepDistance}
 ],[obstacle],p);
 const segment=result.segmentDiagnostics[0];
 assert.equal(segment.intervalCount,result.maxAdaptiveIntervals);
 assert.equal(segment.adaptiveCapReached,true);
 assert.equal(result.segmentsAtAdaptiveSamplingCap,1);
 assert.equal(result.intermediateSamplesAnalyzed,segment.intervalCount-1);
 assert.ok(Number.isFinite(segment.maxWheelCenterDisplacementPerInterval));
});
 
test('per-wheel clearance skips intermediate RK4 samples when the reconstructed endpoint does not match',()=>{
 const p={...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0};
 const inconsistent={x:0.5,y:0,psi:0,psiT:0,gear:1,steer:0.18,stepDistance:0.5};
 const obstacle={x:0.4,y:1.5,w:0.1,h:0.1,name:'endpoint mismatch post'};
 const result=planner.analyzeWheelTrajectoryClearance([start,inconsistent],[obstacle],p);
 assert.equal(result.segmentsWithIntermediateKinematicSamples,0);
 assert.equal(result.segmentsWithoutIntermediateKinematicSamples,1);
 assert.equal(result.intermediateSamplesAnalyzed,0);
 assert.equal(result.segmentDiagnostics[0].status,'kinematic-endpoint-mismatch');
 assert.ok(result.wheels.some(wheel=>Number.isFinite(wheel.minimumClearanceLowerBound)));
});

test('per-wheel trajectory clearance rejects missing or inconsistent integration distances',()=>{
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const missing={x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0};
 const tooFar={x:0.2,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05};
 assert.throws(()=>planner.analyzeWheelTrajectoryClearance([start,missing],[],params),/stepDistance/);
 assert.throws(()=>planner.analyzeWheelTrajectoryClearance([start,tooFar],[],params),/integration stepDistance/);
});

test('per-wheel trajectory clearance reports no limiting wheel when the obstacle set is empty',()=>{
 const path=[{x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0}];
 const result=planner.analyzeWheelTrajectoryClearance(path,[],params);
 assert.equal(result.wheels.length,10);
 assert.equal(result.limitingWheel,null);
 assert.equal(result.minimumClearanceLowerBound,Infinity);
});


test('per-wheel clearance allows straight travel but rejects turning without measured Ackermann steering track',()=>{
 const p={...params};
 delete p.tractorSteeringTrack;
 const straight={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const straightResult=planner.analyzeWheelTrajectoryClearance([straight],[],p);
 assert.equal(straightResult.wheels.length,10);
 const turning={...straight,steer:0.2};
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance([turning],[],p),
  /измеренное tractorSteeringTrack/
 );
});


test('strict per-wheel obstacle clearance requires bounded measured axle tracks and steering-pivot bounds',()=>{
 const p={
  ...params,
  tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79
 };
 delete p.tractorSteeringTrack;
 const straight={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const obstacle={x:50,y:50,w:1,h:1,name:'distant wheel-track calibration obstacle'};
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance([straight],[obstacle],p,{requireMeasuredTrackBounds:true}),
  /Измеренная геометрия колёс.*tractorFrontTrackUncertainty/
 );
 const calibrated={
  ...p,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerTrackUncertainty:0.03
 };
 const straightResult=planner.analyzeWheelTrajectoryClearance(
  [straight],[obstacle],calibrated,{requireMeasuredTrackBounds:true}
 );
 assert.equal(straightResult.wheelTrackCalibration.status,'bounded-operator-inputs');
 const turning={...straight,steer:0.2};
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance([turning],[obstacle],{
   ...calibrated,tractorSteeringTrack:2.12
  },{requireMeasuredTrackBounds:true}),
  /tractorSteeringTrackUncertainty/
 );
 const turningResult=planner.analyzeWheelTrajectoryClearance([turning],[obstacle],{
  ...calibrated,tractorSteeringTrack:2.12,tractorSteeringTrackUncertainty:0.02
 },{requireMeasuredTrackBounds:true});
 assert.equal(turningResult.wheelTrackCalibration.status,'bounded-operator-inputs');
 assert.equal(turningResult.wheelTrackCalibration.steeringGeometryRequired,true);
});

test('initial-pose replay can require bounded wheel-track geometry before accepting obstacle clearance',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 const result=planner.analyzeInitialPoseUncertainty(
  states,[{x:50,y:50,w:1,h:1,name:'pose replay wheel calibration post'}],
  {...params,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79},
  {positionX:0.01,positionY:0.01,tractorHeadingDeg:0.1,trailerHeadingDeg:0.1},
  integrate,{minClearance:0.1,requireMeasuredWheelTrackBounds:true}
 );
 assert.equal(result.ok,false);
 assert.equal(result.reason,'clearance-analysis-failed');
 assert.match(result.error,/Измеренная геометрия колёс/);
});

test('clearance checker forwards steering to protruding front tire collision geometry',()=>{
 const p={
  ...params,
  tractorFrontTrack:2.4,tractorRearTrack:2.05,trailerTrack:2.5,
  tireLength:1.2,tireWidth:0.8
 };
 const state={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.6};
 const wheel=physics.wheelFootprints(state,p,state.steer).find(item=>
  item.name==='левое переднее колесо тягача'
 );
 assert.ok(wheel);
 const contact=wheel.polygon[0];
 const obstacle={x:contact.x,y:contact.y,w:0.04,h:0.04,name:'steered wheel post'};
 const result=planner.clearance(state,[obstacle],p);
 assert.equal(result.vehiclePart,'тягач');
 assert.equal(result.component,'левое переднее колесо тягача');
 assert.equal(result.obstacle,'steered wheel post');
 assert.ok(result.distance<=1e-9,'the steered tire corner should intersect the obstacle');
 const unsteered=planner.clearance({...state,steer:0},[obstacle],p);
 assert.ok(unsteered.distance>0.1,'the same obstacle must not intersect the unsteered tire envelope');
});


test('clearance checker applies the requested Ackermann wheel angle before measuring a protruding front tire',()=>{
 const p={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  tractorFrontTrack:2.4,tractorSteeringTrack:2.4,tractorRearTrack:2.05,
  trailerTrack:2.5,tireLength:1.2,tireWidth:0.8
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const wheel=physics.wheelFootprints(q,p,0.6).find(item=>
  item.name==='левое переднее колесо тягача'
 );
 assert.ok(wheel);
 const corner=wheel.polygon[0];
 const obstacle={x:corner.x,y:corner.y,w:0.04,h:0.04,name:'front tire corner post'};
 const straight=planner.clearance(q,[obstacle],p,0);
 const steered=planner.clearance(q,[obstacle],p,0.6);
 assert.ok(straight.distance>0.1,JSON.stringify(straight));
 assert.equal(steered.distance,0,JSON.stringify(steered));
 assert.equal(steered.component,'левое переднее колесо тягача');
 const stateSteered=planner.clearance({...q,steer:0.6},[obstacle],p);
 assert.equal(stateSteered.distance,0);
});


test('obstacle pose uncertainty envelope contains bounded X/Y translation and heading rotation',()=>{
 const anchor={x:3,y:-2};
 const polygon=[
  {x:2.5,y:-2.2},{x:3.5,y:-2.2},
  {x:3.5,y:-1.8},{x:2.5,y:-1.8}
 ];
 const original=polygon.map(point=>({...point}));
 const bounds={positionX:0.12,positionY:0.08,headingDeg:5};
 const result=planner.inflateObstaclePoseUncertainty(polygon,anchor,bounds);
 assert.ok(Math.abs(result.positionInflation-Math.hypot(0.12,0.08))<1e-12);
 assert.ok(result.headingInflation>0);
 assert.ok(Math.abs(result.totalInflation-result.positionInflation-result.headingInflation)<1e-12);
 const inside=(point,poly)=>{
  let sign=0;
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length];
   const cross=(b.x-a.x)*(point.y-a.y)-(b.y-a.y)*(point.x-a.x);
   if(Math.abs(cross)<1e-8)continue;
   const current=Math.sign(cross);
   if(sign&&current!==sign)return false;
   sign=current;
  }
  return true;
 };
 for(const tx of [-bounds.positionX,bounds.positionX]){
  for(const ty of [-bounds.positionY,bounds.positionY]){
   for(const angle of [-5,5]){
    const radians=angle*Math.PI/180,cos=Math.cos(radians),sin=Math.sin(radians);
    for(const point of polygon){
     const dx=point.x-anchor.x,dy=point.y-anchor.y;
     const moved={x:anchor.x+dx*cos-dy*sin+tx,y:anchor.y+dx*sin+dy*cos+ty};
     assert.ok(inside(moved,result.polygon),JSON.stringify({moved,envelope:result.polygon}));
    }
   }
  }
 }
 assert.deepEqual(polygon,original,'the source polygon must not be mutated');
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{}),/положительными/);
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{positionX:0,positionY:0.08,headingDeg:5}),/положительными/);
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{positionX:0.12,positionY:0,headingDeg:5}),/положительными/);
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{positionX:0.12,positionY:0.08,headingDeg:0}),/положительными/);
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{positionX:-0.01,positionY:0.08,headingDeg:5}),/Допуски положения/);
 assert.throws(()=>planner.inflateObstaclePoseUncertainty(polygon,anchor,{positionX:0,positionY:0,headingDeg:46}),/Допуски положения/);
});

test('bounded obstacle map pose uncertainty lowers individual clearances for the ten wheels',()=>{
 const p={...params,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const wheel=physics.wheelFootprints(q,p,0).find(item=>item.name==='левое переднее колесо тягача');
 assert.ok(wheel);
 const center=wheel.polygon.reduce((sum,point)=>({x:sum.x+point.x/wheel.polygon.length,y:sum.y+point.y/wheel.polygon.length}),{x:0,y:0});
 const outerY=Math.max(...wheel.polygon.map(point=>point.y));
 const anchor={x:center.x,y:outerY+0.21};
 const obstaclePolygon=[
  {x:anchor.x-0.06,y:anchor.y-0.06},
  {x:anchor.x+0.06,y:anchor.y-0.06},
  {x:anchor.x+0.06,y:anchor.y+0.06},
  {x:anchor.x-0.06,y:anchor.y+0.06}
 ];
 const nominal=planner.analyzeWheelTrajectoryClearance([q],[{name:'manual post',polygon:obstaclePolygon}],p);
 const envelope=planner.inflateObstaclePoseUncertainty(obstaclePolygon,anchor,{positionX:0.12,positionY:0.08,headingDeg:4});
 const bounded=planner.analyzeWheelTrajectoryClearance([q],[{name:'manual post',polygon:envelope.polygon}],p);
 assert.equal(nominal.wheels.length,10);
 assert.equal(bounded.wheels.length,10);
 const nominalWheel=nominal.wheels.find(item=>item.name==='левое переднее колесо тягача');
 const boundedWheel=bounded.wheels.find(item=>item.name==='левое переднее колесо тягача');
 assert.ok(nominalWheel&&boundedWheel);
 assert.ok(nominalWheel.minimumSampledPolygonClearance>0,JSON.stringify(nominalWheel));
 assert.ok(boundedWheel.minimumSampledPolygonClearance<nominalWheel.minimumSampledPolygonClearance,JSON.stringify({nominalWheel,boundedWheel}));
});

test('multiple independently uncertain obstacles constrain all ten wheels along a route segment',()=>{
 const p={...params,tractorFrontTrack:2.05,tractorRearTrack:2.05,trailerTrack:2.79,tireLength:0.72,tireWidth:0.44};
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const next={...start,x:0.05,stepDistance:0.05};
 const footprints=physics.wheelFootprints(start,p,0);
 const postForWheel=(wheel,side,name,bounds)=>{
  const xs=wheel.polygon.map(point=>point.x),ys=wheel.polygon.map(point=>point.y);
  const anchor={
   x:(Math.min(...xs)+Math.max(...xs))/2,
   y:side==='left'?Math.max(...ys)+0.55:Math.min(...ys)-0.55
  };
  const half=0.04;
  const polygon=[
   {x:anchor.x-half,y:anchor.y-half},
   {x:anchor.x+half,y:anchor.y-half},
   {x:anchor.x+half,y:anchor.y+half},
   {x:anchor.x-half,y:anchor.y+half}
  ];
  const inflated=planner.inflateObstaclePoseUncertainty(polygon,anchor,bounds);
  return {
   nominal:{name,polygon},
   bounded:{name,polygon:inflated.polygon}
  };
 };
 const frontLeft=footprints.find(wheel=>wheel.name==='левое переднее колесо тягача');
 const trailerRightRear=footprints.find(wheel=>wheel.name==='правое колесо 3-й оси полуприцепа');
 assert.ok(frontLeft&&trailerRightRear);
 const frontPost=postForWheel(frontLeft,'left','столб у переднего левого колеса',{positionX:0.12,positionY:0.08,headingDeg:5});
 const trailerPost=postForWheel(trailerRightRear,'right','столб у правого колеса третьей оси',{positionX:0.08,positionY:0.14,headingDeg:7});
 const nominal=planner.analyzeWheelTrajectoryClearance([start,next],[frontPost.nominal,trailerPost.nominal],p);
 const bounded=planner.analyzeWheelTrajectoryClearance([start,next],[frontPost.bounded,trailerPost.bounded],p);
 assert.equal(nominal.statesAnalyzed,2);
 assert.equal(bounded.statesAnalyzed,2);
 assert.equal(nominal.segmentsAnalyzed,1);
 assert.equal(bounded.segmentsAnalyzed,1);
 assert.equal(nominal.wheels.length,10);
 assert.equal(bounded.wheels.length,10);
 for(const wheel of bounded.wheels){
  assert.ok(Number.isFinite(wheel.minimumSampledPolygonClearance),JSON.stringify(wheel));
  assert.ok(Number.isFinite(wheel.minimumClearanceLowerBound),JSON.stringify(wheel));
 }
 const nominalFront=nominal.wheels.find(wheel=>wheel.name===frontLeft.name);
 const boundedFront=bounded.wheels.find(wheel=>wheel.name===frontLeft.name);
 const nominalTrailer=nominal.wheels.find(wheel=>wheel.name===trailerRightRear.name);
 const boundedTrailer=bounded.wheels.find(wheel=>wheel.name===trailerRightRear.name);
 assert.equal(nominalFront.minimumSampledPolygonDetail.obstacle,frontPost.nominal.name);
 assert.equal(boundedFront.minimumSampledPolygonDetail.obstacle,frontPost.bounded.name);
 assert.equal(nominalTrailer.minimumSampledPolygonDetail.obstacle,trailerPost.nominal.name);
 assert.equal(boundedTrailer.minimumSampledPolygonDetail.obstacle,trailerPost.bounded.name);
 assert.ok(boundedFront.minimumSampledPolygonClearance<nominalFront.minimumSampledPolygonClearance);
 assert.ok(boundedTrailer.minimumSampledPolygonClearance<nominalTrailer.minimumSampledPolygonClearance);
 assert.ok(boundedFront.minimumClearanceLowerBound<=nominalFront.minimumClearanceLowerBound+1e-9);
 assert.ok(boundedTrailer.minimumClearanceLowerBound<=nominalTrailer.minimumClearanceLowerBound+1e-9);
});


test('camera obstacle uncertainty compares raw nominal polygon with its conservative envelope',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,params);
 const cameraObstacle={
  kind:'camera-obstacle',
  name:'camera post with uncertain map pose',
  nominalPolygon:[
   {x:20,y:20},{x:21,y:20},{x:21,y:21},{x:20,y:21}
  ],
  polygon:[
   {x:-1,y:-1},{x:1,y:-1},{x:1,y:1},{x:-1,y:1}
  ]
 };
 const result=planner.planAlternativesWithGeometryUncertainty({
  start,goal:{x:target.x,y:target.y,heading:target.psi},
  params,obstacles:[cameraObstacle],integrate,
  maxExpansions:1200,alternativeMaxExpansions:1200,
  positionTolerance:0.05,headingTolerance:0.02,
  maxTerminalArticulation:0.5,minClearance:0.30,
  measurementUncertainty:0,costTolerance:0.001
 });
 assert.equal(result.ok,false,JSON.stringify(result));
 assert.equal(result.reason,'geometry-envelope-no-route');
 assert.ok(result.nominalCandidateSummaries.length>0,
  'the raw nominal obstacle polygon must allow the nominal candidate search');
 assert.equal(result.geometrySensitivity.perObstaclePoseEnvelopeCount,1);
 assert.equal(result.geometrySensitivity.status,'no-route-under-envelope');
 assert.equal(result.envelopeFailure.reason,'no-candidate-route');
 assert.ok(result.envelopeFailure.failures.every(failure=>failure.reason==='start-collision'));
});


test('invalid nominal camera obstacle polygon is rejected before planning',()=>{
 const result=planner.planAlternativesWithGeometryUncertainty({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[{
   name:'invalid camera obstacle',
   polygon:[{x:0,y:0},{x:1,y:0},{x:1,y:1},{x:0,y:1}],
   nominalPolygon:[{x:0,y:0},{x:1,y:1},{x:1,y:0},{x:0,y:1}]
  }],
  integrate,maxExpansions:100,alternativeMaxExpansions:100
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'invalid-input');
 assert.match(result.errors.join(' '),/Номинальный контур препятствия/);
});


test('multi-start planner blocks a recommendation while any constrained initial action is still unexplored',()=>{
 const result=planner.planAlternatives({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:2,y:0},
  params,obstacles:[],integrate,
  maxExpansions:3,alternativeMaxExpansions:3,
  positionTolerance:0.9,headingTolerance:0.25,
  maxTerminalArticulation:0.35,minClearance:0.30,costTolerance:0.1
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'search-incomplete');
 assert.ok(result.candidatesFound>0,'some candidate routes should be found before the budget is reached');
 assert.equal(result.candidatesAttempted,5);
 assert.equal(result.recommendation,null);
 assert.ok(result.incompleteActions.length>0);
 assert.ok(result.incompleteActions.every(item=>item.candidateIndex>1&&item.reason==='search-limit'));
});

test('reserve planning preserves an incomplete nominal search instead of reporting no route',()=>{
 const result=planner.planAlternativesWithReserve({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[],integrate,
  maxExpansions:3,alternativeMaxExpansions:3,
  measurementUncertainty:0.10
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'search-incomplete');
 assert.equal(result.sensitivity.status,'nominal-search-incomplete');
 assert.equal(result.recommendation,null);
});

test('geometry uncertainty planning preserves an incomplete nominal search',()=>{
 const result=planner.planAlternativesWithGeometryUncertainty({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:2,y:0},
  params,obstacles:[],integrate,
  maxExpansions:3,alternativeMaxExpansions:3,
  obstaclePositionUncertainty:0.05
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'search-incomplete');
 assert.equal(result.geometrySensitivity.status,'nominal-search-incomplete');
 assert.equal(result.recommendation,null);
});


test('adaptive per-wheel displacement-rate bound covers dense RK4 references in forward and reverse at high articulation',()=>{
 const p={...params,trailerTrack:2.79,footprintUncertainty:0.03};
 const obstacle={x:60,y:60,w:0.2,h:0.2,name:'dense rate reference far obstacle'};
 const stepDistance=0.12,denseSteps=96,denseStep=stepDistance/denseSteps;
 for(const articulationDeg of [-70,-35,0,35,70]){
  for(const steer of [-0.42,0,0.42]){
   for(const gear of [-1,1]){
    const start={
     x:0,y:0,psi:0.2,psiT:0.2-articulationDeg*Math.PI/180,
     gear,steer,stepDistance:0
    };
    const end=physics.rk4(start,gear*0.7,steer,stepDistance/0.7,p);
    const result=planner.analyzeWheelTrajectoryClearance([
     start,{...end,gear,steer,stepDistance}
    ],[obstacle],p);
    const segment=result.segmentDiagnostics[0];
    assert.equal(segment.status,'rk4-adaptive-intermediate-samples');
    assert.ok(Number.isFinite(segment.maxWheelCenterRatePerMeter));
    let denseState=start;
    let previous=physics.wheelFootprints(denseState,p,steer);
    for(let sample=1;sample<=denseSteps;sample++){
     denseState=physics.rk4(denseState,gear*0.7,steer,denseStep/0.7,p);
     const current=physics.wheelFootprints(denseState,p,steer);
     assert.equal(current.length,10);
     for(let wheelIndex=0;wheelIndex<current.length;wheelIndex++){
      const before=previous[wheelIndex],after=current[wheelIndex];
      assert.equal(after.name,before.name);
      const observedRate=Math.hypot(
       after.center.x-before.center.x,after.center.y-before.center.y
      )/denseStep;
      assert.ok(observedRate<=segment.maxWheelCenterRatePerMeter+1e-4,
       JSON.stringify({articulationDeg,steer,gear,wheel:after.name,observedRate,bound:segment.maxWheelCenterRatePerMeter}));
     }
     previous=current;
    }
   }
  }
 }
});


test('adaptive per-wheel interval lower bounds stay below dense reverse high-articulation clearance references',()=>{
 const p={...params,trailerTrack:2.79,footprintUncertainty:0.05};
 const articulationDeg=70,steer=-0.35,gear=-1,stepDistance=0.2,denseSteps=256;
 const start={
  x:0,y:0,psi:0.15,psiT:0.15-articulationDeg*Math.PI/180,
  gear,steer,stepDistance:0
 };
 const middle=physics.rk4(start,gear*0.7,steer,stepDistance*0.5/0.7,p);
 const target=physics.wheelFootprints(middle,p,steer).find(wheel=>
  wheel.name==='левое колесо 1-й оси полуприцепа'
 );
 assert.ok(target);
 const outward={x:-Math.sin(target.heading),y:Math.cos(target.heading)};
 const obstacle={
  x:target.center.x+outward.x*0.95,
  y:target.center.y+outward.y*0.95,
  w:0.2,h:0.2,name:'dense reverse clearance reference'
 };
 const end=physics.rk4(start,gear*0.7,steer,stepDistance/0.7,p);
 const result=planner.analyzeWheelTrajectoryClearance([
  start,{...end,gear,steer,stepDistance}
 ],[obstacle],p);
 const segment=result.segmentDiagnostics[0];
 assert.equal(segment.status,'rk4-adaptive-intermediate-samples');
 assert.ok(segment.intervalCount>4);
 const tireRadius=Math.hypot(
  p.tireLength/2+p.footprintUncertainty,
  p.tireWidth/2+p.footprintUncertainty
 );
 const denseMinimumByWheel=new Map();
 let state=start;
 for(let sample=0;sample<=denseSteps;sample++){
  if(sample>0)state=physics.rk4(state,gear*0.7,steer,
   stepDistance/denseSteps/0.7,p);
  for(const wheel of physics.wheelFootprints(state,p,steer)){
   const dx=Math.max(
    obstacle.x-obstacle.w/2-wheel.center.x,
    0,
    wheel.center.x-(obstacle.x+obstacle.w/2)
   );
   const dy=Math.max(
    obstacle.y-obstacle.h/2-wheel.center.y,
    0,
    wheel.center.y-(obstacle.y+obstacle.h/2)
   );
   const circleClearance=Math.hypot(dx,dy)-tireRadius;
   denseMinimumByWheel.set(wheel.name,Math.min(
    denseMinimumByWheel.get(wheel.name)??Infinity,circleClearance
   ));
  }
 }
 for(const wheel of result.wheels){
  const denseReference=denseMinimumByWheel.get(wheel.name);
  assert.ok(Number.isFinite(denseReference));
  assert.ok(denseReference>=0,
   wheel.name+' must remain outside the tire circumscribed-circle reference in this test fixture');
  assert.ok(wheel.minimumClearanceLowerBound<=denseReference+1e-4,
   JSON.stringify({wheel:wheel.name,lowerBound:wheel.minimumClearanceLowerBound,denseReference}));
 }
});

test('planner marks the initial transmission and steering inputs as unknown until the first control is selected',()=>{
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:2,y:0},params,obstacles:[],integrate,maxExpansions:2000
 });
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.states[0].gearKnown,false);
 assert.equal(result.states[0].steerKnown,false);
});

test('planner does not charge a steering change from an unknown initial angle',()=>{
 const target={x:0,y:0,psi:0,psiT:0};
 for(let index=0;index<12;index++)Object.assign(target,physics.rk4(target,0.7,0.12,0.05/0.7,params));
 const goal={x:target.x,y:target.y,heading:target.psi};
 const planFrom=start=>planner.plan({
  start,goal,params,obstacles:[],integrate,maxExpansions:500,
  positionTolerance:0.001,headingTolerance:0.001,maxTerminalArticulation:0.5,
  firstActionConstraint:{initialGear:1,firstTurn:'left'}
 });
 const unknown=planFrom({x:0,y:0,psi:0,psiT:0,gear:null,steer:0.12,
  gearKnown:false,steerKnown:false});
 const knownAligned=planFrom({x:0,y:0,psi:0,psiT:0,gear:null,steer:0.12,
  gearKnown:false,steerKnown:true});
 const knownNeutral=planFrom({x:0,y:0,psi:0,psiT:0,gear:null,steer:0,
  gearKnown:false,steerKnown:true});
 assert.equal(unknown.ok,true,JSON.stringify(unknown));
 assert.equal(knownAligned.ok,true,JSON.stringify(knownAligned));
 assert.equal(knownNeutral.ok,true,JSON.stringify(knownNeutral));
 assert.equal(unknown.states[0].steer,null);
 assert.equal(unknown.states[0].steerKnown,false);
 assert.ok(Math.abs(unknown.length-0.6096)<1e-7,unknown.length);
 assert.ok(Math.abs(knownAligned.length-unknown.length)<1e-7);
 assert.ok(Math.abs(knownNeutral.length-(unknown.length+0.1))<1e-7);
});

test('per-wheel clearance treats the first reverse selection as an unknown initial control, not a measured gear change',()=>{
 const p={...params,footprintUncertainty:0.02};
 const start={
  x:0,y:0,psi:0.12,psiT:-0.08,gear:1,steer:0,
  gearKnown:false,steerKnown:false,stepDistance:0
 };
 const stepDistance=0.18,steer=0.18;
 const end=physics.rk4(start,-0.7,steer,stepDistance/0.7,p);
 const result=planner.analyzeWheelTrajectoryClearance([
  start,{...end,gear:-1,steer,stepDistance}
 ],[{x:50,y:50,w:0.2,h:0.2,name:'initial-selection far obstacle'}],p);
 const segment=result.segmentDiagnostics[0];
 assert.equal(segment.status,'rk4-adaptive-intermediate-samples');
 assert.equal(segment.gearTransition.kind,'initial-gear-selection');
 assert.equal(segment.gearTransition.from,null);
 assert.equal(segment.gearTransition.to,-1);
 assert.equal(segment.gearChangedAtSegmentStart,false);
 assert.equal(result.segmentsWithGearChangeAtStart,0);
 assert.equal(result.segmentsWithInitialGearSelection,1);
 assert.ok(segment.endpointResidual.position<=1e-8);
 assert.ok(Math.abs(result.distanceAlongRoute-stepDistance)<1e-12);
});

test('per-wheel clearance reconstructs both directions of an in-route gear change from the shared pose',()=>{
 const p={...params,footprintUncertainty:0.02};
 const stepDistance=0.2,steer=0.16;
 const farObstacle={x:50,y:50,w:0.2,h:0.2,name:'gear-boundary far obstacle'};
 for(const [fromGear,toGear] of [[1,-1],[-1,1]]){
  const start={
   x:0,y:0,psi:0.2,psiT:-0.15,gear:fromGear,steer,
   gearKnown:true,steerKnown:true,stepDistance:0
  };
  const end=physics.rk4(start,toGear*0.7,steer,stepDistance/0.7,p);
  const wrongDirection=physics.rk4(start,fromGear*0.7,steer,stepDistance/0.7,p);
  assert.ok(Math.hypot(end.x-wrongDirection.x,end.y-wrongDirection.y)>0.1);
  const result=planner.analyzeWheelTrajectoryClearance([
   start,{...end,gear:toGear,steer,stepDistance}
  ],[farObstacle],p);
  const segment=result.segmentDiagnostics[0];
  assert.equal(segment.status,'rk4-adaptive-intermediate-samples');
  assert.equal(segment.gearChangedAtSegmentStart,true);
  assert.deepEqual(segment.gearTransition,{
   kind:'gear-change',from:fromGear,to:toGear,at:'segment-start',
   dwellTimeModelled:false,durationSeconds:null,durationKnown:false,timeStatus:'unknown',
   requiresStopBeforeChange:true,requiresOperatorConfirmation:true,
   confirmationMode:'explicit-playback-confirmation',spatialSegmentUsesGear:toGear
  });
  assert.equal(segment.motionModel,'constant-control-spatial-segment; gear-change dwell not modelled');
  assert.ok(segment.endpointResidual.position<=1e-8);
  assert.equal(result.segmentsWithGearChangeAtStart,1);
  assert.ok(Math.abs(result.distanceAlongRoute-stepDistance)<1e-12);
 }
});

test('per-wheel clearance checks the stationary steering-control pose before the following segment moves',()=>{
 const p={...params,footprintUncertainty:0.01};
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:true,steerKnown:true,stepDistance:0
 };
 const steer=0.55,stepDistance=0.02;
 const target=physics.wheelFootprints(start,p,steer).find(wheel=>
  wheel.name==='левое переднее колесо тягача'
 );
 assert.ok(target);
 const outerCorner=target.polygon.reduce((best,point)=>point.y>best.y?point:best);
 const obstacle={
  x:outerCorner.x,y:outerCorner.y,w:0.01,h:0.01,
  name:'steering-control-start post'
 };
 const oldPose=planner.analyzeWheelTrajectoryClearance([start],[obstacle],p);
 const oldWheel=oldPose.wheels.find(wheel=>wheel.name===target.name);
 assert.ok(oldWheel.minimumSampledPolygonClearance>0);
 const end=physics.rk4(start,0.7,steer,stepDistance/0.7,p);
 const result=planner.analyzeWheelTrajectoryClearance([
  start,{...end,gear:1,steer,stepDistance}
 ],[obstacle],p);
 const segment=result.segmentDiagnostics[0];
 const wheel=result.wheels.find(item=>item.name===target.name);
 assert.equal(segment.steeringChangedAtSegmentStart,true);
 assert.equal(segment.controlStartPoseChecked,true);
 assert.equal(result.controlStartPosesAnalyzed,1);
 assert.equal(result.controlStartWheelChecks,10);
 assert.ok(wheel.minimumIntermediatePolygonClearance<=1e-9);
 assert.equal(wheel.minimumIntermediatePolygonDetail.controlStartPose,true);
 assert.equal(wheel.minimumIntermediatePolygonDetail.sampleFraction,0);
 assert.ok(Math.abs(wheel.minimumIntermediatePolygonDetail.distanceAlongRoute)<1e-12);
});


test('wheel trajectory diagnostics expose in-route gear changes as untimed stop-and-confirm events',()=>{
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:true,steerKnown:true,stepDistance:0
 };
 const step=0.25;
 const reverse=physics.rk4(start,-0.7,0,step/0.7,params);
 const states=[
  start,
  {...reverse,gear:-1,steer:0,gearKnown:true,steerKnown:true,stepDistance:step}
 ];
 const result=planner.analyzeWheelTrajectoryClearance(states,[],params);
 assert.equal(result.segmentsWithGearChangeAtStart,1);
 assert.equal(result.temporalEvents.length,1);
 const event=result.temporalEvents[0];
 assert.equal(event.type,'gear-change');
 assert.equal(event.from,1);
 assert.equal(event.to,-1);
 assert.equal(event.segmentIndex,1);
 assert.equal(event.requiresStopBeforeChange,true);
 assert.equal(event.requiresOperatorConfirmation,true);
 assert.equal(event.confirmationMode,'explicit-playback-confirmation');
 assert.equal(event.durationSeconds,null);
 assert.equal(event.durationKnown,false);
 assert.equal(event.timeStatus,'unknown');
 assert.equal(result.totalDurationSeconds,null);
 assert.equal(result.timeModelComplete,false);
});

test('unknown initial gear is represented as route-start selection, not a timed shift',()=>{
 const start={
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:false,steerKnown:false,stepDistance:0
 };
 const step=0.25;
 const reverse=physics.rk4(start,-0.7,0,step/0.7,params);
 const states=[
  start,
  {...reverse,gear:-1,steer:0,gearKnown:true,steerKnown:true,stepDistance:step}
 ];
 const result=planner.analyzeWheelTrajectoryClearance(states,[],params);
 assert.equal(result.segmentsWithInitialGearSelection,1);
 assert.equal(result.segmentsWithGearChangeAtStart,0);
 assert.equal(result.temporalEvents.length,1);
 const event=result.temporalEvents[0];
 assert.equal(event.type,'initial-gear-selection');
 assert.equal(event.from,null);
 assert.equal(event.to,-1);
 assert.equal(event.requiresStopBeforeChange,false);
 assert.equal(event.requiresOperatorConfirmation,true);
 assert.equal(event.confirmationMode,'route-start');
 assert.equal(event.durationSeconds,null);
 assert.equal(event.durationKnown,false);
});


test('gear transition boundary is the last waypoint reached before the new gear segment',()=>{
 const states=[
  {gear:1},{gear:1},{gear:-1},{gear:-1},{gear:1},{gear:1}
 ];
 const forwardToReverse=planner.nextGearTransitionBoundary(states,1,1);
 assert.deepEqual(forwardToReverse,{from:1,to:-1,changeIndex:2,boundaryIndex:1});
 const afterReverseConfirmation=planner.nextGearTransitionBoundary(states,1,-1);
 assert.deepEqual(afterReverseConfirmation,{from:-1,to:1,changeIndex:4,boundaryIndex:3});
 const noFurtherShift=planner.nextGearTransitionBoundary(states,3,1);
 assert.equal(noFurtherShift,null);
 const initialReverse=[{gear:1},{gear:-1},{gear:-1}];
 assert.equal(planner.nextGearTransitionBoundary(initialReverse,1,-1),null);
});
 
test('gear transition boundary refuses unknown current and future gear metadata',()=>{
 const states=[{gear:null},{gear:1},{gear:-1,gearKnown:false}];
 assert.deepEqual(
  planner.nextGearTransitionBoundary(states,1,null),
  {invalid:true,reason:'unknown-current-gear',index:1}
 );
 assert.deepEqual(
  planner.nextGearTransitionBoundary(states,1,1),
  {invalid:true,reason:'unknown-route-gear',index:2}
 );
 const missing=[{gear:null},{gear:1},{}];
 assert.deepEqual(
  planner.nextGearTransitionBoundary(missing,1,1),
  {invalid:true,reason:'unknown-route-gear',index:2}
 );
});

test('candidate route scoring refuses missing or stale moving control metadata',()=>{
 const initial={x:0,y:0,psi:0,psiT:0,gear:null,steer:null,
  gearKnown:false,steerKnown:false,stepDistance:0};
 const unknownGear={x:1,y:0,psi:0,psiT:0,gear:null,steer:0,
  gearKnown:false,steerKnown:true,stepDistance:1};
 const gearScore=planner.scoreCandidateRoute({
  states:[initial,unknownGear],minimumClearanceLowerBound:1,requiredClearance:0.5
 },params);
 assert.equal(gearScore.status,'not-evaluated');
 assert.equal(gearScore.reason,'unknown-gear');
 assert.equal(gearScore.invalidStateIndex,1);
 const unknownSteering={...unknownGear,gear:1,gearKnown:true,steer:0,steerKnown:false};
 const steeringScore=planner.scoreCandidateRoute({
  states:[initial,unknownSteering],minimumClearanceLowerBound:1,requiredClearance:0.5
 },params);
 assert.equal(steeringScore.status,'not-evaluated');
 assert.equal(steeringScore.reason,'unknown-steering');
 const valid={...unknownGear,gear:1,gearKnown:true,steer:0,steerKnown:true};
 const validScore=planner.scoreCandidateRoute({
  states:[initial,valid],minimumClearanceLowerBound:1,requiredClearance:0.5
 },params);
 assert.equal(validScore.status,'complete');
 assert.equal(validScore.gearChanges,0);
 assert.ok(Number.isFinite(validScore.cost));
});

test('candidate route scoring counts the initial gear change only when the initial gear is confirmed',()=>{
 const makeRoute=(initialGear,initialGearKnown,movingGear)=>({
  states:[
   {x:0,y:0,psi:0,psiT:0,gear:initialGear,steer:0,
    gearKnown:initialGearKnown,steerKnown:true,stepDistance:0},
   {x:1,y:0,psi:0,psiT:0,gear:movingGear,steer:0,
    gearKnown:true,steerKnown:true,stepDistance:1}
  ],
  minimumClearanceLowerBound:1,
  requiredClearance:0.5
 });
 const knownForwardToReverse=planner.scoreCandidateRoute(makeRoute(1,true,-1),params);
 assert.equal(knownForwardToReverse.status,'complete');
 assert.equal(knownForwardToReverse.initialGearKnown,true);
 assert.equal(knownForwardToReverse.initialGearChange,true);
 assert.equal(knownForwardToReverse.gearChanges,1);
 assert.equal(knownForwardToReverse.components.gearChangePenalty,0.75);

 const knownForwardToForward=planner.scoreCandidateRoute(makeRoute(1,true,1),params);
 assert.equal(knownForwardToForward.gearChanges,0);
 assert.equal(knownForwardToForward.initialGearChange,false);

 const unknownInitial=planner.scoreCandidateRoute(makeRoute(null,false,-1),params);
 assert.equal(unknownInitial.status,'complete');
 assert.equal(unknownInitial.initialGearKnown,false);
 assert.equal(unknownInitial.initialGearChange,false);
 assert.equal(unknownInitial.gearChanges,0);

 const staleNumericUnknown=planner.scoreCandidateRoute(makeRoute(1,false,-1),params);
 assert.equal(staleNumericUnknown.initialGearKnown,false);
 assert.equal(staleNumericUnknown.gearChanges,0);

 const invalidConfirmed=planner.scoreCandidateRoute(makeRoute(0,true,-1),params);
 assert.equal(invalidConfirmed.status,'not-evaluated');
 assert.equal(invalidConfirmed.reason,'invalid-initial-gear');
 assert.equal(invalidConfirmed.invalidStateIndex,0);

 const invalidUnflagged=planner.scoreCandidateRoute(makeRoute(0,undefined,-1),params);
 assert.equal(invalidUnflagged.status,'not-evaluated');
 assert.equal(invalidUnflagged.reason,'invalid-initial-gear');
});
 
test('per-axle trailer tire widths are used by individual clearance and swept bounds',()=>{
 const base={
  ...params,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  trailerTrack:2.79,tireLength:0.72,tireWidth:0.44
 };
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const firstAxle=physics.trailerAxlePoints(q,base)[0];
 const obstacle={x:firstAxle.x,y:1.92,w:0.1,h:0.1,name:'axle-specific outer tire edge'};
 const single=planner.analyzeWheelTrajectoryClearance([q],[obstacle],base);
 const calibrated=planner.analyzeWheelTrajectoryClearance([q],[obstacle],{
  ...base,trailerAxle1TireGroupWidth:0.74
 });
 const first=calibrated.wheels.find(item=>item.name==='левое колесо 1-й оси полуприцепа');
 const second=calibrated.wheels.find(item=>item.name==='левое колесо 2-й оси полуприцепа');
 const baselineFirst=single.wheels.find(item=>item.name==='левое колесо 1-й оси полуприцепа');
 assert.ok(first&&second&&baselineFirst);
 assert.equal(first.footprintWidth,0.74);
 assert.equal(second.footprintWidth,0.44);
 assert.ok(first.minimumSampledPolygonClearance<baselineFirst.minimumSampledPolygonClearance);
 const baselineRate=planner.sweptDisplacementRatesPerMeter(0.2,base);
 const calibratedRate=planner.sweptDisplacementRatesPerMeter(0.2,{
  ...base,trailerAxle1TireGroupWidth:0.74
 });
 assert.ok(calibratedRate.trailer>baselineRate.trailer);
});

test('swept trailer displacement bound includes each axle track and asymmetric axle offsets',()=>{
 const q={x:0,y:0,psi:0.32,psiT:-0.14};
 const baseParams={
  ...params,trailerWidth:2.9,
  trailerAxle1Track:2.2,trailerAxle2Track:2.2,trailerAxle3Track:2.2
 };
 const base=planner.sweptDisplacementRatesPerMeter(0.24,baseParams,q,0.05);
 const widerThird=planner.sweptDisplacementRatesPerMeter(
  0.24,{...baseParams,trailerAxle3Track:3.2},q,0.05
 );
 assert.ok(widerThird.trailer>base.trailer,
  'a wider third axle track must expand the swept displacement envelope');
});

test('per-wheel adaptive displacement rate uses the configured track of its own trailer axle',()=>{
 const measureRate=thirdAxleTrack=>{
  const p={
   ...params,trailerLength:13.6,trailerWidth:2.9,trailerAxleSpacing:1.3,
   trailerTrack:2.79,trailerAxle3Track:thirdAxleTrack,tireLength:0.72,tireWidth:0.44
  };
  const steer=0.45,stepDistance=0.8;
  const start={x:0,y:0,psi:0.25,psiT:-0.2,gear:1,steer,stepDistance:0};
  const end=physics.rk4(start,0.7,steer,stepDistance/0.7,p);
  const result=planner.analyzeWheelTrajectoryClearance(
   [start,{...end,gear:1,steer,stepDistance}],
   [{x:100,y:100,w:1,h:1,name:'distant reference obstacle'}],p
  );
  assert.equal(result.segmentsWithIntermediateKinematicSamples,1);
  const wheel=result.wheels.find(item=>item.name==='левое колесо 3-й оси полуприцепа');
  assert.ok(wheel&&wheel.limitingDetail);
  return wheel.limitingDetail.displacementRate;
 };
 const commonRate=measureRate(2.79);
 const widerThirdAxleRate=measureRate(3.4);
 assert.ok(widerThirdAxleRate>commonRate);
});


test('vertical wheel clearance shifts component and obstacle heights along the configured road grade',()=>{
 const p={
  ...params,roadSurface:flatRoadSurface,
  vehicleVerticalProfiles:{
   'tractor-front-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'tractor-rear-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-1-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-2-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-3-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
  }
 };
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const target=physics.wheelFootprints(q,p,0).find(wheel=>wheel.name==='левое переднее колесо тягача');
 assert.ok(target);
 const obstacle={
  name:'upslope vertical beam',
  x:target.center.x+0.8,y:target.center.y-0.05,w:0.1,h:0.1,
  zMin:1.2,zMax:1.4,zUncertainty:0.02
 };
 const flat=planner.analyzeWheelTrajectoryClearance([q],[obstacle],p);
 const uphill=planner.analyzeWheelTrajectoryClearance([q],[obstacle],{
  ...p,
  roadSurface:{
   originX:target.center.x,originY:target.center.y,originZ:0,
   gradeX:0.1,gradeY:0,
   originZUncertainty:0.001,gradeXUncertainty:0.0001,gradeYUncertainty:0.0001,
   surfaceResidualUncertainty:0.001
  }
 });
 const flatWheel=flat.wheels.find(wheel=>wheel.name===target.name);
 const uphillWheel=uphill.wheels.find(wheel=>wheel.name===target.name);
 assert.ok(flatWheel&&uphillWheel);
 assert.equal(flat.roadSurfaceStatus,'configured-planar-surface-with-bounds');
 assert.equal(uphill.roadSurfaceStatus,'configured-planar-surface-with-bounds');
 assert.equal(flatWheel.minimumSampledPolygonDetail.roadSurfaceStatus,'configured-planar-surface-with-bounds');
 assert.equal(uphillWheel.minimumSampledPolygonDetail.roadSurfaceStatus,'configured-planar-surface-with-bounds');
 assert.ok(uphillWheel.minimumSampledPolygonDetail.verticalGap>flatWheel.minimumSampledPolygonDetail.verticalGap);
 assert.ok(uphillWheel.minimumSampledPolygonClearance>flatWheel.minimumSampledPolygonClearance);
});

test('downhill road grade reduces the modeled vertical separation and remains bounded',()=>{
 const p={
  ...params,roadSurface:flatRoadSurface,
  vehicleVerticalProfiles:{'tractor-front-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}}
 };
 const q={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const target=physics.wheelFootprints(q,p,0).find(wheel=>wheel.name==='левое переднее колесо тягача');
 const obstacle={
  name:'downhill vertical beam',
  x:target.center.x+0.8,y:target.center.y-0.05,w:0.1,h:0.1,
  zMin:1.2,zMax:1.4,zUncertainty:0.02
 };
 const flat=planner.analyzeWheelTrajectoryClearance([q],[obstacle],p);
 const downhill=planner.analyzeWheelTrajectoryClearance([q],[obstacle],{
  ...p,
  roadSurface:{
   originX:target.center.x,originY:target.center.y,originZ:0,
   gradeX:-0.1,gradeY:0,
   originZUncertainty:0.01,gradeXUncertainty:0.002,gradeYUncertainty:0.0001,
   surfaceResidualUncertainty:0.01
  }
 });
 const a=flat.wheels.find(wheel=>wheel.name===target.name);
 const b=downhill.wheels.find(wheel=>wheel.name===target.name);
 assert.ok(a&&b);
 assert.ok(b.minimumSampledPolygonDetail.verticalGap<a.minimumSampledPolygonDetail.verticalGap);
 assert.ok(b.minimumSampledPolygonDetail.verticalGap>=0);
});


test('swept displacement bounds include vertical motion induced by road grade and grade uncertainty',()=>{
 const base={...params};
 const flat=planner.sweptDisplacementRatesPerMeter(0.2,base);
 const graded=planner.sweptDisplacementRatesPerMeter(0.2,{
  ...base,
  roadSurface:{
   originX:0,originY:0,originZ:0,gradeX:0.12,gradeY:-0.04,
   originZUncertainty:0.01,gradeXUncertainty:0.01,gradeYUncertainty:0.005,
   surfaceResidualUncertainty:0.02
  }
 });
 assert.ok(graded.roadSurfaceGradientBound>Math.hypot(0.12,-0.04));
 assert.ok(graded.roadSurfaceRateScale>1);
 assert.ok(graded.tractor>flat.tractor);
 assert.ok(graded.cab>flat.cab);
 assert.ok(graded.trailer>flat.trailer);
});

test('per-wheel swept lower-bound rate includes the configured road-surface gradient',()=>{
 const p={
  ...params,
  vehicleVerticalProfiles:{
   'tractor-front-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'tractor-rear-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-1-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-2-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-axle-3-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
  }
 };
 const start={x:0,y:0,psi:0.2,psiT:0.1,gear:1,steer:0.2,stepDistance:0};
 const distance=0.5,steer=0.2;
 const end=physics.rk4(start,0.7,steer,distance/0.7,p);
 const obstacle={x:100,y:100,w:1,h:1,zMin:0,zMax:1,zUncertainty:0.01,name:'distant reference obstacle'};
 const flat=planner.analyzeWheelTrajectoryClearance(
  [start,{...end,gear:1,steer,stepDistance:distance}],[obstacle],p
 );
 const graded=planner.analyzeWheelTrajectoryClearance(
  [start,{...end,gear:1,steer,stepDistance:distance}],[obstacle],{
   ...p,
   roadSurface:{
    originX:0,originY:0,originZ:0,gradeX:0.1,gradeY:0,
    originZUncertainty:0.001,gradeXUncertainty:0.01,gradeYUncertainty:0.0001,
    surfaceResidualUncertainty:0.001
   }
  }
 );
 const flatWheel=flat.wheels.find(wheel=>wheel.name==='левое переднее колесо тягача');
 const gradedWheel=graded.wheels.find(wheel=>wheel.name==='левое переднее колесо тягача');
 assert.ok(flatWheel&&gradedWheel);
 assert.ok(gradedWheel.limitingDetail.displacementRate>flatWheel.limitingDetail.displacementRate);
});


function suspensionPoint(compression=0,rebound=0.08,uncertainty=0.005){
 return {compression,rebound,uncertainty};
}
function calibratedSuspension(){
 const axle=()=>({left:suspensionPoint(),right:suspensionPoint()});
 return {
  tractor:{front:axle(),rear:axle()},
  trailer:{axle1:axle(),axle2:axle(),axle3:axle()}
 };
}

test('cab vertical clearance requires both chassis suspension and independent cab-mount bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacle=[{name:'overhead beam',x:2.1,y:0,w:0.1,h:0.1,zMin:2.24,zMax:2.30,zUncertainty:0.01}];
 const base={
  ...params,roadSurface:flatRoadSurface,
  wheelbaseUncertainty:0.02,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerAxleSpacingUncertainty:0.02,
  trailerTrackUncertainty:0.02,
  vehicleVerticalProfiles:{
   'tractor-body':{zMin:0.4,zMax:0.8,uncertaintyMargin:0.02},
   'tractor-cab':{zMin:2.0,zMax:2.2,uncertaintyMargin:0.02},
   'trailer-body':{zMin:0.5,zMax:4.0,uncertaintyMargin:0.02}
  }
 };
 const staticResult=planner.clearance(q,obstacle,base);
 assert.equal(staticResult.distance,0);
 assert.equal(staticResult.verticalStatus,'vehicle-height-unverified');
 const chassisOnly=planner.clearance(q,obstacle,{...base,suspensionTravel:calibratedSuspension()});
 assert.equal(chassisOnly.distance,0);
 assert.equal(chassisOnly.verticalStatus,'vehicle-height-unverified',
  'chassis heave/pitch/roll alone must not stand in for cab-mount travel');
 const boundedResult=planner.clearance(q,obstacle,{
  ...base,
  suspensionTravel:calibratedSuspension(),
  cabMountVerticalTravel:{min:-0.03,max:0.04,uncertainty:0.005}
 });
 assert.equal(boundedResult.verticalStatus,'vertical-overlap');
 assert.equal(boundedResult.suspensionStatus,'bounded-rigid-plane-support-envelope');
 assert.ok(boundedResult.suspensionDisplacement&&boundedResult.suspensionDisplacement.max>0);
 assert.equal(boundedResult.distance,0,'combined chassis and cab-mount envelope must prevent a false vertical-separation result');
});

test('tractor and trailer body profiles cannot claim vertical separation without suspension bounds',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const geometry={
  ...params,roadSurface:flatRoadSurface,
  vehicleVerticalProfiles:{
   'tractor-body':{zMin:0.4,zMax:0.8,uncertaintyMargin:0.02},
   'trailer-body':{zMin:0.5,zMax:1.0,uncertaintyMargin:0.02}
  }
 };
 const tractorObstacle=[{
  name:'overhead obstacle above tractor body',
  x:2.1,y:0,w:0.1,h:0.1,zMin:3.0,zMax:3.5,zUncertainty:0.01
 }];
 const tractorResult=planner.createClearanceChecker(tractorObstacle,geometry)(q);
 const tractor=tractorResult.perPart.find(item=>item.vehiclePart==='тягач');
 assert.ok(tractor);
 assert.equal(tractor.component,'основной контур тягача');
 assert.equal(tractor.verticalStatus,'vehicle-height-unverified');
 assert.equal(tractor.distance,0);

 const trailerObstacle=[{
  name:'overhead obstacle above trailer body',
  x:-5,y:0,w:0.1,h:0.1,zMin:3.0,zMax:3.5,zUncertainty:0.01
 }];
 const trailerResult=planner.createClearanceChecker(trailerObstacle,geometry)(q);
 const trailer=trailerResult.perPart.find(item=>item.vehiclePart==='полуприцеп');
 assert.ok(trailer);
 assert.equal(trailer.component,'кузов полуприцепа');
 assert.equal(trailer.verticalStatus,'vehicle-height-unverified');
 assert.equal(trailer.distance,0);
});

test('ground-supported obstacle height is compared only in a calibrated road datum and bounded vehicle profile',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const roadSurface={
  originX:0,originY:0,originZ:0,gradeX:0,gradeY:0,
  originZUncertainty:0.01,gradeXUncertainty:0.001,gradeYUncertainty:0.001,
  surfaceResidualUncertainty:0.01
 };
 const base={
  ...params,roadSurface,
  wheelbaseUncertainty:0.02,
  tractorFrontTrackUncertainty:0.02,
  tractorRearTrackUncertainty:0.02,
  trailerAxleSpacingUncertainty:0.02,
  trailerTrackUncertainty:0.02,
  suspensionTravel:calibratedSuspension(),
  cabMountVerticalTravel:{min:-0.01,max:0.01,uncertainty:0.005},
  vehicleVerticalProfiles:{
   'tractor-body':{zMin:0.4,zMax:1.5,uncertaintyMargin:0.02},
   'tractor-cab':{zMin:2.0,zMax:3.2,uncertaintyMargin:0.02},
   'trailer-body':{zMin:0.5,zMax:3.5,uncertaintyMargin:0.02},
   'mirror':{zMin:2.0,zMax:3.5,uncertaintyMargin:0.02},
   'tractor-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02},
   'trailer-wheel':{zMin:0,zMax:1,uncertaintyMargin:0.02}
  }
 };
 const obstacle=(height)=>[{
  name:'manually measured ground-supported post',
  x:2.1,y:0,w:0.1,h:0.1,
  zMin:0,zMax:height,zUncertainty:0.05,
  verticalDatum:'local-road-surface'
 }];
 const low=planner.createClearanceChecker(obstacle(1.0),base)(q);
 const cabLow=low.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabLow);
 assert.equal(cabLow.verticalStatus,'vertical-separated');
 assert.equal(cabLow.roadSurfaceStatus,'configured-planar-surface-with-bounds');
 assert.ok(cabLow.verticalGap>0);
 const high=planner.createClearanceChecker(obstacle(2.5),base)(q);
 const cabHigh=high.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabHigh);
 assert.equal(cabHigh.verticalStatus,'vertical-overlap');
 assert.equal(cabHigh.distance,0);
 const noSurface=planner.createClearanceChecker(obstacle(1.0),{...base,roadSurface:null})(q);
 const cabNoSurface=noSurface.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabNoSurface);
 assert.equal(cabNoSurface.verticalStatus,'road-surface-unverified');
 assert.equal(cabNoSurface.roadSurfaceStatus,'road-surface-unverified-horizontal-only');
 assert.equal(cabNoSurface.distance,0);
 const missingProfile=planner.createClearanceChecker(obstacle(1.0),{...params,roadSurface})(q);
 const cabMissingProfile=missingProfile.perPart.find(item=>item.vehiclePart==='кабина');
 assert.ok(cabMissingProfile);
 assert.equal(cabMissingProfile.verticalStatus,'vehicle-height-unverified');
 assert.equal(cabMissingProfile.distance,0);
});


test('swept tractor rate uses configurable front overhang, rear overhang, and body width',()=>{
 const base={
  ...params,tractorFrontOverhang:4.3,tractorRearOverhang:1.2,tractorBodyWidth:2.0,
  cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:1.9
 };
 const nominal=planner.sweptDisplacementRatesPerMeter(0.2,base).tractor;
 const longerFront=planner.sweptDisplacementRatesPerMeter(0.2,{...base,tractorFrontOverhang:6.5}).tractor;
 const longerRear=planner.sweptDisplacementRatesPerMeter(0.2,{...base,tractorRearOverhang:4.5}).tractor;
 const widerBody=planner.sweptDisplacementRatesPerMeter(0.2,{...base,tractorBodyWidth:3.0}).tractor;
 assert.ok(longerFront>nominal,'front corner must increase the tractor sweep bound');
 assert.ok(longerRear>nominal,'rear corner must increase the tractor sweep bound');
 assert.ok(widerBody>nominal,'wider body must increase the tractor sweep bound');
});

test('bounded planner accepts uncertainty intervals for all configurable tractor outer dimensions',()=>{
 const start={x:0,y:0,psi:0,psiT:0};
 const calibratedParams={
  ...params,tractorFrontOverhang:5.0,tractorRearOverhang:1.2,tractorBodyWidth:2.55
 };
 let target={...start};
 for(let i=0;i<12;i++)target=physics.rk4(target,0.7,0.24,0.05/0.7,calibratedParams);
 for(const [key,delta] of [
  ['tractorFrontOverhang',0.001],
  ['tractorRearOverhang',0.001],
  ['tractorBodyWidth',0.001]
 ]){
  const nominal=calibratedParams[key];
  const result=planner.planAlternativesWithVehicleParameterBounds({
   start,goal:{x:target.x,y:target.y,heading:target.psi},
   params:calibratedParams,obstacles:[],integrate,
   alternativeMaxExpansions:1200,
   positionTolerance:0.05,headingTolerance:0.02,
   maxTerminalArticulation:0.5,minClearance:0.30,
   measurementUncertainty:0,obstaclePositionUncertainty:0,
   obstacleSizeUncertainty:0,vehicleFootprintUncertainty:0,
   vehicleParameterBounds:{[key]:{min:nominal-delta,max:nominal+delta}}
  });
  assert.equal(result.ok,true,key+': '+JSON.stringify(result));
  assert.equal(result.parameterSensitivity.activeParameterCount,1,key);
  assert.equal(result.parameterSensitivity.testedScenarioCount,2,key);
  assert.equal(result.parameterSensitivity.coverage,'full-endpoint-combinations',key);
 }
});


test('three active vehicle geometry parameters enumerate all eight joint endpoint combinations',()=>{
 const rows=planner.parameterEndpointVectors(3);
 const combinations=rows.map(row=>row.join(''));
 assert.equal(rows.length,8);
 assert.equal(new Set(combinations).size,8);
 assert.deepEqual(combinations.slice().sort(),[
  '000','001','010','011','100','101','110','111'
 ]);
});

test('swept displacement bounds include measured auxiliary envelopes on tractor and trailer',()=>{
 const q={psi:0,psiT:0};
 const base=planner.sweptDisplacementRatesPerMeter(0.25,params,q);
 const tractorEnvelope={
  name:'measured front bumper extension',
  anchor:'tractor-front-axle',
  longitudinalOffset:4.5,lateralOffset:0,
  length:1.0,width:0.6,headingOffsetDeg:0,
  uncertaintyMargin:0.05
 };
 const tractor=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,auxiliaryEnvelopes:[tractorEnvelope]
 },q);
 assert.ok(tractor.tractor>base.tractor,
  'a measured component beyond the tractor front envelope must increase the tractor sweep-rate bound');
 const trailerEnvelope={
  name:'measured rear underrun-guard extension',
  anchor:'trailer-axle-3',
  longitudinalOffset:-4.8,lateralOffset:2.8,
  length:4.0,width:2.0,headingOffsetDeg:0,
  uncertaintyMargin:0.1
 };
 const trailer=planner.sweptDisplacementRatesPerMeter(0.25,{
  ...params,auxiliaryEnvelopes:[trailerEnvelope]
 },q);
 assert.ok(trailer.trailer>base.trailer,
  'a measured component beyond the trailer rear envelope must increase the trailer sweep-rate bound');
});

test('increasing auxiliary-envelope uncertainty expands the corresponding swept-displacement bound',()=>{
 const q={psi:0,psiT:0};
 // This measured trailer-mounted extension is deliberately outside the base
 // trailer rear/side contour, so its corner radius is the active sweep bound.
 const envelope={
  name:'measured trailer rear-side extension',
  anchor:'trailer-axle-3',
  longitudinalOffset:-4.8,lateralOffset:2.8,
  length:4.0,width:2.0,headingOffsetDeg:0,
  uncertaintyMargin:0.1
 };
 const small=planner.sweptDisplacementRatesPerMeter(0.3,{
  ...params,auxiliaryEnvelopes:[envelope]
 },q);
 const large=planner.sweptDisplacementRatesPerMeter(0.3,{
  ...params,auxiliaryEnvelopes:[{...envelope,uncertaintyMargin:0.45}]
 },q);
 assert.ok(large.trailer>small.trailer,
  'increasing uncertainty on a bound-dominating trailer component must increase the trailer sweep-rate bound');
});



test('measured auxiliary envelope participates in obstacle clearance and its uncertainty expands the collision footprint',()=>{
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacle=[{x:2.0,y:2.47,w:0.1,h:0.1,name:'post beside measured side step'}];
 const envelope={
  name:'measured side step',
  anchor:'tractor-rear-axle',
  longitudinalOffset:2.0,lateralOffset:2.0,
  length:1.2,width:0.8,headingOffsetDeg:0,
  uncertaintyMargin:0.01
 };
 const small=planner.clearance(q,obstacle,{
  ...params,auxiliaryEnvelopes:[envelope]
 });
 const large=planner.clearance(q,obstacle,{
  ...params,auxiliaryEnvelopes:[{...envelope,uncertaintyMargin:0.1}]
 });
 assert.ok(small.distance>0,
  'the smaller measured uncertainty should leave the post just outside the auxiliary envelope');
 assert.ok(large.distance<=0,
  'the larger measured uncertainty should make the post intersect the expanded auxiliary envelope');
 assert.equal(large.component,'measured side step');
 assert.equal(large.obstacle,'post beside measured side step');
});


test('articulated planner rejects an initial collision with a measured auxiliary envelope',()=>{
 const envelope={
  name:'measured side step',
  anchor:'tractor-rear-axle',
  longitudinalOffset:2.0,lateralOffset:2.0,
  length:1.2,width:0.8,headingOffsetDeg:0,
  uncertaintyMargin:0.1
 };
 const result=planner.plan({
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:8,y:0},
  params:{...params,auxiliaryEnvelopes:[envelope]},
  obstacles:[{x:2.0,y:2.0,w:0.2,h:0.2,name:'side-step collision post'}],
  integrate,
  maxExpansions:1000
 });
 assert.equal(result.ok,false);
 assert.equal(result.reason,'start-collision');
 assert.equal(result.minimumClearanceDetail.component,'measured side step');
 assert.equal(result.minimumClearanceDetail.obstacle,'side-step collision post');
});


test('trajectory clearance tracks an auxiliary envelope through a swept segment lower bound',()=>{
 const envelope={
  name:'measured side step',
  anchor:'tractor-rear-axle',
  longitudinalOffset:2.0,lateralOffset:2.0,
  length:1.2,width:0.8,headingOffsetDeg:0,
  uncertaintyMargin:0.01
 };
 const vehicle={...params,auxiliaryEnvelopes:[envelope]};
 const obstacle=[{x:2.72,y:2.0,w:0.1,h:0.1,name:'post along side-step path'}];
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.1}
 ];
 const startClearance=planner.clearance(states[0],obstacle,vehicle);
 assert.ok(startClearance.distance>0,
  'the first sampled pose should be clear of the post');
 assert.equal(startClearance.component,'measured side step');
 const analysis=planner.analyzeTrajectoryClearance(states,obstacle,vehicle);
 const tractor=analysis.parts.find(part=>part.vehiclePart==='тягач');
 assert.ok(tractor);
 assert.ok(tractor.minimumSampledClearance<=0,
  'the later sampled pose should detect contact with the measured side step');
 assert.equal(tractor.minimumSampledDetail.component,'measured side step');
 assert.ok(tractor.minimumClearanceLowerBound<=0,
  'the swept segment lower bound must include the auxiliary component');
 assert.equal(tractor.limitingDetail.kind,'segment-lower-bound');
 assert.equal(tractor.limitingDetail.componentAtReference,'measured side step');
 assert.equal(tractor.limitingDetail.obstacleAtReference,'post along side-step path');
});


test('start recommendation mirrors steering and tractor yaw while preserving gear and lead-in distance',()=>{
 for(const gear of [1,-1]){
  const states=[
   {x:0,y:0,psi:0,psiT:0,gear,steer:0,stepDistance:0},
   {x:gear*0.2,y:0,psi:0,psiT:0,gear,steer:0,stepDistance:0.2},
   {x:gear*0.4,y:0.01,psi:gear*0.04,psiT:gear*0.02,gear,steer:0.12,stepDistance:0.21},
   {x:gear*0.6,y:0.05,psi:gear*0.08,psiT:gear*0.04,gear,steer:0.12,stepDistance:0.21}
  ];
  const mirrored=states.map(state=>({...state,y:-state.y,psi:-state.psi,psiT:-state.psiT,steer:-state.steer}));
  const originalAdvice=planner.recommendStart(states);
  const mirroredAdvice=planner.recommendStart(mirrored);
  assert.equal(originalAdvice.ok,true);
  assert.equal(mirroredAdvice.ok,true);
  assert.equal(originalAdvice.initialGear,gear);
  assert.equal(mirroredAdvice.initialGear,gear);
  assert.equal(originalAdvice.firstTurn,'left');
  assert.equal(mirroredAdvice.firstTurn,'right');
  assert.equal(originalAdvice.tractorYawDirection,gear===1?'left':'right');
  assert.equal(mirroredAdvice.tractorYawDirection,gear===1?'right':'left');
  assert.ok(Math.abs(originalAdvice.firstTurnDistance-mirroredAdvice.firstTurnDistance)<1e-12);
 }
});

test('start-action evidence explains the nearest different action with an auditable score breakdown',()=>{
 const candidates=[
  {label:'вперёд, руль влево',cost:12.5,initialGear:1,firstTurn:'left',steeringWheelDirection:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:0.8,
   scoreComponents:{pathLength:10,gearChangePenalty:0.75,articulationPenalty:0.5,clearancePenalty:1.25}},
  {label:'назад, руль вправо',cost:14,initialGear:-1,firstTurn:'right',steeringWheelDirection:'right',firstTurnGear:-1,tractorYawDirection:'left',firstTurnDistance:0.8,
   scoreComponents:{pathLength:11,gearChangePenalty:1.5,articulationPenalty:0.75,clearancePenalty:0.75}},
  {label:'вперёд, руль влево — близкий вариант',cost:12.6,initialGear:1,firstTurn:'left',steeringWheelDirection:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:0.9,
   scoreComponents:{pathLength:10.1,gearChangePenalty:0.75,articulationPenalty:0.5,clearancePenalty:1.25}}
 ];
 const result=planner.explainStartActionComparison(candidates,0);
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'compared-different-action');
 assert.equal(result.alternative.index,1);
 assert.ok(Math.abs(result.scoreDelta-1.5)<1e-12);
 assert.deepEqual(result.componentDeltas,{pathLength:1,gearChangePenalty:0.75,articulationPenalty:0.25,clearancePenalty:-0.5});
 assert.equal(result.dominantComponent,'pathLength');
 assert.equal(result.selectedHasLowerTotalScore,true);
});

test('start-action evidence exposes confirmed initial gear transition metadata',()=>{
 const candidates=[
  {label:'forward left',cost:4,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:1,
   initialGearKnown:true,initialGearChange:true,gearChanges:1,
   scoreComponents:{pathLength:2.5,gearChangePenalty:0.75,articulationPenalty:0.5,clearancePenalty:0.25}},
  {label:'reverse right',cost:5,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',firstTurnDistance:1,
   initialGearKnown:false,initialGearChange:false,gearChanges:0,
   scoreComponents:{pathLength:4.25,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.25}}
 ];
 const result=planner.explainStartActionComparison(candidates,0);
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.selected.initialGearKnown,true);
 assert.equal(result.selected.initialGearChange,true);
 assert.equal(result.selected.gearChanges,1);
 assert.equal(result.alternative.initialGearKnown,false);
 assert.equal(result.alternative.initialGearChange,false);
 assert.equal(result.alternative.gearChanges,0);
});

test('start-action evidence does not claim a side advantage without a different-action candidate',()=>{
 const candidates=[
  {label:'forward left',cost:4,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:1,
   scoreComponents:{pathLength:3,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.5}},
  {label:'forward left near',cost:4.1,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:1.1,
   scoreComponents:{pathLength:3.1,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.5}}
 ];
 const result=planner.explainStartActionComparison(candidates,0);
 assert.equal(result.ok,true);
 assert.equal(result.status,'no-different-action-alternative');
 assert.equal(result.alternative,null);
});

test('start-action evidence rejects an inconsistent score decomposition',()=>{
 const candidates=[
  {label:'forward left',cost:4,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:1,
   scoreComponents:{pathLength:3,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.5}},
  {label:'reverse right',cost:5,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',firstTurnDistance:1,
   scoreComponents:{pathLength:4,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.1}}
 ];
 const result=planner.explainStartActionComparison(candidates,0);
 assert.equal(result.ok,false);
 assert.equal(result.reason,'score-breakdown-mismatch');
});


test('start-action evidence rejects score components that share an unreported common offset',()=>{
 const candidates=[
  {label:'forward left',cost:5,initialGear:1,firstTurn:'left',firstTurnGear:1,tractorYawDirection:'left',firstTurnDistance:1,
   scoreComponents:{pathLength:3,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.5}},
  {label:'reverse right',cost:6,initialGear:-1,firstTurn:'right',firstTurnGear:-1,tractorYawDirection:'left',firstTurnDistance:1,
   scoreComponents:{pathLength:4,gearChangePenalty:0,articulationPenalty:0.5,clearancePenalty:0.5}}
 ];
 const result=planner.explainStartActionComparison(candidates,0);
 assert.equal(result.ok,false);
 assert.equal(result.reason,'score-breakdown-mismatch');
});
test('swept-clearance diagnostics reject incomplete trailer axle geometry instead of assuming a nominal spacing',()=>{
 const incomplete={
  ...params,
  trailerAxleSpacing:undefined,
  trailerAxleSpacing12:1.1,
  trailerAxleSpacing23:undefined
 };
 assert.throws(
  ()=>planner.sweptDisplacementRatesPerMeter(0,incomplete),
  /Vehicle geometry is incomplete or invalid for swept-clearance checking/
 );
 const route=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance(route,[],incomplete),
  /incomplete|invalid|шаги трёхосной тележки/i
 );
});


test('per-wheel swept clearance reports axle-spacing uncertainty and uses the shared bounds',()=>{
 const route=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 const incomplete=planner.analyzeWheelTrajectoryClearance(route,[],params);
 assert.equal(incomplete.axleSpacingUncertaintyStatus,'incomplete');
 assert.equal(incomplete.minimumClearanceLowerBoundCompleteForAxleSpacing,false);
 assert.match(incomplete.minimumClearanceLowerBoundScope,/nominal outer-axle positions/);
 const calibrated={
  ...params,
  trailerAxleSpacing:0,
  trailerAxleSpacing12:0.8,
  trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.02,
  trailerAxleSpacing23Uncertainty:0.05
 };
 const complete=planner.analyzeWheelTrajectoryClearance(route,[],calibrated);
 assert.equal(complete.axleSpacingUncertaintyStatus,'complete');
 assert.equal(complete.minimumClearanceLowerBoundCompleteForAxleSpacing,true);
 assert.deepEqual(complete.axleSpacingUncertaintyByAxle,[
  {axleIndex:1,bound:0.02,source:'individual-spacing'},
  {axleIndex:2,bound:0,source:'equivalent-center'},
  {axleIndex:3,bound:0.05,source:'individual-spacing'}
 ]);
 const firstWheel=complete.wheels.find(wheel=>
  wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===1
 );
 const thirdWheel=complete.wheels.find(wheel=>
  wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===3
 );
 assert.equal(firstWheel.axleSpacingUncertaintyBound,0.02);
 assert.equal(firstWheel.axleSpacingUncertaintyStatus,'bounded');
 assert.equal(thirdWheel.axleSpacingUncertaintyBound,0.05);
 assert.equal(thirdWheel.axleSpacingUncertaintyStatus,'bounded');
 const rates=planner.sweptDisplacementRatesPerMeter(0,calibrated);
 assert.equal(rates.axleSpacingUncertaintyStatus,'complete');
 assert.deepEqual(rates.axlePositionUncertaintyBounds,[0.02,0,0.05]);

 const commonFallback={
  ...params,
  trailerAxleSpacing:1.3,
  trailerAxleSpacing12:0,
  trailerAxleSpacing23:0,
  trailerAxleSpacingUncertainty:0.03
 };
 const fallback=planner.analyzeWheelTrajectoryClearance(route,[],commonFallback);
 assert.equal(fallback.axleSpacingUncertaintyStatus,'complete');
 assert.equal(fallback.axleSpacingGeometryStatus,'common-spacing-fallback-assumption');
 assert.deepEqual(fallback.axleSpacingFallbacks,[
  {axleIndex:1,spacing:'1–2',parameter:'trailerAxleSpacing12',source:'common-fallback'},
  {axleIndex:3,spacing:'2–3',parameter:'trailerAxleSpacing23',source:'common-fallback'}
 ]);
 assert.match(fallback.minimumClearanceLowerBoundScope,/common trailerAxleSpacing fallback assumption/);
 assert.equal(complete.axleSpacingGeometryStatus,'individual-spacing-inputs');
 assert.deepEqual(complete.axleSpacingFallbacks,[]);

 const only12={...commonFallback,trailerAxleSpacing12:0.9,trailerAxleSpacing12Uncertainty:0.02};
 const fallback23=planner.analyzeWheelTrajectoryClearance(route,[],only12);
 assert.deepEqual(fallback23.axleSpacingFallbacks,[
  {axleIndex:3,spacing:'2–3',parameter:'trailerAxleSpacing23',source:'common-fallback'}
 ]);
 assert.deepEqual(fallback23.axleSpacingUncertaintyByAxle,[
  {axleIndex:1,bound:0.02,source:'individual-spacing'},
  {axleIndex:2,bound:0,source:'equivalent-center'},
  {axleIndex:3,bound:0.03,source:'common-fallback'}
 ]);

 const only23={...commonFallback,trailerAxleSpacing12:0,trailerAxleSpacing23:1.6,trailerAxleSpacing23Uncertainty:0.05};
 const fallback12=planner.analyzeWheelTrajectoryClearance(route,[],only23);
 assert.deepEqual(fallback12.axleSpacingFallbacks,[
  {axleIndex:1,spacing:'1–2',parameter:'trailerAxleSpacing12',source:'common-fallback'}
 ]);
 assert.deepEqual(fallback12.axleSpacingUncertaintyByAxle,[
  {axleIndex:1,bound:0.03,source:'common-fallback'},
  {axleIndex:2,bound:0,source:'equivalent-center'},
  {axleIndex:3,bound:0.05,source:'individual-spacing'}
 ]);
});


test('trailer swept-rate spectral bound dominates sampled exact no-slip point speeds across articulation angles',()=>{
 const p={
  ...params,
  trailerAxleSpacing:0,
  trailerAxleSpacing12:0.8,
  trailerAxleSpacing23:1.6,
  trailerAxleSpacing12Uncertainty:0.05,
  trailerAxleSpacing23Uncertainty:0.08,
  trailerAxle1Track:2.15,
  trailerAxle2Track:2.20,
  trailerAxle3Track:2.25,
  trailerAxle1TireGroupWidth:0.72,
  trailerAxle2TireGroupWidth:0.75,
  trailerAxle3TireGroupWidth:0.80,
  footprintUncertainty:0.03,
  trailerKingpinToFront:1.8
 };
 const offsets=physics.trailerAxleOffsets(p);
 const spacingInfo=physics.trailerAxleSpacingUncertaintyInfo(p);
 const tracks=physics.trailerAxleTracks(p);
 const groupWidths=physics.trailerAxleTireGroupWidths(p);
 const footprintUncertainty=p.footprintUncertainty;
 const maxOuterWidth=Math.max(...tracks.map((track,index)=>track+groupWidths[index]))+
  2*footprintUncertainty;
 const frontFromAxle=p.kingpinAxles+p.trailerKingpinToFront+footprintUncertainty;
 const rearFromAxle=p.kingpinAxles-(p.trailerLength-p.trailerKingpinToFront+footprintUncertainty);
 const wheelLongitudinals=offsets.flatMap((offset,index)=>{
  const bound=spacingInfo.bounds[index];
  const possibleCenters=Number.isFinite(bound)?[offset-bound,offset+bound]:[offset];
  return possibleCenters.flatMap(center=>[
   center-p.tireLength/2-footprintUncertainty,
   center+p.tireLength/2+footprintUncertainty
  ]);
 });
 const longitudinalPoints=[frontFromAxle,rearFromAxle,...wheelLongitudinals];
 const lateralPoints=[-maxOuterWidth/2,maxOuterWidth/2];
 const steeringAngles=[-0.4,-0.2,0.15,0.35];
 const articulationSamples=1440;
 for(const steer of steeringAngles){
  const rateBound=planner.sweptDisplacementRatesPerMeter(steer,p).trailer;
  const curvature=Math.abs(Math.tan(steer)/p.wheelbase);
  let sampledMaximum=0;
  for(const longitudinal of longitudinalPoints){
   for(const lateral of lateralPoints){
    for(const gearSign of [-1,1]){
     const coupling=gearSign*p.hitchOffset*curvature;
     for(let sample=0;sample<articulationSamples;sample++){
      const beta=-Math.PI+2*Math.PI*sample/articulationSamples;
      const c=Math.cos(beta),s=Math.sin(beta);
      const longitudinalRate=c*(1+coupling*lateral/p.kingpinAxles)+
       s*(coupling-lateral/p.kingpinAxles);
      const lateralRate=c*(-coupling*longitudinal/p.kingpinAxles)+
       s*(longitudinal/p.kingpinAxles);
      sampledMaximum=Math.max(sampledMaximum,Math.hypot(longitudinalRate,lateralRate));
     }
    }
   }
  }
  assert.ok(rateBound+1e-10>=sampledMaximum,
   'spectral bound '+rateBound+' must dominate sampled point speed '+sampledMaximum+' at steer '+steer);
 }
});

test('initial pose uncertainty replays the fixed route at nominal and all 16 independent bound corners',()=>{
 const states=[{x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0}];
 let q={x:0,y:0,psi:0,psiT:0};
 for(let index=0;index<20;index++){
  q=physics.rk4(q,0.7,0,0.05/0.7,params);
  states.push({...q,gear:1,steer:0,stepDistance:0.05});
 }
 const result=planner.analyzeInitialPoseUncertainty(
  states,[],params,
  {positionX:0.05,positionY:0.04,tractorHeadingDeg:0.5,trailerHeadingDeg:0.75},
  integrate,
  {goal:{x:1,y:0,heading:0},minClearance:0.3,positionTolerance:0.9,
   headingTolerance:5*Math.PI/180,maxTerminalArticulation:5*Math.PI/180}
 );
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.scenarioCount,17);
 assert.equal(result.cornerScenarioCount,16);
 assert.equal(result.scenariosEvaluated,17);
 assert.equal(result.model,'fixed-control-rk4-replay');
 assert.equal(result.continuousBoundVerified,false);
 assert.equal(result.replanningIncluded,false);
 assert.equal(result.recommendationOptimizationIncluded,false);
 assert.equal(result.kinematicParameterUncertaintyIncluded,false);
 assert.match(result.uncertaintyScope,/initial X\/Y position and tractor\/trailer heading bounds only/);
 assert.equal(result.clearanceFailures,0);
 assert.equal(result.goalFailures,0);
});

test('initial pose uncertainty replay preserves unknown initial gear and steering metadata',()=>{
 const poseParams={
  ...params,
  trailerAxleSpacing12:1.3,trailerAxleSpacing23:1.3,
  trailerAxleSpacing12Uncertainty:0.02,trailerAxleSpacing23Uncertainty:0.02
 };
 const states=[{
  x:0,y:0,psi:0,psiT:0,gear:1,steer:0,
  gearKnown:false,steerKnown:false,stepDistance:0
 }];
 let q={x:0,y:0,psi:0,psiT:0};
 for(let index=0;index<4;index++){
  q=physics.rk4(q,-0.7,0.12,0.05/0.7,poseParams);
  states.push({...q,gear:-1,steer:0.12,gearKnown:true,steerKnown:true,stepDistance:0.05});
 }
 const result=planner.analyzeInitialPoseUncertainty(
  states,[{x:50,y:50,w:0.2,h:0.2,name:'far pose replay obstacle'}],poseParams,
  {positionX:0.02,positionY:0.02,tractorHeadingDeg:0.1,trailerHeadingDeg:0.1},
  integrate,{minClearance:0.1}
 );
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.scenariosEvaluated,17);
 for(const scenario of result.scenarioResults){
  assert.equal(scenario.initialGearKnown,false);
  assert.equal(scenario.initialSteeringKnown,false);
  assert.equal(scenario.wheelInitialSteeringOrientationUnknown,true);
  assert.equal(scenario.segmentsWithInitialGearSelection,1);
  assert.equal(scenario.segmentsWithInitialSteeringSelection,1);
  assert.equal(scenario.wheelClearanceStatus,'complete');
 }
});

test('initial pose uncertainty rejects unknown gear or steering in moving states',()=>{
 const base=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 const uncertainty={positionX:0.05,positionY:0.05,tractorHeadingDeg:0.5,trailerHeadingDeg:0.5};
 const missingGear=planner.analyzeInitialPoseUncertainty([
  base[0],{...base[1],gear:null,gearKnown:false}
 ],[],params,uncertainty,integrate);
 assert.equal(missingGear.ok,false);
 assert.equal(missingGear.status,'invalid-route');
 assert.equal(missingGear.reason,'invalid-route-state');
 assert.match(missingGear.error,/unknown or invalid gear/);
 const missingSteering=planner.analyzeInitialPoseUncertainty([
  base[0],{...base[1],steer:null,steerKnown:false}
 ],[],params,uncertainty,integrate);
 assert.equal(missingSteering.ok,false);
 assert.equal(missingSteering.status,'invalid-route');
 assert.equal(missingSteering.reason,'invalid-route-state');
 assert.match(missingSteering.error,/unknown or invalid steering/);
});

test('initial pose uncertainty is not assessed when any required positive bound is missing',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ];
 const result=planner.analyzeInitialPoseUncertainty(
  states,[],params,
  {positionX:0.05,positionY:0.04,tractorHeadingDeg:0.5,trailerHeadingDeg:0},
  integrate
 );
 assert.equal(result.ok,false);
 assert.equal(result.status,'not-assessed');
 assert.deepEqual(result.missingBounds,['trailerHeadingDeg']);
 assert.equal(result.scenarioCount,0);
});

test('initial pose uncertainty blocks a fixed route when one of the 16 corners loses the required clearance',()=>{
 const states=[{x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0}];
 let q={x:0,y:0,psi:0,psiT:0};
 for(let index=0;index<4;index++){
  q=physics.rk4(q,0.7,0,0.05/0.7,params);
  states.push({...q,gear:1,steer:0,stepDistance:0.05});
 }
 const obstacle={x:2,y:1.8,w:0.2,h:0.2,name:'near-side pallet'};
 const poseParams={
  ...params,
  trailerAxleSpacing12:1.3,trailerAxleSpacing23:1.3,
  trailerAxleSpacing12Uncertainty:0.02,trailerAxleSpacing23Uncertainty:0.02
 };
 const wheelProbe=planner.analyzeWheelTrajectoryClearance(states,[obstacle],poseParams);
 assert.equal(wheelProbe.axleSpacingUncertaintyStatus,'complete',JSON.stringify(wheelProbe));
 assert.equal(wheelProbe.segmentsWithoutIntermediateKinematicSamples,0,JSON.stringify(wheelProbe.segmentDiagnostics));
 const result=planner.analyzeInitialPoseUncertainty(
  states,[obstacle],poseParams,
  {positionX:0.02,positionY:0.50,tractorHeadingDeg:0.1,trailerHeadingDeg:0.1},
  integrate,
  {minClearance:0.10}
 );
 assert.equal(result.ok,false,JSON.stringify(result));
 assert.equal(result.status,'clearance-failed-in-pose-scenario',JSON.stringify(result));
 assert.equal(result.wheelClearanceEvaluated,true);
 assert.ok(Number.isFinite(result.minimumWheelClearanceLowerBound));
 assert.equal(result.scenarioResults[0].clearancePassed,true,'nominal pose should preserve the requested clearance');
 assert.equal(result.scenarioResults[0].wheelClearancePassed,true,'nominal wheel envelopes should preserve the requested clearance');
 assert.ok(result.scenarioResults.slice(1).some(scenario=>!scenario.clearancePassed),'at least one perturbed corner should lose clearance');
 assert.ok(result.clearanceFailures>0);
 assert.ok(result.scenariosEvaluated<=17);
});

test('initial pose uncertainty rejects routes without explicit integration distances',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0,psiT:0,gear:1,steer:0}
 ];
 const result=planner.analyzeInitialPoseUncertainty(
  states,[],params,
  {positionX:0.05,positionY:0.05,tractorHeadingDeg:0.5,trailerHeadingDeg:0.5},
  integrate
 );
 assert.equal(result.ok,false);
 assert.equal(result.status,'invalid-route');
 assert.equal(result.reason,'invalid-route-state');
});


function makePoseRecommendationCandidate(label,cost,action,scenarioMutator=()=>({})){
 const scenarioNames=['nominal',...Array.from({length:16},(_,index)=>'corner-'+String(index+1).padStart(2,'0'))];
 const scenarioResults=scenarioNames.map((name,index)=>({
  name,clearancePassed:true,goalReached:true,
  wheelClearanceStatus:'complete',
  minimumClearanceLowerBound:1,
  maximumArticulationDegrees:15,
  ...scenarioMutator(name,index)
 }));
 return {
  label,cost,metrics:{pathLength:cost,gearChanges:0},
  recommendation:{
   initialGear:1,firstTurn:action,steeringWheelDirection:action,
   firstTurnGear:1,tractorYawDirection:action,
   firstTurnAfterGearChange:false,firstTurnDistance:0.5
  },
  initialPoseSensitivity:{ok:true,requiredClearance:0.3,scenarioResults}
 };
}

test('initial-pose recommendation comparison stays stable when the same first action wins all 17 scenarios',()=>{
 const left=makePoseRecommendationCandidate('вперёд-влево',10,'left');
 const right=makePoseRecommendationCandidate('вперёд-вправо',11,'right');
 const result=planner.compareCandidateRecommendationAcrossPoseScenarios([left,right]);
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'stable');
 assert.equal(result.stable,true);
 assert.equal(result.scenarioWinners.length,17);
 assert.equal(result.recommendation.firstTurn,'left');
 assert.deepEqual(result.changedScenarios,[]);
});

test('initial-pose recommendation comparison withholds a side when the best action changes at a pose corner',()=>{
 const left=makePoseRecommendationCandidate('вперёд-влево',10,'left',(name)=>(
  name==='corner-03'?{maximumArticulationDegrees:60}:{}
 ));
 const right=makePoseRecommendationCandidate('вперёд-вправо',10.5,'right');
 const result=planner.compareCandidateRecommendationAcrossPoseScenarios([left,right]);
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'changed');
 assert.equal(result.stable,false);
 assert.equal(result.recommendation,null);
 assert.ok(result.changedScenarios.some(item=>item.scenario==='corner-03'));
});

test('initial-pose recommendation comparison reports near-equal opposite actions as ambiguous',()=>{
 const left=makePoseRecommendationCandidate('вперёд-влево',10,'left');
 const right=makePoseRecommendationCandidate('вперёд-вправо',10.1,'right');
 const result=planner.compareCandidateRecommendationAcrossPoseScenarios([left,right],{costTolerance:0.25});
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'ambiguous');
 assert.equal(result.stable,false);
 assert.equal(result.recommendation,null);
 assert.equal(result.ambiguousScenarios.length,17);
});

test('initial-pose recommendation comparison labels a single feasible candidate as unverified against alternatives',()=>{
 const only=makePoseRecommendationCandidate('единственный найденный вариант',10,'left');
 const result=planner.compareCandidateRecommendationAcrossPoseScenarios([only]);
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'single-candidate-unverified');
 assert.equal(result.stable,null);
 assert.equal(result.recommendation.firstTurn,'left');
});

test('initial-pose recommendation comparison fails closed when a candidate lacks one pose scenario',()=>{
 const left=makePoseRecommendationCandidate('вперёд-влево',10,'left');
 const right=makePoseRecommendationCandidate('вперёд-вправо',11,'right');
 right.initialPoseSensitivity.scenarioResults.pop();
 const result=planner.compareCandidateRecommendationAcrossPoseScenarios([left,right]);
 assert.equal(result.ok,false);
 assert.equal(result.reason,'candidate-pose-evidence-incomplete');
});

test('articulation exposure bounds between route nodes with a two-endpoint Lipschitz envelope',()=>{
 const p={...params};
 let seed=0x71a2c3d4;
 const random=()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296;};
 for(let index=0;index<80;index++){
  const psi=(random()*2-1)*Math.PI;
  const beta=(random()*2-1)*1.2;
  const gear=random()<0.5?-1:1;
  const steer=(random()*2-1)*0.55;
  const distance=0.05+random()*0.8;
  const start={x:0,y:0,psi,psiT:psi-beta,gear,steer,stepDistance:0};
  const end=physics.rk4(start,gear*0.7,steer,distance/0.7,p);
  const route=[start,{...end,gear,steer,stepDistance:distance}];
  const result=planner.articulationExposure(route,{params:p});
  assert.equal(result.articulationUpperBoundComplete,true,JSON.stringify(result));
  assert.equal(result.articulationUpperBoundStatus,'bounded-per-segment-lipschitz');
  assert.equal(result.segmentsWithBound,1);
  assert.equal(result.segmentsWithoutBound,0);
  assert.equal(result.continuousPeakVerified,false);
  let sample={...start};
  let densePeak=Math.abs(Math.atan2(Math.sin(sample.psi-sample.psiT),Math.cos(sample.psi-sample.psiT)));
  for(let step=1;step<=80;step++){
   sample=physics.rk4(sample,gear*0.7,steer,distance/80/0.7,p);
   densePeak=Math.max(densePeak,Math.abs(Math.atan2(Math.sin(sample.psi-sample.psiT),Math.cos(sample.psi-sample.psiT))));
  }
  assert.ok(result.conservativeUpperBoundRadians+1e-8>=densePeak,
   JSON.stringify({index,distance,steer,densePeak,bound:result.conservativeUpperBoundRadians}));
 }
});

test('articulation upper bound is withheld when route distance or control metadata is incomplete',()=>{
 const start={x:0,y:0,psi:0,psiT:-0.3,gear:1,steer:0.1,stepDistance:0};
 const end=physics.rk4(start,0.7,0.1,0.2/0.7,params);
 const noDistance=planner.articulationExposure([
  start,{...end,gear:1,steer:0.1}
 ],{params});
 assert.equal(noDistance.articulationUpperBoundComplete,false);
 assert.equal(noDistance.conservativeUpperBoundDegrees,null);
 assert.equal(noDistance.articulationUpperBoundStatus,'incomplete');
 assert.ok(noDistance.boundFailureReasons.some(reason=>reason.includes('missing-integration-stepDistance')));
 const noControl=planner.articulationExposure([
  start,{...end,stepDistance:0.2}
 ],{params});
 assert.equal(noControl.articulationUpperBoundComplete,false);
 assert.equal(noControl.conservativeUpperBoundRadians,null);
 assert.ok(noControl.boundFailureReasons.some(reason=>reason.includes('missing-segment-control-metadata')));
});

test('articulation upper bound rejects endpoint changes that exceed the model rate bound',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0.05,y:0,psi:0.8,psiT:0,gear:1,steer:0,stepDistance:0.05}
 ],{params});
 assert.equal(result.articulationUpperBoundComplete,false);
 assert.equal(result.conservativeUpperBoundDegrees,null);
 assert.ok(result.boundFailureReasons.some(reason=>reason.includes('endpoint-angle-change-exceeds-model-rate-bound')));
});

test('articulation exposure keeps the legacy discrete result when no physical parameters are supplied',()=>{
 const result=planner.articulationExposure([
  {x:0,y:0,psi:0,psiT:0},
  {x:0.2,y:0,psi:0.1,psiT:0}
 ]);
 assert.equal(result.samplingMethod,'discrete-route-states');
 assert.equal(result.articulationUpperBoundRequested,false);
 assert.equal(result.articulationUpperBoundStatus,'not-requested');
 assert.equal(result.conservativeUpperBoundRadians,null);
});


test('per-wheel clearance rejects moving segments whose numeric gear or steering is explicitly marked unknown',()=>{
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const unknownGear={...start,x:0.05,stepDistance:0.05,gearKnown:false};
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance([start,unknownGear],[],params),
  /unknown gear/
 );
 const unknownSteer={...start,x:0.05,stepDistance:0.05,steerKnown:false};
 assert.throws(
  ()=>planner.analyzeWheelTrajectoryClearance([start,unknownSteer],[],params),
  /unknown steering/
 );
});

test('per-wheel clearance uses an orientation-independent envelope for unknown initial steering and preserves unknown initial gear',()=>{
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const next={...start,x:0.05,stepDistance:0.05};
 const farObstacle={x:50,y:50,w:0.2,h:0.2,name:'unknown initial control far obstacle'};
 const unknownInitialSteer={...start,steerKnown:false};
 const steeringResult=planner.analyzeWheelTrajectoryClearance(
  [unknownInitialSteer,next],[farObstacle],params
 );
 assert.equal(steeringResult.initialSteeringOrientationUnknown,true);
 assert.match(steeringResult.minimumClearanceLowerBoundScope,/initial tire orientation was unknown.*circumscribed envelope/);
 assert.equal(steeringResult.segmentDiagnostics[0].initialSteeringSelectionAtSegmentStart,true);
 assert.equal(steeringResult.segmentDiagnostics[0].controlStartPoseChecked,true);
 assert.ok(steeringResult.wheels.every(wheel=>wheel.polygonOrientationUnverifiedSamples===1));

 const unknownInitialGear={...start,gearKnown:false};
 const gearResult=planner.analyzeWheelTrajectoryClearance([unknownInitialGear,next],[],params);
 assert.equal(gearResult.segmentsWithInitialGearSelection,1);
 assert.equal(gearResult.segmentDiagnostics[0].gearTransition.kind,'initial-gear-selection');
 assert.equal(gearResult.segmentDiagnostics[0].gearTransition.from,null);
 assert.equal(gearResult.segmentDiagnostics[0].gearTransition.to,1);
});


test('start recommendation rejects stale numeric gear and steering marked unknown on moving segments',()=>{
 const initial={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,gearKnown:false,steerKnown:false,stepDistance:0};
 const moving={x:0.5,y:0,psi:0.02,psiT:0.01,gear:1,steer:0.2,stepDistance:0.5};
 const unknownGear={...moving,gearKnown:false};
 const unknownSteer={...moving,steerKnown:false};
 assert.deepEqual(planner.recommendStart([initial,unknownGear]),{
  ok:false,reason:'invalid-route-gear',index:1
 });
 assert.deepEqual(planner.recommendStart([initial,unknownSteer]),{
  ok:false,reason:'invalid-route-steering',index:1
 });
 assert.equal(
  planner.compareStartCandidates([{states:[initial,unknownGear],cost:1}]).reason,
  'invalid-candidate-route'
 );
 const valid=planner.recommendStart([initial,moving]);
 assert.equal(valid.ok,true);
 assert.equal(valid.initialGear,1);
 assert.equal(valid.firstTurn,'left');
});

test('vehicle-parameter progress budget includes gate post-width and depth envelope scenarios',()=>{
 const gateGeometry={
  centerX:3.5,centerY:0,clearWidth:8,postWidth:0.25,depth:0.6,heading:Math.PI/2,
  widthUncertainty:0.001,
  postWidthUncertainty:0.01,
  depthUncertainty:0.02,
  positionUncertainty:0.001,
  headingUncertaintyDeg:0.001
 };
 const reportedBudgets=[];
 const result=planner.planAlternativesWithVehicleParameterBounds({
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:7,y:0},
  params,obstacles:planner.createGateObstacles(gateGeometry),integrate,
  gateGeometry,
  alternativeMaxExpansions:1,
  positionTolerance:0.9,
  maxTerminalArticulation:12*Math.PI/180,
  minClearance:0.3,
  measurementUncertainty:0,
  obstaclePositionUncertainty:0,
  obstacleSizeUncertainty:0,
  vehicleFootprintUncertainty:0,
  vehicleParameterBounds:{wheelbase:{min:3.79,max:3.81}},
  onProgress:progress=>reportedBudgets.push(progress.maxExpansions)
 });
 assert.ok(reportedBudgets.length>0,JSON.stringify(result));
 assert.ok(reportedBudgets.every(value=>value===30),JSON.stringify({reportedBudgets,result}));
});


test('trajectory clearance reports separate left and right mirror lower bounds',()=>{
 const p={
  ...params,cabOffset:2.1,cabFront:1.35,cabRear:0.9,cabWidth:2.25,
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8
 };
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0.2,stepDistance:0};
 const finish={
  ...physics.rk4(start,0.7,start.steer,0.05/0.7,p),
  gear:1,steer:start.steer,stepDistance:0.05
 };
 const obstacles=[
  {x:3,y:1.75,w:0.2,h:0.2,name:'left mirror post'},
  {x:3,y:-1.95,w:0.2,h:0.2,name:'right mirror post'}
 ];
 const result=planner.analyzeTrajectoryClearance([start,finish],obstacles,p);
 assert.equal(result.mirrorClearanceStatus,'computed');
 assert.equal(result.mirrorClearances.length,2);
 const left=result.mirrorClearances.find(item=>item.sideKey==='left');
 const right=result.mirrorClearances.find(item=>item.sideKey==='right');
 assert.ok(left&&right);
 assert.equal(left.name,'левое зеркало');
 assert.equal(right.name,'правое зеркало');
 assert.equal(left.limitingDetail.obstacleAtReference,'left mirror post');
 assert.equal(right.limitingDetail.obstacleAtReference,'right mirror post');
 assert.ok(left.minimumHorizontalClearanceLowerBound<right.minimumHorizontalClearanceLowerBound);
 assert.ok(left.minimumHorizontalClearanceLowerBound<=left.minimumSampledHorizontalClearance);
 assert.ok(right.minimumHorizontalClearanceLowerBound<=right.minimumSampledHorizontalClearance);
 assert.equal(left.horizontalMotionStatus,'not-assessed');
 assert.equal(right.horizontalMotionStatus,'not-assessed');
 assert.equal(result.parts[1].minimumSampledDetail.component,'левое зеркало');
});

test('mirror trajectory clearance is explicitly not configured when mirror dimensions are absent',()=>{
 const state={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const result=planner.analyzeTrajectoryClearance([state],[{x:3,y:1.7,w:0.2,h:0.2}],{...params,mirrorOutboard:0});
 assert.equal(result.mirrorClearanceStatus,'not-configured');
 assert.ok(result.mirrorClearances.every(item=>item.status==='not-configured'));
 assert.ok(result.mirrorClearances.every(item=>item.minimumHorizontalClearanceLowerBound===Infinity));
});

test('configured mirror trajectory clearance distinguishes an empty obstacle set',()=>{
 const p={...params,mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8};
 const state={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const result=planner.analyzeTrajectoryClearance([state],[],p);
 assert.equal(result.mirrorClearanceStatus,'no-obstacles');
 assert.ok(result.mirrorClearances.every(item=>item.status==='no-obstacles'));
 assert.ok(result.mirrorClearances.every(item=>item.minimumHorizontalClearanceLowerBound===Infinity));
});


function makeVerticalMirrorClearanceFixture(){
 const axle=()=>({
  left:{compression:0.03,rebound:0.04,uncertainty:0.005},
  right:{compression:0.03,rebound:0.04,uncertainty:0.005}
 });
 const p={
  ...params,
  wheelbaseUncertainty:0.02,
  tractorFrontTrack:2.05,tractorFrontTrackUncertainty:0.02,
  tractorRearTrack:2.05,tractorRearTrackUncertainty:0.02,
  trailerAxleSpacing:1.3,trailerAxleSpacingUncertainty:0.02,
  trailerTrack:2.11,trailerTrackUncertainty:0.02,
  suspensionTravel:{
   tractor:{front:axle(),rear:axle()},
   trailer:{axle1:axle(),axle2:axle(),axle3:axle()}
  },
  cabMountVerticalTravel:{min:-0.01,max:0.01,uncertainty:0.005},
  mirrorVerticalDeflection:{
   left:{min:-0.01,max:0.01,uncertainty:0.005},
   right:{min:-0.02,max:0.015,uncertainty:0.006}
  },
  mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8,
  vehicleVerticalProfiles:{
   mirror:{zMin:2.4,zMax:2.8,uncertaintyMargin:0.02}
  },
  roadSurface:flatRoadSurface
 };
 const q={x:0,y:0,psi:0,psiT:0};
 const leftMirror=physics.mirrorPolygons(q,p).find(item=>item.sideKey==='left');
 assert.ok(leftMirror?.verticalRange,'fixture must provide a bounded left-mirror vertical interval');
 const xs=leftMirror.polygon.map(point=>point.x);
 const ys=leftMirror.polygon.map(point=>point.y);
 const bounds={minX:Math.min(...xs),maxX:Math.max(...xs),minY:Math.min(...ys),maxY:Math.max(...ys)};
 const centerX=(bounds.minX+bounds.maxX)/2,centerY=(bounds.minY+bounds.maxY)/2;
 const obstacles=[
  {x:centerX,y:centerY,w:0.1,h:0.1,zMin:0.1,zMax:1.0,zUncertainty:0.01,name:'low post below mirror'},
  {x:bounds.maxX+0.1,y:centerY,w:0.1,h:0.1,zMin:2.3,zMax:2.9,zUncertainty:0.01,name:'same-height post'}
 ];
 return {p,q,obstacles,bounds};
}

test('mirror checker selects the closest combined 3D obstacle independently from the horizontal nearest obstacle',()=>{
 const {p,q,obstacles}=makeVerticalMirrorClearanceFixture();
 const result=planner.createClearanceChecker(obstacles,p)(q);
 const left=result.perMirror.find(item=>item.sideKey==='left');
 assert.ok(left);
 assert.equal(left.obstacle,'low post below mirror');
 assert.equal(left.verticalStatus,'vertical-separated');
 assert.equal(left.distanceObstacle,'same-height post');
 assert.equal(left.distanceVerticalStatus,'vertical-overlap');
 assert.ok(left.horizontalDistance<1e-9);
 assert.ok(left.distance>0);
 assert.ok(left.distanceHorizontalDistance>0);
 assert.ok(left.distance<1,'same-height obstacle must be the limiting combined-distance result');
});

test('mirror trajectory reports a segment lower bound for combined 3D distance and keeps horizontal clearance separate',()=>{
 const {p,q,obstacles}=makeVerticalMirrorClearanceFixture();
 const start={...q,gear:1,steer:0.2,stepDistance:0};
 const finish={
  ...physics.rk4(start,0.7,start.steer,0.05/0.7,p),
  gear:1,steer:start.steer,stepDistance:0.05
 };
 const result=planner.analyzeTrajectoryClearance([start,finish],obstacles,p);
 const left=result.mirrorClearances.find(item=>item.sideKey==='left');
 assert.ok(left);
 assert.ok(Number.isFinite(left.minimumSampledClearance));
 assert.ok(left.minimumClearanceLowerBound<=left.minimumSampledClearance);
 assert.equal(left.limitingClearanceDetail.kind,'segment-3d-distance-lower-bound');
 assert.equal(left.limitingClearanceDetail.distanceObstacleAtReference,'same-height post');
 assert.equal(left.limitingClearanceDetail.verticalStatus,'vertical-overlap');
 const expectedRate=planner.sweptDisplacementRatesPerMeter(start.steer,p,start,0.05).cab;
 assert.ok(Math.abs(left.limitingClearanceDetail.displacementRate-expectedRate)<1e-12);
 assert.ok(left.minimumHorizontalClearanceLowerBound<=left.minimumSampledHorizontalClearance);
});

test('mirror combined distance falls back to horizontal-only when obstacle or vehicle vertical datum is unverified',()=>{
 const p={...params,mirrorOutboard:0.45,mirrorLongitudinal:3.0,mirrorLength:0.8};
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacle={x:3,y:1.75,w:0.2,h:0.2,zMin:0.2,zMax:1.0,zUncertainty:0.01,name:'unverified vertical post'};
 const left=planner.createClearanceChecker([obstacle],p)(q).perMirror.find(item=>item.sideKey==='left');
 assert.ok(left);
 assert.equal(left.distance,left.horizontalDistance);
 assert.equal(left.distanceVerticalStatus,'road-surface-unverified');
});


test('segment swept clearance uses the steering command active at the segment start',()=>{
 const {p,q,obstacles}=makeVerticalMirrorClearanceFixture();
 const start={...q,gear:1,steer:0,gearKnown:true,steerKnown:true,stepDistance:0};
 const segmentSteer=0.55,stepDistance=0.05;
 const finish={
  ...physics.rk4(start,0.7,segmentSteer,stepDistance/0.7,p),
  gear:1,steer:segmentSteer,gearKnown:true,steerKnown:true,stepDistance
 };
 const result=planner.analyzeTrajectoryClearance([start,finish],obstacles,p);
 const left=result.mirrorClearances.find(item=>item.sideKey==='left');
 assert.ok(left);
 assert.equal(left.limitingClearanceDetail.kind,'segment-3d-distance-lower-bound');
 const expectedRate=planner.sweptDisplacementRatesPerMeter(segmentSteer,p,start,stepDistance).cab;
 assert.ok(Math.abs(left.limitingClearanceDetail.displacementRate-expectedRate)<1e-12,
  'segment bound must use the steering command applied to the segment, not the previous pose command');
});

test('reverse start recommendation distinguishes steering-wheel direction from tractor yaw',()=>{
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:-1,steer:0,stepDistance:0},
  {x:-0.1,y:0,psi:-0.01,psiT:0,gear:-1,steer:0.2,stepDistance:0.1}
 ];
 const recommendation=planner.recommendStart(states);
 assert.equal(recommendation.ok,true);
 assert.equal(recommendation.initialGear,-1);
 assert.equal(recommendation.firstTurn,'left');
 assert.equal(recommendation.steeringWheelDirection,'left');
 assert.equal(recommendation.firstTurnGear,-1);
 assert.equal(recommendation.tractorYawDirection,'right');
 assert.equal(recommendation.firstTurnAfterGearChange,false);
});

test('all alternative-planning entry points fail closed before search for unvalidated trailer dynamics',()=>{
 const base={
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:3,y:0},
  params,obstacles:[],integrate,maxExpansions:1000,
  requireSafetyGrade:true
 };
 const entryPoints=[
  ['planAlternatives',planner.planAlternatives],
  ['planAlternativesWithReserve',planner.planAlternativesWithReserve],
  ['planAlternativesWithGeometryUncertainty',planner.planAlternativesWithGeometryUncertainty],
  ['planAlternativesWithVehicleParameterBounds',planner.planAlternativesWithVehicleParameterBounds]
 ];
 for(const [name,run] of entryPoints){
  const result=run(base);
  assert.equal(result.ok,false,name+': '+JSON.stringify(result));
  assert.equal(result.reason,'invalid-input',name);
  assert.equal(result.expanded,0,name);
  assert.ok(result.errors.some(message=>message.includes('Рекомендация заблокирована')),name);
 }
});

test('planner reports independent left and right mirror obstacle clearances',()=>{
 const mirrorParams={...params,mirrorOutboard:0.35,mirrorLongitudinal:3.0,mirrorLength:0.8};
 const q={x:0,y:0,psi:0,psiT:0};
 const obstacles=[{x:3,y:1.6,w:0.2,h:0.2,name:'left mirror test obstacle'}];
 const result=planner.createClearanceChecker(obstacles,mirrorParams)(q);
 assert.equal(result.perMirror.length,2);
 const left=result.perMirror.find(item=>item.sideKey==='left');
 const right=result.perMirror.find(item=>item.sideKey==='right');
 assert.ok(left,'left mirror diagnostic must be present');
 assert.ok(right,'right mirror diagnostic must be present');
 assert.equal(left.obstacle,'left mirror test obstacle');
 assert.ok(Number.isFinite(left.horizontalDistance));
 assert.ok(left.horizontalDistance<right.horizontalDistance);
 assert.equal(right.obstacle,'left mirror test obstacle');
 assert.ok(right.horizontalDistance>left.horizontalDistance,'right mirror must have a larger clearance to the same obstacle');
});


test('per-axle tridem clearance aggregates each axle across an integrated route segment',()=>{
 const p={
  ...params,
  trailerAxleSpacing12:1.2,trailerAxleSpacing23:1.4,
  trailerAxleSpacing12Uncertainty:0.02,trailerAxleSpacing23Uncertainty:0.03
 };
 const start={x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0};
 const stepDistance=0.05,segmentSteer=0.12;
 const finish={
  ...physics.rk4(start,0.7,segmentSteer,stepDistance/0.7,p),
  gear:1,steer:segmentSteer,stepDistance
 };
 const footprints=physics.wheelFootprints(start,p,0);
 const offsets=[0.7,0.9,1.1];
 const obstacles=offsets.map((offset,index)=>{
  const target=footprints.find(wheel=>
   wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===index+1&&wheel.side==='left'
  );
  assert.ok(target,'missing left tire footprint for trailer axle '+(index+1));
  return {
   x:target.center.x-0.05,y:target.center.y+offset,w:0.1,h:0.1,
   name:'route axle '+(index+1)+' marker'
  };
 });
 const result=planner.analyzeWheelTrajectoryClearance([start,finish],obstacles,p);
 assert.equal(result.statesAnalyzed,2);
 assert.equal(result.segmentsAnalyzed,1);
 assert.ok(Math.abs(result.distanceAlongRoute-stepDistance)<1e-10);
 assert.equal(result.trailerAxleClearanceStatus,'computed');
 assert.equal(result.trailerAxleClearances.length,3);
 for(let index=0;index<3;index++){
  const axle=result.trailerAxleClearances[index];
  const axleWheels=result.wheels.filter(wheel=>
   wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===index+1
  );
  assert.equal(axle.status,'computed');
  assert.equal(axle.limitingObstacle,'route axle '+(index+1)+' marker');
  assert.ok(axleWheels.length>=2);
  assert.ok(axleWheels.every(wheel=>Number.isFinite(wheel.minimumClearanceLowerBound)));
  assert.ok(axle.minimumClearanceLowerBound<=
   Math.min(...axleWheels.map(wheel=>wheel.minimumSampledEnvelopeClearance))+1e-9);
 }
});

test('trailer rear overhang contributes to the articulated trailer swept-displacement bound when it is the limiting envelope',()=>{
 // Move the kingpin reference close enough to the rear end that the rear
 // envelope, rather than the front corner, controls the maximum point rate.
 const base={...params,kingpinAxles:2,trailerLength:13.6};
 const extended={...base,trailerLength:15.0};
 const nominal=planner.sweptDisplacementRatesPerMeter(0.3,base).trailer;
 const longer=planner.sweptDisplacementRatesPerMeter(0.3,extended).trailer;
 assert.ok(Number.isFinite(nominal)&&Number.isFinite(longer));
 assert.ok(longer>nominal,
  'when the rear corner is the limiting envelope, a longer measured rear overhang must increase its conservative sweep rate');
});


test('near-equal candidates with materially different first-turn distances do not produce a precise start recommendation',()=>{
 const earlyTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0.12},
  {x:1,y:0.02,gear:1,steer:0.12}
 ];
 const lateTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0},
  {x:1,y:-0.02,gear:1,steer:0.12},
  {x:1.5,y:-0.05,gear:1,steer:0.12}
 ];
 const result=planner.compareStartCandidates([
  {states:earlyTurn,cost:10,label:'ранний поворот'},
  {states:lateTurn,cost:10.1,label:'поздний поворот'}
 ],{costTolerance:0.25,firstTurnDistanceTolerance:0.25});
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'ambiguous');
 assert.equal(result.recommendation,null);
 assert.ok(result.ambiguousFields.includes('firstTurnDistance'));
 assert.equal(result.bestCandidate.firstTurn,'left');
 assert.equal(result.comparableAlternatives[0].firstTurn,'left');
 assert.ok(Math.abs(result.bestCandidate.firstTurnDistance-0.5)<1e-9);
 assert.ok(result.comparableAlternatives[0].firstTurnDistance>1.0&&result.comparableAlternatives[0].firstTurnDistance<1.01);
});

test('near-equal candidates with first-turn distances inside tolerance retain a common start recommendation',()=>{
 const earlyTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.5,y:0,gear:1,steer:0.12},
  {x:1,y:0.02,gear:1,steer:0.12}
 ];
 const nearbyTurn=[
  {x:0,y:0,gear:1,steer:0},
  {x:0.2,y:0,gear:1,steer:0},
  {x:0.7,y:0.02,gear:1,steer:0.12},
  {x:1.2,y:0.05,gear:1,steer:0.12}
 ];
 const result=planner.compareStartCandidates([
  {states:earlyTurn,cost:10,label:'ранний поворот'},
  {states:nearbyTurn,cost:10.1,label:'сопоставимый поворот'}
 ],{costTolerance:0.25,firstTurnDistanceTolerance:0.25});
 assert.equal(result.ok,true,JSON.stringify(result));
 assert.equal(result.status,'preferred');
 assert.equal(result.recommendation.firstTurn,'left');
 assert.ok(!result.ambiguousFields.includes('firstTurnDistance'));
});
