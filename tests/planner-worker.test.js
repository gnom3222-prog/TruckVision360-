'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');

test('planner worker reports ambiguous reverse starts instead of choosing one arbitrarily',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 const context=vm.createContext(sandbox);
 sandbox.importScripts=(...files)=>{
  for(const file of files){
   const cleanFile=file.split('?')[0];
   const source=fs.readFileSync(path.join(__dirname,'..',cleanFile),'utf8');
   vm.runInContext(source,context,{filename:cleanFile});
  }
 };
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 assert.equal(typeof onMessage,'function','worker should register a message handler');
 onMessage({data:{
  id:17,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:-3,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,tractorSteeringTrack:2.05},
   obstacles:[],
   maxExpansions:5000,
   minClearance:0.3,
   measurementUncertainty:0.1
  }
 }});
 assert.ok(messages.some(m=>m.id===17&&m.type==='progress'),'worker should send progress');
 assert.ok(messages.some(m=>m.id===17&&m.type==='progress'&&m.progress.scenario==='reserve'),'worker should report the uncertainty-reserve scenario');
 const resultMessage=messages.find(m=>m.id===17&&m.type==='result');
 assert.ok(resultMessage,'worker should return a result');
 assert.equal(resultMessage.result.ok,false,JSON.stringify(resultMessage.result));
 assert.equal(resultMessage.result.reason,'ambiguous-start');
 assert.equal(resultMessage.result.status,'ambiguous');
 assert.equal(resultMessage.result.candidatesAttempted,5);
 assert.ok(resultMessage.result.candidatesFound>=2);
 assert.equal(resultMessage.result.comparison.recommendation,null,'ambiguous candidates must not produce a single start recommendation');
 assert.equal(resultMessage.result.recommendationPoseSensitivity.ok,false,'missing initial-pose bounds must not produce a stable start-action comparison');
 assert.equal(resultMessage.result.recommendationPoseSensitivity.reason,'candidate-pose-evidence-incomplete');
 assert.equal(resultMessage.result.candidateRoutes.length,0,'routes without a complete pose screen must not be offered for manual selection');
 assert.ok(resultMessage.result.rejectedCandidateCount>=2);
 assert.equal(resultMessage.result.parameterSensitivity.status,'not-varied','zero physical dimension tolerances must be reported as not assessed');
 assert.equal(resultMessage.result.jointUncertaintyCoverage.status,'not-applicable');
 assert.equal(resultMessage.result.jointUncertaintyCoverage.crossProductScenarioCount,0);
 assert.equal(resultMessage.result.jointUncertaintyCoverage.status,'not-applicable');
 assert.equal(resultMessage.result.jointUncertaintyCoverage.crossProductScenarioCount,0);
 assert.ok(resultMessage.result.candidateSummaries.some(candidate=>candidate.initialGear===-1&&candidate.firstTurn==='left'));
 assert.ok(resultMessage.result.candidateSummaries.some(candidate=>candidate.initialGear===-1&&candidate.firstTurn==='right'));
});


test('planner worker fails closed when candidate pose replay exceeds its configured budget',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 const context=vm.createContext(sandbox);
 sandbox.importScripts=(...files)=>{
  for(const file of files){
   const cleanFile=file.split('?')[0];
   const source=fs.readFileSync(path.join(__dirname,'..',cleanFile),'utf8');
   vm.runInContext(source,context,{filename:cleanFile});
  }
 };
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 onMessage({data:{
  id:18,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:-3,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,tractorSteeringTrack:2.05},
   obstacles:[],
   maxExpansions:5000,
   minClearance:0.3,
   measurementUncertainty:0.1,
   maxCandidatePoseReplayStates:1
  }
 }});
 const resultMessage=messages.find(m=>m.id===18&&m.type==='result');
 assert.ok(resultMessage,'worker should return a result');
 assert.equal(resultMessage.result.recommendationPoseSensitivity.status,'candidate-pose-screen-budget-exceeded');
 assert.equal(resultMessage.result.candidateRoutes.length,0);
 assert.ok(resultMessage.result.rejectedCandidateCount>=2);
});

test('planner worker discloses that geometry and initial-pose uncertainty screens are separate',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 let poseScreenOk=true;
 let recommendationScreenOk=true;
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:true,states,selectedCandidate:0,
   candidateRoutes:[{index:0,states}],
   parameterSensitivity:{
    status:'stable-across-joint-endpoint-combinations',
    activeParameterCount:1,scenarioCount:3,testedScenarioCount:2,
    kinematicParameterUncertaintyIncluded:true,
    completedScenarios:[
     {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
     {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
    ]
   }
  }),
  analyzeInitialPoseUncertainty:()=>({
   ok:poseScreenOk,status:poseScreenOk?'stable':'not-assessed',scenarioCount:17,
   scenarioResults:Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'}))
  }),
  compareCandidateRecommendationAcrossPoseScenarios:()=>({
   ok:recommendationScreenOk,status:recommendationScreenOk?'stable':'not-assessed',stable:recommendationScreenOk,scenarioCount:17,
   recommendation:{initialGear:1,firstTurn:null}
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 assert.equal(typeof onMessage,'function');
 onMessage({data:{
  id:19,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:1,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
   maxCandidatePoseReplayStates:1000
  }
 }});
 const resultMessage=messages.find(message=>message.id===19&&message.type==='result');
 assert.ok(resultMessage,'worker should return a result');
 const coverage=resultMessage.result.jointUncertaintyCoverage;
 assert.equal(coverage.status,'not-evaluated');
 assert.equal(coverage.evaluated,false);
 assert.equal(coverage.activeParameterCount,1);
 assert.equal(coverage.parameterScenarioCount,2);
 assert.equal(coverage.plannedParameterScenarioCount,3,
  'the worker must preserve the planner-reported planned scenario count');
 assert.equal(coverage.poseScenarioCount,17);
 assert.equal(coverage.crossProductScenarioCount,0);
 assert.match(coverage.note,/плановое и завершённое число геометрических сценариев не совпадает/);
 poseScreenOk=false;
 recommendationScreenOk=true;
 onMessage({data:{
  id:20,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:1,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
   maxCandidatePoseReplayStates:1000
  }
 }});
 const incompleteMessage=messages.find(message=>message.id===20&&message.type==='result');
 assert.ok(incompleteMessage);
 assert.equal(incompleteMessage.result.jointUncertaintyCoverage.status,'not-evaluated');
 assert.equal(incompleteMessage.result.jointUncertaintyCoverage.poseScenarioCount,0,
  'an unassessed pose screen must not be reported as 17 completed scenarios');
});

test('planner worker reports not-applicable when geometry and initial-pose uncertainty are not active together',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:true,states,selectedCandidate:0,
   candidateRoutes:[{index:0,states}],
   parameterSensitivity:{
    status:'stable-across-joint-endpoint-combinations',
    activeParameterCount:1,testedScenarioCount:2
   }
  }),
  analyzeInitialPoseUncertainty:(states,obstacles,params,uncertainty)=>({
   ok:!!uncertainty,status:uncertainty?'stable':'not-assessed',scenarioCount:uncertainty?17:0,
   scenarioResults:uncertainty?Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'})):[]
  }),
  compareCandidateRecommendationAcrossPoseScenarios:()=>({
   ok:true,status:'stable',stable:true,scenarioCount:17,
   recommendation:{initialGear:1,firstTurn:null}
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 assert.equal(typeof onMessage,'function');
 onMessage({data:{
  id:19,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:1,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   maxCandidatePoseReplayStates:1000
  }
 }});
 const resultMessage=messages.find(message=>message.id===19&&message.type==='result');
 assert.ok(resultMessage,'worker should return a result');
 const coverage=resultMessage.result.jointUncertaintyCoverage;
 assert.equal(coverage.status,'not-applicable');
 assert.equal(coverage.evaluated,false);
 assert.equal(coverage.activeParameterCount,1);
 assert.equal(coverage.parameterScenarioCount,2);
 assert.equal(coverage.poseScenarioCount,0);
 assert.equal(coverage.crossProductScenarioCount,0);
});


test('planner worker evaluates the finite joint geometry-by-initial-pose replay',()=>{
 const messages=[];
 let onMessage=null;
 const geometryCalls=[];
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:true,states,selectedCandidate:0,
   candidateRoutes:[{index:0,states}],
   parameterSensitivity:{
    status:'stable-across-joint-endpoint-combinations',
    coverage:'full-endpoint-combinations',
    interiorCoverage:'one-factor-midpoints',
    activeParameterCount:1,scenarioCount:2,testedScenarioCount:2,
    midpointScenarioCount:0,testedMidpointScenarioCount:0,
    allParameterCombinationsEvaluated:true,pairwiseEndpointCoverage:false,
    suppliedBounds:{wheelbase:{min:3.7,max:3.9,nominal:3.8}},
    kinematicParameterUncertaintyIncluded:true,
    completedScenarios:[
     {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
     {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
    ]
   }
  }),
  analyzeInitialPoseUncertainty:(route,obstacles,params)=> {
   geometryCalls.push(params.wheelbase);
   const clearance=params.wheelbase===3.9?0.4:params.wheelbase===3.7?0.6:0.5;
   return {
    ok:true,status:'stable-across-16-corners-plus-nominal',
    scenarioCount:17,scenariosEvaluated:17,
    scenarioResults:Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'})),
    minimumClearanceLowerBound:clearance,
    minimumBodyClearanceLowerBound:clearance,
    minimumWheelClearanceLowerBound:clearance,
    clearanceFailures:0,goalFailures:0,wheelClearanceIncompleteScenarios:0,
    maximumArticulationDegrees:8,limitingScenario:'corner-16'
   };
  },
  compareCandidateRecommendationAcrossPoseScenarios:()=>({
   ok:true,status:'stable',stable:true,scenarioCount:17,
   recommendation:{initialGear:1,firstTurn:null}
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 assert.equal(typeof onMessage,'function');
 const options={
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:1,y:0},
  params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
  obstacles:[],
  vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
  initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
  maxCandidatePoseReplayStates:1000,
  maxJointUncertaintyReplayStates:1000
 };
 onMessage({data:{id:31,options}});
 const message=messages.find(item=>item.id===31&&item.type==='result');
 assert.ok(message,'worker should return a result');
 const coverage=message.result.jointUncertaintyCoverage;
 assert.equal(coverage.status,'stable-across-sampled-joint-geometry-pose-scenarios');
 assert.equal(coverage.evaluated,true);
 assert.equal(coverage.passed,true);
 assert.equal(coverage.geometryScenarioCount,3,'nominal plus two completed geometry scenarios');
 assert.equal(coverage.poseScenarioCountPerGeometry,17);
 assert.equal(coverage.plannedCrossProductScenarioCount,51);
 assert.equal(coverage.crossProductScenarioCount,51);
 assert.equal(coverage.completedGeometryScenarioCount,3);
 assert.equal(coverage.minimumClearanceLowerBound,0.4);
 assert.equal(coverage.replanningIncluded,false);
 assert.equal(coverage.continuousBoundVerified,false);
 assert.equal(coverage.kinematicParameterUncertaintyIncluded,true);
 assert.deepEqual(geometryCalls,[3.8,3.8,3.7,3.9],
  'one base pose screen and three joint geometry/pose screens should use nominal, min and max geometry');
 assert.match(coverage.note,/не непрерывная граница/);

 const callsBeforeBudget=geometryCalls.length;
 onMessage({data:{id:32,options:{...options,maxJointUncertaintyReplayStates:1}}});
 const budgetMessage=messages.find(item=>item.id===32&&item.type==='result');
 assert.ok(budgetMessage);
 assert.equal(budgetMessage.result.jointUncertaintyCoverage.status,'not-evaluated');
 assert.equal(budgetMessage.result.jointUncertaintyCoverage.reason,'joint-replay-budget-exceeded');
 assert.equal(budgetMessage.result.jointUncertaintyCoverage.evaluated,false);
 assert.equal(budgetMessage.result.jointUncertaintyCoverage.crossProductScenarioCount,0);
 assert.equal(geometryCalls.length,callsBeforeBudget+1,
  'budget rejection must skip all joint replay calls after the separate base pose screen');
});


test('planner worker withholds a first-action recommendation when joint geometry changes the winning action',()=>{
 const messages=[];
 let onMessage=null;
 let comparisonCalls=0;
 let switchAtMaximum=true;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const statesLeft=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 const statesRight=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0,y:1,psi:0.1,psiT:0.05,gear:1,steer:0.1,stepDistance:1}
 ];
 const actionLeft={
  initialGear:1,firstTurn:'left',steeringWheelDirection:'left',
  firstTurnGear:1,tractorYawDirection:'left',firstTurnAfterGearChange:false,
  firstTurnDistance:0.5
 };
 const actionRight={
  initialGear:1,firstTurn:'right',steeringWheelDirection:'right',
  firstTurnGear:1,tractorYawDirection:'right',firstTurnAfterGearChange:false,
  firstTurnDistance:0.5
 };
 const scenarioResults=()=>{
  return Array.from({length:17},(_,index)=>({
   name:index===0?'nominal':'corner-'+String(index).padStart(2,'0'),
   clearancePassed:true,goalReached:true,wheelClearanceStatus:'complete',
   minimumClearanceLowerBound:0.55,maximumArticulationDegrees:8
  }));
 };
 const comparisonFor=action=>({
  ok:true,status:'stable',stable:true,recommendation:action,nominalAction:action,
  scenarioCount:17,candidatesCompared:2,changedScenarios:[],ambiguousScenarios:[],
  scenarioWinners:scenarioResults().map((scenario,index)=>({
   scenario:scenario.name,candidateIndex:action===actionLeft?0:1,
   label:action===actionLeft?'левый вариант':'правый вариант',
   cost:2,action,minimumClearanceLowerBound:0.55,maximumArticulationDegrees:8
  }))
 });
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:true,states:statesLeft,selectedCandidate:0,recommendation:actionLeft,
   candidateRoutes:[
    {index:0,label:'левый вариант',states:statesLeft,cost:2,
     metrics:{pathLength:2,gearChanges:0},recommendation:actionLeft},
    {index:1,label:'правый вариант',states:statesRight,cost:2.1,
     metrics:{pathLength:2.1,gearChanges:0},recommendation:actionRight}
   ],
   parameterSensitivity:{
    status:'stable-across-joint-endpoint-combinations',
    coverage:'full-endpoint-combinations',interiorCoverage:'one-factor-midpoints',
    activeParameterCount:1,scenarioCount:2,testedScenarioCount:2,
    midpointScenarioCount:0,testedMidpointScenarioCount:0,
    allParameterCombinationsEvaluated:true,pairwiseEndpointCoverage:false,
    suppliedBounds:{wheelbase:{min:3.7,max:3.9,nominal:3.8}},
    kinematicParameterUncertaintyIncluded:true,
    completedScenarios:[
     {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
     {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
    ]
   }
  }),
  analyzeInitialPoseUncertainty:()=>({
   ok:true,status:'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,requiredClearance:0.3,
   scenarioResults:scenarioResults(),
   minimumClearanceLowerBound:0.55,
   minimumBodyClearanceLowerBound:0.55,
   minimumWheelClearanceLowerBound:0.55,
   clearanceFailures:0,goalFailures:0,wheelClearanceIncompleteScenarios:0,
   maximumArticulationDegrees:8,limitingScenario:'corner-16'
  }),
  compareCandidateRecommendationAcrossPoseScenarios:()=>{
   comparisonCalls++;
   if(comparisonCalls===1)return comparisonFor(actionLeft);
   // Nominal and minimum wheelbase retain the left first action; the maximum
   // wheelbase sample changes only when switchAtMaximum is enabled.
   return comparisonFor(comparisonCalls===4&&switchAtMaximum?actionRight:actionLeft);
  },
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 onMessage({data:{
  id:65,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:1,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
   maxCandidatePoseReplayStates:1000,
   maxJointUncertaintyReplayStates:1000
  }
 }});
 const message=messages.find(item=>item.id===65&&item.type==='result');
 assert.ok(message,'worker should return a result');
 const result=message.result;
 assert.equal(result.jointUncertaintyCoverage.status,'stable-across-sampled-joint-geometry-pose-scenarios');
 assert.equal(result.jointUncertaintyCoverage.passed,true);
 assert.equal(result.jointRecommendationSensitivity.status,'changed');
 assert.equal(result.jointRecommendationSensitivity.stable,false);
 assert.equal(result.jointRecommendationSensitivity.combinedScenarioCount,51);
 assert.equal(result.jointRecommendationSensitivity.scenarioWinners.length,51);
 assert.ok(result.jointRecommendationSensitivity.changedScenarios.some(item=>
  item.geometryScenario==='wheelbase-max'
 ),'the maximum wheelbase geometry sample must identify the changed first action');
 assert.equal(result.candidateRoutes.length,2,
  'candidate routes must remain available for explicit manual selection when joint recommendation changes');
 assert.ok(result.candidateRoutes.every(candidate=>
  candidate.jointUncertaintyCoverage?.evaluated===true&&candidate.jointUncertaintyCoverage?.passed===true
 ));
 assert.equal(comparisonCalls,4,
  'one pose-only comparison plus one comparison for each of the three geometry samples');

 // With the same candidate set, a constant winner across all joint samples
 // may be reported as stable; this remains a finite heuristic comparison.
 comparisonCalls=0;
 switchAtMaximum=false;
 onMessage({data:{id:67,options:{
  start:{x:0,y:0,psi:0,psiT:0},
  goal:{x:1,y:0},
  params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
  obstacles:[],
  vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
  initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
  maxCandidatePoseReplayStates:1000,
  maxJointUncertaintyReplayStates:1000
 }}});
 const stableMessage=messages.find(item=>item.id===67&&item.type==='result');
 assert.ok(stableMessage);
 assert.equal(stableMessage.result.jointRecommendationSensitivity.status,
  'stable-across-sampled-joint-geometry-pose-recommendations');
 assert.equal(stableMessage.result.jointRecommendationSensitivity.stable,true);
 assert.equal(stableMessage.result.jointRecommendationSensitivity.scenarioWinners.length,51);
 assert.equal(stableMessage.result.candidateRoutes,undefined,
  'candidate payload may be compacted only after joint recommendation stability is confirmed');
 assert.equal(comparisonCalls,4);
});


test('planner worker jointly screens manual candidates when the nominal first action is ambiguous',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  [{x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
   {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}],
  [{x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
   {x:0,y:1,psi:0.1,psiT:0.05,gear:1,steer:0.1,stepDistance:1}]
 ];
 const actions=[
  {initialGear:1,firstTurn:'left',steeringWheelDirection:'left',firstTurnGear:1,tractorYawDirection:'left'},
  {initialGear:1,firstTurn:'right',steeringWheelDirection:'right',firstTurnGear:1,tractorYawDirection:'right'}
 ];
 const scenarioResults=()=>Array.from({length:17},(_,index)=>({
  name:index===0?'nominal':'corner-'+String(index).padStart(2,'0'),
  clearancePassed:true,goalReached:true,wheelClearanceStatus:'complete',
  minimumClearanceLowerBound:0.6,maximumArticulationDegrees:8
 }));
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:false,reason:'ambiguous-start',
   candidateRoutes:states.map((route,index)=>({
    index,label:'candidate-'+index,cost:2+index*0.1,states:route,
    metrics:{pathLength:2+index*0.1,gearChanges:0},recommendation:actions[index]
   })),
   parameterSensitivity:{
    status:'stable-across-joint-endpoint-combinations',
    coverage:'full-endpoint-combinations',
    interiorCoverage:'one-factor-midpoints',
    activeParameterCount:1,scenarioCount:2,testedScenarioCount:2,
    midpointScenarioCount:0,testedMidpointScenarioCount:0,
    allParameterCombinationsEvaluated:true,pairwiseEndpointCoverage:false,
    suppliedBounds:{wheelbase:{min:3.7,max:3.9,nominal:3.8}},
    kinematicParameterUncertaintyIncluded:true,
    completedScenarios:[
     {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
     {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
    ]
   }
  }),
  analyzeInitialPoseUncertainty:()=>({
   ok:true,status:'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,requiredClearance:0.3,
   scenarioResults:scenarioResults(),minimumClearanceLowerBound:0.6,
   minimumBodyClearanceLowerBound:0.6,minimumWheelClearanceLowerBound:0.6,
   clearanceFailures:0,goalFailures:0,wheelClearanceIncompleteScenarios:0,
   maximumArticulationDegrees:8
  }),
  compareCandidateRecommendationAcrossPoseScenarios:()=>({
   ok:true,status:'stable',stable:true,scenarioCount:17,candidatesCompared:2,
   recommendation:actions[0],nominalAction:actions[0],
   scenarioWinners:scenarioResults().map((scenario,index)=>({
    scenario:scenario.name,candidateIndex:0,action:actions[0],cost:2,
    minimumClearanceLowerBound:0.6,maximumArticulationDegrees:8
   })),
   changedScenarios:[],ambiguousScenarios:[]
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 onMessage({data:{
  id:66,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},goal:{x:1,y:0},
   params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
   maxCandidatePoseReplayStates:1000,maxJointUncertaintyReplayStates:1000
  }
 }});
 const message=messages.find(item=>item.id===66&&item.type==='result');
 assert.ok(message,'worker should return a result');
 const result=message.result;
 assert.equal(result.reason,'ambiguous-start');
 assert.equal(result.jointUncertaintyCoverage.status,'not-evaluated',
  'there is no single selected route for the top-level joint clearance summary');
 assert.equal(result.candidateRoutes.length,2);
 assert.ok(result.candidateRoutes.every(candidate=>
  candidate.jointUncertaintyCoverage?.evaluated===true&&candidate.jointUncertaintyCoverage?.passed===true
 ),'each manually selectable candidate must receive its own complete joint geometry-pose screen');
 assert.equal(result.jointRecommendationSensitivity.status,'not-assessed',
  'an ambiguous base search must not be turned into a single joint recommendation');
});


test('planner worker rejects parameter scenarios with missing active keys, out-of-range values, or duplicate endpoints',()=>{
 const messages=[];
 let onMessage=null;
 let currentEvidence=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({ok:true,states,selectedCandidate:0,parameterSensitivity:currentEvidence}),
  analyzeInitialPoseUncertainty:()=>({
   ok:true,status:'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,
   scenarioResults:Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'}))
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 const options={
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:1,y:0},
  params:{wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
  obstacles:[],
  vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
  initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
  maxJointUncertaintyReplayStates:1000
 };
 const makeEvidence=completedScenarios=>({
  status:'stable-across-joint-endpoint-combinations',
  coverage:'full-endpoint-combinations',
  interiorCoverage:'one-factor-midpoints',
  activeParameterCount:1,scenarioCount:2,testedScenarioCount:2,
  midpointScenarioCount:0,testedMidpointScenarioCount:0,
  allParameterCombinationsEvaluated:true,pairwiseEndpointCoverage:false,
  suppliedBounds:{wheelbase:{min:3.7,max:3.9,nominal:3.8}},
  kinematicParameterUncertaintyIncluded:true,
  completedScenarios
 });
 const invalidEvidence=[
  makeEvidence([
   {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{},endpointSides:{wheelbase:'min'}},
   {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
  ]),
  makeEvidence([
   {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.6},endpointSides:{wheelbase:'min'}},
   {name:'wheelbase-max',kind:'endpoint-combination',parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
  ]),
  makeEvidence([
   {name:'wheelbase-min',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
   {name:'wheelbase-max-duplicate',kind:'endpoint-combination',parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}}
  ])
 ];
 for(let index=0;index<invalidEvidence.length;index++){
  currentEvidence=invalidEvidence[index];
  const id=900+index;
  onMessage({data:{id,options}});
  const message=messages.find(item=>item.id===id&&item.type==='result');
  assert.ok(message,'worker should return a result for invalid evidence '+index);
  const coverage=message.result.jointUncertaintyCoverage;
  assert.equal(coverage.status,'not-evaluated');
  assert.equal(coverage.evaluated,false);
  assert.equal(coverage.reason,'parameter-scenarios-incomplete');
  assert.equal(coverage.parameterScenarioEvidenceStatus,'incomplete');
  assert.equal(coverage.crossProductScenarioCount,0);
  assert.ok(coverage.parameterScenarioEvidenceReason);
 }
});

test('planner worker validates pairwise endpoint coverage for four active geometry parameters',()=>{
 const messages=[];
 let onMessage=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 const keys=['wheelbase','hitchOffset','kingpinAxles','trailerLength'];
 const suppliedBounds=Object.fromEntries(keys.map(key=>[key,{min:1,max:3,nominal:2}]));
 const parity=value=>{
  let result=0;
  for(let n=value;n;n>>=1)result^=n&1;
  return result;
 };
 const masks=[1,2,3,4];
 const completedScenarios=[];
 for(let row=0;row<8;row++){
  const parameterValues={},endpointSides={};
  keys.forEach((key,index)=>{
   const high=parity(row&masks[index])===1;
   parameterValues[key]=high?3:1;
   endpointSides[key]=high?'max':'min';
  });
  completedScenarios.push({
   name:'pairwise-'+row,kind:'endpoint-combination',parameterValues,endpointSides
  });
 }
 completedScenarios.push({
  name:'joint-all-high',kind:'endpoint-combination',
  parameterValues:Object.fromEntries(keys.map(key=>[key,3])),
  endpointSides:Object.fromEntries(keys.map(key=>[key,'max']))
 });
 const parameterSensitivity={
  status:'stable-across-pairwise-endpoint-scenarios',
  coverage:'pairwise-endpoint-covering-array',
  interiorCoverage:'one-factor-midpoints',
  activeParameterCount:4,scenarioCount:9,testedScenarioCount:9,
  midpointScenarioCount:0,testedMidpointScenarioCount:0,
  allParameterCombinationsEvaluated:false,pairwiseEndpointCoverage:true,
  suppliedBounds,kinematicParameterUncertaintyIncluded:true,
  completedScenarios
 };
 let geometryCalls=0;
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({ok:true,states,selectedCandidate:0,parameterSensitivity}),
  analyzeInitialPoseUncertainty:()=>({
   ok:true,status:'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,
   scenarioResults:Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'})),
   minimumClearanceLowerBound:0.5,minimumBodyClearanceLowerBound:0.5,
   minimumWheelClearanceLowerBound:0.5,clearanceFailures:0,goalFailures:0,
   wheelClearanceIncompleteScenarios:0,maximumArticulationDegrees:8
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 onMessage({data:{id:950,options:{
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:1,y:0},
  params:{wheelbase:2,hitchOffset:2,kingpinAxles:2,trailerLength:2,trailerWidth:2.55,trailerAxleSpacing:1.3,footprintUncertainty:0},
  obstacles:[],vehicleParameterBounds:suppliedBounds,
  initialPoseUncertainty:{positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1},
  maxJointUncertaintyReplayStates:1000
 }}});
 const message=messages.find(item=>item.id===950&&item.type==='result');
 assert.ok(message,'worker should return a result');
 const coverage=message.result.jointUncertaintyCoverage;
 assert.equal(coverage.parameterScenarioEvidenceStatus,'complete');
 assert.equal(coverage.status,'stable-across-sampled-joint-geometry-pose-scenarios');
 assert.equal(coverage.evaluated,true);
 assert.equal(coverage.plannedParameterScenarioCount,9);
 assert.equal(coverage.parameterScenarioCount,9);
 assert.equal(coverage.geometryScenarioCount,10);
 assert.equal(coverage.crossProductScenarioCount,170);
});


test('planner worker cross-checks sensitivity evidence against every requested active vehicle bound',()=>{
 const messages=[];
 let onMessage=null;
 let currentEvidence=null;
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 const states=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:1}
 ];
 const params={
  wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
  trailerLength:13.6,trailerWidth:2.55,trailerAxleSpacing:1.3,
  footprintUncertainty:0
 };
 const requestedBounds={
  wheelbase:{min:3.7,max:3.9},
  kingpinAxles:{min:7.8,max:8.2}
 };
 const makeEvidence=bounds=>{
  const keys=Object.keys(bounds);
  const completedScenarios=[];
  for(let mask=0;mask<(1<<keys.length);mask++){
   const parameterValues={},endpointSides={};
   keys.forEach((key,index)=>{
    const high=((mask>>index)&1)===1;
    parameterValues[key]=high?bounds[key].max:bounds[key].min;
    endpointSides[key]=high?'max':'min';
   });
   completedScenarios.push({
    name:'endpoint-'+mask,kind:'endpoint-combination',parameterValues,endpointSides
   });
  }
  return {
   status:'stable-across-joint-endpoint-combinations',
   coverage:'full-endpoint-combinations',
   interiorCoverage:'one-factor-midpoints',
   activeParameterCount:keys.length,
   scenarioCount:completedScenarios.length,
   testedScenarioCount:completedScenarios.length,
   midpointScenarioCount:0,
   testedMidpointScenarioCount:0,
   allParameterCombinationsEvaluated:true,
   pairwiseEndpointCoverage:keys.length>=2,
   suppliedBounds:Object.fromEntries(keys.map(key=>[key,{
    ...bounds[key],nominal:params[key]
   }])),
   kinematicParameterUncertaintyIncluded:true,
   completedScenarios
  };
 };
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>({
   ok:true,states,selectedCandidate:0,parameterSensitivity:currentEvidence
  }),
  analyzeInitialPoseUncertainty:()=>({
   ok:true,status:'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,
   scenarioResults:Array.from({length:17},(_,index)=>({name:index?'corner-'+index:'nominal'}))
  }),
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const workerSource=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(workerSource,context,{filename:'planner-worker.js'});
 const options={
  start:{x:0,y:0,psi:0,psiT:0},goal:{x:1,y:0},params,
  obstacles:[],vehicleParameterBounds:requestedBounds,
  initialPoseUncertainty:{
   positionX:0.1,positionY:0.1,tractorHeadingDeg:1,trailerHeadingDeg:1
  },
  maxJointUncertaintyReplayStates:1000
 };
 const cases=[
  {
   evidence:makeEvidence({wheelbase:requestedBounds.wheelbase}),
   expectedReason:'requested-parameter-bounds-mismatch'
  },
  {
   evidence:makeEvidence({
    wheelbase:{min:3.6,max:3.9},
    kingpinAxles:requestedBounds.kingpinAxles
   }),
   expectedReason:'requested-parameter-bounds-mismatch'
  },
  {
   evidence:null,
   expectedReason:'parameter-bounds-missing'
  }
 ];
 for(let index=0;index<cases.length;index++){
  currentEvidence=cases[index].evidence;
  const id=1200+index;
  onMessage({data:{id,options}});
  const message=messages.find(item=>item.id===id&&item.type==='result');
  assert.ok(message,'worker should return a result for evidence case '+index);
  const coverage=message.result.jointUncertaintyCoverage;
  assert.equal(coverage.status,'not-evaluated');
  assert.equal(coverage.evaluated,false);
  assert.equal(coverage.reason,'parameter-scenarios-incomplete');
  assert.equal(coverage.parameterScenarioEvidenceStatus,'incomplete');
  assert.equal(coverage.parameterScenarioEvidenceReason,cases[index].expectedReason);
  assert.equal(coverage.crossProductScenarioCount,0);
 }
});
