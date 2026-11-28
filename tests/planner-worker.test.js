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
    activeParameterCount:1,testedScenarioCount:2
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
 assert.equal(coverage.poseScenarioCount,17);
 assert.equal(coverage.crossProductScenarioCount,0);
 assert.match(coverage.note,/совместное декартово произведение не оценивалось/);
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
