'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const planner=require('../articulated-planner.js');

function runWorker({switchAtPositiveX=false,maxJointReplanExpansions=200000,maxJointUncertaintyReplayStates=1000,candidateArticulationDegrees=8,baseReason=null,candidateSearches=5,fixedReplannedRouteFails=false,missingNominalCandidate=false}={}){
 const messages=[];
 let onMessage=null;
 let planCalls=0,replannedPoseAnalysisCalls=0;
 let currentAction=null;
 const left={
  initialGear:1,firstTurn:'left',steeringWheelDirection:'left',
  firstTurnGear:1,tractorYawDirection:'left',
  firstTurnAfterGearChange:false,firstTurnDistance:0.5
 };
 const right={
  initialGear:1,firstTurn:'right',steeringWheelDirection:'right',
  firstTurnGear:1,tractorYawDirection:'right',
  firstTurnAfterGearChange:false,firstTurnDistance:0.5
 };
 const statesLeft=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0,psi:0,psiT:0,gear:1,steer:0.1,stepDistance:1}
 ];
 const statesRight=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:0,y:1,psi:0.1,psiT:0.05,gear:1,steer:-0.1,stepDistance:1}
 ];
 const statesReplanned=[
  {x:0,y:0,psi:0,psiT:0,gear:1,steer:0,stepDistance:0},
  {x:1,y:0.2,psi:0.02,psiT:0.01,gear:1,steer:0.12,stepDistance:1}
 ];
 const poseScenarios=()=>Array.from({length:17},(_,index)=>({
  name:index===0?'nominal':'corner-'+String(index).padStart(2,'0'),
  clearancePassed:true,goalReached:true,
  wheelClearanceStatus:'skipped-no-obstacles',
  minimumClearanceLowerBound:0.8,
  maximumArticulationDegrees:8
 }));
 const fixedComparison=()=>({
  ok:true,status:'stable',stable:true,recommendation:left,nominalAction:left,
  scenarioCount:17,candidatesCompared:2,
  changedScenarios:[],ambiguousScenarios:[],
  scenarioWinners:poseScenarios().map((scenario,index)=>({
   scenario:scenario.name,candidateIndex:0,label:'левый вариант',
   cost:2,action:left,minimumClearanceLowerBound:0.8,
   maximumArticulationDegrees:8
  }))
 });
 const sandbox={};
 sandbox.self=sandbox;
 sandbox.postMessage=message=>messages.push(message);
 sandbox.addEventListener=(type,handler)=>{if(type==='message')onMessage=handler;};
 sandbox.importScripts=()=>{};
 sandbox.TruckVisionPhysics={rk4:q=>({...q})};
 sandbox.TruckVisionPlanner={
  planAlternativesWithVehicleParameterBounds:()=>{
   const candidates=[
    {index:0,label:'левый вариант',states:statesLeft,cost:2,
     metrics:{pathLength:2,gearChanges:0},recommendation:left,
     trajectoryClearance:{minimumClearanceLowerBound:Infinity}},
    {index:1,label:'правый вариант',states:statesRight,cost:2.1,
     metrics:{pathLength:2.1,gearChanges:0},recommendation:right,
     trajectoryClearance:{minimumClearanceLowerBound:Infinity}}
   ];
   const base={
    ok:!baseReason,reason:baseReason||undefined,
    states:statesLeft,selectedCandidate:0,recommendation:left,
    candidateRoutes:candidates,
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
      {name:'wheelbase-min',kind:'endpoint-combination',
       parameterValues:{wheelbase:3.7},endpointSides:{wheelbase:'min'}},
      {name:'wheelbase-max',kind:'endpoint-combination',
       parameterValues:{wheelbase:3.9},endpointSides:{wheelbase:'max'}}
     ]
    }
   };
   if(baseReason==='uncertainty-sensitive-start'){
    base.candidateRoutes=[];
    base.conservativeCandidateRoutes=candidates.map(candidate=>({...candidate}));
   }
   return base;
  },
  analyzeInitialPoseUncertainty:states=>{
   const isNominalReplannedRoute=states?.[1]?.y===0.2;
   if(isNominalReplannedRoute)replannedPoseAnalysisCalls++;
   const fails=fixedReplannedRouteFails&&isNominalReplannedRoute&&replannedPoseAnalysisCalls>1;
   return {
   ok:!fails,status:fails?'failed-in-sampled-joint-geometry-pose-scenarios':'stable-across-16-corners-plus-nominal',
   scenarioCount:17,scenariosEvaluated:17,
   scenarioResults:poseScenarios(),
   minimumClearanceLowerBound:0.8,
   minimumBodyClearanceLowerBound:0.8,
   minimumWheelClearanceLowerBound:0.8,
   clearanceFailures:fails?1:0,goalFailures:0,
   wheelClearanceIncompleteScenarios:0,
   maximumArticulationDegrees:8,limitingScenario:'corner-16'
  };
  },
  compareCandidateRecommendationAcrossPoseScenarios:fixedComparison,
  analyzeTrajectoryClearance:()=>({minimumClearanceLowerBound:Infinity}),
  goalReached:()=>true,
  articulationExposure:()=>({maxAngleDegrees:candidateArticulationDegrees}),
  recommendStart:states=>states?.[1]?.y>0.5?right:left,
  compareStartCandidates:candidates=>({
   ok:true,status:'preferred',
   recommendation:currentAction,
   bestCandidate:{index:missingNominalCandidate?9:0,recommendation:currentAction},
   candidatesCompared:candidates.length,
   ambiguousFields:[]
  }),
  explainStartActionComparison:planner.explainStartActionComparison,
  planAlternatives:options=>{
   planCalls++;
   currentAction=switchAtPositiveX&&options.start.x>0.05?right:left;
   return {
    ok:true,status:'preferred',expanded:10,candidatesAttempted:candidateSearches,
    candidateRoutes:[
     {index:0,label:'переоптимизированный номинальный вариант',states:statesReplanned,cost:1,
      metrics:{pathLength:1,components:{pathLength:1,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
       axleScrubExposure:{status:'complete',integratedExposureComplete:true,
        cumulativeAbsoluteLateralTravelByAxle:[0.1,0.2,0.3],
        maxAbsLateralVelocityByAxle:[0.01,0.02,0.03],
        cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.01,0.01,0.01],
        includedInCandidateCost:false}},
      trajectoryClearance:{minimumClearanceLowerBound:Infinity}},
     {index:1,label:'правый вариант',states:statesRight,cost:2.1,
      metrics:{pathLength:2.1,components:{pathLength:2.1,gearChangePenalty:0,articulationPenalty:0,clearancePenalty:0},
       axleScrubExposure:{status:'complete',integratedExposureComplete:true,
        cumulativeAbsoluteLateralTravelByAxle:[0.15,0.25,0.35],
        maxAbsLateralVelocityByAxle:[0.015,0.025,0.035],
        cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:[0.01,0.01,0.01],
        includedInCandidateCost:false}},
      trajectoryClearance:{minimumClearanceLowerBound:Infinity}}
    ]
   };
  },
  createGateObstacles:()=>[],
  inflateConvexPolygon:polygon=>polygon
 };
 const context=vm.createContext(sandbox);
 const source=fs.readFileSync(path.join(__dirname,'..','planner-worker.js'),'utf8');
 vm.runInContext(source,context,{filename:'planner-worker.js'});
 assert.equal(typeof onMessage,'function');
 onMessage({data:{
  id:501,
  options:{
   start:{x:0,y:0,psi:0,psiT:0},
   goal:{x:1,y:0},
   params:{
    wheelbase:3.8,hitchOffset:0.575,kingpinAxles:8,
    trailerLength:13.6,trailerWidth:2.55,
    trailerAxleSpacing:1.3,footprintUncertainty:0
   },
   obstacles:[],
   vehicleParameterBounds:{wheelbase:{min:3.7,max:3.9}},
   initialPoseUncertainty:{
    positionX:0.1,positionY:0.1,
    tractorHeadingDeg:1,trailerHeadingDeg:1
   },
   maxCandidatePoseReplayStates:1000,
   maxJointUncertaintyReplayStates,
   maxJointReplanExpansions,
   alternativeMaxExpansions:500,
   maxExpansions:500,
   minClearance:0.3
  }
 }});
 const message=messages.find(item=>item.id===501&&item.type==='result');
 assert.ok(message,'worker should return a result');
 return {result:message.result,planCalls};
}

test('planner worker re-optimizes every sampled joint geometry-pose scenario and reports stable first action',()=>{
 const {result,planCalls}=runWorker();
 const sensitivity=result.jointReplanSensitivity;
 assert.ok(sensitivity,'joint re-planning evidence should be returned');
 assert.equal(sensitivity.status,'stable-across-sampled-joint-reoptimized-scenarios');
 assert.equal(sensitivity.stable,true);
 assert.equal(sensitivity.replanningAttempted,true);
 assert.equal(sensitivity.replanningIncluded,true);
 assert.equal(sensitivity.replanningComplete,true);
 assert.equal(sensitivity.geometryScenarioCount,3);
 assert.equal(sensitivity.poseScenarioCountPerGeometry,17);
 assert.equal(sensitivity.plannedScenarioCount,51);
 assert.equal(sensitivity.completedScenarioCount,51);
 assert.equal(sensitivity.plannedCandidateSearches,255);
 assert.equal(sensitivity.attemptedCandidateSearches,255);
 assert.equal(sensitivity.completedCandidateSearches,255);
 assert.equal(sensitivity.scenarioResults.length,51);
 assert.equal(sensitivity.expanded,510);
 assert.equal(planCalls,51,'a fresh candidate search must run for every geometry × pose scenario');
 assert.equal(sensitivity.recommendation.firstTurn,'left');
 assert.equal(result.ok,true,'a stable nominal replan must replace the previous route only after fixed replay passes');
 assert.equal(result.jointReplannedRoute.integrated,true);
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.passed,true);
 assert.equal(result.jointUncertaintyCoverage.passed,true);
 assert.equal(result.states[1].y,0.2,'the displayed route state must come from the nominal re-optimized candidate');
 assert.equal(result.candidateRoutes[0].index,0);
 assert.equal(result.selectedCandidate,0);
 assert.equal(result.recommendationComparison.bestCandidate.index,0);
 assert.equal(result.recommendationEvidence.status,'compared-different-action');
 assert.equal(result.recommendationEvidence.selected.action.firstTurn,'left');
 assert.equal(result.recommendationEvidence.alternative.action.firstTurn,'right');
 const scrubEvidence=result.recommendationEvidence.axleScrubExposureComparison;
 assert.equal(scrubEvidence.status,'diagnostic-only');
 assert.deepEqual(scrubEvidence.selectedByAxle,[0.1,0.2,0.3]);
 assert.deepEqual(scrubEvidence.alternativeByAxle,[0.15,0.25,0.35]);
 assert.equal(scrubEvidence.includedInCandidateCost,false);
 assert.equal(scrubEvidence.spacingUncertaintyComparison.status,'complete');
 assert.equal(result.fixedCandidateRoutes.length,2,'original fixed candidates remain available for diagnostics');
 assert.equal(result.recommendationPoseSensitivity.status,'joint-replanned');
 assert.equal(sensitivity.continuousBoundVerified,false);
 assert.equal(sensitivity.globalOptimalityVerified,false);
});

test('planner worker withholds recommendation when re-optimized first action changes across pose scenarios',()=>{
 const {result,planCalls}=runWorker({switchAtPositiveX:true});
 const sensitivity=result.jointReplanSensitivity;
 assert.equal(sensitivity.status,'changed');
 assert.equal(sensitivity.stable,false);
 assert.equal(sensitivity.recommendation,null);
 assert.equal(sensitivity.replanningComplete,true);
 assert.equal(sensitivity.completedScenarioCount,51);
 assert.ok(sensitivity.changedScenarios.some(item=>item.poseScenario==='corner-02'));
 assert.equal(planCalls,51);
});

test('planner worker fails closed when joint re-planning budget cannot cover every scenario',()=>{
 const {result,planCalls}=runWorker({maxJointReplanExpansions:10000});
 const sensitivity=result.jointReplanSensitivity;
 assert.equal(sensitivity.status,'not-assessed');
 assert.equal(sensitivity.reason,'joint-replan-budget-exceeded');
 assert.equal(sensitivity.replanningAttempted,false);
 assert.equal(sensitivity.replanningComplete,false);
 assert.equal(sensitivity.completedScenarioCount,0);
 assert.equal(planCalls,0,'budget rejection must happen before starting partial re-planning');
});


test('planner worker excludes re-optimized candidates at the articulation stop threshold',()=>{
 const {result,planCalls}=runWorker({candidateArticulationDegrees:55});
 const sensitivity=result.jointReplanSensitivity;
 assert.equal(sensitivity.status,'no-feasible-candidate-in-joint-replan-scenario');
 assert.equal(sensitivity.recommendation,null);
 assert.equal(sensitivity.noFeasibleScenarios.length,51);
 assert.equal(sensitivity.completedScenarioCount,51);
 assert.equal(planCalls,51);
});


test('planner worker jointly screens conservative candidates when nominal and reserve first actions differ',()=>{
 const {result,planCalls}=runWorker({baseReason:'uncertainty-sensitive-start'});
 const sensitivity=result.jointReplanSensitivity;
 assert.equal(sensitivity.status,'stable-across-sampled-joint-reoptimized-scenarios');
 assert.equal(sensitivity.replanningComplete,true);
 assert.equal(sensitivity.completedScenarioCount,51);
 assert.equal(planCalls,51);
 assert.equal(result.ok,true);
 assert.equal(result.jointReplannedRoute.integrated,true);
 assert.equal(result.fixedConservativeCandidateRoutes.length,2);
 assert.equal(result.states[1].y,0.2);
 for(const candidate of result.fixedConservativeCandidateRoutes){
  assert.equal(candidate.initialPoseSensitivity.ok,true);
  assert.equal(candidate.jointUncertaintyCoverage.evaluated,true);
  assert.equal(candidate.jointUncertaintyCoverage.passed,true);
  assert.equal(candidate.jointReplanSensitivity.status,'stable-across-sampled-joint-reoptimized-scenarios');
 }
});


test('planner worker withholds a stable label when the nominal best candidate cannot be resolved',()=>{
 const {result}=runWorker({missingNominalCandidate:true});
 assert.equal(result.jointReplanSensitivity.status,'not-assessed');
 assert.equal(result.jointReplanSensitivity.reason,'nominal-replanned-route-unavailable');
 assert.equal(result.jointReplanSensitivity.recommendation,null);
 assert.equal(result.jointReplannedRoute,undefined);
 assert.notEqual(result.states[1].y,0.2);
});

test('planner worker includes the extra nominal route replay in the shared state budget',()=>{
 const {result}=runWorker({maxJointUncertaintyReplayStates:150});
 assert.equal(result.jointReplanSensitivity.status,'stable-across-sampled-joint-reoptimized-scenarios');
 assert.equal(result.jointReplannedRoute.integrated,false);
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.status,'not-evaluated');
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.evaluated,false);
 assert.equal(result.jointUncertaintyCoverage.reason,'joint-replay-budget-exceeded');
 assert.match(result.jointReplanSensitivity.note,/оценено: нет/);
 assert.match(result.jointReplanSensitivity.note,/статус: not-evaluated/);
 assert.doesNotMatch(result.jointReplanSensitivity.note,/прошла проверку/);
 assert.equal(result.states[1].y,0,'the route must not be replaced when its additional replay exceeds the shared budget');
});

test('planner worker does not expose the re-optimized route when its fixed-control replay fails',()=>{
 const {result}=runWorker({fixedReplannedRouteFails:true});
 assert.equal(result.jointReplanSensitivity.status,'stable-across-sampled-joint-reoptimized-scenarios');
 assert.equal(result.jointReplannedRoute.integrated,false);
 assert.equal(result.jointReplannedRoute.reason,'nominal-replanned-route-fixed-replay-not-passed');
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.status,'failed-in-sampled-joint-geometry-pose-scenarios');
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.evaluated,true);
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.completedCrossProductScenarioCount,51);
 assert.equal(result.jointReplanSensitivity.nominalRouteReplay.passed,false);
 assert.equal(result.jointUncertaintyCoverage.status,'failed-in-sampled-joint-geometry-pose-scenarios');
 assert.equal(result.jointUncertaintyCoverage.passed,false);
 assert.match(result.jointReplanSensitivity.note,/Номинальная переоптимизированная траектория не выбрана/);
 assert.match(result.jointReplanSensitivity.note,/фиксированное повторное воспроизведение по всем совместным сценариям не прошло проверку/);
 assert.doesNotMatch(result.jointReplanSensitivity.note,/повторно интегрирована .*прошла проверку/);
 assert.notEqual(result.states[1].y,0.2,'the nominal replan must not replace the route after failed fixed replay');
});

test('planner worker does not count a partial candidate set as a completed scenario',()=>{
 const {result,planCalls}=runWorker({candidateSearches:4});
 const sensitivity=result.jointReplanSensitivity;
 assert.equal(sensitivity.status,'not-assessed');
 assert.equal(sensitivity.replanningComplete,false);
 assert.equal(sensitivity.completedScenarioCount,0);
 assert.equal(sensitivity.attemptedCandidateSearches,4);
 assert.equal(sensitivity.completedCandidateSearches,0);
 assert.equal(sensitivity.incompleteScenarios[0].reason,'candidate-search-count-mismatch');
 assert.equal(planCalls,1);
});
