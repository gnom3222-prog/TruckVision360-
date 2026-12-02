'use strict';
importScripts('./vehicle-physics.js?v=20261130-26','./articulated-planner.js?v=20261202-02');


function inspectRequestedParameterBounds(bounds,params){
 const invalid=reason=>({ok:false,hasEntries:true,activeKeys:[],reason});
 const isRecord=value=>!!value&&typeof value==='object'&&!Array.isArray(value);
 if(bounds===undefined||bounds===null)return {ok:true,hasEntries:false,activeKeys:[]};
 if(!isRecord(bounds))return invalid('requested-parameter-bounds-invalid');
 const entries=Object.entries(bounds);
 if(!entries.length)return {ok:true,hasEntries:false,activeKeys:[]};
 const activeKeys=[];
 for(const [key,bound] of entries){
  const nominal=params?.[key];
  if(!key||!isRecord(bound)||
     ![bound.min,bound.max,nominal].every(Number.isFinite)||
     bound.min>bound.max||bound.min>nominal||nominal>bound.max){
   return invalid('requested-parameter-bound-invalid');
  }
  if(bound.max-bound.min>1e-12)activeKeys.push(key);
 }
 return {ok:true,hasEntries:true,activeKeys};
}

function validateParameterScenarioEvidence(sensitivity,requestedBounds,baseParams){
 const invalid=reason=>({ok:false,reason});
 const isRecord=value=>!!value&&typeof value==='object'&&!Array.isArray(value);
 const same=(a,b)=>Number.isFinite(a)&&Number.isFinite(b)&&Math.abs(a-b)<=1e-12;
 if(!isRecord(sensitivity))return invalid('parameter-sensitivity-missing');
 const suppliedBounds=sensitivity.suppliedBounds;
 if(!isRecord(suppliedBounds))return invalid('parameter-bounds-missing');
 const entries=Object.entries(suppliedBounds);
 if(!entries.length)return invalid('parameter-bounds-empty');
 const requested=inspectRequestedParameterBounds(requestedBounds,baseParams);
 if(!requested.ok)return invalid(requested.reason);
 const requestedKeys=Object.keys(requestedBounds||{}).sort();
 const suppliedKeys=Object.keys(suppliedBounds).sort();
 if(requestedKeys.length!==suppliedKeys.length||
    requestedKeys.some((key,index)=>key!==suppliedKeys[index])){
  return invalid('requested-parameter-bounds-mismatch');
 }
 for(const key of requestedKeys){
  const expected=requestedBounds[key];
  const supplied=suppliedBounds[key];
  if(!same(supplied.min,expected.min)||!same(supplied.max,expected.max)||
     !same(supplied.nominal,baseParams?.[key])){
   return invalid('requested-parameter-bounds-mismatch');
  }
 }
 for(const [key,bound] of entries){
  if(!key||!isRecord(bound)||
     ![bound.min,bound.max,bound.nominal].every(Number.isFinite)||
     bound.min>bound.nominal||bound.nominal>bound.max){
   return invalid('parameter-bound-invalid');
  }
 }
 const activeEntries=entries.filter(([,bound])=>bound.max-bound.min>1e-12);
 const activeCount=activeEntries.length;
 if(!Number.isInteger(sensitivity.activeParameterCount)||
    sensitivity.activeParameterCount!==activeCount||activeCount<1||activeCount>31){
  return invalid('active-parameter-count-mismatch');
 }
 const activeKeys=activeEntries.map(([key])=>key);
 const activeBounds=new Map(activeEntries);
 const fullEndpointCoverage=activeCount<=3;
 const expectedCoverage=fullEndpointCoverage?
  'full-endpoint-combinations':'pairwise-endpoint-covering-array';
 const expectedStatus=fullEndpointCoverage?
  'stable-across-joint-endpoint-combinations':'stable-across-pairwise-endpoint-scenarios';
 if(sensitivity.coverage!==expectedCoverage||
    sensitivity.status!==expectedStatus||
    sensitivity.interiorCoverage!=='one-factor-midpoints'||
    sensitivity.allParameterCombinationsEvaluated!==fullEndpointCoverage||
    sensitivity.pairwiseEndpointCoverage!==(activeCount>=2)||
    sensitivity.kinematicParameterUncertaintyIncluded!==true){
  return invalid('parameter-coverage-contract-mismatch');
 }
 const planned=sensitivity.scenarioCount;
 const tested=sensitivity.testedScenarioCount;
 const scenarios=sensitivity.completedScenarios;
 if(!Number.isInteger(planned)||planned<1||
    !Number.isInteger(tested)||tested!==planned||
    !Array.isArray(scenarios)||scenarios.length!==planned){
  return invalid('parameter-scenario-count-mismatch');
 }
 const endpointScenarios=[];
 const midpointScenarios=new Map();
 const names=new Set();
 for(const scenario of scenarios){
  if(!isRecord(scenario)||typeof scenario.name!=='string'||!scenario.name.trim()||
     names.has(scenario.name)||!isRecord(scenario.parameterValues)||
     !isRecord(scenario.endpointSides)){
   return invalid('parameter-scenario-record-invalid');
  }
  names.add(scenario.name);
  const values=scenario.parameterValues;
  const valueKeys=Object.keys(values).sort();
  const sideKeys=Object.keys(scenario.endpointSides).sort();
  if(scenario.kind==='endpoint-combination'){
   if(valueKeys.length!==activeCount||
      activeKeys.some(key=>!Object.prototype.hasOwnProperty.call(values,key))||
      sideKeys.length!==activeCount||
      activeKeys.some(key=>!Object.prototype.hasOwnProperty.call(scenario.endpointSides,key))){
    return invalid('endpoint-scenario-parameter-keys-incomplete');
   }
   let signature='';
   for(const key of activeKeys){
    const bound=activeBounds.get(key);
    const value=values[key];
    const side=scenario.endpointSides[key];
    if(same(value,bound.min)&&side==='min')signature+='0';
    else if(same(value,bound.max)&&side==='max')signature+='1';
    else return invalid('endpoint-scenario-value-outside-declared-bound');
   }
   endpointScenarios.push(signature);
  }else if(scenario.kind==='one-factor-midpoint'){
   if(valueKeys.length!==1||sideKeys.length!==1||valueKeys[0]!==sideKeys[0]){
    return invalid('midpoint-scenario-parameter-keys-invalid');
   }
   const key=valueKeys[0],bound=activeBounds.get(key);
   const midpoint=bound?(bound.min+bound.max)/2:NaN;
   if(!bound||same(midpoint,bound.nominal)||
      !same(values[key],midpoint)||scenario.endpointSides[key]!=='midpoint'||
      midpointScenarios.has(key)){
    return invalid('midpoint-scenario-value-invalid');
   }
   midpointScenarios.set(key,true);
  }else{
   return invalid('parameter-scenario-kind-unknown');
  }
 }
 const expectedMidpointKeys=activeEntries
  .filter(([,bound])=>!same((bound.min+bound.max)/2,bound.nominal))
  .map(([key])=>key);
 if(!Number.isInteger(sensitivity.midpointScenarioCount)||
    sensitivity.midpointScenarioCount!==expectedMidpointKeys.length||
    !Number.isInteger(sensitivity.testedMidpointScenarioCount)||
    sensitivity.testedMidpointScenarioCount!==expectedMidpointKeys.length||
    midpointScenarios.size!==expectedMidpointKeys.length||
    expectedMidpointKeys.some(key=>!midpointScenarios.has(key))){
  return invalid('midpoint-scenario-coverage-incomplete');
 }
 const width=activeCount<=7?3:activeCount<=15?4:5;
 const expectedEndpointCount=fullEndpointCoverage?
  (1<<activeCount):(1<<width)+1;
 if(endpointScenarios.length!==expectedEndpointCount){
  return invalid('endpoint-scenario-count-invalid');
 }
 const uniqueEndpointSignatures=new Set(endpointScenarios);
 if(uniqueEndpointSignatures.size!==endpointScenarios.length){
  return invalid('endpoint-scenario-duplicate');
 }
 if(fullEndpointCoverage){
  for(let mask=0;mask<(1<<activeCount);mask++){
   const signature=activeKeys.map((_,index)=>(mask>>index)&1?'1':'0').join('');
   if(!uniqueEndpointSignatures.has(signature))return invalid('full-endpoint-combinations-incomplete');
  }
 }else{
  const allHigh='1'.repeat(activeCount);
  if(!uniqueEndpointSignatures.has(allHigh))return invalid('joint-high-endpoint-missing');
  for(let first=0;first<activeCount;first++){
   for(let second=first+1;second<activeCount;second++){
    for(const firstSide of ['0','1']){
     for(const secondSide of ['0','1']){
      const covered=endpointScenarios.some(signature=>
       signature[first]===firstSide&&signature[second]===secondSide
      );
      if(!covered)return invalid('pairwise-endpoint-coverage-incomplete');
     }
    }
   }
  }
 }
 return {ok:true,reason:null,activeParameterKeys:activeKeys,scenarioCount:planned};
}

self.addEventListener('message',event=>{
 const data=event.data||{};
 const id=data.id;
 try{
  if(!self.TruckVisionPhysics||!self.TruckVisionPlanner)throw new Error('Модули физики или планировщика не загрузились.');
  const options=data.options||{};
  const integrate=(q,v,delta,dt,params)=>self.TruckVisionPhysics.rk4(q,v,delta,dt,params);
  const result=self.TruckVisionPlanner.planAlternativesWithVehicleParameterBounds({
   ...options,
   integrate,
   onProgress:progress=>self.postMessage({id,type:'progress',progress})
  });
  let poseObstacles=Array.isArray(options.obstacles)?options.obstacles.slice():[];
  if(options.gateGeometry!==undefined&&options.gateGeometry!==null){
   const boundedGatePosts=self.TruckVisionPlanner.createGateObstacles(options.gateGeometry);
   poseObstacles=[
    ...poseObstacles.filter(obstacle=>obstacle?.kind!=='gate-jamb'),
    ...boundedGatePosts
   ];
  }
  const obstaclePositionUncertainty=options.obstaclePositionUncertainty??0;
  const obstacleSizeUncertainty=options.obstacleSizeUncertainty??0;
  const obstacleExpansionPerSide=obstaclePositionUncertainty+obstacleSizeUncertainty/2;
  poseObstacles=poseObstacles.map(obstacle=>{
   if(Array.isArray(obstacle?.polygon)){
    return {...obstacle,polygon:self.TruckVisionPlanner.inflateConvexPolygon(
     obstacle.polygon,Math.SQRT2*obstacleExpansionPerSide
    )};
   }
   return {...obstacle,w:obstacle.w+2*obstacleExpansionPerSide,
    h:obstacle.h+2*obstacleExpansionPerSide};
  });
  const baseFootprint=options.params.footprintUncertainty??0;
  const vehicleFootprintUncertainty=options.vehicleFootprintUncertainty??0;
  const poseParams={
   ...options.params,
   footprintUncertainty:baseFootprint+vehicleFootprintUncertainty
  };
  const measurementReserve=2*(options.measurementUncertainty??0);
  const requiredClearance=(options.minClearance??0.3)+measurementReserve;
  const poseOptions={
   goal:options.goal,
   minClearance:requiredClearance,
   positionTolerance:options.positionTolerance,
   headingTolerance:options.headingTolerance,
   maxTerminalArticulation:options.maxTerminalArticulation,
   requireMeasuredWheelTrackBounds:true
  };
  const assessPose=states=>{
   const analysis=self.TruckVisionPlanner.analyzeInitialPoseUncertainty(
    states,poseObstacles,poseParams,options.initialPoseUncertainty,
    integrate,poseOptions
   );
   return {
    ...analysis,
    geometryEnvelopeApplied:true,
    expandedObstacleCount:poseObstacles.length,
    obstacleExpansionPerSide,
    expandedFootprintUncertainty:poseParams.footprintUncertainty,
    measurementReserve,
    gateGeometryIncluded:options.gateGeometry!==undefined&&options.gateGeometry!==null
   };
  };
  const poseRouteKeys=['candidateRoutes','conservativeCandidateRoutes'];
  const candidatePoseRoutes=poseRouteKeys.flatMap(key=>Array.isArray(result[key])?result[key]:[]);
  const selectedRouteCovered=candidatePoseRoutes.some(candidate=>
   candidate&&(candidate.index===result.selectedCandidate||candidate.states===result.states)
  );
  const poseRoutes=selectedRouteCovered||!result.ok||!Array.isArray(result.states)?
   candidatePoseRoutes:[...candidatePoseRoutes,{states:result.states}];
  const estimatedReplayStates=poseRoutes.reduce((sum,candidate)=>
   sum+(Array.isArray(candidate?.states)?candidate.states.length*17:0),0
  );
  const maxCandidatePoseReplayStates=options.maxCandidatePoseReplayStates??150000;
  const validReplayBudget=Number.isInteger(maxCandidatePoseReplayStates)&&
   maxCandidatePoseReplayStates>=1&&maxCandidatePoseReplayStates<=1000000;
  if(poseRoutes.length&&(!validReplayBudget||estimatedReplayStates>maxCandidatePoseReplayStates)){
   const note='Сравнение первых действий не выполнено: сценарная проверка всех найденных кандидатов потребовала бы '+
    estimatedReplayStates+' повторных состояний при лимите '+maxCandidatePoseReplayStates+
    '. Уменьшите сложность сцены или используйте более короткий маршрут; резерв погрешности не уменьшайте.';
   result.initialPoseSensitivity=result.ok?{
    ok:false,status:'not-assessed',reason:'candidate-pose-screen-budget-exceeded',
    estimatedReplayStates,maxCandidatePoseReplayStates,note
   }:result.initialPoseSensitivity;
   result.recommendationPoseSensitivity={
    ok:false,status:'candidate-pose-screen-budget-exceeded',stable:false,
    recommendation:null,reason:'candidate-pose-screen-budget-exceeded',
    estimatedReplayStates,maxCandidatePoseReplayStates,note
   };
   result.rejectedCandidateCount=candidatePoseRoutes.length;
   result.candidateRoutes=[];
   result.conservativeCandidateRoutes=[];
  }else{
   for(const key of poseRouteKeys){
    if(Array.isArray(result[key])){
     result[key]=result[key].map(candidate=>candidate&&Array.isArray(candidate.states)?
      {...candidate,initialPoseSensitivity:assessPose(candidate.states)}:candidate);
    }
   }
   if(result.ok&&Array.isArray(result.candidateRoutes)){
    const selectedCandidate=result.candidateRoutes.find(candidate=>
     candidate&&(candidate.index===result.selectedCandidate||candidate.states===result.states)
    );
    result.initialPoseSensitivity=selectedCandidate?.initialPoseSensitivity||
     (Array.isArray(result.states)?assessPose(result.states):{
      ok:false,status:'not-assessed',reason:'selected-candidate-pose-evidence-missing',
      note:'Не найдена сценарная проверка выбранной траектории.'
     });
   }else if(result.ok&&Array.isArray(result.states)){
    result.initialPoseSensitivity=assessPose(result.states);
   }
   if(Array.isArray(result.candidateRoutes)&&result.candidateRoutes.length){
    result.recommendationPoseSensitivity=self.TruckVisionPlanner.compareCandidateRecommendationAcrossPoseScenarios(
     result.candidateRoutes,{
      costTolerance:options.costTolerance??0.25,
      firstTurnDistanceTolerance:options.firstTurnDistanceTolerance??0.25
     }
    );
    if(result.recommendationPoseSensitivity.ok&&
       ['stable','single-candidate-unverified'].includes(result.recommendationPoseSensitivity.status)&&
       result.reason!=='ambiguous-start'&&result.initialPoseSensitivity?.ok===true){
     // Keep candidates until their first actions are compared across the joint
     // geometry × initial-pose replay below.
    }else{
     const allCandidates=result.candidateRoutes;
     result.candidateRoutes=allCandidates.filter(candidate=>
      candidate&&candidate.initialPoseSensitivity?.ok===true
     ).map(candidate=>({
      ...candidate,
      recommendationPoseSensitivity:result.recommendationPoseSensitivity
     }));
     result.rejectedCandidateCount=(result.rejectedCandidateCount||0)+
      allCandidates.length-result.candidateRoutes.length;
    }
   }else{
    result.recommendationPoseSensitivity={
     ok:false,status:'not-assessed',stable:false,recommendation:null,
     reason:'candidate-routes-unavailable',
     note:'Сравнение первых действий по альтернативным траекториям не выполнено.'
    };
   }
  }
  const parameterSensitivity=result.parameterSensitivity||{};
  const poseBounds=options.initialPoseUncertainty||{};
  const poseBoundsActive=['positionX','positionY','tractorHeadingDeg','trailerHeadingDeg'].every(key=>
   Number.isFinite(poseBounds[key])&&poseBounds[key]>0
  );
  const requestedParameterBounds=inspectRequestedParameterBounds(
   options.vehicleParameterBounds,options.params
  );
  const requestedActiveParameterCount=requestedParameterBounds.activeKeys.length;
  const reportedActiveParameterCount=Number.isInteger(parameterSensitivity.activeParameterCount)?
   parameterSensitivity.activeParameterCount:0;
  const activeParameterCount=Math.max(
   requestedActiveParameterCount,
   reportedActiveParameterCount,
   requestedParameterBounds.ok?0:(requestedParameterBounds.hasEntries?1:0)
  );
  const parameterScenarioCount=Number.isInteger(parameterSensitivity.testedScenarioCount)?
   parameterSensitivity.testedScenarioCount:0;
  const plannedParameterScenarioCount=Number.isInteger(parameterSensitivity.scenarioCount)?
   parameterSensitivity.scenarioCount:0;
  const parameterEvidenceStatusComplete=[
   'stable-across-joint-endpoint-combinations',
   'stable-across-pairwise-endpoint-scenarios'
  ].includes(parameterSensitivity.status);
  const initialPoseEvidence=result.initialPoseSensitivity;
  const poseScenarioCount=initialPoseEvidence?.ok===true&&Number.isInteger(initialPoseEvidence.scenarioCount)?
   initialPoseEvidence.scenarioCount:0;
  const jointCoverageRequired=activeParameterCount>0&&poseBoundsActive;
  const jointPoseScenarioCount=17;
  const completedParameterScenarios=Array.isArray(parameterSensitivity.completedScenarios)?
   parameterSensitivity.completedScenarios:[];
  const parameterScenarioEvidence=activeParameterCount>0?
   validateParameterScenarioEvidence(
    parameterSensitivity,options.vehicleParameterBounds,options.params
   ):
   {ok:false,reason:'no-active-parameters'};
  const parameterScenariosComplete=parameterScenarioEvidence.ok&&
   parameterScenarioCount>0&&plannedParameterScenarioCount===parameterScenarioCount&&
   parameterEvidenceStatusComplete;
  const geometryScenarios=[{name:'номинальная геометрия',kind:'nominal',parameterValues:{}},
   ...completedParameterScenarios.map(scenario=>({
    name:scenario.name||'параметрический сценарий',
    kind:scenario.kind||'parameter-scenario',
    parameterValues:scenario.parameterValues
   }))
  ];
  const routeEntries=[];
  const routeCoverage=[];
  const jointRecommendationEvidenceByRoute=new Map();
  const addRouteEntry=(candidate,states,selected,key)=>{
   if(!Array.isArray(states)||states.length<2)return null;
   const existing=routeEntries.find(entry=>entry.states===states||
    (candidate&&entry.candidate&&candidate.index!==undefined&&candidate.index===entry.candidate.index));
   if(existing){
    if(selected){existing.selected=true;existing.key=key||existing.key;}
    if(candidate)existing.candidate=candidate;
    return existing;
   }
   const entry={candidate,states,selected:!!selected,key:key||'candidate-'+routeEntries.length};
   routeEntries.push(entry);
   return entry;
  };
  const jointRouteSourceKeys=result.reason==='uncertainty-sensitive-start'?
   ['conservativeCandidateRoutes']:['candidateRoutes'];
  for(const key of jointRouteSourceKeys){
   if(Array.isArray(result[key])){
    result[key].forEach((candidate,index)=>{
     if(!candidate||candidate.initialPoseSensitivity?.ok!==true)return;
     addRouteEntry(candidate,candidate.states,
      result.ok&&key==='candidateRoutes'&&
       (candidate.index===result.selectedCandidate||candidate.states===result.states),
      key+'-'+(candidate.index??index));
    });
   }
  }
  let selectedRouteEntry=routeEntries.find(entry=>entry.selected)||null;
  if(result.ok&&Array.isArray(result.states)&&result.states.length>=2&&!selectedRouteEntry){
   selectedRouteEntry=addRouteEntry(null,result.states,true,'selected-route');
  }
  const maxJointUncertaintyReplayStates=options.maxJointUncertaintyReplayStates??
   options.maxCandidatePoseReplayStates??150000;
  const validJointReplayBudget=Number.isInteger(maxJointUncertaintyReplayStates)&&
   maxJointUncertaintyReplayStates>=1&&maxJointUncertaintyReplayStates<=1000000;
  const plannedCrossProductScenarioCount=geometryScenarios.length*jointPoseScenarioCount;
  let estimatedJointReplayStates=routeEntries.reduce((sum,entry)=>
   sum+entry.states.length*plannedCrossProductScenarioCount,0);
  const baseJointCoverage={
   activeParameterCount,parameterScenarioCount,plannedParameterScenarioCount,poseScenarioCount,
   parameterScenarioEvidenceStatus:parameterScenarioEvidence.ok?'complete':'incomplete',
   parameterScenarioEvidenceReason:parameterScenarioEvidence.reason||null,
   geometryScenarioCount:jointCoverageRequired&&parameterScenariosComplete?geometryScenarios.length:0,
   poseScenarioCountPerGeometry:jointPoseScenarioCount,
   plannedCrossProductScenarioCount:jointCoverageRequired&&parameterScenariosComplete?
    plannedCrossProductScenarioCount:0,
   crossProductScenarioCount:0,completedCrossProductScenarioCount:0,
   completedGeometryScenarioCount:0,
   estimatedReplayStates:estimatedJointReplayStates,
   maxJointUncertaintyReplayStates,
   routeCount:routeEntries.length,
   model:'fixed-control-rk4-replay',
   fixedControlReplay:true,
   replanningIncluded:false,
   continuousBoundVerified:false,
   kinematicParameterUncertaintyIncluded:false,
   coverage:parameterSensitivity.coverage||'not-reported',
   interiorCoverage:parameterSensitivity.interiorCoverage||'not-reported'
  };
  const makeJointNotEvaluated=(reason,note)=>({
   ...baseJointCoverage,status:'not-evaluated',evaluated:false,passed:false,reason,note
  });
  const finiteMinimum=(values)=>{
   const finite=values.filter(Number.isFinite);
   return finite.length?Math.min(...finite):null;
  };
  const runJointReplayForRoute=(entry)=>{
   if(!jointCoverageRequired){
    return {
     ...baseJointCoverage,status:'not-applicable',evaluated:false,passed:null,
     note:'Совместная проверка не требуется: активные границы геометрии и исходной позы одновременно не заданы.'
    };
   }
   if(!parameterScenariosComplete){
    return makeJointNotEvaluated('parameter-scenarios-incomplete',
     'Совместная проверка не выполнена: плановое и завершённое число геометрических сценариев не совпадает либо полнота параметрических доказательств не подтверждена.');
   }
   if(!entry||!Array.isArray(entry.states)||entry.states.length<2){
    return makeJointNotEvaluated('selected-route-unavailable',
     'Совместная проверка не выполнена: нет фиксированной последовательности управления для повторного интегрирования.');
   }
   const poseEvidence=entry.candidate?.initialPoseSensitivity||
    (entry.selected?initialPoseEvidence:null);
   const poseEvidenceComplete=!!poseEvidence&&(
    poseEvidence.scenariosEvaluated===jointPoseScenarioCount||
    (Array.isArray(poseEvidence.scenarioResults)&&poseEvidence.scenarioResults.length===jointPoseScenarioCount)
   );
   if(!poseEvidenceComplete){
    return makeJointNotEvaluated('initial-pose-screen-incomplete',
     'Совместная проверка не выполнена: исходная поза не имеет 17 завершённых сценариев для этой траектории.');
   }
   if(!validJointReplayBudget||estimatedJointReplayStates>maxJointUncertaintyReplayStates){
    return makeJointNotEvaluated('joint-replay-budget-exceeded',
     'Совместная проверка не выполнена: оценка '+estimatedJointReplayStates+
      ' повторных состояний превышает лимит '+maxJointUncertaintyReplayStates+
      ' или лимит задан некорректно. Используйте более короткую траекторию/меньше альтернатив; не уменьшайте допуски.');
   }
   const geometryResults=[];
   const recommendationScenarioResults=[];
   const clearanceValues=[],bodyClearanceValues=[],wheelClearanceValues=[];
   let completedCrossProductScenarioCount=0;
   let completedGeometryScenarioCount=0;
   let clearanceFailures=0,goalFailures=0,wheelClearanceIncompleteScenarios=0;
   let maximumArticulationDegrees=0,limitingScenario=null;
   let fullyEvaluated=true,allPassed=true;
   for(const geometryScenario of geometryScenarios){
    const scenarioParams={
     ...poseParams,
     ...geometryScenario.parameterValues
    };
    const screen=self.TruckVisionPlanner.analyzeInitialPoseUncertainty(
     entry.states,poseObstacles,scenarioParams,poseBounds,integrate,poseOptions
    );
    const evaluatedCount=Number.isInteger(screen?.scenariosEvaluated)?
     screen.scenariosEvaluated:
     (Array.isArray(screen?.scenarioResults)?screen.scenarioResults.length:0);
    completedCrossProductScenarioCount+=evaluatedCount;
    const complete=evaluatedCount===jointPoseScenarioCount&&
     screen?.scenarioCount===jointPoseScenarioCount&&
     Array.isArray(screen.scenarioResults)&&screen.scenarioResults.length===jointPoseScenarioCount;
    if(!complete){
     fullyEvaluated=false;
     allPassed=false;
     geometryResults.push({
      name:geometryScenario.name,kind:geometryScenario.kind,
      parameterValues:geometryScenario.parameterValues,
      status:screen?.status||'not-assessed',
      evaluatedScenarioCount:evaluatedCount,
      passed:false,reason:screen?.reason||'incomplete-pose-replay'
     });
     break;
    }
    completedGeometryScenarioCount++;
    recommendationScenarioResults.push({
     name:geometryScenario.name,
     kind:geometryScenario.kind,
     scenarioResults:screen.scenarioResults
    });
    if(screen.ok!==true)allPassed=false;
    clearanceFailures+=Number(screen.clearanceFailures)||0;
    goalFailures+=Number(screen.goalFailures)||0;
    wheelClearanceIncompleteScenarios+=Number(screen.wheelClearanceIncompleteScenarios)||0;
    if(Number.isFinite(screen.maximumArticulationDegrees)){
     maximumArticulationDegrees=Math.max(maximumArticulationDegrees,screen.maximumArticulationDegrees);
    }
    if(Number.isFinite(screen.minimumClearanceLowerBound)){
     clearanceValues.push(screen.minimumClearanceLowerBound);
     if(!limitingScenario||screen.minimumClearanceLowerBound<=Math.min(...clearanceValues)){
      limitingScenario=geometryScenario.name+'/'+(screen.limitingScenario||'pose-scenario');
     }
    }
    if(Number.isFinite(screen.minimumBodyClearanceLowerBound))bodyClearanceValues.push(screen.minimumBodyClearanceLowerBound);
    if(Number.isFinite(screen.minimumWheelClearanceLowerBound))wheelClearanceValues.push(screen.minimumWheelClearanceLowerBound);
    geometryResults.push({
     name:geometryScenario.name,kind:geometryScenario.kind,
     parameterValues:geometryScenario.parameterValues,
     status:screen.status,passed:screen.ok===true,
     evaluatedScenarioCount:evaluatedCount,
     minimumClearanceLowerBound:Number.isFinite(screen.minimumClearanceLowerBound)?screen.minimumClearanceLowerBound:null,
     minimumBodyClearanceLowerBound:Number.isFinite(screen.minimumBodyClearanceLowerBound)?screen.minimumBodyClearanceLowerBound:null,
     minimumWheelClearanceLowerBound:Number.isFinite(screen.minimumWheelClearanceLowerBound)?screen.minimumWheelClearanceLowerBound:null,
     clearanceFailures:Number(screen.clearanceFailures)||0,
     goalFailures:Number(screen.goalFailures)||0,
     wheelClearanceIncompleteScenarios:Number(screen.wheelClearanceIncompleteScenarios)||0,
     maximumArticulationDegrees:Number.isFinite(screen.maximumArticulationDegrees)?screen.maximumArticulationDegrees:null,
     limitingScenario:screen.limitingScenario||null
    });
   }
   const evaluated=fullyEvaluated&&completedGeometryScenarioCount===geometryScenarios.length;
   if(evaluated)jointRecommendationEvidenceByRoute.set(entry.key,recommendationScenarioResults);
   const passed=evaluated&&allPassed;
   const status=evaluated?
    (passed?'stable-across-sampled-joint-geometry-pose-scenarios':
     'failed-in-sampled-joint-geometry-pose-scenarios'):
    'not-evaluated';
   const note=evaluated?
    (passed?
     'Фиксированные команды маршрута повторно интегрированы для '+geometryScenarios.length+
      ' геометрических конфигураций × 17 сценариев исходной позы ('+completedCrossProductScenarioCount+
      ' сочетаний). Это конечный screening-набор, не непрерывная граница, не повторная оптимизация и не доказательство безопасности.':
     'Совместный screening завершён для '+completedCrossProductScenarioCount+
      ' сочетаний и выявил хотя бы один не пройденный сценарий. Маршрут и рекомендация не считаются подтверждёнными; проверьте минимальный зазор, угол сочленения и достижение цели.') :
    'Совместная проверка не завершена полностью; результат не подтверждён.';

   return {
    ...baseJointCoverage,status,evaluated,passed,
    completedCrossProductScenarioCount,
    crossProductScenarioCount:completedCrossProductScenarioCount,
    completedGeometryScenarioCount,
    minimumClearanceLowerBound:finiteMinimum(clearanceValues),
    minimumBodyClearanceLowerBound:finiteMinimum(bodyClearanceValues),
    minimumWheelClearanceLowerBound:finiteMinimum(wheelClearanceValues),
    clearanceFailures,goalFailures,wheelClearanceIncompleteScenarios,
    maximumArticulationDegrees,
    limitingScenario,
    scenarioResults:geometryResults,
    kinematicParameterUncertaintyIncluded:true,
    reason:evaluated?null:'joint-pose-replay-incomplete',
    note:note||'Совместная проверка не завершена; результат не подтверждён.'
   };
  };
  if(!jointCoverageRequired){
   result.jointUncertaintyCoverage={
    ...baseJointCoverage,status:'not-applicable',evaluated:false,passed:null,
    note:'Совместная проверка не требуется: активные границы геометрии и исходной позы одновременно не заданы.'
   };
   routeEntries.forEach(entry=>{
    if(entry.candidate)entry.candidate.jointUncertaintyCoverage=result.jointUncertaintyCoverage;
   });
  }else if(!parameterScenariosComplete||
    (!result.ok&&
     (!['ambiguous-start','uncertainty-sensitive-start'].includes(result.reason)||routeEntries.length===0))){
   const unavailable=makeJointNotEvaluated(
    !parameterScenariosComplete?'parameter-scenarios-incomplete':
     result.reason==='ambiguous-start'?'candidate-routes-unavailable':'base-plan-not-successful',
    !parameterScenariosComplete?
     'Совместная проверка не выполнена: плановое и завершённое число геометрических сценариев не совпадает либо полнота параметрических доказательств не подтверждена.':
     result.reason==='ambiguous-start'?
      'Совместная проверка не выполнена: нет прошедших начальную проверку фиксированных кандидатных траекторий.':
      'Совместная проверка не выполнена: основной поиск не завершился успешно.'
   );
   result.jointUncertaintyCoverage=unavailable;
   routeEntries.forEach(entry=>{if(entry.candidate)entry.candidate.jointUncertaintyCoverage=unavailable;});
  }else if(!validJointReplayBudget||estimatedJointReplayStates>maxJointUncertaintyReplayStates){
   const unavailable=makeJointNotEvaluated('joint-replay-budget-exceeded',
    'Совместная проверка не выполнена: оценка '+estimatedJointReplayStates+
     ' повторных состояний превышает лимит '+maxJointUncertaintyReplayStates+
     ' или лимит задан некорректно. Используйте более короткую траекторию/меньше альтернатив; не уменьшайте допуски.');
   result.jointUncertaintyCoverage=unavailable;
   routeEntries.forEach(entry=>{if(entry.candidate)entry.candidate.jointUncertaintyCoverage=unavailable;});
  }else{
   for(const entry of routeEntries){
    const coverage=runJointReplayForRoute(entry);
    routeCoverage.push({entry,coverage});
    if(entry.candidate)entry.candidate.jointUncertaintyCoverage=coverage;
   }
   const selectedCoverage=routeCoverage.find(item=>item.entry.selected)?.coverage;
   result.jointUncertaintyCoverage=selectedCoverage||makeJointNotEvaluated(
    result.reason==='ambiguous-start'?'ambiguous-start-has-no-selected-route':'selected-route-unavailable',
    result.reason==='ambiguous-start'?
     'Номинальный поиск нашёл несколько начальных действий и не выбрал одну траекторию. Совместные результаты доступны отдельно в каждом кандидатном маршруте.':
     'Совместная проверка не выполнена: выбранная траектория отсутствует среди проверенных кандидатов.'
   );
  }

  const jointRecommendationNotAssessed=(reason,note)=>({
   ok:false,status:'not-assessed',stable:false,recommendation:null,reason,
   geometryScenarioCount:jointCoverageRequired&&parameterScenariosComplete?geometryScenarios.length:0,
   poseScenarioCountPerGeometry:jointPoseScenarioCount,
   combinedScenarioCount:0,candidatesCompared:0,
   geometryComparisons:[],scenarioWinners:[],changedScenarios:[],ambiguousScenarios:[],
   note
  });
  if(!jointCoverageRequired){
   result.jointRecommendationSensitivity={
    ok:true,status:'not-applicable',stable:null,recommendation:null,
    geometryScenarioCount:0,poseScenarioCountPerGeometry:jointPoseScenarioCount,
    combinedScenarioCount:0,candidatesCompared:0,
    geometryComparisons:[],scenarioWinners:[],changedScenarios:[],ambiguousScenarios:[],
    note:'Сравнение первых действий по совместной геометрии и исходной позе не требуется: обе группы границ не активны одновременно.'
   };
  }else{
   const candidateRouteCoverage=routeCoverage.filter(item=>item.entry.candidate);
   const expectedCandidateCount=routeEntries.filter(entry=>entry.candidate).length;
   const allCandidateScreensComplete=expectedCandidateCount>0&&
    candidateRouteCoverage.length===expectedCandidateCount&&
    candidateRouteCoverage.every(item=>item.coverage?.evaluated===true&&
     Array.isArray(jointRecommendationEvidenceByRoute.get(item.entry.key))&&
     jointRecommendationEvidenceByRoute.get(item.entry.key).length===geometryScenarios.length);
   if(!result.ok||!allCandidateScreensComplete){
    result.jointRecommendationSensitivity=jointRecommendationNotAssessed(
     !result.ok?'base-plan-not-successful':'candidate-joint-evidence-incomplete',
     'Устойчивость первого действия не оценена: для всех найденных кандидатов отсутствует полный набор совместных сценариев геометрии и исходной позы.'
    );
   }else{
    const geometryComparisons=[];
    const comparisonResults=[];
    let comparisonFailure=null;
    for(let geometryIndex=0;geometryIndex<geometryScenarios.length;geometryIndex++){
     const candidates=candidateRouteCoverage.map(item=>{
      const evidence=jointRecommendationEvidenceByRoute.get(item.entry.key)?.[geometryIndex];
      if(!evidence||!Array.isArray(evidence.scenarioResults)||evidence.scenarioResults.length!==jointPoseScenarioCount)return null;
      return {
       ...item.entry.candidate,
       initialPoseSensitivity:{
        ...(item.entry.candidate.initialPoseSensitivity||{}),
        scenarioResults:evidence.scenarioResults
       }
      };
     });
     if(candidates.some(candidate=>!candidate)){
      comparisonFailure={reason:'joint-recommendation-scenario-evidence-incomplete'};
      break;
     }
     let comparison;
     try{
      comparison=self.TruckVisionPlanner.compareCandidateRecommendationAcrossPoseScenarios(
       candidates,{
        costTolerance:options.costTolerance??0.25,
        firstTurnDistanceTolerance:options.firstTurnDistanceTolerance??0.25
       }
      );
     }catch(error){
      comparisonFailure={
       reason:'joint-recommendation-comparison-error',
       error:error&&error.message?error.message:String(error)
      };
      break;
     }
     if(!comparison||!Array.isArray(comparison.scenarioWinners)||
        (comparison.ok===true&&comparison.scenarioWinners.length!==jointPoseScenarioCount)){
      comparisonFailure={reason:'joint-recommendation-comparison-invalid'};
      break;
     }
     comparisonResults.push(comparison);
     geometryComparisons.push({
      geometryScenario:geometryScenarios[geometryIndex].name,
      geometryKind:geometryScenarios[geometryIndex].kind,
      status:comparison.status||'not-assessed',
      ok:comparison.ok===true,
      candidatesCompared:comparison.candidatesCompared||0,
      scenarioWinnerCount:comparison.scenarioWinners.length,
      changedScenarioCount:Array.isArray(comparison.changedScenarios)?comparison.changedScenarios.length:0,
      ambiguousScenarioCount:Array.isArray(comparison.ambiguousScenarios)?comparison.ambiguousScenarios.length:0
     });
     if(comparison.ok!==true&&comparison.status!=='no-feasible-candidate-in-pose-scenario'){
      comparisonFailure={reason:comparison.reason||'joint-recommendation-comparison-not-assessed'};
      break;
     }
    }
    if(comparisonFailure){
     result.jointRecommendationSensitivity=jointRecommendationNotAssessed(
      comparisonFailure.reason,
      'Сравнение первых действий по совместным сценариям не завершено. '+(comparisonFailure.error||'Недостаточно подтверждённых данных для ранжирования.')
     );
    }else{
     const comparisons=comparisonResults;
     const noFeasible=comparisons.find(item=>item.status==='no-feasible-candidate-in-pose-scenario');
     const invalidComparison=comparisons.find(item=>item.ok!==true&&item.status!=='no-feasible-candidate-in-pose-scenario');
     const scenarioWinners=[];
     const changedScenarios=[];
     const ambiguousScenarios=[];
     const nominalAction=comparisons[0]?.scenarioWinners?.[0]?.action||null;
     const firstTurnDistanceTolerance=options.firstTurnDistanceTolerance??0.25;
     const sameAction=(a,b)=>{
      if(!a||!b)return a===b;
      const fields=['initialGear','firstTurn','steeringWheelDirection','firstTurnGear','tractorYawDirection','firstTurnAfterGearChange'];
      if(fields.some(field=>(a[field]??null)!==(b[field]??null)))return false;
      const da=Number.isFinite(a.firstTurnDistance)?a.firstTurnDistance:null;
      const db=Number.isFinite(b.firstTurnDistance)?b.firstTurnDistance:null;
      return da===null||db===null?da===db:Math.abs(da-db)<=firstTurnDistanceTolerance+1e-9;
     };
     for(let geometryIndex=0;geometryIndex<comparisons.length;geometryIndex++){
      const comparison=comparisons[geometryIndex];
      const geometryName=geometryScenarios[geometryIndex].name;
      for(let poseIndex=0;poseIndex<(comparison.scenarioWinners||[]).length;poseIndex++){
       const winner=comparison.scenarioWinners[poseIndex];
       const record={geometryScenario:geometryName,...winner};
       scenarioWinners.push(record);
       if(nominalAction&&!sameAction(nominalAction,winner.action)){
        changedScenarios.push({
         geometryScenario:geometryName,scenario:winner.scenario,
         nominalAction,scenarioAction:winner.action,
         nominalCandidateIndex:comparisons[0]?.scenarioWinners?.[0]?.candidateIndex??null,
         scenarioCandidateIndex:winner.candidateIndex
        });
       }
      }
      for(const item of comparison.ambiguousScenarios||[]){
       ambiguousScenarios.push({geometryScenario:geometryName,...item});
      }
     }
     if(result.reason!=='ambiguous-start'&&result.recommendation&&nominalAction&&
        !sameAction(nominalAction,result.recommendation)){
      changedScenarios.unshift({
       geometryScenario:geometryScenarios[0].name,scenario:'nominal',
       nominalAction:result.recommendation,scenarioAction:nominalAction,
       reason:'joint-nominal-winner-differs-from-selected-route'
      });
     }
     const base={
      geometryScenarioCount:geometryScenarios.length,
      poseScenarioCountPerGeometry:jointPoseScenarioCount,
      combinedScenarioCount:scenarioWinners.length,
      plannedCombinedScenarioCount:geometryScenarios.length*jointPoseScenarioCount,
      candidatesCompared:candidateRouteCoverage.length,
      geometryComparisons,scenarioWinners,changedScenarios,ambiguousScenarios,
      nominalAction,
      replanningIncluded:false,
      continuousBoundVerified:false,
      note:'Первые действия сравниваются среди ограниченного набора найденных фиксированных кандидатов в каждой конечной геометрической конфигурации × 17 сценариев исходной позы. Это не повторная оптимизация и не непрерывная гарантия.'
     };
     if(noFeasible){
      result.jointRecommendationSensitivity={
       ...base,ok:false,status:'no-feasible-candidate-in-joint-scenario',
       stable:false,recommendation:null,
       reason:'no-feasible-candidate-in-joint-scenario',
       note:'В одном из совместных сценариев нет кандидата, одновременно прошедшего зазор и достижение цели. Автоматическая рекомендация блокируется. '+base.note
      };
     }else if(invalidComparison){
      result.jointRecommendationSensitivity=jointRecommendationNotAssessed(
       invalidComparison.reason||'joint-recommendation-comparison-invalid',
       'Сравнение первых действий по совместным сценариям не подтверждено: '+base.note
      );
     }else if(ambiguousScenarios.length){
      result.jointRecommendationSensitivity={
       ...base,ok:true,status:'ambiguous',stable:false,recommendation:null,
       reason:'joint-recommendation-ambiguous',
       note:'В одном или нескольких совместных сценариях близкие по эвристическому баллу кандидаты имеют разные первые действия. Однозначная рекомендация не выдаётся. '+base.note
      };
     }else if(changedScenarios.length){
      result.jointRecommendationSensitivity={
       ...base,ok:true,status:'changed',stable:false,recommendation:null,
       reason:'joint-recommendation-changed',
       note:'Лучшее первое действие меняется между совместными сценариями геометрии и исходной позы либо отличается от номинально выбранного маршрута. Однозначная рекомендация не выдаётся. '+base.note
      };
     }else if(candidateRouteCoverage.length<2||
       comparisons.some(item=>item.status==='single-candidate-unverified')){
      result.jointRecommendationSensitivity={
       ...base,ok:true,status:'single-candidate-unverified',stable:null,recommendation:null,
       reason:'single-candidate-unverified',
       note:'Совместные сценарии пройдены только для одного фиксированного кандидата; сравнение стороны и направления с альтернативами не подтверждено. '+base.note
      };
     }else{
      result.jointRecommendationSensitivity={
       ...base,ok:true,status:'stable-across-sampled-joint-geometry-pose-recommendations',
       stable:true,recommendation:nominalAction,
       reason:null,
       note:'Одно и то же первое действие выигрывает во всех завершённых совместных сценариях среди найденных фиксированных кандидатов. Это конечное эвристическое сравнение, не глобальная оптимальность и не гарантия безопасности. '+base.note
      };
     }
    }
   }
  }

  const jointReplanNotAssessed=(reason,note,extra={})=>({
   ok:false,status:'not-assessed',stable:false,recommendation:null,reason,
   model:'scenario-wise-A*-candidate-search',
   geometryScenarioCount:jointCoverageRequired&&parameterScenariosComplete?geometryScenarios.length:0,
   poseScenarioCountPerGeometry:jointPoseScenarioCount,
   plannedScenarioCount:jointCoverageRequired&&parameterScenariosComplete?
    geometryScenarios.length*jointPoseScenarioCount:0,
   completedScenarioCount:0,plannedCandidateSearches:0,
   attemptedCandidateSearches:0,completedCandidateSearches:0,
   expanded:0,maxJointReplanExpansions:null,perCandidateMaxExpansions:null,
   replanningAttempted:false,replanningIncluded:false,replanningComplete:false,
   continuousBoundVerified:false,globalOptimalityVerified:false,
   changedScenarios:[],ambiguousScenarios:[],noFeasibleScenarios:[],incompleteScenarios:[],
   scenarioResults:[],note,...extra
  });
  const runJointScenarioReplanning=()=>{
   if(!jointCoverageRequired){
    return {
     ...jointReplanNotAssessed('not-applicable',
      'Повторная оптимизация не требуется: активные границы геометрии и исходной позы не заданы одновременно.'),
     ok:true,status:'not-applicable',stable:null
    };
   }
   if(!parameterScenariosComplete){
    return jointReplanNotAssessed('parameter-scenarios-incomplete',
     'Повторная оптимизация не выполнена: плановое и завершённое число геометрических сценариев не совпадает либо полнота параметрических доказательств не подтверждена.');
   }
   if(!result.ok&&!['ambiguous-start','uncertainty-sensitive-start'].includes(result.reason)){
    return jointReplanNotAssessed('base-plan-unavailable',
     'Повторная оптимизация не выполнена: исходный поиск не завершился допустимым маршрутом или полным набором кандидатных вариантов.');
   }
   if(routeEntries.length===0){
    return jointReplanNotAssessed('candidate-routes-unavailable',
     'Повторная оптимизация не выполнена: нет базовых кандидатных траекторий с завершённой проверкой исходной позы.');
   }
   const requiredFunctions=[
    'planAlternatives','compareStartCandidates','explainStartActionComparison','goalReached','recommendStart',
    'analyzeTrajectoryClearance','articulationExposure'
   ];
   const missingFunctions=requiredFunctions.filter(name=>
    typeof self.TruckVisionPlanner[name]!=='function'
   );
   if(poseObstacles.length&&typeof self.TruckVisionPlanner.analyzeWheelTrajectoryClearance!=='function'){
    missingFunctions.push('analyzeWheelTrajectoryClearance');
   }
   if(missingFunctions.length){
    return jointReplanNotAssessed('replanning-functions-unavailable',
     'Повторная оптимизация не выполнена: отсутствуют функции '+missingFunctions.join(', ')+'.');
   }
   const poseDefinitions=[{name:'nominal',signs:[0,0,0,0]}];
   for(let mask=0;mask<16;mask++){
    poseDefinitions.push({
     name:'corner-'+String(mask+1).padStart(2,'0'),
     signs:[0,1,2,3].map(index=>(mask&(1<<index))?1:-1)
    });
   }
   const plannedScenarioCount=geometryScenarios.length*poseDefinitions.length;
   const configuredBudget=options.maxJointReplanExpansions??(
    Number.isFinite(options.maxCandidatePoseReplayStates)&&options.maxCandidatePoseReplayStates<=120000?
     750000:1500000
   );
   const validBudget=Number.isSafeInteger(configuredBudget)&&configuredBudget>=10000&&configuredBudget<=20000000;
   const requestedPerCandidate=options.alternativeMaxExpansions??options.maxExpansions??24000;
   const budgetPerCandidate=validBudget?
    Math.floor(configuredBudget/(plannedScenarioCount*5)):0;
   const perCandidateMaxExpansions=Math.min(requestedPerCandidate,budgetPerCandidate);
   if(!validBudget||!Number.isInteger(requestedPerCandidate)||requestedPerCandidate<1||
      perCandidateMaxExpansions<500){
    return jointReplanNotAssessed('joint-replan-budget-exceeded',
     'Повторная оптимизация не запущена: вычислительный бюджет не позволяет выполнить все '+
      plannedScenarioCount+' сценариев и пять вариантов первых действий в каждом. Не уменьшайте допуски; упростите сцену или задайте больший maxJointReplanExpansions.',{
       geometryScenarioCount:geometryScenarios.length,
       poseScenarioCountPerGeometry:poseDefinitions.length,
       plannedScenarioCount,
       plannedCandidateSearches:plannedScenarioCount*5,
       maxJointReplanExpansions:validBudget?configuredBudget:null,
       perCandidateMaxExpansions:Number.isFinite(perCandidateMaxExpansions)?perCandidateMaxExpansions:null
      });
   }
   const plannedExpansionBudget=plannedScenarioCount*5*perCandidateMaxExpansions;
   const normalizeAngle=value=>Math.atan2(Math.sin(value),Math.cos(value));
   const sameAction=(a,b)=>{
    if(!a||!b)return a===b;
    const fields=['initialGear','firstTurn','steeringWheelDirection','firstTurnGear','tractorYawDirection','firstTurnAfterGearChange'];
    if(fields.some(field=>(a[field]??null)!==(b[field]??null)))return false;
    const da=Number.isFinite(a.firstTurnDistance)?a.firstTurnDistance:null;
    const db=Number.isFinite(b.firstTurnDistance)?b.firstTurnDistance:null;
    return da===null||db===null?da===db:
     Math.abs(da-db)<=(options.firstTurnDistanceTolerance??0.25)+1e-9;
   };
   const scenarioResults=[],changedScenarios=[],ambiguousScenarios=[],noFeasibleScenarios=[],incompleteScenarios=[];
   let completedScenarioCount=0,attemptedCandidateSearches=0,completedCandidateSearches=0,totalExpanded=0;
   let feasibleCandidateCount=0,anySingleCandidate=false,nominalAction=null;
   let nominalComparisonStatus=null,nominalReplannedCandidate=null,stopped=false;
   const requiredGoalOptions={
    positionTolerance:options.positionTolerance,
    headingTolerance:options.headingTolerance,
    maxTerminalArticulation:options.maxTerminalArticulation
   };
   const maxArticulationDegrees=options.maxArticulationDegrees??55;
   if(!Number.isFinite(maxArticulationDegrees)||maxArticulationDegrees<=0||maxArticulationDegrees>90){
    return jointReplanNotAssessed('invalid-articulation-limit',
     'Повторная оптимизация не выполнена: порог блокировки угла сочленения должен быть положительным и не превышать 90°.');
   }
   for(let geometryIndex=0;geometryIndex<geometryScenarios.length&&!stopped;geometryIndex++){
    const geometryScenario=geometryScenarios[geometryIndex];
    const scenarioParams={...poseParams,...geometryScenario.parameterValues};
    for(let poseIndex=0;poseIndex<poseDefinitions.length;poseIndex++){
     const poseScenario=poseDefinitions[poseIndex];
     const [sx,sy,spsi,spsiT]=poseScenario.signs;
     const poseStart={
      ...options.start,
      x:options.start.x+sx*poseBounds.positionX,
      y:options.start.y+sy*poseBounds.positionY,
      psi:normalizeAngle(options.start.psi+spsi*poseBounds.tractorHeadingDeg*Math.PI/180),
      psiT:normalizeAngle(options.start.psiT+spsiT*poseBounds.trailerHeadingDeg*Math.PI/180)
     };
     const replanOptions={
      ...options,
      start:poseStart,
      params:scenarioParams,
      obstacles:poseObstacles,
      minClearance:requiredClearance,
      maxExpansions:perCandidateMaxExpansions,
      alternativeMaxExpansions:perCandidateMaxExpansions,
      integrate,
      onProgress:progress=>{
       try{
        self.postMessage({id,type:'progress',progress:{
         ...progress,phase:'joint-replan',
         jointReplanGeometryScenario:geometryScenario.name,
         jointReplanPoseScenario:poseScenario.name,
         jointReplanScenarioIndex:completedScenarioCount+1,
         jointReplanScenarioCount:plannedScenarioCount,
         expanded:totalExpanded+(Number(progress.expanded)||0),
         maxExpansions:plannedExpansionBudget
        }});
       }catch(_){}
      }
     };
     for(const key of [
      'vehicleParameterBounds','initialPoseUncertainty','maxCandidatePoseReplayStates',
      'maxJointUncertaintyReplayStates','maxJointReplanExpansions','maxArticulationDegrees','measurementUncertainty',
      'obstaclePositionUncertainty','obstacleSizeUncertainty','vehicleFootprintUncertainty',
      'gateGeometry'
     ])delete replanOptions[key];
     let planned;
     try{
      planned=self.TruckVisionPlanner.planAlternatives(replanOptions);
     }catch(error){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:'replanning-error',error:error&&error.message?error.message:String(error)
      });
      stopped=true;
      break;
     }
     const scenarioExpanded=Number.isFinite(planned?.expanded)?planned.expanded:0;
     totalExpanded+=scenarioExpanded;
     const scenarioCandidateSearches=Number(planned?.candidatesAttempted)||0;
     attemptedCandidateSearches+=scenarioCandidateSearches;
     if(planned?.reason==='search-incomplete'){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:'search-incomplete',expanded:scenarioExpanded,
       attemptedCandidateSearches:scenarioCandidateSearches,
       incompleteActions:planned.incompleteActions||[]
      });
      stopped=true;
      break;
     }
     if(scenarioCandidateSearches!==5){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:'candidate-search-count-mismatch',
       attemptedCandidateSearches:scenarioCandidateSearches,expectedCandidateSearches:5
      });
      stopped=true;
      break;
     }
     completedCandidateSearches+=scenarioCandidateSearches;
     const rawCandidates=Array.isArray(planned?.candidateRoutes)?planned.candidateRoutes:[];
     if(!rawCandidates.length){
      if(planned?.reason==='ambiguous-start'||planned?.reason==='candidate-comparison-failed'||
         planned?.reason==='invalid-input'){
       incompleteScenarios.push({
        geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
        reason:planned.reason||'candidate-routes-unavailable'
       });
       stopped=true;
       break;
      }
      completedScenarioCount++;
      noFeasibleScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:planned?.reason||'no-candidate-route'
      });
      scenarioResults.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       status:'no-feasible-candidate',feasibleCandidateCount:0,
       candidatesCompared:0,expanded:scenarioExpanded,action:null
      });
      continue;
     }
     const assessedCandidates=[];
     let scenarioIncomplete=null;
     let scenarioMinimumBodyClearance=Infinity,scenarioMinimumWheelClearance=Infinity;
     let scenarioMaximumArticulationDegrees=0;
     for(const candidate of rawCandidates){
      if(!candidate||!Array.isArray(candidate.states)||candidate.states.length<2||
         !Number.isFinite(candidate.cost)||candidate.cost<0){
       scenarioIncomplete={reason:'invalid-candidate-route-or-cost'};
       break;
      }
      let trajectoryClearance=candidate.trajectoryClearance;
      try{
       if(!trajectoryClearance){
        trajectoryClearance=self.TruckVisionPlanner.analyzeTrajectoryClearance(
         candidate.states,poseObstacles,scenarioParams
        );
       }
      }catch(error){
       scenarioIncomplete={reason:'body-clearance-analysis-failed',error:error&&error.message?error.message:String(error)};
       break;
      }
      const bodyLowerBound=trajectoryClearance?.minimumClearanceLowerBound;
      if(typeof bodyLowerBound!=='number'||Number.isNaN(bodyLowerBound)){
       scenarioIncomplete={reason:'body-clearance-bound-missing'};
       break;
      }
      if(bodyLowerBound<requiredClearance-1e-9)continue;
      let wheelLowerBound=Infinity,wheelClearance=null;
      if(poseObstacles.length){
       try{
        wheelClearance=self.TruckVisionPlanner.analyzeWheelTrajectoryClearance(
         candidate.states,poseObstacles,scenarioParams,{requireMeasuredTrackBounds:true}
        );
       }catch(error){
        scenarioIncomplete={reason:'wheel-clearance-analysis-failed',error:error&&error.message?error.message:String(error)};
        break;
       }
       if(wheelClearance?.axleSpacingUncertaintyStatus!=='complete'||
          (Number(wheelClearance?.segmentsWithoutIntermediateKinematicSamples)||0)>0||
          typeof wheelClearance?.minimumClearanceLowerBound!=='number'||
          Number.isNaN(wheelClearance.minimumClearanceLowerBound)){
        scenarioIncomplete={reason:'wheel-clearance-incomplete'};
        break;
       }
       wheelLowerBound=wheelClearance.minimumClearanceLowerBound;
       if(wheelLowerBound<requiredClearance-1e-9)continue;
      }
      const finalState=candidate.states[candidate.states.length-1];
      let reached=false;
      try{
       reached=self.TruckVisionPlanner.goalReached(finalState,options.goal,requiredGoalOptions);
      }catch(error){
       scenarioIncomplete={reason:'goal-check-failed',error:error&&error.message?error.message:String(error)};
       break;
      }
      if(!reached)continue;
      let articulation;
      try{
       articulation=self.TruckVisionPlanner.articulationExposure(candidate.states);
      }catch(error){
       scenarioIncomplete={reason:'articulation-analysis-failed',error:error&&error.message?error.message:String(error)};
       break;
      }
      if(!Number.isFinite(articulation?.maxAngleDegrees)){
       scenarioIncomplete={reason:'articulation-evidence-missing'};
       break;
      }
      if(articulation.maxAngleDegrees>=maxArticulationDegrees-1e-9)continue;
      scenarioMaximumArticulationDegrees=Math.max(scenarioMaximumArticulationDegrees,articulation.maxAngleDegrees);
      scenarioMinimumBodyClearance=Math.min(scenarioMinimumBodyClearance,bodyLowerBound);
      scenarioMinimumWheelClearance=Math.min(scenarioMinimumWheelClearance,wheelLowerBound);
      assessedCandidates.push({
       index:candidate.index??assessedCandidates.length,
       label:candidate.label||'вариант '+(assessedCandidates.length+1),
       cost:candidate.cost,
       states:candidate.states,
       metrics:candidate.metrics||null,
       recommendation:candidate.recommendation||self.TruckVisionPlanner.recommendStart(candidate.states,options),
       trajectoryClearance,
       wheelClearance,
       minimumBodyClearanceLowerBound:bodyLowerBound,
       minimumWheelClearanceLowerBound:Number.isFinite(wheelLowerBound)?wheelLowerBound:null
      });
     }
     if(scenarioIncomplete){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       ...scenarioIncomplete
      });
      stopped=true;
      break;
     }
     completedScenarioCount++;
     feasibleCandidateCount+=assessedCandidates.length;
     if(!assessedCandidates.length){
      noFeasibleScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:'no-candidate-passed-clearance-and-goal'
      });
      scenarioResults.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       status:'no-feasible-candidate',feasibleCandidateCount:0,
       candidatesCompared:rawCandidates.length,expanded:scenarioExpanded,action:null,
       minimumBodyClearanceLowerBound:null,minimumWheelClearanceLowerBound:null
      });
      continue;
     }
     let comparison;
     try{
      comparison=self.TruckVisionPlanner.compareStartCandidates(assessedCandidates,{
       costTolerance:options.costTolerance??0.25,
       firstTurnDistanceTolerance:options.firstTurnDistanceTolerance??0.25
      });
     }catch(error){
      comparison=null;
      scenarioIncomplete={reason:'candidate-comparison-failed',error:error&&error.message?error.message:String(error)};
     }
     if(scenarioIncomplete||!comparison||comparison.ok!==true){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:scenarioIncomplete?.reason||comparison?.reason||'candidate-comparison-not-assessed',
       error:scenarioIncomplete?.error||null
      });
      stopped=true;
      break;
     }
     const action=comparison.recommendation||comparison.bestCandidate?.recommendation||null;
     if(comparison.status==='ambiguous'){
      ambiguousScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       ambiguousFields:comparison.ambiguousFields||[],
       candidatesCompared:comparison.candidatesCompared||assessedCandidates.length
      });
     }else if(comparison.status==='single-candidate'){
      anySingleCandidate=true;
     }else if(!action){
      incompleteScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       reason:'scenario-recommendation-missing'
      });
      stopped=true;
      break;
     }
     if(geometryIndex===0&&poseIndex===0){
      nominalAction=action;
      nominalComparisonStatus=comparison.status||null;
      const bestIndex=comparison.bestCandidate?.index;
      const bestCandidate=Number.isInteger(bestIndex)?assessedCandidates[bestIndex]:null;
      if(bestCandidate&&comparison.status==='preferred'&&action){
       nominalReplannedCandidate={
        ...bestCandidate,
        recommendation:action,
        comparison:{
         ok:true,status:comparison.status,
         candidatesCompared:comparison.candidatesCompared||assessedCandidates.length,
         ambiguousFields:comparison.ambiguousFields||[],
         bestCandidate:comparison.bestCandidate,
         comparableAlternatives:comparison.comparableAlternatives||[]
        },
        recommendationEvidence:self.TruckVisionPlanner.explainStartActionComparison(
         assessedCandidates.map(candidate=>({
          label:candidate.label,cost:candidate.cost,
          initialGear:candidate.recommendation?.initialGear,
          firstTurn:candidate.recommendation?.firstTurn,
          steeringWheelDirection:candidate.recommendation?.steeringWheelDirection??candidate.recommendation?.firstTurn,
          firstTurnGear:candidate.recommendation?.firstTurnGear,
          tractorYawDirection:candidate.recommendation?.tractorYawDirection,
          firstTurnDistance:candidate.recommendation?.firstTurnDistance,
          scoreComponents:candidate.metrics?.components||candidate.metrics?.scoreComponents||null,
          axleScrubExposure:candidate.metrics?.axleScrubExposure||null
         })),
         bestIndex,
         {firstTurnDistanceTolerance:options.firstTurnDistanceTolerance??0.25}
        )
       };
      }
     }
     if(action&&nominalAction&&!sameAction(nominalAction,action)){
      changedScenarios.push({
       geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
       nominalAction,scenarioAction:action
      });
     }
     scenarioResults.push({
      geometryScenario:geometryScenario.name,poseScenario:poseScenario.name,
      status:comparison.status||'not-assessed',
      feasibleCandidateCount:assessedCandidates.length,
      candidatesCompared:comparison.candidatesCompared||assessedCandidates.length,
      expanded:scenarioExpanded,action,
      bestCandidateIndex:comparison.bestCandidate?.index??null,
      bestCandidateLabel:comparison.bestCandidate?.label||null,
      ambiguousFields:comparison.ambiguousFields||[],
      minimumBodyClearanceLowerBound:Number.isFinite(scenarioMinimumBodyClearance)?scenarioMinimumBodyClearance:null,
      minimumWheelClearanceLowerBound:Number.isFinite(scenarioMinimumWheelClearance)?scenarioMinimumWheelClearance:null,
      maximumArticulationDegrees:scenarioMaximumArticulationDegrees
     });
    }
   }
   const replanningComplete=!stopped&&completedScenarioCount===plannedScenarioCount&&
    incompleteScenarios.length===0;
   const originalAction=result.recommendation||
    (result.ok&&Array.isArray(result.states)?self.TruckVisionPlanner.recommendStart(result.states):null);
   if(replanningComplete&&result.ok&&originalAction&&nominalAction&&!sameAction(originalAction,nominalAction)){
    changedScenarios.unshift({
     geometryScenario:geometryScenarios[0].name,poseScenario:'nominal',
     nominalAction:originalAction,scenarioAction:nominalAction,
     reason:'replanned-nominal-action-differs-from-selected-route'
    });
   }
   let status='not-assessed',reason='joint-replan-incomplete',recommendation=null,note;
   if(incompleteScenarios.length||!replanningComplete){
    note='Повторная оптимизация не завершена для всех '+plannedScenarioCount+
     ' сочетаний геометрии и исходной позы. Сторона и направление не рекомендуются; виртуальный автопроезд заблокирован.';
   }else if(noFeasibleScenarios.length){
    status='no-feasible-candidate-in-joint-replan-scenario';
    reason=status;
    note='В одном или нескольких совместных сценариях повторный поиск не нашёл кандидат, прошедший зазор, колёсную оболочку, достижение цели и порог угла сочленения ниже '+maxArticulationDegrees+'°.';
   }else if(ambiguousScenarios.length){
    status='ambiguous';
    reason='joint-replan-ambiguous';
    note='В одном или нескольких совместных сценариях близкие по эвристическому баллу варианты имеют разные первые действия.';
   }else if(changedScenarios.length){
    status='changed';
    reason='joint-replan-action-changed';
    note='Первое действие повторно оптимизированного маршрута меняется между совместными сценариями либо отличается от номинально выбранного маршрута.';
   }else if(anySingleCandidate){
    status='single-candidate-unverified';
    reason=status;
    note='Хотя сценарии повторно рассчитаны, в одном или нескольких сценариях найден только один допустимый кандидат; сравнение альтернативных сторон не подтверждено.';
   }else{
    status='stable-across-sampled-joint-reoptimized-scenarios';
    reason=null;
    recommendation=nominalAction;
    note='Для каждого конечного сочетания геометрии и исходной позы выполнен отдельный ограниченный поиск пяти первых действий. Одно и то же действие выиграло во всех сценариях среди найденных допустимых кандидатов; это не глобальная оптимальность и не непрерывная граница.';
   }
   return {
    ok:replanningComplete&&status==='stable-across-sampled-joint-reoptimized-scenarios',
    status,stable:status==='stable-across-sampled-joint-reoptimized-scenarios',
    reason,recommendation,baselineAction:originalAction,nominalAction,
    geometryScenarioCount:geometryScenarios.length,
    poseScenarioCountPerGeometry:poseDefinitions.length,
    plannedScenarioCount,completedScenarioCount,
    plannedCandidateSearches:plannedScenarioCount*5,
    attemptedCandidateSearches,completedCandidateSearches,
    feasibleCandidateCount,expanded:totalExpanded,
    maxArticulationDegrees,
    maxJointReplanExpansions:configuredBudget,
    perCandidateMaxExpansions,
    plannedExpansionBudget,
    replanningAttempted:true,replanningIncluded:completedScenarioCount>0,
    replanningComplete,model:'scenario-wise-A*-candidate-search',
    continuousBoundVerified:false,globalOptimalityVerified:false,
    changedScenarios,ambiguousScenarios,noFeasibleScenarios,incompleteScenarios,
    scenarioResults,nominalReplannedCandidate,
    note:note+' Бюджет ограничивает число расширений; неполный поиск не трактуется как отсутствие маршрута.'
   };
  };
  result.jointReplanSensitivity=runJointScenarioReplanning();
  const nominalReplannedCandidate=result.jointReplanSensitivity?.nominalReplannedCandidate||null;
  const nominalReplannedCandidateAvailable=!!nominalReplannedCandidate&&
   Array.isArray(nominalReplannedCandidate.states)&&nominalReplannedCandidate.states.length>=2;
  if(result.jointReplanSensitivity&&Object.prototype.hasOwnProperty.call(result.jointReplanSensitivity,'nominalReplannedCandidate')){
   delete result.jointReplanSensitivity.nominalReplannedCandidate;
  }
  if(result.jointReplanSensitivity?.status==='stable-across-sampled-joint-reoptimized-scenarios'&&
     nominalReplannedCandidateAvailable){
   const nominalPoseScreen=assessPose(nominalReplannedCandidate.states);
   const replannedCandidate={
    ...nominalReplannedCandidate,
    sourceCandidateIndex:nominalReplannedCandidate.index,
    index:0,
    initialPoseSensitivity:nominalPoseScreen,
    jointReplanSensitivity:{
     status:result.jointReplanSensitivity.status,
     stable:true,recommendation:result.jointReplanSensitivity.recommendation,
     note:result.jointReplanSensitivity.note
    }
   };
   const replannedComparison={
    ...nominalReplannedCandidate.comparison,
    bestCandidate:{
     ...nominalReplannedCandidate.comparison.bestCandidate,
     sourceIndex:replannedCandidate.sourceCandidateIndex??null,
     index:0
    }
   };
   estimatedJointReplayStates+=replannedCandidate.states.length*plannedCrossProductScenarioCount;
   baseJointCoverage.estimatedReplayStates=estimatedJointReplayStates;
   baseJointCoverage.routeCount=routeEntries.length+1;
   const nominalRouteReplay=runJointReplayForRoute({
    candidate:replannedCandidate,states:replannedCandidate.states,
    selected:true,key:'joint-replanned-nominal-route'
   });
   replannedCandidate.jointUncertaintyCoverage=nominalRouteReplay;
   const replaySummary={
    status:nominalRouteReplay.status||'not-evaluated',
    evaluated:nominalRouteReplay.evaluated===true,
    passed:nominalRouteReplay.passed===true,
    completedCrossProductScenarioCount:nominalRouteReplay.completedCrossProductScenarioCount||0,
    plannedCrossProductScenarioCount,
    minimumClearanceLowerBound:nominalRouteReplay.minimumClearanceLowerBound??null,
    minimumBodyClearanceLowerBound:nominalRouteReplay.minimumBodyClearanceLowerBound??null,
    minimumWheelClearanceLowerBound:nominalRouteReplay.minimumWheelClearanceLowerBound??null,
    maximumArticulationDegrees:nominalRouteReplay.maximumArticulationDegrees??null
   };
   result.jointReplanSensitivity.nominalRouteReplay=replaySummary;
   if(nominalPoseScreen.ok===true&&nominalRouteReplay.evaluated===true&&nominalRouteReplay.passed===true){
    const fixedCandidateSensitivity=result.jointRecommendationSensitivity||null;
    result.fixedCandidateJointRecommendationSensitivity=fixedCandidateSensitivity;
    result.jointRecommendationSensitivity={
     ok:true,status:'stable-across-sampled-joint-geometry-pose-recommendations',
     stable:true,recommendation:nominalReplannedCandidate.recommendation,
     geometryScenarioCount:geometryScenarios.length,
     poseScenarioCountPerGeometry:jointPoseScenarioCount,
     combinedScenarioCount:result.jointReplanSensitivity.completedScenarioCount||0,
     candidatesCompared:nominalReplannedCandidate.comparison?.candidatesCompared||0,
     geometryComparisons:[],scenarioWinners:[],changedScenarios:[],ambiguousScenarios:[],
     note:'После отдельной повторной оптимизации каждого совместного сценария одно и то же первое действие осталось предпочтительным. Фиксированный номинальный маршрут ниже отдельно повторно интегрирован во всех сочетаниях геометрии и исходной позы. Предыдущее сравнение фиксированных кандидатов сохранено отдельно; результат остаётся конечным эвристическим screening, не глобальным оптимумом и не доказательством безопасности.'
    };
    result.recommendationPoseSensitivity={
     ok:true,status:'joint-replanned',stable:true,
     recommendation:nominalReplannedCandidate.recommendation,
     note:'Номинальная переоптимизированная траектория отдельно проверена как фиксированная последовательность управления.'
    };
    result.states=replannedCandidate.states;
    result.ok=true;
    delete result.reason;
    result.recommendation=nominalReplannedCandidate.recommendation;
    result.recommendationComparison=replannedComparison;
    result.recommendationEvidence=nominalReplannedCandidate.recommendationEvidence||null;
    result.initialPoseSensitivity=nominalPoseScreen;
    result.jointUncertaintyCoverage=nominalRouteReplay;
    result.trajectoryClearance=nominalReplannedCandidate.trajectoryClearance||null;
    result.minimumClearanceLowerBound=nominalRouteReplay.minimumClearanceLowerBound??null;
    result.sweptClearanceDetail=nominalReplannedCandidate.trajectoryClearance?.limitingDetail||null;
    result.length=replannedCandidate.states.slice(1).reduce((sum,state,index)=>{
     const previous=replannedCandidate.states[index];
     const step=Number(state.stepDistance);
     return sum+(Number.isFinite(step)&&step>=0?step:Math.hypot(state.x-previous.x,state.y-previous.y));
    },0);
    result.candidatesFound=replannedComparison.candidatesCompared||0;
    result.candidatesAttempted=5;
    result.selectedCandidate=0;
    result.fixedCandidateRoutes=Array.isArray(result.candidateRoutes)?result.candidateRoutes.slice():[];
    result.fixedConservativeCandidateRoutes=Array.isArray(result.conservativeCandidateRoutes)?
     result.conservativeCandidateRoutes.slice():[];
    result.candidateRoutes=[replannedCandidate];
    result.conservativeCandidateRoutes=[];
    result.jointReplannedRoute={
     integrated:true,source:'nominal-geometry-nominal-pose-replan',
     sourceCandidateIndex:replannedCandidate.sourceCandidateIndex,
     stateCount:replannedCandidate.states.length,
     cost:replannedCandidate.cost,
     recommendation:replannedCandidate.recommendation,
     fixedReplay:replaySummary
    };
    result.jointReplanSensitivity.note+=' Номинальная переоптимизированная траектория повторно интегрирована как фиксированная последовательность во всех совместных сценариях и прошла проверку.';
   }else{
    result.jointUncertaintyCoverage=nominalRouteReplay;
    result.jointReplannedRoute={
     integrated:false,source:'nominal-geometry-nominal-pose-replan',
     stateCount:replannedCandidate.states.length,
     cost:replannedCandidate.cost,
     recommendation:replannedCandidate.recommendation,
     fixedReplay:replaySummary,
     reason:nominalPoseScreen.ok!==true?'nominal-initial-pose-screen-failed':
      'nominal-replanned-route-fixed-replay-not-passed'
    };
    result.jointReplanSensitivity.note+=' Номинальная переоптимизированная траектория не выбрана: её фиксированное повторное воспроизведение по всем совместным сценариям не прошло проверку (оценено: '+(nominalRouteReplay.evaluated===true?'да':'нет')+'; пройдено: '+(nominalRouteReplay.passed===true?'да':'нет')+'; статус: '+(nominalRouteReplay.status||'не оценено')+'). Первое действие может оставаться устойчивым среди повторно найденных кандидатов, но эта конкретная последовательность не подтверждена.';
   }
  }
  if(result.jointReplanSensitivity?.status==='stable-across-sampled-joint-reoptimized-scenarios'&&
     !nominalReplannedCandidateAvailable){
   result.jointReplanSensitivity.ok=false;
   result.jointReplanSensitivity.status='not-assessed';
   result.jointReplanSensitivity.stable=false;
   result.jointReplanSensitivity.reason='nominal-replanned-route-unavailable';
   result.jointReplanSensitivity.recommendation=null;
   result.jointReplanSensitivity.note+=' Номинальный кандидат повторной оптимизации отсутствует или не содержит полноценной последовательности состояний; маршрут и рекомендация не подтверждены.';
  }
  const jointReplanSummary={
   status:result.jointReplanSensitivity?.status||'not-assessed',
   stable:result.jointReplanSensitivity?.stable===true,
   reason:result.jointReplanSensitivity?.reason||null,
   recommendation:result.jointReplanSensitivity?.recommendation||null,
   note:result.jointReplanSensitivity?.note||'Повторная оптимизация совместных сценариев не подтверждена.'
  };
  for(const key of ['candidateRoutes','conservativeCandidateRoutes','fixedCandidateRoutes','fixedConservativeCandidateRoutes']){
   if(Array.isArray(result[key])){
    result[key]=result[key].map(candidate=>candidate?{
     ...candidate,jointReplanSensitivity:jointReplanSummary
    }:candidate);
   }
  }

  if(result.jointUncertaintyCoverage&&typeof result.jointUncertaintyCoverage==='object'){
   result.jointUncertaintyCoverage.recommendationStability=result.jointRecommendationSensitivity;
  }
  for(const key of ['candidateRoutes','fixedCandidateRoutes','fixedConservativeCandidateRoutes']){
   if(Array.isArray(result[key])){
    const jointRecommendationSummary={
    status:result.jointRecommendationSensitivity?.status||'not-assessed',
    stable:result.jointRecommendationSensitivity?.stable??false,
    reason:result.jointRecommendationSensitivity?.reason||null,
    note:result.jointRecommendationSensitivity?.note||'Совместное сравнение первых действий не подтверждено.'
   };
    result[key]=result[key].map(candidate=>candidate?{
     ...candidate,jointRecommendationSensitivity:jointRecommendationSummary
    }:candidate);
   }
  }
  const poseRecommendationResolved=result.recommendationPoseSensitivity?.ok===true&&
   ['stable','single-candidate-unverified'].includes(result.recommendationPoseSensitivity.status);
  const jointRecommendationResolved=!jointCoverageRequired||
   result.jointRecommendationSensitivity?.status==='stable-across-sampled-joint-geometry-pose-recommendations';
  if(poseRecommendationResolved&&jointRecommendationResolved&&
     result.reason!=='ambiguous-start'&&result.initialPoseSensitivity?.ok===true){
   delete result.candidateRoutes;
  }
  self.postMessage({id,type:'result',result});
 }catch(error){
  self.postMessage({id,type:'error',message:error&&error.message?error.message:String(error)});
 }
});
