'use strict';
importScripts('./vehicle-physics.js?v=20261128-14','./articulated-planner.js?v=20261128-6');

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
  const activeParameterCount=Number.isInteger(parameterSensitivity.activeParameterCount)?
   parameterSensitivity.activeParameterCount:0;
  const parameterScenarioCount=Number.isInteger(parameterSensitivity.testedScenarioCount)?
   parameterSensitivity.testedScenarioCount:0;
  const initialPoseEvidence=result.initialPoseSensitivity;
  const poseScenarioCount=initialPoseEvidence?.ok===true&&Number.isInteger(initialPoseEvidence.scenarioCount)?
   initialPoseEvidence.scenarioCount:0;
  const jointCoverageRequired=activeParameterCount>0&&poseBoundsActive;
  const jointPoseScenarioCount=17;
  const completedParameterScenarios=Array.isArray(parameterSensitivity.completedScenarios)?
   parameterSensitivity.completedScenarios:[];
  const parameterScenariosComplete=activeParameterCount>0&&parameterScenarioCount>0&&
   completedParameterScenarios.length===parameterScenarioCount&&
   completedParameterScenarios.every(scenario=>scenario&&
    scenario.parameterValues&&typeof scenario.parameterValues==='object'&&
    !Array.isArray(scenario.parameterValues)&&
    Object.values(scenario.parameterValues).every(Number.isFinite));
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
  if(Array.isArray(result.candidateRoutes)){
   result.candidateRoutes.forEach((candidate,index)=>{
    if(!candidate||candidate.initialPoseSensitivity?.ok!==true)return;
    addRouteEntry(candidate,candidate.states,
     candidate.index===result.selectedCandidate||candidate.states===result.states,
     'candidate-'+(candidate.index??index));
   });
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
  const estimatedJointReplayStates=routeEntries.reduce((sum,entry)=>
   sum+entry.states.length*plannedCrossProductScenarioCount,0);
  const baseJointCoverage={
   activeParameterCount,parameterScenarioCount,poseScenarioCount,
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
     'Совместная проверка не выполнена: набор завершённых геометрических сценариев неполон или не согласуется с testedScenarioCount.');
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
    (!result.ok&&(result.reason!=='ambiguous-start'||routeEntries.length===0))){
   const unavailable=makeJointNotEvaluated(
    !parameterScenariosComplete?'parameter-scenarios-incomplete':
     result.reason==='ambiguous-start'?'candidate-routes-unavailable':'base-plan-not-successful',
    !parameterScenariosComplete?
     'Совместная проверка не выполнена: набор завершённых геометрических сценариев неполон.':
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
      const fields=['initialGear','firstTurn','firstTurnGear','tractorYawDirection','firstTurnAfterGearChange'];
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
  if(result.jointUncertaintyCoverage&&typeof result.jointUncertaintyCoverage==='object'){
   result.jointUncertaintyCoverage.recommendationStability=result.jointRecommendationSensitivity;
  }
  if(Array.isArray(result.candidateRoutes)){
   const jointRecommendationSummary={
    status:result.jointRecommendationSensitivity?.status||'not-assessed',
    stable:result.jointRecommendationSensitivity?.stable??false,
    reason:result.jointRecommendationSensitivity?.reason||null,
    note:result.jointRecommendationSensitivity?.note||'Совместное сравнение первых действий не подтверждено.'
   };
   result.candidateRoutes=result.candidateRoutes.map(candidate=>candidate?{
    ...candidate,jointRecommendationSensitivity:jointRecommendationSummary
   }:candidate);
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
