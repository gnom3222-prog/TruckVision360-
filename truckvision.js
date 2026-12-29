
(()=>{
'use strict';

const $=id=>document.getElementById(id);
const canvas=$('view');
const ctx=canvas.getContext('2d');
const G=9.81;
let SCALE=26;
const ARTICULATION_WARNING_DEG=45;
const ARTICULATION_STOP_DEMO_DEG=55;

// Keep advisory and virtual-playback thresholds on one inclusive classification.
// These are software policy thresholds, not vehicle/OEM articulation limits.
function classifyArticulationAngle(degrees){
 if(!Number.isFinite(degrees)||degrees<0||degrees>180){
  return {status:'unknown',warning:false,stop:false,blocked:true};
 }
 const stop=degrees>=ARTICULATION_STOP_DEMO_DEG;
 const warning=degrees>=ARTICULATION_WARNING_DEG;
 return {status:stop?'stop':warning?'warning':'normal',warning,stop,blocked:stop};
}
window.TruckVisionClassifyArticulation=classifyArticulationAngle;

// Keep the assistant's articulation severity independent of obstacle-map availability.
// Unknown and stop states are critical; an obstacle warning must never downgrade them.
function applyArticulationAdviceOverlay(message,color,degrees){
 const classification=classifyArticulationAngle(degrees);
 if(classification.status==='unknown'){
  if(!/виртуальный автопроезд заблокирован/i.test(message)){
   if(!/угол сочленения/i.test(message))message+=' Угол сочленения не определён;';
   message+=' виртуальный автопроезд заблокирован.';
  }
  return {status:'unknown',message,color:'#ff8585'};
 }
 if(classification.stop){
  if(!/виртуальный автопроезд заблокирован/i.test(message)){
   if(!/угол сочленения/i.test(message)){
    message+=' Угол сочленения достиг программного порога '+ARTICULATION_STOP_DEMO_DEG+'°;';
   }
   message+=' виртуальный автопроезд заблокирован.';
  }
  return {status:'stop',message,color:'#ff8585'};
 }
 if(classification.warning){
  if(!/угол сочленения/i.test(message)){
   message+=' Угол сочленения достиг программного порога внимания '+ARTICULATION_WARNING_DEG+
    '°; проверьте положение полуприцепа.';
  }
  return {status:'warning',message,color:color==='#83d6a8'?'#ffd18b':color};
 }
 return {status:'normal',message,color};
}
window.TruckVisionArticulationAdviceOverlay=applyArticulationAdviceOverlay;

const OPTIONAL_UNMEASURED_SUPPORT_TRACK_KEYS=new Set(['tractorFrontTrack','tractorSteeringTrack','tractorRearTrack','trailerTrack']);
let gateMeasurementProvenance=null;
const GATE_MEASUREMENT_SNAPSHOT_KEYS=[
 'gateWidth','gateWidthUncertainty','gateCenterX','gateCenterY','gateHeadingDeg',
 'gatePostWidth','gateDepth','gatePostWidthUncertainty','gateDepthUncertainty',
 'gatePositionUncertainty','gateHeadingUncertaintyDeg','gateLintelEnabled',
 'gateLintelClearHeight','gateLintelCameraHeightUncertainty','gateLintelFloorUncertainty',
 'gateLintelThickness','gateLintelThicknessUncertainty','gateLintelSpan',
 'gateLintelSpanUncertainty','gateLintelDepth','gateLintelDepthUncertainty'
];

const cfg={
 wheelbase:3.8,
 hitchOffset:0.575,
 tractorMass:8500,
 engineForce:24000,
 trailerLength:13.6,
 trailerKingpinToFront:1.5,
 trailerWidth:2.55,
 kingpinAxles:8,
 trailerAxleSpacing:1.3,
 trailerAxleSpacing12:0,
 trailerAxleSpacing23:0,
 cabOffset:2.1,
 cabFront:1.35,
 cabRear:0.9,
 cabWidth:2.25,
 tractorFrontOverhang:5.0,
 tractorRearOverhang:1.2,
 tractorBodyWidth:2.55,
 mirrorOutboard:0,
 mirrorLongitudinal:3.0,
 mirrorLength:0.8,
 tractorFrontTrack:null,
 tractorSteeringTrack:null,
 tractorRearTrack:null,
 trailerTrack:null,
 trailerAxle1Track:0,
 trailerAxle2Track:0,
 trailerAxle3Track:0,
 tractorRearTireGroupWidth:0,
 trailerTireGroupWidth:0,
 trailerAxle1TireGroupWidth:0,
 trailerAxle2TireGroupWidth:0,
 trailerAxle3TireGroupWidth:0,
 tractorRearTireCenterSpacing:0,
 trailerAxle1TireCenterSpacing:0,
 trailerAxle2TireCenterSpacing:0,
 trailerAxle3TireCenterSpacing:0,
 tireLength:0.72,
 tireWidth:0.44,
 auxiliaryEnvelopes:[],
 vehicleVerticalProfiles:{},
 roadSurface:null,
 suspensionTravel:null,
 cabMountVerticalTravel:null,
 mirrorVerticalDeflection:null,
 cabMountHorizontalMotion:null,
 mirrorHorizontalDeflection:null,
 verticalObstacles:[],
 trailerMass:30000,
 mu:0.7,
 crr:0.008,
 brakeDecel:4.5,
 maxAccel:0.8,
 gateWidth:3.5,
 gateCenterX:12,
 gateCenterY:0,
 gateHeadingDeg:90,
 gateWidthUncertainty:0,
 gatePositionUncertainty:0,
 gateHeadingUncertaintyDeg:0,
 gatePostWidth:0.25,
 gateDepth:0.6,
 gatePostWidthUncertainty:0,
 gateDepthUncertainty:0,
 gateLintelEnabled:false,
 gateLintelClearHeight:0,
 gateLintelCameraHeightUncertainty:0,
 gateLintelFloorUncertainty:0,
 gateLintelThickness:0,
 gateLintelThicknessUncertainty:0,
 gateLintelSpan:0,
 gateLintelSpanUncertainty:0,
 gateLintelDepth:0,
 gateLintelDepthUncertainty:0,
 margin:0.2,
 measurementUncertainty:0.15,
 obstaclePositionUncertainty:0.05,
 obstacleSizeUncertainty:0.02,
 vehicleFootprintUncertainty:0.03,
 initialPositionXUncertainty:0,
 initialPositionYUncertainty:0,
 initialTractorHeadingUncertaintyDeg:0,
 initialTrailerHeadingUncertaintyDeg:0,
 wheelbaseUncertainty:0,
 hitchOffsetUncertainty:0,
 kingpinAxlesUncertainty:0,
 trailerLengthUncertainty:0,
 trailerKingpinToFrontUncertainty:0,
 trailerWidthUncertainty:0,
 trailerAxleSpacingUncertainty:0,
 trailerAxleSpacing12Uncertainty:0,
 trailerAxleSpacing23Uncertainty:0,
 tractorSteeringTrackUncertainty:0,
 tractorFrontTrackUncertainty:0,
 tractorRearTrackUncertainty:0,
 trailerTrackUncertainty:0,
 trailerAxle1TrackUncertainty:0,
 trailerAxle2TrackUncertainty:0,
 trailerAxle3TrackUncertainty:0,
 tractorRearTireGroupWidthUncertainty:0,
 trailerTireGroupWidthUncertainty:0,
 trailerAxle1TireGroupWidthUncertainty:0,
 trailerAxle2TireGroupWidthUncertainty:0,
 trailerAxle3TireGroupWidthUncertainty:0,
 tractorRearTireCenterSpacingUncertainty:0,
 trailerAxle1TireCenterSpacingUncertainty:0,
 trailerAxle2TireCenterSpacingUncertainty:0,
 trailerAxle3TireCenterSpacingUncertainty:0,
 tireLengthUncertainty:0,
 tireWidthUncertainty:0,
 cabOffsetUncertainty:0,
 cabFrontUncertainty:0,
 cabRearUncertainty:0,
 cabWidthUncertainty:0,
 tractorFrontOverhangUncertainty:0,
 tractorRearOverhangUncertainty:0,
 tractorBodyWidthUncertainty:0,
 mirrorOutboardUncertainty:0,
 mirrorLongitudinalUncertainty:0,
 mirrorLengthUncertainty:0
};

let state,steer=0,targetSpeed=2,speed=0,drive=0;
let braking=false,distance=0,trace=[],showTrace=true;
let camera={x:5.5,y:0},lastTime=0;
let showObstacles=true,helperEnabled=true;
let plannedRoute=[],alternativeRoutes=[],routeGoal=null,routeAssessment=null;
let routePlayback={active:false,paused:false,index:1,stopReason:'',currentGear:null,pendingGear:null,awaitingGearConfirmation:false,confirmedGearChanges:0};
let plannerWorker=null,plannerRequestId=0,plannerReject=null,routeBuildToken=0;

// Учебный коридор: стены параллельны направлению движения (+X).
// Между внутренними гранями стен остаётся 9.3 м; паллеты стоят
// снаружи коридора и не перекрывают прямой тестовый маршрут к цели (22, 0).
const cameraObstacles=[]; // Session-local obstacles registered through the camera measurement UI.
let perceptionObstacles=[];
let perceptionFrameId=null;
let perceptionFrameTimestamp=0;
let perceptionModeActive=false;
let perceptionFrameStale=false;
let perceptionDataQualityBlocked=false,perceptionDataQualityReason='';
let perceptionCoverageSummary=null,perceptionObjectVisibilitySummary=null;
let perceptionVehiclePose=null,perceptionSceneSignature='',perceptionLastUpdateAction='none';
const obstacles=[
 {x:8.0,y:3.3,w:1.2,h:1.2,name:'Паллет A'},
 {x:16.0,y:-3.3,w:1.0,h:1.0,name:'Паллет B'},
 {x:13.0,y:5.0,w:16.0,h:0.7,name:'Стена слева'},
 {x:13.0,y:-5.0,w:16.0,h:0.7,name:'Стена справа'}
 ];

function gateGeometryForPlanner(){
 if(!$('gateEnabled')||!$('gateEnabled').checked)return null;
 const geometry={
  centerX:cfg.gateCenterX,
  centerY:cfg.gateCenterY,
  clearWidth:cfg.gateWidth,
  postWidth:cfg.gatePostWidth,
  depth:cfg.gateDepth,
  postWidthUncertainty:cfg.gatePostWidthUncertainty,
  depthUncertainty:cfg.gateDepthUncertainty,
  heading:cfg.gateHeadingDeg*Math.PI/180,
  widthUncertainty:cfg.gateWidthUncertainty,
  positionUncertainty:cfg.gatePositionUncertainty,
  headingUncertaintyDeg:cfg.gateHeadingUncertaintyDeg
 };
 if(cfg.gateLintelEnabled&&$('gateLintelEnabled')&&$('gateLintelEnabled').checked&&$('gateLintelAlignmentConfirmed')&&$('gateLintelAlignmentConfirmed').checked){
  geometry.lintel={
   clearHeight:cfg.gateLintelClearHeight,
   clearHeightUncertainty:cfg.gateLintelCameraHeightUncertainty,
   floorDatumUncertainty:cfg.gateLintelFloorUncertainty,
   thickness:cfg.gateLintelThickness,
   thicknessUncertainty:cfg.gateLintelThicknessUncertainty,
   span:cfg.gateLintelSpan,
   spanUncertainty:cfg.gateLintelSpanUncertainty,
   depth:cfg.gateLintelDepth,
   depthUncertainty:cfg.gateLintelDepthUncertainty
  };
 }
 try{
  planner.createGateObstacles(geometry);
 }catch(error){
  const status=$('gateResult');
  if(status)status.textContent='Ворота не включены в карту: '+(error&&error.message?error.message:String(error))+' Исправьте положительные допуски и повторите проверку.';
  return null;
 }
 return geometry;
}
function sceneObstacles(){
 if(perceptionFrameTimestamp&&Date.now()-perceptionFrameTimestamp>perception.MAX_AGE_MS){
  perceptionObstacles=[];perceptionFrameId=null;perceptionFrameTimestamp=0;perceptionFrameStale=true;
  perceptionDataQualityBlocked=true;perceptionDataQualityReason='Данные датчиков устарели';
 perceptionCoverageSummary=null;perceptionObjectVisibilitySummary=null;perceptionVehiclePose=null;perceptionSceneSignature='';
  updatePerceptionStatus('Данные датчиков устарели. Объекты удалены из активной карты; демонстрационная карта не подставляется. Требуется новый кадр.');
  if(typeof invalidateRouteForSettingsChange==='function')invalidateRouteForSettingsChange();
 }
 // Once a live sensor frame has been accepted, loss of freshness must never
 // silently switch the scene back to unrelated demonstration obstacles.
 const result=perceptionModeActive?[]:obstacles.map(obstacle=>({...obstacle}));
 // User-registered camera obstacles remain part of the map while live perception is active.
 result.push(...cameraObstacles.map(obstacle=>({...obstacle,polygon:obstacle.polygon.map(point=>({...point})),nominalPolygon:obstacle.nominalPolygon.map(point=>({...point})),anchor:{...obstacle.anchor},mapPoseUncertainty:{...obstacle.mapPoseUncertainty}})));
 result.push(...(cfg.verticalObstacles||[]).map(obstacle=>({...obstacle,
  polygon:Array.isArray(obstacle.polygon)?obstacle.polygon.map(point=>({...point})):undefined
 })));
 result.push(...perceptionObstacles.map(obstacle=>({...obstacle,polygon:obstacle.polygon.map(point=>({...point}))})));
 const gateGeometry=gateGeometryForPlanner();
 if(gateGeometry)result.push(...planner.createGateObstacles(gateGeometry));
 return result;
}

const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const norm=a=>Math.atan2(Math.sin(a),Math.cos(a));
const physics=window.TruckVisionPhysics;
if(!physics)throw new Error('TruckVision physics module failed to load.');
const planner=window.TruckVisionPlanner;
if(!planner)throw new Error('TruckVision articulated planner module failed to load.');
const perception=window.TruckVisionPerception;
if(!perception)throw new Error('TruckVision perception adapter failed to load.');
function updatePerceptionStatus(message){
 const el=$('perceptionStatus');
 if(el)el.textContent=message;
}
function syncSimulatorPoseFromPerception(frame){
 const q={x:frame.vehiclePose.x,y:frame.vehiclePose.y,psi:frame.vehiclePose.heading,psiT:frame.trailerPose.heading,
  steer:null,steerKnown:false};
 state=q;speed=0;drive=0;braking=false;distance=0;
 const axle=axlePoint(q);
 trace=[{...q,ax:axle.x,ay:axle.y}];
 camera={x:q.x,y:q.y};
}
function perceptionPoseFromFrame(frame){
 return {
  x:frame.vehiclePose.x,y:frame.vehiclePose.y,heading:frame.vehiclePose.heading,
  trailerHeading:frame.trailerPose.heading,
  positionUncertaintyM:frame.vehiclePose.positionUncertaintyM,
  headingUncertaintyDeg:frame.vehiclePose.headingUncertaintyDeg,
  trailerHeadingUncertaintyDeg:frame.trailerPose.headingUncertaintyDeg,
  verticalDatum:frame.vehiclePose.verticalDatum??null,
  referenceHeightM:frame.vehiclePose.referenceHeightM??null,
  referenceHeightUncertaintyM:frame.vehiclePose.referenceHeightUncertaintyM??null,
  pitchDeg:frame.vehiclePose.pitchDeg??null,rollDeg:frame.vehiclePose.rollDeg??null,
  attitudeUncertaintyDeg:frame.vehiclePose.attitudeUncertaintyDeg??null
 };
}
function perceptionScanReadinessBlocker(scanSampling){
 if(!scanSampling||scanSampling.routeBlocking!==true)return null;
 const labels={
  'scan-synchronization-missing-required-scan-plane':'не получен текущий скан одной из обязательных плоскостей',
  'scan-synchronization-required-scan-stale-or-future':'обязательный скан устарел или имеет недопустимую будущую метку времени',
  'scan-synchronization-inter-sensor-skew-exceeded':'рассогласование времени между LiDAR превышает заявленный предел',
  'scan-synchronization-inter-plane-skew-exceeded':'рассогласование между вертикальными плоскостями превышает заявленный предел',
  'lidar-multi-sensor-synchronization-not-declared':'для нескольких scan-enabled LiDAR/плоскостей не объявлена общая политика синхронизации',
  'lidar-temporal-inconsistency-or-stale-scan':'обнаружено временное несоответствие или устаревший скан LiDAR',
  'lidar-angular-sampling-incomplete':'угловая выборка LiDAR неполная',
  'lidar-cross-scan-discontinuity':'обнаружен разрыв между последовательными сканами LiDAR'
 };
 return (scanSampling.routeBlockReasons||[]).map(reason=>labels[reason]||reason).join('; ')||
  'качество текущих сканов не соответствует объявленным ограничениям';
}
function perceptionSceneSignatureFor(obstacles,summary,coverage,scanSampling){
 const objects=obstacles.map(obstacle=>({
  id:obstacle.id,source:obstacle.source,confidence:obstacle.confidence,
  polygon:obstacle.polygon,zMin:obstacle.zMin??null,zMax:obstacle.zMax??null,
  zUncertainty:obstacle.zUncertainty??null
 })).sort((a,b)=>String(a.id).localeCompare(String(b.id)));
 const sectors=(coverage.sectors||[]).map(sector=>({
  startDeg:sector.startDeg,endDeg:sector.endDeg,
  minRangeM:sector.minRangeM,maxRangeM:sector.maxRangeM,
  source:sector.source,sensorIds:[...sector.sensorIds].sort(),
  health:sector.health,occluded:sector.occluded
 })).sort((a,b)=>a.startDeg-b.startDeg||a.endDeg-b.endDeg);
 const synchronization=scanSampling&&scanSampling.scanSynchronization;
 const scanHealth=scanSampling?{
  samplingStatus:scanSampling.status,
  temporalStatus:scanSampling.temporalStatus,
  temporalIssueScanCount:scanSampling.temporalIssueScanCount||0,
  excessiveGapScanCount:scanSampling.excessiveGapScanCount||0,
  insufficientSampleScanCount:scanSampling.insufficientSampleScanCount||0,
  crossScanStatus:scanSampling.crossScanContinuity?.status||'not-assessed',
  crossScanIssueCount:scanSampling.crossScanContinuity?.issueCount||0,
  missingCurrentScanGroupCount:scanSampling.crossScanContinuity?.missingCurrentScanGroupCount||0,
  routeBlocking:scanSampling.routeBlocking===true,
  routeBlockReasons:[...(scanSampling.routeBlockReasons||[])].sort(),
  synchronization:synchronization?{
   configured:synchronization.configured===true,
   status:synchronization.status,
   missingRequiredPlaneCount:synchronization.missingRequiredPlaneCount||0,
   staleRequiredScanCount:synchronization.staleRequiredScanCount||0,
   interSensorSkewIssueCount:synchronization.interSensorSkewIssueCount||0,
   interPlaneSkewIssueCount:synchronization.interPlaneSkewIssueCount||0,
   planes:(synchronization.planes||[]).map(plane=>({
    sensorId:plane.sensorId,scanPlaneId:plane.scanPlaneId,status:plane.status,
    present:plane.status==='present'
   })).sort((a,b)=>a.sensorId.localeCompare(b.sensorId)||a.scanPlaneId.localeCompare(b.scanPlaneId))
  }:null
 }:null;
 return JSON.stringify({
  coordinateFrame:coverage.coordinateFrame,rangeReferencePoint:coverage.rangeReferencePoint||null,complete:coverage.complete,
  blindZones:coverage.blindZones,sectors,
  summary:{
   sectorCount:summary.sectorCount,
   minimumDetectionRangeM:summary.minimumDetectionRangeM,
   declaredMaximumRangeM:summary.declaredMaximumRangeM,
   sources:[...summary.sources].sort(),sensorIds:[...summary.sensorIds].sort(),
   sensorExtrinsicsDeclared:summary.sensorExtrinsicsDeclared,
   sensorExtrinsicsVerified:summary.sensorExtrinsicsVerified,
   sensorModels:summary.sensorModels,
   scanSynchronization:summary.scanSynchronization||null
  },
  scanHealth,
  objects
 });
}
function rejectPerceptionFrame(errors){
 perceptionModeActive=true;
 perceptionObstacles=[];perceptionFrameId=null;perceptionFrameTimestamp=0;perceptionFrameStale=true;
 perceptionDataQualityBlocked=true;perceptionDataQualityReason='Кадр датчиков отклонён';
 perceptionCoverageSummary=null;perceptionObjectVisibilitySummary=null;perceptionVehiclePose=null;perceptionSceneSignature='';
 perceptionLastUpdateAction='rejected-frame-route-invalidated';
 invalidateRouteForSettingsChange();
 updatePerceptionStatus('Кадр отклонён: '+errors.join(' ')+' Live-режим остаётся активным; демонстрационная карта не подставляется. Ожидается новый корректный кадр.');
 draw();
 return {ok:false,errors};
}
window.TruckVisionSetPerceptionFrame=frame=>{
 const errors=perception.validateFrame(frame);
 if(errors.length)return rejectPerceptionFrame(errors);
 let converted;
 try{converted=perception.toObstacles(frame);}
 catch(error){return rejectPerceptionFrame([error.message||'Не удалось преобразовать координаты.']);}
 const nextPose=perceptionPoseFromFrame(frame);
 const nextCoverageSummary=perception.coverageSummary(frame.coverage);
 const nextObjectVisibilitySummary=perception.assessObjectVisibility(frame);
 const nextScanSampling=nextObjectVisibilitySummary?.lidarRayEvidence?.scanSampling||null;
 const nextScanBlocker=perceptionScanReadinessBlocker(nextScanSampling);
 const nextSceneSignature=perceptionSceneSignatureFor(converted,nextCoverageSummary,frame.coverage,nextScanSampling);
 const hadFreshFrame=perceptionModeActive&&!perceptionFrameStale&&perceptionFrameTimestamp>0&&
  !!perceptionVehiclePose&&!!perceptionCoverageSummary;
 const hadRouteBeforeRefresh=Array.isArray(plannedRoute)&&plannedRoute.length>=2&&!!routeAssessment;
 const poseLocationChanged=!hadFreshFrame||
  !Object.is(perceptionVehiclePose.x,nextPose.x)||!Object.is(perceptionVehiclePose.y,nextPose.y)||
  !Object.is(perceptionVehiclePose.heading,nextPose.heading)||
  !Object.is(perceptionVehiclePose.trailerHeading,nextPose.trailerHeading);
 const poseBoundsChanged=!hadFreshFrame||
  !Object.is(perceptionVehiclePose.positionUncertaintyM,nextPose.positionUncertaintyM)||
  !Object.is(perceptionVehiclePose.headingUncertaintyDeg,nextPose.headingUncertaintyDeg)||
  !Object.is(perceptionVehiclePose.trailerHeadingUncertaintyDeg,nextPose.trailerHeadingUncertaintyDeg)||
  !Object.is(perceptionVehiclePose.verticalDatum,nextPose.verticalDatum)||
  !Object.is(perceptionVehiclePose.referenceHeightM,nextPose.referenceHeightM)||
  !Object.is(perceptionVehiclePose.referenceHeightUncertaintyM,nextPose.referenceHeightUncertaintyM)||
  !Object.is(perceptionVehiclePose.pitchDeg,nextPose.pitchDeg)||
  !Object.is(perceptionVehiclePose.rollDeg,nextPose.rollDeg)||
  !Object.is(perceptionVehiclePose.attitudeUncertaintyDeg,nextPose.attitudeUncertaintyDeg);
 const sceneChanged=!hadFreshFrame||perceptionSceneSignature!==nextSceneSignature;
 perceptionObstacles=converted;
 perceptionFrameId=frame.frameId;
 perceptionFrameTimestamp=frame.timestamp;
 perceptionModeActive=true;
 perceptionFrameStale=false;
 perceptionDataQualityBlocked=!!nextScanBlocker;
 perceptionDataQualityReason=nextScanBlocker||'';
 perceptionCoverageSummary=nextCoverageSummary;
 perceptionObjectVisibilitySummary=nextObjectVisibilitySummary;
 perceptionVehiclePose=nextPose;
 perceptionSceneSignature=nextSceneSignature;
 if(!hadFreshFrame||poseLocationChanged||poseBoundsChanged||sceneChanged)syncSimulatorPoseFromPerception(frame);
 if(!hadFreshFrame||poseLocationChanged||poseBoundsChanged||sceneChanged){
  perceptionLastUpdateAction=!hadFreshFrame?'initial-live-frame-route-invalidated':
   poseLocationChanged?'vehicle-or-trailer-pose-changed-route-invalidated':
   poseBoundsChanged?'pose-uncertainty-changed-route-invalidated':
   'coverage-or-obstacle-map-changed-route-invalidated';
  invalidateRouteForSettingsChange();
 }else{
  perceptionLastUpdateAction=hadRouteBeforeRefresh?
   'freshness-refreshed-route-preserved':'freshness-refreshed-no-route';
 }
 const coverageText=perceptionCoverageSummary?
  ' · заявлено 360° / ≥'+perceptionCoverageSummary.declaredMaximumRangeM.toFixed(1)+' м от задней оси тягача · ближняя зона от '+perceptionCoverageSummary.minimumDetectionRangeM.toFixed(2)+' м · датчиков: '+perceptionCoverageSummary.sensorModels.length+' · монтаж и FOV объявлены, калибровка и физическая видимость не подтверждены':'';
 const visibilityText=perceptionObjectVisibilitySummary&&perceptionObjectVisibilitySummary.assessedObjectCount?
  ' · горизонтальный FOV: '+perceptionObjectVisibilitySummary.possibleHorizontalFovCount+'/'+perceptionObjectVisibilitySummary.assessedObjectCount+
  ' объектов имеют геометрическое пересечение; плановые перекрытия: '+perceptionObjectVisibilitySummary.possiblePlanarOcclusionCount+
  (perceptionObjectVisibilitySummary.verticalFovAssessed?
   ' · вертикальный FOV: '+perceptionObjectVisibilitySummary.possibleVerticalFovCount+'/'+perceptionObjectVisibilitySummary.verticalFovAssessedObjectCount+
   ' объектов имеют возможное пересечение; вне заявленного вертикального FOV: '+perceptionObjectVisibilitySummary.outsideDeclaredVerticalFovCount+
   ' · возможные 3D-пересечения центрального луча: '+perceptionObjectVisibilitySummary.possible3dCenterRayOcclusionCount:
   ' · вертикальный FOV не оценён: нет общего высотного датума/измеренных высот')+' · аппаратная видимость не подтверждена':'';
 const rayEvidence=perceptionObjectVisibilitySummary&&perceptionObjectVisibilitySummary.lidarRayEvidence;
 const rayEvidenceText=!rayEvidence||rayEvidence.status==='not-assessed'?
  ' · измеренные лучи LiDAR не предоставлены; свободная площадь и маршрут не подтверждены':
  rayEvidence.status==='invalid'?
   ' · лучевые данные LiDAR отклонены: '+(rayEvidence.errors||[]).length+' ошибок; свободная площадь и маршрут не подтверждены':
   ' · лучи LiDAR: '+rayEvidence.rayCount+' (возвраты: '+rayEvidence.hitRayCount+', no-return: '+rayEvidence.noReturnRayCount+'); импульсов: '+rayEvidence.pulseCount+'; multi-return: '+rayEvidence.multiReturnPulseCount+'; оболочка пучка рассчитана по объявленной расходимости, но не подтверждена; свободная площадь не подтверждена';
 const scanSampling=rayEvidence&&rayEvidence.scanSampling;
 const scanSamplingText=!scanSampling||scanSampling.status==='not-assessed'?
  ' · угловая выборка скана LiDAR не оценена: отсутствует scanId/scanModel/scanSequenceIndex':
  ' · угловые сканы LiDAR: '+scanSampling.scanCount+'; сканов с превышенным промежутком: '+scanSampling.excessiveGapScanCount+'; недостаточно уникальных направлений: '+scanSampling.insufficientSampleScanCount+
  '; временные несоответствия: '+(scanSampling.temporalIssueScanCount||0)+' ('+(scanSampling.temporalStatus||'not-assessed')+'); временная целостность и свободная площадь не подтверждены';
 const crossScan=scanSampling&&scanSampling.crossScanContinuity;
 const crossScanText=!crossScan?' · межскановая непрерывность не оценена':
  crossScan.status==='within-declared-inter-scan-limits'?
   ' · межскановые переходы: '+crossScan.pairCount+' в пределах заявленного интервала; аппаратная непрерывность не подтверждена':
   crossScan.status==='inter-scan-discontinuity'?
    ' · межскановые несоответствия: '+crossScan.issueCount+'; пропущено по индексам: '+crossScan.missingScanCount:
    ' · межскановая непрерывность не оценена ('+crossScan.status+')';
 const scanSync=scanSampling&&scanSampling.scanSynchronization;
 const scanSyncText=!scanSync||!scanSync.configured?'':
  scanSync.status==='within-declared-synchronization-limits'?
   ' · обязательные LiDAR/слои синхронизированы в пределах заявленных допусков; аппаратная синхронизация не подтверждена':
   ' · синхронизация LiDAR/слоёв: '+scanSync.status+'; отсутствует: '+scanSync.missingRequiredPlaneCount+
   '; устарело: '+scanSync.staleRequiredScanCount+
   '; превышение рассогласования датчиков: '+scanSync.interSensorSkewIssueCount+
   '; плоскостей: '+scanSync.interPlaneSkewIssueCount+
   '; верхняя оценка рассогласования датчиков: '+(Number.isFinite(scanSync.maxInterSensorSkewUpperBoundMsObserved)?scanSync.maxInterSensorSkewUpperBoundMsObserved.toFixed(1)+' мс':'н/д')+
   '; плоскостей: '+(Number.isFinite(scanSync.maxInterPlaneSkewUpperBoundMsObserved)?scanSync.maxInterPlaneSkewUpperBoundMsObserved.toFixed(1)+' мс':'н/д')+
   '; верхняя оценка возраста: '+(Number.isFinite(scanSync.maxRequiredScanAgeMsObserved)?scanSync.maxRequiredScanAgeMsObserved.toFixed(1)+' мс':'н/д');
 const scanBlockText=nextScanBlocker?' · оценка маршрута заблокирована: '+nextScanBlocker:'';
 const streamText=perceptionLastUpdateAction==='freshness-refreshed-route-preserved'?
  ' · поток обновлён без изменения карты; прежний маршрут сохранён':
  perceptionLastUpdateAction==='freshness-refreshed-no-route'?
   ' · поток обновлён без изменения карты; маршрут ещё не построен':
   ' · поза или карта изменились; прежний маршрут аннулирован';
 updatePerceptionStatus('Датчики передали '+converted.length+' объектов · кадр '+frame.frameId+' · '+frame.objects.map(o=>o.source).filter((v,i,a)=>a.indexOf(v)===i).join(', ')+coverageText+visibilityText+rayEvidenceText+scanSamplingText+crossScanText+scanSyncText+scanBlockText+streamText);
 draw();
 return {ok:true,accepted:converted.length,frameId:perceptionFrameId,
  routePreserved:hadRouteBeforeRefresh&&perceptionLastUpdateAction==='freshness-refreshed-route-preserved',
  sceneUnchanged:!sceneChanged,updateAction:perceptionLastUpdateAction};
};
window.TruckVisionGetPerceptionCoverageDiagnostics=()=>perceptionCoverageSummary?{
 ...perceptionCoverageSummary,sources:[...perceptionCoverageSummary.sources],sensorIds:[...perceptionCoverageSummary.sensorIds],
 scanSynchronization:perceptionCoverageSummary.scanSynchronization?{
  ...perceptionCoverageSummary.scanSynchronization,
  requiredPlanes:perceptionCoverageSummary.scanSynchronization.requiredPlanes.map(plane=>({...plane}))
 }:null,
 objectVisibility:perceptionObjectVisibilitySummary?{...perceptionObjectVisibilitySummary,
  lidarRayEvidence:perceptionObjectVisibilitySummary.lidarRayEvidence?{
   ...perceptionObjectVisibilitySummary.lidarRayEvidence,
   sensorIds:[...perceptionObjectVisibilitySummary.lidarRayEvidence.sensorIds],
   errors:[...(perceptionObjectVisibilitySummary.lidarRayEvidence.errors||[])],
   scanSampling:perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling?{
    ...perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling,
    scans:(perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.scans||[]).map(scan=>({...scan,
     largestGap:scan.largestGap?{...scan.largestGap}:null,
     temporalWarnings:[...(scan.temporalWarnings||[])]
    })),
    crossScanContinuity:perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.crossScanContinuity?{
     ...perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.crossScanContinuity,
     pairs:(perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.crossScanContinuity.pairs||[]).map(pair=>({...pair,warnings:[...(pair.warnings||[])]}))
    }:null,
    scanSynchronization:perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.scanSynchronization?{
     ...perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.scanSynchronization,
     planes:(perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.scanSynchronization.planes||[]).map(plane=>({...plane})),
     pairs:(perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.scanSynchronization.pairs||[]).map(pair=>({
      ...pair,first:{...pair.first},second:{...pair.second},warnings:[...(pair.warnings||[])]
     }))
    }:null,
    routeBlockReasons:[...(perceptionObjectVisibilitySummary.lidarRayEvidence.scanSampling.routeBlockReasons||[])]
   }:null,
   rays:perceptionObjectVisibilitySummary.lidarRayEvidence.rays.map(ray=>({...ray,
    rangeIntervalM:[...ray.rangeIntervalM],
    rearAxleRangeIntervalM:[...ray.rearAxleRangeIntervalM],
    directionVehicle:{...ray.directionVehicle},
    originVehicleLocal:{...ray.originVehicleLocal},
    reportedNoReturnCenterlineEnd:ray.reportedNoReturnCenterlineEnd?{...ray.reportedNoReturnCenterlineEnd}:null,
    hitPointVehicleLocal:ray.hitPointVehicleLocal?{...ray.hitPointVehicleLocal}:null,
    beamFootprint:ray.beamFootprint?{...ray.beamFootprint}:null
   }))
  }:null,
  objects:perceptionObjectVisibilitySummary.objects.map(item=>({...item,
  candidateSensorIds:[...item.candidateSensorIds],
  sensorsWithPossibleHorizontalFov:[...item.sensorsWithPossibleHorizontalFov],
  centerWithinHorizontalFov:[...item.centerWithinHorizontalFov],
  potentialPlanarOccluders:[...item.potentialPlanarOccluders],
  potential3dCenterRayOccluders:[...item.potential3dCenterRayOccluders],
  unknownHeightPlanarOccluders:[...item.unknownHeightPlanarOccluders],
  sensorResults:(item.sensorResults||[]).map(result=>({...result,
   potentialPlanarOccluders:[...result.potentialPlanarOccluders],
   potential3dCenterRayOccluders:[...result.potential3dCenterRayOccluders],
   unknownHeightPlanarOccluders:[...result.unknownHeightPlanarOccluders],
   verticalFov:{...result.verticalFov,verticalAngleRangeDeg:result.verticalFov.verticalAngleRangeDeg?[...result.verticalFov.verticalAngleRangeDeg]:undefined}
  }))
 }))}:null,
 sensorModels:perceptionCoverageSummary.sensorModels.map(model=>({
  ...model,extrinsics:{...model.extrinsics,position:{...model.extrinsics.position},orientation:{...model.extrinsics.orientation}},
  fieldOfView:{...model.fieldOfView},beamModel:model.beamModel?{...model.beamModel}:null,calibration:{...model.calibration}
 })),
 route:routeAssessment?.perceptionRouteCoverage||null,
 stream:{lastUpdateAction:perceptionLastUpdateAction,frameFresh:!perceptionFrameStale&&!!perceptionFrameTimestamp}
}:null;
window.TruckVisionGetPerceptionStreamDiagnostics=()=>({
 lastUpdateAction:perceptionLastUpdateAction,frameFresh:!perceptionFrameStale&&!!perceptionFrameTimestamp,
 dataQualityBlocked:perceptionDataQualityBlocked,dataQualityReason:perceptionDataQualityReason,
 frameId:perceptionFrameId
});
window.TruckVisionGetArticulatedPoseDiagnostics=()=>({
 simulatedPose:state?{x:state.x,y:state.y,tractorHeading:state.psi,trailerHeading:state.psiT}:null,
 perceptionReferencePose:perceptionVehiclePose?{...perceptionVehiclePose}:null,
 frameFresh:!perceptionFrameStale&&!!perceptionFrameTimestamp,
 dataQualityBlocked:perceptionDataQualityBlocked,dataQualityReason:perceptionDataQualityReason
});
window.TruckVisionClearPerceptionFrame=()=>{
 perceptionObstacles=[];perceptionFrameId=null;perceptionFrameTimestamp=0;
 perceptionFrameStale=perceptionModeActive;
 perceptionDataQualityBlocked=perceptionModeActive;
 perceptionDataQualityReason=perceptionModeActive?'Кадр датчиков очищен':'';
 perceptionCoverageSummary=null;perceptionObjectVisibilitySummary=null;perceptionVehiclePose=null;perceptionSceneSignature='';
 perceptionLastUpdateAction='explicit-clear-route-invalidated';
 invalidateRouteForSettingsChange();
 updatePerceptionStatus(perceptionModeActive?
  'Кадр датчиков очищен. Live-режим остаётся активным; ожидается новый кадр, демонстрационная карта не подставляется.':
  'Нет активного кадра датчиков. Используется демонстрационная карта; для реальной сцены подключите свежий поток.');
 draw();return true;
};


function readSettings(){
 const candidate={...cfg};
 for(const key of Object.keys(candidate)){
  if(key==='gateLintelEnabled'){
   const input=$('gateLintelEnabled');
   candidate[key]=!!(input&&input.checked);
   continue;
  }
  if(['auxiliaryEnvelopes','vehicleVerticalProfiles','roadSurface','suspensionTravel','cabMountVerticalTravel','mirrorVerticalDeflection','cabMountHorizontalMotion','mirrorHorizontalDeflection','verticalObstacles'].includes(key)){
   const input=$(key);
   if(input){
    const fallback=['roadSurface','suspensionTravel','cabMountVerticalTravel','mirrorVerticalDeflection','cabMountHorizontalMotion','mirrorHorizontalDeflection'].includes(key)?'null':key==='vehicleVerticalProfiles'?'{}':'[]';
    try{candidate[key]=JSON.parse(String(input.value||fallback));}
    catch(error){return {ok:false,changed:false,errors:[key+': введите корректный JSON.']};}
   }
   continue;
  }
  const input=$(key);
  if(input){
   if(String(input.value).trim()===''){
    if(OPTIONAL_UNMEASURED_SUPPORT_TRACK_KEYS.has(key)){
     candidate[key]=null;
     continue;
    }
    return {ok:false,changed:false,errors:[key+': поле не должно быть пустым.']};
   }
   candidate[key]=Number(input.value);
  }
 }
 const errors=physics.validateVehicleParams(candidate);
 const gateEnabled=!!($('gateEnabled')&&$('gateEnabled').checked);
 if(gateEnabled){
  const requiredGateBounds=[
   ['gateWidthUncertainty',candidate.gateWidthUncertainty,0.001,2],
   ['gatePostWidthUncertainty',candidate.gatePostWidthUncertainty,0.001,1],
   ['gateDepthUncertainty',candidate.gateDepthUncertainty,0.001,2],
   ['gatePositionUncertainty',candidate.gatePositionUncertainty,0.001,2],
   ['gateHeadingUncertaintyDeg',candidate.gateHeadingUncertaintyDeg,0.001,45]
  ];
  for(const [key,value,min,max] of requiredGateBounds){
   if(!Number.isFinite(value)||value<min||value>max){
    errors.push(key+': при включённых воротах задайте положительную границу неопределённости от '+min+' до '+max+'. Ноль означает «не задано».');
   }
  }
  if(candidate.gateLintelEnabled){
   if(!$('gateLintelAlignmentConfirmed')||!$('gateLintelAlignmentConfirmed').checked){
    errors.push('gateLintelAlignmentConfirmed: независимо подтвердите центрирование, параллельность и горизонтальность перемычки; иначе маршрут с включённой перемычкой заблокирован.');
   }
   const lintelBounds=[
    ['gateLintelCameraHeightUncertainty',candidate.gateLintelCameraHeightUncertainty,0.001,2],
    ['gateLintelFloorUncertainty',candidate.gateLintelFloorUncertainty,0.001,1],
    ['gateLintelThicknessUncertainty',candidate.gateLintelThicknessUncertainty,0.001,1],
    ['gateLintelSpanUncertainty',candidate.gateLintelSpanUncertainty,0.001,2],
    ['gateLintelDepthUncertainty',candidate.gateLintelDepthUncertainty,0.001,2]
   ];
   for(const [key,value,min,max] of lintelBounds){
    if(!Number.isFinite(value)||value<min||value>max){
     errors.push(key+': для верхней перемычки задайте положительную границу неопределённости от '+min+' до '+max+' м.');
    }
   }
  }
  try{
   const gateCandidate={
    centerX:candidate.gateCenterX,centerY:candidate.gateCenterY,
    clearWidth:candidate.gateWidth,postWidth:candidate.gatePostWidth,
    depth:candidate.gateDepth,
    postWidthUncertainty:candidate.gatePostWidthUncertainty,
    depthUncertainty:candidate.gateDepthUncertainty,
    heading:candidate.gateHeadingDeg*Math.PI/180,
    widthUncertainty:candidate.gateWidthUncertainty,
    positionUncertainty:candidate.gatePositionUncertainty,
    headingUncertaintyDeg:candidate.gateHeadingUncertaintyDeg
   };
   if(candidate.gateLintelEnabled){
    gateCandidate.lintel={
     clearHeight:candidate.gateLintelClearHeight,
     clearHeightUncertainty:candidate.gateLintelCameraHeightUncertainty,
     floorDatumUncertainty:candidate.gateLintelFloorUncertainty,
     thickness:candidate.gateLintelThickness,
     thicknessUncertainty:candidate.gateLintelThicknessUncertainty,
     span:candidate.gateLintelSpan,
     spanUncertainty:candidate.gateLintelSpanUncertainty,
     depth:candidate.gateLintelDepth,
     depthUncertainty:candidate.gateLintelDepthUncertainty
    };
   }
   planner.createGateObstacles(gateCandidate);
  }catch(error){
   errors.push('gate: '+(error&&error.message?error.message:String(error)));
  }
 }
 if(!Array.isArray(candidate.verticalObstacles)){
  errors.push('verticalObstacles: ожидается JSON-массив вертикальных препятствий.');
 }else{
  errors.push(...planner.validateObstacles(candidate.verticalObstacles));
  candidate.verticalObstacles.forEach((obstacle,index)=>{
   if(!obstacle||!Number.isFinite(obstacle.zMin)||!Number.isFinite(obstacle.zMax)){
    errors.push('verticalObstacles['+index+']: задайте измеренные zMin и zMax.');
   }
  });
 }
 const limits={
  tractorMass:[1000,50000],
  engineForce:[1000,200000],
  trailerMass:[1000,100000],
  mu:[0.05,1.5],
  crr:[0,0.1],
  brakeDecel:[0.1,12],
  maxAccel:[0.1,3],
  tractorFrontTrack:[1,3.5],
  tractorSteeringTrack:[1,3.5],
  tractorRearTrack:[1,3.5],
  trailerTrack:[1,4.5],
  trailerAxle1Track:[0,4.5],
  trailerAxle2Track:[0,4.5],
  trailerAxle3Track:[0,4.5],
  trailerAxleSpacing12:[0,5],
  trailerAxleSpacing23:[0,5],
  tractorRearTireGroupWidth:[0,1.5],
  trailerTireGroupWidth:[0,1.5],
  trailerAxle1TireGroupWidth:[0,1.5],
  trailerAxle2TireGroupWidth:[0,1.5],
  trailerAxle3TireGroupWidth:[0,1.5],
  tractorRearTireCenterSpacing:[0,1.5],
  trailerAxle1TireCenterSpacing:[0,1.5],
  trailerAxle2TireCenterSpacing:[0,1.5],
  trailerAxle3TireCenterSpacing:[0,1.5],
  tireLength:[0.2,1.5],
  tireWidth:[0.1,0.8],
  tractorFrontOverhang:[1,10],
  tractorRearOverhang:[0.2,5],
  tractorBodyWidth:[1.8,3.2],
  gateWidth:[1,20],
  gateCenterX:[-100,100],
  gateCenterY:[-100,100],
  gateHeadingDeg:[-180,180],
  gateWidthUncertainty:[0,2],
  gatePositionUncertainty:[0,2],
  gateHeadingUncertaintyDeg:[0,45],
  gatePostWidth:[0.05,2],
  gateDepth:[0.05,10],
  gatePostWidthUncertainty:[0,1],
  gateDepthUncertainty:[0,2],
  gateLintelClearHeight:[0,15],
  gateLintelCameraHeightUncertainty:[0,2],
  gateLintelFloorUncertainty:[0,1],
  gateLintelThickness:[0,2],
  gateLintelThicknessUncertainty:[0,1],
  gateLintelSpan:[0,30],
  gateLintelSpanUncertainty:[0,2],
  gateLintelDepth:[0,10],
  gateLintelDepthUncertainty:[0,2],
  margin:[0,5],
  measurementUncertainty:[0,5],
  obstaclePositionUncertainty:[0,1],
  obstacleSizeUncertainty:[0,1],
  vehicleFootprintUncertainty:[0,0.5],
  initialPositionXUncertainty:[0,2],
  initialPositionYUncertainty:[0,2],
  initialTractorHeadingUncertaintyDeg:[0,45],
  initialTrailerHeadingUncertaintyDeg:[0,45],
  wheelbaseUncertainty:[0,2],
  hitchOffsetUncertainty:[0,1],
  kingpinAxlesUncertainty:[0,5],
  trailerLengthUncertainty:[0,5],
  trailerKingpinToFrontUncertainty:[0,2],
  trailerWidthUncertainty:[0,1.5],
  trailerAxleSpacingUncertainty:[0,2],
  trailerAxleSpacing12Uncertainty:[0,2],
  trailerAxleSpacing23Uncertainty:[0,2],
  trailerAxle1TrackUncertainty:[0,1.5],
  trailerAxle2TrackUncertainty:[0,1.5],
  trailerAxle3TrackUncertainty:[0,1.5],
  tractorSteeringTrackUncertainty:[0,1.25],
  tractorFrontTrackUncertainty:[0,1.25],
  tractorRearTrackUncertainty:[0,1.25],
  trailerTrackUncertainty:[0,1.5],
  tractorRearTireGroupWidthUncertainty:[0,0.5],
  trailerTireGroupWidthUncertainty:[0,0.5],
  trailerAxle1TireGroupWidthUncertainty:[0,0.5],
  trailerAxle2TireGroupWidthUncertainty:[0,0.5],
  trailerAxle3TireGroupWidthUncertainty:[0,0.5],
  tractorRearTireCenterSpacingUncertainty:[0,0.5],
  trailerAxle1TireCenterSpacingUncertainty:[0,0.5],
  trailerAxle2TireCenterSpacingUncertainty:[0,0.5],
  trailerAxle3TireCenterSpacingUncertainty:[0,0.5],
  tireLengthUncertainty:[0,0.5],
  tireWidthUncertainty:[0,0.3],
  cabOffsetUncertainty:[0,2],
  cabFrontUncertainty:[0,1],
  cabRearUncertainty:[0,1],
  cabWidthUncertainty:[0,0.5],
  tractorFrontOverhangUncertainty:[0,2],
  tractorRearOverhangUncertainty:[0,1.5],
  tractorBodyWidthUncertainty:[0,1],
  mirrorOutboardUncertainty:[0,0.5],
  mirrorLongitudinalUncertainty:[0,1],
  mirrorLengthUncertainty:[0,0.5]
 };
 for(const [key,range] of Object.entries(limits)){
  const value=candidate[key];
  if(OPTIONAL_UNMEASURED_SUPPORT_TRACK_KEYS.has(key)&&(value===null||value===undefined))continue;
  if(!Number.isFinite(value)||value<range[0]||value>range[1]){
   errors.push(key+': допустимый диапазон '+range[0]+'–'+range[1]+'.');
  }
 }
 if(Number.isFinite(candidate.gateWidthUncertainty)&&
    candidate.gateWidthUncertainty>=candidate.gateWidth-0.05){
  errors.push('gateWidthUncertainty: консервативная ширина проёма должна оставаться больше 0,05 м.');
 }
 if(candidate.gateLintelEnabled){
  if(!$('gateLintelAlignmentConfirmed')||!$('gateLintelAlignmentConfirmed').checked){
   errors.push('gateLintelAlignmentConfirmed: подтвердите, что перемычка центрирована, параллельна линии ворот и горизонтальна; иначе эту упрощённую призму использовать нельзя.');
  }
  if(!$('gateEnabled')||!$('gateEnabled').checked){
   errors.push('gateLintelEnabled: сначала включите учёт косяков ворот на карте.');
  }else{
   try{
    planner.createGateObstacles({
     centerX:candidate.gateCenterX,centerY:candidate.gateCenterY,
     clearWidth:candidate.gateWidth,postWidth:candidate.gatePostWidth,
     depth:candidate.gateDepth,heading:candidate.gateHeadingDeg*Math.PI/180,
     widthUncertainty:candidate.gateWidthUncertainty,
     positionUncertainty:candidate.gatePositionUncertainty,
     headingUncertaintyDeg:candidate.gateHeadingUncertaintyDeg,
     lintel:{
      clearHeight:candidate.gateLintelClearHeight,
      clearHeightUncertainty:candidate.gateLintelCameraHeightUncertainty,
      floorDatumUncertainty:candidate.gateLintelFloorUncertainty,
      thickness:candidate.gateLintelThickness,
      thicknessUncertainty:candidate.gateLintelThicknessUncertainty,
      span:candidate.gateLintelSpan,
      spanUncertainty:candidate.gateLintelSpanUncertainty,
      depth:candidate.gateLintelDepth,
      depthUncertainty:candidate.gateLintelDepthUncertainty
     }
    });
   }catch(error){
    errors.push('Верхняя перемычка: '+(error&&error.message?error.message:'некорректные измерения.'));
   }
  }
 }
 const parameterUncertaintyMap=physics.VEHICLE_PARAMETER_UNCERTAINTY_MAP;
 for(const [uncertaintyKey,parameterKey] of Object.entries(parameterUncertaintyMap)){
  const uncertainty=candidate[uncertaintyKey];
  if(uncertainty===undefined||uncertainty===null)continue;
  if(!Number.isFinite(uncertainty)||uncertainty<0){
   errors.push(uncertaintyKey+': погрешность должна быть конечным неотрицательным числом.');
   continue;
  }
  if(uncertainty===0)continue;
  const fallbackOnlyParameters=new Set([
   'trailerAxleSpacing12','trailerAxleSpacing23',
   'trailerAxle1Track','trailerAxle2Track','trailerAxle3Track',
   'tractorRearTireCenterSpacing','trailerAxle1TireCenterSpacing',
   'trailerAxle2TireCenterSpacing','trailerAxle3TireCenterSpacing'
  ]);
  if(parameterKey==='trailerAxleSpacing'&&candidate.trailerAxleSpacing12>0&&candidate.trailerAxleSpacing23>0)continue;
  if(parameterKey==='trailerTrack'&&[1,2,3].every(index=>
     Number.isFinite(candidate['trailerAxle'+index+'Track'])&&candidate['trailerAxle'+index+'Track']>0
  ))continue;
  if(fallbackOnlyParameters.has(parameterKey)&&candidate[parameterKey]===0){
   errors.push(uncertaintyKey+': сначала задайте индивидуальное измеренное значение '+parameterKey+'.');
   continue;
  }
  const lower=parameterKey==='mirrorOutboard'&&candidate[parameterKey]===0?candidate[parameterKey]:candidate[parameterKey]-uncertainty;
  const upper=candidate[parameterKey]+uncertainty;
  for(const endpoint of [lower,upper]){
   const endpointErrors=physics.validateVehicleParams({...candidate,[parameterKey]:endpoint});
   endpointErrors.forEach(message=>errors.push(uncertaintyKey+': крайнее значение '+parameterKey+'='+endpoint.toFixed(3)+' м: '+message));
  }
 }
 physics.validateTireGroupWidthUncertainty(candidate).forEach(message=>errors.push(message));
 if(errors.length)return {ok:false,changed:false,errors};
 if(gateMeasurementProvenance&&gateMeasurementProvenance.status==='current'){
  const staleFields=GATE_MEASUREMENT_SNAPSHOT_KEYS.filter(key=>!Object.is(candidate[key],gateMeasurementProvenance.snapshot[key]));
  if(staleFields.length){
   gateMeasurementProvenance={...gateMeasurementProvenance,status:'stale-after-manual-edit',
    staleFields,invalidatedAt:new Date().toISOString()};
   renderGateMeasurementProvenance();
  }
 }
 const changed=Object.keys(cfg).some(key=>{
  const before=cfg[key],after=candidate[key];
  if((before&&typeof before==='object')||(after&&typeof after==='object'))return JSON.stringify(before)!==JSON.stringify(after);
  return !Object.is(before,after);
 });
 Object.assign(cfg,candidate);
 updateSteeringControlAvailability();
 return {ok:true,changed,errors:[]};
}

function vehicleParameterBoundsFromSettings(){
 return physics.vehicleParameterBoundsFromUncertainties(cfg);
}

function invalidateRouteForSettingsChange(){
 routeBuildToken++;
 cancelPlannerWorker('Параметры модели изменены; прежний расчёт отменён.');
 $('planRoute').disabled=false;
 if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: параметры модели изменились.');
 plannedRoute=[];
 alternativeRoutes=[];
 $('alternativeRouteSelect').style.display='none';
 $('alternativeRouteSelect').value='';
 routeGoal=null;
 routeAssessment=null;
 $('routeAdvice').textContent='Параметры модели изменены. Постройте маршрут заново.';
 $('difficultyAdvice').textContent='Сложность не рассчитана: прежняя оценка маршрута недействительна.';
}

function resetState(){
 state={x:0,y:0,psi:0,psiT:0,steer,steerKnown:true};
 speed=0;
 drive=0;
 braking=false;
 distance=0;
 trace=[{...state,ax:axlePoint(state).x,ay:axlePoint(state).y}];
 camera={x:5.5,y:0};
}

function hitchPoint(q){return physics.hitchPoint(q,cfg);}

function axlePoint(q){return physics.axlePoint(q,cfg);}

function derivative(q,v,delta){
 return physics.derivative(q,v,delta,cfg);
}

function rk4(q,v,delta,dt){
 return physics.rk4(q,v,delta,dt,cfg);
}

function toScreen(p){
 return{
  x:canvas.width/2+(p.x-camera.x)*SCALE,
  y:canvas.height/2+(p.y-camera.y)*SCALE
 };
}

function localPoint(origin,angle,longitudinal,lateral=0){
 return{
  x:origin.x+longitudinal*Math.cos(angle)-lateral*Math.sin(angle),
  y:origin.y+longitudinal*Math.sin(angle)+lateral*Math.cos(angle)
 };
}

function drawLine(points,color,width=2,dash=[]){
 ctx.beginPath();
 points.forEach((p,i)=>{
  const z=toScreen(p);
  if(i===0)ctx.moveTo(z.x,z.y);
  else ctx.lineTo(z.x,z.y);
 });
 ctx.strokeStyle=color;
 ctx.lineWidth=width;
 ctx.setLineDash(dash);
 ctx.stroke();
 ctx.setLineDash([]);
}

function drawPolygon(points,fill){
 const p=points.map(toScreen);
 ctx.beginPath();
 p.forEach((z,i)=>{
  if(i===0)ctx.moveTo(z.x,z.y);
  else ctx.lineTo(z.x,z.y);
 });
 ctx.closePath();
 ctx.fillStyle=fill;
 ctx.fill();
 ctx.strokeStyle='#dceaf5';
 ctx.lineWidth=2;
 ctx.stroke();
}

function drawBody(origin,angle,front,rear,width,fill){
 drawPolygon([
  localPoint(origin,angle,front,width/2),
  localPoint(origin,angle,rear,width/2),
  localPoint(origin,angle,rear,-width/2),
  localPoint(origin,angle,front,-width/2)
 ],fill);
}

function bodyCorners(origin,angle,front,rear,width){
 return[
  localPoint(origin,angle,front,width/2),
  localPoint(origin,angle,rear,width/2),
  localPoint(origin,angle,rear,-width/2),
  localPoint(origin,angle,front,-width/2)
 ];
}

function vehiclePolygons(q){return physics.vehiclePolygons(q,{...cfg,footprintUncertainty:cfg.vehicleFootprintUncertainty});}
function nominalVehiclePolygons(q){return physics.vehiclePolygons(q,{...cfg,footprintUncertainty:0});}
function vehicleCollisionParts(q,uncertainty=cfg.vehicleFootprintUncertainty,steeringAngle){
 return physics.vehicleCollisionParts(q,{...cfg,footprintUncertainty:uncertainty},steeringAngle);
}

function obstaclePolygon(o){
 if(Array.isArray(o.nominalPolygon))return o.nominalPolygon.map(point=>({x:point.x,y:point.y}));
 if(Array.isArray(o.polygon))return o.polygon.map(point=>({x:point.x,y:point.y}));
 return[
  {x:o.x-o.w/2,y:o.y-o.h/2},
  {x:o.x+o.w/2,y:o.y-o.h/2},
  {x:o.x+o.w/2,y:o.y+o.h/2},
  {x:o.x-o.w/2,y:o.y+o.h/2}
 ];
}

function polygonsIntersect(a,b){
 const axes=[];
 for(const p of [a,b]){
  for(let i=0;i<p.length;i++){
   const n=p[(i+1)%p.length];
   const c=p[i];
   const dx=n.x-c.x;
   const dy=n.y-c.y;
   const len=Math.hypot(dx,dy)||1;
   axes.push({x:-dy/len,y:dx/len});
  }
 }
 for(const axis of axes){
  const pa=a.map(p=>p.x*axis.x+p.y*axis.y);
  const pb=b.map(p=>p.x*axis.x+p.y*axis.y);
  if(Math.max(...pa)<Math.min(...pb)||
     Math.max(...pb)<Math.min(...pa))return false;
 }
 return true;
}

function pointSegmentDistance(p,a,b){
 const dx=b.x-a.x;
 const dy=b.y-a.y;
 const l2=dx*dx+dy*dy;
 const t=l2?clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/l2,0,1):0;
 return Math.hypot(p.x-(a.x+t*dx),p.y-(a.y+t*dy));
}

function polygonDistance(a,b){
 if(polygonsIntersect(a,b))return 0;
 let best=Infinity;
 for(const p of a)
  for(let i=0;i<b.length;i++)
   best=Math.min(best,pointSegmentDistance(p,b[i],b[(i+1)%b.length]));
 for(const p of b)
  for(let i=0;i<a.length;i++)
   best=Math.min(best,pointSegmentDistance(p,a[i],a[(i+1)%a.length]));
 return best;
}

function obstacleEnvelopePolygon(obstacle){
 const nominal=obstaclePolygon(obstacle);
 const expansion=Math.max(0,cfg.obstaclePositionUncertainty)+Math.max(0,cfg.obstacleSizeUncertainty)/2;
 if(obstacle.kind==='camera-obstacle'&&Array.isArray(obstacle.nominalPolygon)){
  const pose=planner.inflateObstaclePoseUncertainty(nominal,obstacle.anchor,obstacle.mapPoseUncertainty||{});
  const totalInflation=Math.max(0,obstacle.measurementInflation||0)+pose.totalInflation+Math.SQRT2*expansion;
  return planner.inflateConvexPolygon(nominal,totalInflation);
 }
 if(expansion<=0)return nominal;
 return Array.isArray(obstacle.polygon)?
  planner.inflateConvexPolygon(nominal,Math.SQRT2*expansion):
  obstaclePolygon({...obstacle,w:obstacle.w+2*expansion,h:obstacle.h+2*expansion});
}
function clearanceMeasurementReserve(){return 2*Math.max(0,cfg.measurementUncertainty);}

function assessScene(q=state){
 const activeObstacles=showObstacles?sceneObstacles():[];
 const clearanceGeometryCalibration=activeObstacles.length&&typeof physics.obstacleClearanceGeometryStatus==='function'?
  physics.obstacleClearanceGeometryStatus(cfg,[q]):
  (activeObstacles.length?{status:'diagnostic-unavailable',errors:['Проверка геометрии автопоезда недоступна.']}:{status:'not-required',errors:[]});
 let calibrationErrors=Array.isArray(clearanceGeometryCalibration.errors)?[...clearanceGeometryCalibration.errors]:['Проверка геометрии автопоезда недоступна.'];
 let nominalParts,boundedParts;
 try{
  nominalParts=vehicleCollisionParts(q,0);
  boundedParts=vehicleCollisionParts(q,cfg.vehicleFootprintUncertainty);
 }catch(error){
  calibrationErrors.push(error&&error.message?error.message:String(error));
  const perceptionDataUnavailable=perceptionModeActive&&(perceptionFrameStale||perceptionDataQualityBlocked);
  return{
   nearest:{distance:NaN,geometryLowerBound:NaN,effectiveDistance:NaN,
    name:perceptionDataUnavailable?'карта LiDAR/камер недоступна':'геометрия колёс не откалибрована',
    vehiclePart:null,bodyIndex:null,component:null},
   collision:false,collisionDetail:null,obstacleChecksEnabled:showObstacles,
   clearanceGeometryCalibration:{...clearanceGeometryCalibration,status:'incomplete',errors:calibrationErrors},
   clearanceGeometryCalibrationIncomplete:true,
   perceptionDataUnavailable,
   beta:Math.abs(norm(q.psi-q.psiT))*180/Math.PI
  };
 }
 // A partial set of retained manual objects is not a complete live map: never publish numeric clearance after live data expires.
 const perceptionDataUnavailable=perceptionModeActive&&(perceptionFrameStale||perceptionDataQualityBlocked);
 if(perceptionDataUnavailable){
  let knownCollisionDetail=null;
  if(showObstacles){
   for(const obstacle of activeObstacles){
    const nominalObstacle=obstaclePolygon(obstacle);
    for(let bodyIndex=0;bodyIndex<nominalParts.length&&!knownCollisionDetail;bodyIndex++){
     for(const component of nominalParts[bodyIndex].components){
      if(polygonDistance(component.polygon,nominalObstacle)===0){
       knownCollisionDetail={
        distance:0,geometryLowerBound:NaN,effectiveDistance:NaN,
        name:obstacle.name,vehiclePart:nominalParts[bodyIndex].vehiclePart,
        bodyIndex:nominalParts[bodyIndex].bodyIndex,component:component.name
       };
       break;
      }
     }
    }
    if(knownCollisionDetail)break;
   }
  }
  return{
   nearest:{distance:NaN,geometryLowerBound:NaN,effectiveDistance:NaN,
    name:'карта LiDAR/камер недоступна',vehiclePart:null,bodyIndex:null,component:null},
   collision:!!knownCollisionDetail,collisionDetail:knownCollisionDetail,
   obstacleChecksEnabled:showObstacles,
   clearanceGeometryCalibration:{
    ...clearanceGeometryCalibration,status:'incomplete',
    errors:[...calibrationErrors,'Свежая live-карта LiDAR/камер недоступна; числовой зазор по неполной карте не рассчитывается.']
   },
   clearanceGeometryCalibrationIncomplete:true,
   perceptionDataUnavailable:true,
   beta:Math.abs(norm(q.psi-q.psiT))*180/Math.PI
  };
 }
 const clearanceGeometryCalibrationIncomplete=activeObstacles.length>0&&calibrationErrors.length>0;
 let nearest={
  distance:Infinity,geometryLowerBound:Infinity,effectiveDistance:Infinity,
  name:'нет заданных препятствий',vehiclePart:null,bodyIndex:null,component:null
 };
 let collision=false,collisionDetail=null;

 if(showObstacles){
  for(const obstacle of activeObstacles){
   const nominalObstacle=obstaclePolygon(obstacle);
   const boundedObstacle=obstacleEnvelopePolygon(obstacle);
   for(let i=0;i<boundedParts.length;i++){
    for(let j=0;j<boundedParts[i].components.length;j++){
     const nominalComponent=nominalParts[i].components[j];
     const boundedComponent=boundedParts[i].components[j];
     const nominalDistance=polygonDistance(nominalComponent.polygon,nominalObstacle);
     const geometryLowerBound=polygonDistance(boundedComponent.polygon,boundedObstacle);
     const effectiveDistance=geometryLowerBound-clearanceMeasurementReserve();
     const detail={
      distance:nominalDistance,geometryLowerBound,effectiveDistance,
      name:obstacle.name,vehiclePart:boundedParts[i].vehiclePart,
      bodyIndex:boundedParts[i].bodyIndex,component:boundedComponent.name
     };
     if(effectiveDistance<nearest.effectiveDistance)nearest=detail;
     if(nominalDistance===0){
      collision=true;
      if(!collisionDetail)collisionDetail=detail;
     }
    }
   }
  }
 }
 return{
  nearest,collision,collisionDetail,
  obstacleChecksEnabled:showObstacles,
  clearanceGeometryCalibration:{...clearanceGeometryCalibration,errors:calibrationErrors},
  clearanceGeometryCalibrationIncomplete,
  beta:Math.abs(norm(q.psi-q.psiT))*180/Math.PI
 };
}

function updateAssistant(){
 const el=$('assistantAdvice');
 let message='';
 let color='#83d6a8';

 if(!helperEnabled){
  message='Помощник выключен. Контроль препятствий остаётся доступен только визуально.';
  color='#a9bacb';
 }else if(!showObstacles){
  message='Проверка препятствий отключена. Свободный путь не подтверждён; предупреждения по объектам неактивны. Включите препятствия перед оценкой или виртуальным проездом.';
  color='#ffd18b';
 }else{
  const a=assessScene();
  const effectiveClearance=a.nearest.effectiveDistance;
  const partText=a.nearest.vehiclePart?
   'Часть автопоезда: '+a.nearest.vehiclePart+'. '+
   (a.nearest.component?'Компонент: '+a.nearest.component+'. ':''):'';

  if(a.collision){
   const hit=a.collisionDetail||a.nearest;
   message='Стоп! Номинальные расчётные контуры '+(hit.vehiclePart||'автопоезда')+
    (hit.component?' · '+hit.component:'')+
    ' пересекаются с препятствием '+hit.name+'. Остановитесь и измените траекторию.';
   if(a.perceptionDataUnavailable)message+=' Свежая карта LiDAR/камер недоступна; числовой зазор не рассчитывается даже по отдельным известным объектам.';
   else if(a.clearanceGeometryCalibrationIncomplete)message+=' Геометрия автопоезда не откалибрована; расчёт не подтверждает фактический зазор.';
   color='#ff8585';
  }else if(a.perceptionDataUnavailable){
   message='Нет свежей карты LiDAR/камер. Числовой зазор и свободный путь не рассчитываются; отдельные вручную зарегистрированные объекты не заменяют полную карту окружающей среды.';
   const articulationStatus=classifyArticulationAngle(a.beta);
   if(articulationStatus.status==='unknown'){
    message+=' Дополнительно: угол сочленения не определён. Остановитесь и проверьте положение полуприцепа.';
   }else if(articulationStatus.stop){
    message+=' Дополнительно: большой угол сочленения '+a.beta.toFixed(0)+'°; не продолжайте резкий задний ход.';
   }else if(articulationStatus.warning){
    message+=' Дополнительно: угол сочленения '+a.beta.toFixed(0)+'° требует внимания.';
   }
   color='#ffd18b';
  }else if(a.clearanceGeometryCalibrationIncomplete){
   const trackReasons=a.clearanceGeometryCalibration.errors.slice(0,3).join(' ');
   message='Зазор до препятствий не подтверждён: геометрия автопоезда не откалибрована. '+
    trackReasons+(a.clearanceGeometryCalibration.errors.length>3?' Имеются и другие незаданные размеры или допуски.':'')+
    ' Числовое значение зазора не показывается; проверьте фактическое пространство.';
   const articulationStatus=classifyArticulationAngle(a.beta);
   if(articulationStatus.status==='unknown'){
    message+=' Дополнительно: угол сочленения не определён. Остановитесь и проверьте положение полуприцепа.';
   }else if(articulationStatus.stop){
    message+=' Дополнительно: большой угол сочленения '+a.beta.toFixed(0)+'°; не продолжайте резкий задний ход.';
   }else if(articulationStatus.warning){
    message+=' Дополнительно: угол сочленения '+a.beta.toFixed(0)+'° требует внимания.';
   }
   color='#ffd18b';
  }else if(Number.isFinite(effectiveClearance)&&effectiveClearance<=0){
   message='Заданная оболочка погрешности пересекается с контуром. '+partText+
    'Объект: '+a.nearest.name+'. Номинальный зазор '+a.nearest.distance.toFixed(2)+
    ' м; нижняя оценка после допусков '+effectiveClearance.toFixed(2)+
    ' м. Свободный проход не подтверждён; проверьте фактическое пространство.';
   color='#ff8585';
  }else if(classifyArticulationAngle(a.beta).status==='unknown'){
   message='Стоп! Угол сочленения не определён. Остановитесь и проверьте положение полуприцепа.';
   color='#ff8585';
  }else if(classifyArticulationAngle(a.beta).stop){
   message='Осторожно! Большой угол сочленения '+
    a.beta.toFixed(0)+
    ' градусов. Уменьшите угол складывания. Не продолжайте резкий задний ход.';
   color='#ffd18b';
  }else if(classifyArticulationAngle(a.beta).warning){
   message='Предупреждение: угол сочленения достиг '+a.beta.toFixed(0)+
    '°. Это программный порог внимания, а не предел устойчивости. Снизьте скорость и проверьте положение полуприцепа.';
   color='#ffd18b';
  }else if(effectiveClearance<0.45){
   message='Очень близко к объекту '+a.nearest.name+'. '+partText+
    'Геометрический зазор '+a.nearest.distance.toFixed(2)+' м; после заданного резерва неопределённости остаётся '+
    Math.max(0,effectiveClearance).toFixed(2)+' м. Остановитесь и проверьте пространство.';
   color='#ff8585';
  }else if(effectiveClearance<1.0){
   message='Внимание! Препятствие '+a.nearest.name+'. '+partText+
    'Расчётный зазор '+a.nearest.distance.toFixed(2)+
    ' м; после заданного резерва остаётся '+Math.max(0,effectiveClearance).toFixed(2)+' м. Маневрируйте медленно.';
   color='#ffd18b';
  }else if(Number.isFinite(a.nearest.distance)){
   message='В текущей позе расчётные контуры не пересекают заданные объекты. Ближайший объект: '+
    a.nearest.name+'. '+partText+'Расчётный зазор '+a.nearest.distance.toFixed(2)+
    ' м; после заданного резерва неопределённости остаётся '+
    Math.max(0,effectiveClearance).toFixed(2)+' м. Контролируйте зеркала и фактическое пространство.';
  }else{
   message='В тестовой карте нет заданных препятствий. Проверка не подтверждает свободный путь в реальном пространстве.';
   color='#ffd18b';
  }
 }

 if(helperEnabled&&showObstacles&&cfg.mirrorOutboard<=0){
  message+=' Геометрия зеркал не задана: зеркала не входят в проверку зазоров. Измерьте их вынос и настройте оболочку в параметрах.';
  if(color==='#83d6a8')color='#ffd18b';
 }
 if(helperEnabled){
  const articulationOverlay=applyArticulationAdviceOverlay(
   message,color,Math.abs(norm(state.psi-state.psiT))*180/Math.PI
  );
  message=articulationOverlay.message;
  color=articulationOverlay.color;
 }
 if(el){
  el.textContent=message;
  el.style.color=color;
 }
}
function sweptClearanceColor(pathIndex,polygons,obstaclePolygons){
 if(perceptionModeActive&&(perceptionFrameStale||perceptionDataQualityBlocked))return 'rgba(145,165,180,0.18)';
 let nearest=Infinity;
 for(const body of polygons){
  for(const obstacle of obstaclePolygons){
   nearest=Math.min(nearest,polygonDistance(body,obstacle));
  }
 }
 const reserve=2*Math.max(0,cfg.measurementUncertainty);
 if(!showObstacles)return 'rgba(125,165,205,0.28)';
 const effective=nearest-reserve;
 if(effective<0.45)return 'rgba(255,92,92,0.42)';
 if(effective<1.0)return 'rgba(255,190,82,0.38)';
 return 'rgba(52,190,160,0.34)';
}

function clearanceForVehicleParts(q=state){
 const obstacles=showObstacles?sceneObstacles():[];
 let calibration={status:'not-required',errors:[]};
 if(showObstacles&&obstacles.length){
  if(typeof physics.obstacleClearanceGeometryStatus!=='function'){
   calibration={status:'diagnostic-unavailable',errors:['Проверка геометрии автопоезда недоступна.']};
  }else{
   try{
    calibration=physics.obstacleClearanceGeometryStatus(cfg,[q]);
   }catch(error){
    calibration={status:'incomplete',errors:[error&&error.message?error.message:String(error)]};
   }
  }
 }
 const fallbackGroups=[
  {bodyIndex:0,vehiclePart:'тягач'},
  {bodyIndex:1,vehiclePart:'кабина'},
  {bodyIndex:2,vehiclePart:'полуприцеп'}
 ];
 const unavailable=(groups,reason,nameOverride)=>{
  const source=Array.isArray(groups)&&groups.length?groups:fallbackGroups;
  const errors=Array.isArray(reason)?reason.filter(Boolean):[];
  const name=nameOverride||(calibration.status==='incomplete'||calibration.status==='diagnostic-unavailable'
   ?'геометрия не откалибрована':'геометрия не рассчитана');
  return source.map((group,index)=>({
   index,
   bodyIndex:Number.isFinite(group.bodyIndex)?group.bodyIndex:index,
   distance:NaN,geometryLowerBound:NaN,effective:NaN,
   name,vehiclePart:group.vehiclePart||fallbackGroups[index]?.vehiclePart||'автопоезд',
   component:null,color:'#8795a4',
   steeringOrientationStatus:group.steeringOrientationStatus||'unavailable',
   clearanceScope:'not-calculated',
   calibrationStatus:calibration.status,
   calibrationErrors:errors
  }));
 };
 if(perceptionModeActive&&(perceptionFrameStale||perceptionDataQualityBlocked)){
  calibration={status:'live-perception-unavailable',
   errors:[perceptionFrameStale?
    'Свежая live-карта LiDAR/камер недоступна; числовой зазор не рассчитывается.':
    'Качество live-данных LiDAR/камер не подтверждено: '+(perceptionDataQualityReason||'неизвестная причина')+'; числовой зазор не рассчитывается.']};
  return unavailable(null,calibration.errors,'карта LiDAR/камер недоступна или качество данных не подтверждено');
 }
 let nominalParts,boundedParts;
 try{
  nominalParts=vehicleCollisionParts(q,0);
  boundedParts=vehicleCollisionParts(q,cfg.vehicleFootprintUncertainty);
 }catch(error){
  return unavailable(null,[...(calibration.errors||[]),error&&error.message?error.message:String(error)]);
 }
 if(showObstacles&&obstacles.length&&calibration.status!=='bounded-operator-inputs'){
  return unavailable(boundedParts,calibration.errors);
 }
 if(!obstacles.length){
  const name=showObstacles?'нет препятствий':'проверка отключена';
  return boundedParts.map((group,index)=>({
   index,bodyIndex:group.bodyIndex,
   distance:Infinity,geometryLowerBound:Infinity,effective:Infinity,
   name,vehiclePart:group.vehiclePart,component:null,color:'#8ba5b8',
   steeringOrientationStatus:group.steeringOrientationStatus,
   clearanceScope:'not-applicable',calibrationStatus:calibration.status
  }));
 }
 const obstacleEnvelopes=obstacles.map(obstacle=>({
  name:obstacle.name,
  nominalPolygon:obstaclePolygon(obstacle),
  boundedPolygon:obstacleEnvelopePolygon(obstacle)
 }));
 // This is an instantaneous nominal-pose display with footprint/obstacle
 // envelopes. Full vehicle-parameter endpoint screening belongs to route analysis.
 return boundedParts.map((group,index)=>{
  let nearest={
   distance:Infinity,geometryLowerBound:Infinity,effective:Infinity,
   name:'нет препятствий',vehiclePart:group.vehiclePart,component:null
  };
  for(const obstacle of obstacleEnvelopes){
   for(let componentIndex=0;componentIndex<group.components.length;componentIndex++){
    const nominalComponent=nominalParts[index].components[componentIndex];
    const boundedComponent=group.components[componentIndex];
    const distance=polygonDistance(nominalComponent.polygon,obstacle.nominalPolygon);
    const geometryLowerBound=polygonDistance(boundedComponent.polygon,obstacle.boundedPolygon);
    const effective=geometryLowerBound-clearanceMeasurementReserve();
    if(effective<nearest.effective){
     nearest={
      distance,geometryLowerBound,effective,name:obstacle.name,
      vehiclePart:group.vehiclePart,component:boundedComponent.name
     };
    }
   }
  }
  const color=nearest.effective<0.45?'#ff6262':nearest.effective<1?'#ffc45f':'#42d6a0';
  return{index,bodyIndex:group.bodyIndex,...nearest,color,
   steeringOrientationStatus:group.steeringOrientationStatus,
   clearanceScope:'nominal-current-pose',calibrationStatus:calibration.status};
 });
}

// Read-only diagnostics for regression tests and external inspection; it never changes simulator state.
window.TruckVisionGetClearanceDiagnostics=()=>({
 obstacleChecksEnabled:showObstacles,
 parts:clearanceForVehicleParts(state),
 scene:assessScene(state),
 verticalClearance:{
  obstacleCount:sceneObstacles().filter(obstacle=>Number.isFinite(obstacle.zMin)&&Number.isFinite(obstacle.zMax)).length,
  manualObstacleCount:(cfg.verticalObstacles||[]).length,
  configuredProfileClasses:Object.keys(cfg.vehicleVerticalProfiles||{}),
  suspensionTravelStatus:physics.suspensionTravelStatus(cfg),
  cabMountVerticalTravelConfigured:!!cfg.cabMountVerticalTravel,
  mirrorVerticalDeflectionConfigured:!!cfg.mirrorVerticalDeflection
 },
 horizontalClearance:{
  cabMountHorizontalMotionConfigured:!!cfg.cabMountHorizontalMotion,
  mirrorHorizontalDeflectionConfigured:!!cfg.mirrorHorizontalDeflection
 },
 cameraObstacles:cameraObstacles.map(obstacle=>({
  name:obstacle.name,
  measuredWidth:obstacle.measuredWidth,
  measuredDepth:obstacle.measuredDepth,
  sizeUncertainty:{sigmaWidth:obstacle.sigmaWidth,sigmaDepth:obstacle.sigmaDepth,radial2Sigma:obstacle.measurementInflation},
  mapPoseUncertainty:{positionX:obstacle.positionUncertaintyX,positionY:obstacle.positionUncertaintyY,headingDeg:obstacle.headingUncertaintyDeg},
  envelopeInflation:{position:obstacle.positionInflation,heading:obstacle.headingInflation,totalPose:obstacle.poseInflation,measurement:obstacle.measurementInflation},
  measurementProvenanceStatus:obstacle.measurementProvenance?'recorded':'not-recorded',
  measurementSampleCount:obstacle.measurementProvenance?.samples?.length||0
 })),
 uncertainty:{
  measurement:cfg.measurementUncertainty,
  obstaclePosition:cfg.obstaclePositionUncertainty,
  obstacleSize:cfg.obstacleSizeUncertainty,
  vehicleFootprint:cfg.vehicleFootprintUncertainty,
  cab:{offset:cfg.cabOffset,front:cfg.cabFront,rear:cfg.cabRear,width:cfg.cabWidth},
  mirror:{outboard:cfg.mirrorOutboard,longitudinal:cfg.mirrorLongitudinal,length:cfg.mirrorLength,enabled:cfg.mirrorOutboard>0}
 }
});

function drawSweptCorridor(path,kind){
 if(!Array.isArray(path)||path.length<2)return;
 if(kind==='planned'&&path.slice(1).some(q=>
  !q||q.steerKnown===false||!Number.isFinite(q.steer)||Math.abs(q.steer)>=Math.PI/2||
  q.gearKnown===false||(q.gear!==1&&q.gear!==-1)
 )){
  const routeAdvice=$('routeAdvice');
  if(routeAdvice)routeAdvice.textContent+=' Коридор не отрисован: управляющие данные одного из движущихся сегментов не подтверждены. Проверка зазора и виртуальный автопроезд заблокированы.';
  return;
 }
 if(kind==='planned'&&showObstacles&&sceneObstacles().length){
  const calibration=typeof physics.obstacleClearanceGeometryStatus==='function'?
   physics.obstacleClearanceGeometryStatus(cfg,path):
   {errors:['Проверка геометрии автопоезда недоступна.']};
  if(calibration.errors.length){
   const routeAdvice=$('routeAdvice');
   if(routeAdvice&&!routeAdvice.textContent.includes('Коридор не отрисован из-за неполной геометрической калибровки')){
    routeAdvice.textContent+=' Коридор не отрисован из-за неполной геометрической калибровки: '+calibration.errors.join(' ')+'. Проверка зазора и виртуальный автопроезд заблокированы.';
   }
   return;
  }
 }
 if(kind==='planned'&&perceptionModeActive&&routeAssessment?.perceptionRouteCoverage?.passed!==true){
  return; // Never draw an unverified live route as a green/amber clearance corridor.
 }
 const stride=Math.max(1,Math.ceil(path.length/240));
 const samples=[];
 for(let i=0;i<path.length;i+=stride){
  const q=path[i];
  if(q&&[q.x,q.y,q.psi,q.psiT].every(Number.isFinite))samples.push(q);
 }
 const last=path[path.length-1];
 if(last&&samples[samples.length-1]!==last&&[last.x,last.y,last.psi,last.psiT].every(Number.isFinite))samples.push(last);
 if(samples.length<2)return;
 const obstaclePolygons=showObstacles?sceneObstacles().map(obstacleEnvelopePolygon):[];
 let previous=null;
 for(const q of samples){
  let polygons;
  try{
   polygons=vehicleCollisionParts(q).flatMap(group=>group.components.map(component=>component.polygon));
  }catch(error){
   if(kind==='planned'){
    const routeAdvice=$('routeAdvice');
    if(routeAdvice)routeAdvice.textContent+=' Коридор не отрисован: '+(error&&error.message?error.message:String(error))+'. Проверка зазора не подтверждена; виртуальный автопроезд заблокирован.';
   }
   return;
  }
  const fill=sweptClearanceColor(0,polygons,obstaclePolygons);
  polygons.forEach((poly,index)=>{
   const points=poly.map(toScreen);
   ctx.beginPath();
   points.forEach((point,i)=>i?ctx.lineTo(point.x,point.y):ctx.moveTo(point.x,point.y));
   ctx.closePath();
   ctx.fillStyle=fill;
   ctx.fill();
   if(previous&&previous[index]&&previous[index].length===poly.length){
    const before=previous[index];
    for(let corner=0;corner<poly.length;corner++){
     const next=(corner+1)%poly.length;
     const quad=[before[corner],before[next],poly[next],poly[corner]].map(toScreen);
     ctx.beginPath();
     quad.forEach((point,i)=>i?ctx.lineTo(point.x,point.y):ctx.moveTo(point.x,point.y));
     ctx.closePath();
     ctx.fillStyle=fill;
     ctx.fill();
    }
   }
   ctx.beginPath();
   points.forEach((point,i)=>i?ctx.lineTo(point.x,point.y):ctx.moveTo(point.x,point.y));
   ctx.closePath();
   ctx.strokeStyle=kind==='planned'?'rgba(112,238,205,0.95)':'rgba(135,190,225,0.68)';
   ctx.lineWidth=kind==='planned'?2.4:1.6;
   ctx.stroke();
  });
  previous=polygons;
 }
 const label=toScreen(samples[Math.floor(samples.length*0.55)]);
 ctx.save();
 ctx.font='bold 12px system-ui';
 ctx.fillStyle=kind==='planned'?'#7df0c9':'#a9cde5';
 ctx.fillText(kind==='planned'?'РАСЧЁТНЫЙ КОРИДОР':'ПРОЙДЕННЫЙ ГАБАРИТ',label.x+8,label.y-18);
 ctx.restore();
}

function drawEnvelopePolygon(poly,color){
 const points=poly.map(toScreen);
 ctx.beginPath();
 points.forEach((point,index)=>index?ctx.lineTo(point.x,point.y):ctx.moveTo(point.x,point.y));
 ctx.closePath();
 ctx.strokeStyle=color;
 ctx.lineWidth=1.5;
 ctx.setLineDash([5,4]);
 ctx.stroke();
 ctx.setLineDash([]);
}

function drawObstacles(){
 if(!showObstacles)return;
 for(const o of sceneObstacles()){
  const nominal=obstaclePolygon(o);
  const expanded=obstacleEnvelopePolygon(o);
  drawEnvelopePolygon(expanded,'#ffd18b');
  const p=nominal.map(toScreen);
  ctx.beginPath();
  p.forEach((z,i)=>i?ctx.lineTo(z.x,z.y):ctx.moveTo(z.x,z.y));
  ctx.closePath();
  ctx.fillStyle=o.kind==='gate-jamb'?'#9a6635':'#8b4c43';
  ctx.fill();
  ctx.strokeStyle=o.kind==='gate-jamb'?'#ffe0a8':'#ffc0a8';
  ctx.lineWidth=2;
  ctx.stroke();
  const center=nominal.reduce((sum,point)=>({x:sum.x+point.x/nominal.length,y:sum.y+point.y/nominal.length}),{x:0,y:0});
  const label=toScreen(center);
  ctx.fillStyle='#fff';
  ctx.font='12px system-ui';
  const confidenceText=o.kind==='perception-obstacle'?' · '+Math.round(o.confidence*100)+'% · '+o.source:'';
  ctx.fillText(o.name+confidenceText,label.x+5,label.y-5);
 }
}

function routeBlocked(ix,iy){
 if(!showObstacles)return false;
 const x=ix*0.5;
 const y=iy*0.5;
 const pad=2.2;

 const point={x,y};
 return sceneObstacles().some(o=>{
  const poly=obstaclePolygon(o);
  let inside=false;
  for(let i=0,j=poly.length-1;i<poly.length;j=i++){
   const a=poly[i],b=poly[j];
   const crosses=((a.y>y)!==(b.y>y))&&
    x<(b.x-a.x)*(y-a.y)/(b.y-a.y)+a.x;
   if(crosses)inside=!inside;
  }
  if(inside)return true;
  for(let i=0;i<poly.length;i++){
   if(pointSegmentDistance(point,poly[i],poly[(i+1)%poly.length])<=pad)return true;
  }
  return false;
 });
}

function planAStar(start,goal){
 const step=0.5;
 const cell=p=>({
  x:Math.round(p.x/step),
  y:Math.round(p.y/step)
 });

 const s=cell(start);
 const g=cell(goal);
 const key=p=>p.x+','+p.y;

 const open=[{
  ...s,
  f:Math.hypot(g.x-s.x,g.y-s.y)
 }];

 const came=new Map();
 const cost=new Map([[key(s),0]]);
 const dirs=[
  [-1,-1],[-1,0],[-1,1],
  [0,-1],[0,1],
  [1,-1],[1,0],[1,1]
 ];

 let found=false;
 let loops=0;

 while(open.length&&loops++<40000){
  open.sort((a,b)=>a.f-b.f);
  const cur=open.shift();
  const ck=key(cur);

  if(cur.x===g.x&&cur.y===g.y){
   found=true;
   break;
  }

  for(const [dx,dy] of dirs){
   const n={x:cur.x+dx,y:cur.y+dy};

   // Prevent diagonal moves that squeeze through the corner of blocked cells.
   if(dx!==0&&dy!==0&&
      (routeBlocked(cur.x+dx,cur.y)||routeBlocked(cur.x,cur.y+dy)))continue;

   if(n.x< -24||n.x>120||n.y< -56||n.y>56||
      routeBlocked(n.x,n.y))continue;

   const nk=key(n);
   const ng=cost.get(ck)+(dx&&dy?Math.SQRT2:1);

   if(ng<(cost.get(nk)??Infinity)){
    cost.set(nk,ng);
    came.set(nk,ck);
    open.push({
     ...n,
     f:ng+Math.hypot(g.x-n.x,g.y-n.y)
    });
   }
  }
 }

 if(!found)return null;

 let k=key(g);
 const points=[];

 while(k){
  const [x,y]=k.split(',').map(Number);
  points.push({x:x*step,y:y*step});
  if(k===key(s))break;
  k=came.get(k);
 }

 points.reverse();

 const compact=[];

 for(let i=0;i<points.length;i++){
  if(i===0||i===points.length-1){
   compact.push(points[i]);
   continue;
  }

  const a=points[i-1];
  const b=points[i];
  const c=points[i+1];

  if(
   Math.sign(b.x-a.x)!==Math.sign(c.x-b.x)||
   Math.sign(b.y-a.y)!==Math.sign(c.y-b.y)
  )compact.push(b);
 }

 return compact;
}

function angularDistanceDegrees(a,b){
 const delta=((a-b+540)%360)-180;
 return Math.abs(delta);
}
function assessRouteRangeCoverage(path){
 const notAssessed=reason=>({
  status:'not-assessed',passed:false,reason,verifiedHardwareVisibility:false,
  sectorAware:false,continuousSweptVolumeVerified:false,
  note:'Проверка заявленных дальностей не подтверждает фактическую видимость, окклюзии, ближние слепые зоны или аппаратную полноту.'
 });
 if(!perceptionModeActive)return {
  status:'not-applicable',passed:true,verifiedHardwareVisibility:false,
  sectorAware:false,continuousSweptVolumeVerified:false,
  note:'Демонстрационный режим не предоставляет аппаратной карты покрытия.'
 };
 if(perceptionFrameStale||perceptionDataQualityBlocked||!perceptionFrameTimestamp||!perceptionCoverageSummary||!perceptionVehiclePose){
  return notAssessed(perceptionDataQualityBlocked?'live-scan-data-quality-blocked':'fresh-live-coverage-unavailable');
 }
 const reference=perceptionVehiclePose;
 const sectors=perceptionCoverageSummary.sectors;
 if(perceptionCoverageSummary.rangeReferencePoint!=='tractor-rear-axle'||
    !Array.isArray(sectors)||!sectors.length){
  return notAssessed('sector-range-reference-unavailable');
 }
 if(!Array.isArray(path)||path.length<2)return notAssessed('route-samples-unavailable');
 const start=path[0];
 if(!start||![start.x,start.y,start.psi,start.psiT].every(Number.isFinite))return notAssessed('route-start-pose-incomplete');
 const positionError=Math.hypot(start.x-reference.x,start.y-reference.y);
 const tractorHeadingError=Math.abs(norm(start.psi-reference.heading));
 const trailerHeadingError=Math.abs(norm(start.psiT-reference.trailerHeading));
 const tractorTolerance=reference.headingUncertaintyDeg*Math.PI/180+0.5*Math.PI/180;
 const trailerTolerance=reference.trailerHeadingUncertaintyDeg*Math.PI/180+0.5*Math.PI/180;
 if(positionError>reference.positionUncertaintyM+0.01||tractorHeadingError>tractorTolerance||trailerHeadingError>trailerTolerance){
  return notAssessed('route-start-does-not-match-articulated-live-pose');
 }
 const footprintExpansion=Math.max(0,cfg.vehicleFootprintUncertainty)+Math.max(0,cfg.margin)+
  Math.max(0,cfg.measurementUncertainty)+Math.max(0,cfg.obstaclePositionUncertainty)+Math.max(0,cfg.obstacleSizeUncertainty)/2;
 const samples=[];
 let maximumExtentM=0,maximumVertexStepM=0,previousPoints=null;
 try{
  for(let routeIndex=0;routeIndex<path.length;routeIndex++){
   const q=path[routeIndex];
   if(!q||![q.x,q.y,q.psi,q.psiT].every(Number.isFinite))return notAssessed('route-state-incomplete');
   if(routeIndex>0&&(q.steerKnown===false||!Number.isFinite(q.steer)||Math.abs(q.steer)>=Math.PI/2)){
    return notAssessed('moving-route-steering-unknown');
   }
   const groups=vehicleCollisionParts(q,footprintExpansion);
   const points=groups.flatMap(group=>(group.components||[]).flatMap(component=>{
    const polygon=component.polygon;
    if(!Array.isArray(polygon)||polygon.length<3)return [];
    const expanded=[];
    for(let i=0;i<polygon.length;i++){
     const a=polygon[i],b=polygon[(i+1)%polygon.length];
     if(!a||!b||![a.x,a.y,b.x,b.y].every(Number.isFinite))return [];
     expanded.push({x:a.x,y:a.y});
     expanded.push({x:(a.x+b.x)/2,y:(a.y+b.y)/2});
    }
    return expanded;
   }));
   if(!points.length||points.some(point=>!point||![point.x,point.y].every(Number.isFinite))){
    return notAssessed('vehicle-swept-envelope-unavailable');
   }
   for(const point of points)maximumExtentM=Math.max(maximumExtentM,Math.hypot(point.x-reference.x,point.y-reference.y));
   if(previousPoints){
    if(previousPoints.length!==points.length)return notAssessed('route-footprint-topology-changed');
    for(let i=0;i<points.length;i++)maximumVertexStepM=Math.max(maximumVertexStepM,
     Math.hypot(points[i].x-previousPoints[i].x,points[i].y-previousPoints[i].y));
   }
   samples.push(points);
   previousPoints=points;
  }
 }catch(error){
  return notAssessed('route-footprint-error: '+(error&&error.message?error.message:String(error)));
 }
 if(maximumVertexStepM>1.0)return notAssessed('route-sampling-too-coarse');
 const headingUncertaintyDeg=Math.max(reference.headingUncertaintyDeg,reference.trailerHeadingUncertaintyDeg);
 const headingReserveM=2*maximumExtentM*Math.sin(headingUncertaintyDeg*Math.PI/360);
 const cos=Math.cos(reference.heading),sin=Math.sin(reference.heading);
 const requiredBySector=sectors.map(()=>0);
 let maximumRequiredRangeM=0,maximumAngularMarginDeg=0,pointSampleCount=0;
 let uncoveredPoint=null;
 for(let sampleIndex=0;sampleIndex<samples.length;sampleIndex++){
  for(const point of samples[sampleIndex]){
   const dx=point.x-reference.x,dy=point.y-reference.y;
   const localX=dx*cos+dy*sin;
   const localY=-dx*sin+dy*cos;
   const distance=Math.hypot(localX,localY);
   let bearingDeg=(Math.atan2(localY,localX)*180/Math.PI+360)%360;
   if(bearingDeg>=360-1e-9)bearingDeg=0;
   const originAngularUncertaintyDeg=distance<=reference.positionUncertaintyM+1e-9?180:
    Math.asin(Math.min(1,reference.positionUncertaintyM/distance))*180/Math.PI;
   const stepAngularUncertaintyDeg=distance<=maximumVertexStepM+1e-9?90:
    Math.atan2(maximumVertexStepM,Math.max(distance-reference.positionUncertaintyM,1e-6))*180/Math.PI;
   const angularMarginDeg=Math.min(180,headingUncertaintyDeg+originAngularUncertaintyDeg+stepAngularUncertaintyDeg);
   maximumAngularMarginDeg=Math.max(maximumAngularMarginDeg,angularMarginDeg);
   const plausibleSectors=[];
   for(let i=0;i<sectors.length;i++){
    const sector=sectors[i];
    const center=(sector.startDeg+sector.endDeg)/2;
    const halfWidth=(sector.endDeg-sector.startDeg)/2;
    if(angularDistanceDegrees(bearingDeg,center)<=halfWidth+angularMarginDeg+1e-9){
     plausibleSectors.push(i);
    }
   }
   if(!plausibleSectors.length){
    uncoveredPoint={sampleIndex,bearingDeg,distanceM:distance,angularMarginDeg};
    break;
   }
   const rangeUpperBoundM=distance+maximumVertexStepM+reference.positionUncertaintyM+headingReserveM;
   maximumRequiredRangeM=Math.max(maximumRequiredRangeM,rangeUpperBoundM);
   for(const index of plausibleSectors)requiredBySector[index]=Math.max(requiredBySector[index],rangeUpperBoundM);
   pointSampleCount++;
  }
  if(uncoveredPoint)break;
 }
 if(uncoveredPoint)return {
  ...notAssessed('route-point-not-covered-by-declared-sector'),
  uncoveredPoint,maximumSampledExtentM:maximumExtentM,maximumVertexStepM,
  pointSampleCount,maximumAngularMarginDeg
 };
 const sectorResults=sectors.map((sector,index)=>({
  index,startDeg:sector.startDeg,endDeg:sector.endDeg,
  requiredRangeUpperBoundM:requiredBySector[index],
  declaredMaximumRangeM:sector.maxRangeM,
  marginM:sector.maxRangeM-requiredBySector[index],
  passed:requiredBySector[index]<=sector.maxRangeM
 }));
 const limitingSector=sectorResults.reduce((best,item)=>
  !best||item.marginM<best.marginM?item:best,null);
 const passed=sectorResults.every(item=>item.passed);
 return {
  status:passed?'within-declared-sector-ranges':'exceeds-declared-sector-range',
  passed,verifiedHardwareVisibility:false,sectorAware:true,
  rangeReferencePoint:'tractor-rear-axle',
  maximumSampledExtentM:maximumExtentM,maximumVertexStepM,
  positionUncertaintyM:reference.positionUncertaintyM,headingReserveM,
  rangeUpperBoundM:maximumRequiredRangeM,
  declaredMaximumRangeM:perceptionCoverageSummary.declaredMaximumRangeM,
  minimumDetectionRangeM:perceptionCoverageSummary.minimumDetectionRangeM,
  maximumAngularMarginDeg,pointSampleCount,sampleCount:path.length,
  sectorResults,limitingSector,
  nearFieldBlindZoneChecked:false,
  continuousSweptVolumeVerified:false,
  note:'Выборочные точки вершин и середин рёбер контуров проверены по дальности соответствующих угловых секторов относительно tractor-rear-axle fusion reference. Учитываются границы позы и межкадровый шаг; ближняя слепая зона, физические позиции отдельных датчиков, окклюзии, будущие кадры и непрерывный swept volume не подтверждаются.'
 };
}
window.TruckVisionAssessRouteCoverage=path=>assessRouteRangeCoverage(path);

function summarizeRouteControlMetadata(path){
 const states=Array.isArray(path)?path:[];
 const segmentStates=states.slice(1);
 let missingGearStateCount=0,invalidGearStateCount=0;
 let missingSteeringStateCount=0,invalidSteeringStateCount=0;
 for(const state of segmentStates){
  if(!state||state.gear===undefined||state.gear===null||state.gearKnown===false){
   missingGearStateCount++;
  }else if(state.gear!==1&&state.gear!==-1){
   invalidGearStateCount++;
  }
  if(!state||state.steer===undefined||state.steer===null||state.steerKnown===false){
   missingSteeringStateCount++;
  }else if(!Number.isFinite(state.steer)||Math.abs(state.steer)>=Math.PI/2){
   invalidSteeringStateCount++;
  }
 }
 const hasSegments=segmentStates.length>0;
 const gearComplete=hasSegments&&missingGearStateCount===0&&invalidGearStateCount===0;
 const steeringComplete=hasSegments&&missingSteeringStateCount===0&&invalidSteeringStateCount===0;
 const initial=states[0]||null;
 const initialGearKnown=!!initial&&initial.gearKnown!==false&&(initial.gear===1||initial.gear===-1);
 const initialSteeringKnown=!!initial&&initial.steerKnown!==false&&
  Number.isFinite(initial.steer)&&Math.abs(initial.steer)<Math.PI/2;
 let gearChanges=null,reverseDistance=null,reverseSegments=null;
 if(gearComplete){
  gearChanges=0;reverseDistance=0;reverseSegments=0;
  let previousSegmentGear=null;
  for(let index=1;index<states.length;index++){
   const current=states[index],previous=states[index-1];
   const segmentDistance=planner.routeSegmentDistance(previous,current,index,'maneuver control metrics').distance;
   if(current.gear===-1){
    reverseDistance+=segmentDistance;
    if(previousSegmentGear!==-1)reverseSegments++;
   }
   if(index===1){
    if(initialGearKnown&&current.gear!==initial.gear)gearChanges++;
   }else if(current.gear!==previousSegmentGear){
    gearChanges++;
   }
   previousSegmentGear=current.gear;
  }
 }
 let steeringChanges=null,initialSteeringActions=null;
 if(steeringComplete){
  steeringChanges=0;
  initialSteeringActions=0;
  let previousSegmentSteer=null;
  for(let index=1;index<states.length;index++){
   const currentSteer=states[index].steer;
   if(index===1){
    if(initialSteeringKnown){
     if(Math.abs(currentSteer-initial.steer)>0.12)steeringChanges++;
    }else if(Math.abs(currentSteer)>0.12){
     initialSteeringActions++;
    }
   }else if(Math.abs(currentSteer-previousSegmentSteer)>0.12){
    steeringChanges++;
   }
   previousSegmentSteer=currentSteer;
  }
 }
 const complete=gearComplete&&steeringComplete;
 const gearSummary=!hasSegments?'нет сегментов управления':
  gearComplete?'передача на всех сегментах подтверждена':
   'передача не подтверждена в '+(missingGearStateCount+invalidGearStateCount)+' сегментах';
 const steeringSummary=!hasSegments?'нет сегментов управления':
  steeringComplete?'рулевой угол на всех сегментах подтверждён':
   'рулевой угол не подтверждён в '+(missingSteeringStateCount+invalidSteeringStateCount)+' сегментах';
 const summaryParts=[gearSummary,steeringSummary];
 if(hasSegments&&!initialGearKnown){
  summaryParts.push('исходная передача не подтверждена; начальное включение не считается переключением');
 }
 if(hasSegments&&!initialSteeringKnown){
  summaryParts.push('исходный угол руля не подтверждён; первое рулевое действие оценивается по абсолютной команде, а не по фактической разнице');
 }
 const summary=summaryParts.join('; ');
 return {
  complete,gearComplete,steeringComplete,hasSegments,
  initialGearKnown,initialSteeringKnown,
  missingGearStateCount,invalidGearStateCount,
  missingSteeringStateCount,invalidSteeringStateCount,
  gearChanges,steeringChanges,initialSteeringActions,
  reverseDistance,reverseSegments,
  turns:complete?gearChanges+steeringChanges+initialSteeringActions:null,
  summary
 };
}
window.TruckVisionRouteControlMetadata=summarizeRouteControlMetadata;

// Route states are sampled by the planner; this check screens declared sector ranges
// from one fusion reference and does not claim physical sensor visibility.
function routeMetrics(path,minimumClearanceLowerBound=Infinity,sweptClearanceDetail=null,trajectoryClearance=null){
 const routeControlMetadata=summarizeRouteControlMetadata(path);
 const routeControlMetadataComplete=routeControlMetadata.complete;
 let length=0;
 const gearChanges=routeControlMetadata.gearChanges;
 const steeringChanges=routeControlMetadata.steeringChanges;
 const initialSteeringActions=routeControlMetadata.initialSteeringActions;
 const reverseDistance=routeControlMetadata.reverseDistance;
 const reverseSegments=routeControlMetadata.reverseSegments;
 let minClearance=Infinity,minClearanceDetail=null,maxBeta=0,collision=false,clearanceError=null;
 const routeObstacles=showObstacles?sceneObstacles():[];
 const perceptionRouteCoverage=assessRouteRangeCoverage(path);
 const perceptionRouteCoverageIncomplete=perceptionModeActive&&perceptionRouteCoverage.passed!==true;
 const checkClearance=showObstacles?planner.createClearanceChecker(routeObstacles,cfg):null;
 const hasTurningCommand=path.some(state=>Number.isFinite(state?.steer)&&Math.abs(state.steer)>1e-12);
 const steeringTrackAvailable=Number.isFinite(cfg.tractorSteeringTrack)&&cfg.tractorSteeringTrack>=1&&cfg.tractorSteeringTrack<=3.5;
 if(routeObstacles.length&&!routeControlMetadataComplete){
  clearanceError='управляющие данные передачи и рулевого угла не подтверждены на всех движущихся сегментах';
 }
 if(hasTurningCommand&&!steeringTrackAvailable){
  clearanceError='для поворотной траектории требуется измеренное tractorSteeringTrack; колея шин не является заменой';
 }
 const clearanceGeometryCalibration=routeObstacles.length&&typeof physics.obstacleClearanceGeometryStatus==='function'?
  physics.obstacleClearanceGeometryStatus(cfg,path):
  (routeObstacles.length?
   {status:'diagnostic-unavailable',errors:['Проверка геометрии автопоезда недоступна.']}:
   {status:'not-required',errors:[]});
 const clearanceGeometryCalibrationIncomplete=routeObstacles.length>0&&clearanceGeometryCalibration.errors.length>0;
 if(clearanceGeometryCalibrationIncomplete){
  clearanceError='геометрия автопоезда для оценки зазора не подтверждена: '+clearanceGeometryCalibration.errors.join(' ');
 }
 for(let i=0;i<path.length;i++){
  const q=path[i];
  if(i>0){
   const prev=path[i-1];
   const segmentLength=planner.routeSegmentDistance(prev,q,i,'route metrics').distance;
   length+=segmentLength;
  }
  if(showObstacles&&!clearanceError){
   try{
    const c=checkClearance(q);
    if(c.distance<minClearance){
     minClearance=c.distance;
     minClearanceDetail=Number.isFinite(c.distance)?
      {...c,state:{x:q.x,y:q.y,psi:q.psi,psiT:q.psiT,gear:q.gear,steer:q.steer}}:null;
    }
    if(c.distance<=1e-9)collision=true;
   }catch(error){
    clearanceError=error&&error.message?error.message:String(error);
   }
  }
 }
 const articulationPeak=planner.articulationExposure(path,{params:cfg});
 const articulationBoundIncomplete=articulationPeak.articulationUpperBoundRequested===true&&
  articulationPeak.articulationUpperBoundComplete!==true;
 maxBeta=articulationPeak.articulationUpperBoundComplete===true&&
  Number.isFinite(articulationPeak.conservativeUpperBoundDegrees)?
  articulationPeak.conservativeUpperBoundDegrees:articulationPeak.maxAngleDegrees;
 const articulationLimitDistance=articulationPeak.articulationUpperBoundComplete===true&&
  Number.isFinite(articulationPeak.conservativeUpperBoundDegrees)&&
  articulationPeak.conservativeUpperBoundDegrees>articulationPeak.maxAngleDegrees?
  (articulationPeak.maxInterSegmentUpperBoundDistanceAlongRoute??articulationPeak.distanceAlongRoute):
  articulationPeak.distanceAlongRoute;
 const scrubExposure=physics.trailerAxleScrubExposure(path,cfg,0.7);
 const wheelTrajectory=physics.trailerWheelTrajectoryDiagnostics(path,cfg);
 let tireTrajectory=null,tireTrajectoryError=null;
 try{
  if(typeof physics.wheelTireTrajectoryDiagnostics==='function'){
   tireTrajectory=physics.wheelTireTrajectoryDiagnostics(path,cfg);
  }else tireTrajectoryError='Индивидуальная диагностика траекторий покрышек недоступна.';
 }catch(error){
  tireTrajectoryError=error&&error.message?error.message:String(error);
 }
 const wheelTrackSummary=wheelTrajectory.axles.map((axle,index)=>{
  const segmentAxles=wheelTrajectory.segments.map(segment=>segment.axles[index]);
  const differences=segmentAxles.map(segment=>segment?.outerMinusInner).filter(Number.isFinite);
  const innerSides=[...new Set(segmentAxles.map(segment=>segment?.innerSide).filter(Boolean))];
  const missingGearSegments=wheelTrajectory.segments.filter(segment=>
   segment?.missingControlFields?.includes('gear')
  ).length;
  const undeterminedTurnSegments=segmentAxles.filter(segment=>
   segment?.turnDirection==='undetermined'
  ).length;
  const stationaryTurnSegments=segmentAxles.filter(segment=>
   segment?.turnDirection==='stationary'
  ).length;
  const straightTurnSegments=segmentAxles.filter(segment=>
   segment?.turnDirection==='straight'
  ).length;
  let innerSideSummary;
  if(missingGearSegments>0){
   innerSideSummary=innerSides.length===0?
    'не определена: передача отсутствует':
    'частично не определена: передача отсутствует в '+missingGearSegments+' сегментах';
  }else if(undeterminedTurnSegments>0){
   innerSideSummary=(innerSides.length===0?'не определена':'частично не определена')+
    ': геометрия не позволяет классифицировать поворот в '+undeterminedTurnSegments+' сегментах';
  }else if(wheelTrajectory.segments.length===0){
   innerSideSummary='нет сегментов для классификации';
  }else if(innerSides.length===0){
   innerSideSummary=stationaryTurnSegments===wheelTrajectory.segments.length?
    'не определяется: сегменты без перемещения':
    'не определяется на прямых/неподвижных сегментах';
  }else{
   innerSideSummary=innerSides.length===1?
    (innerSides[0]==='left'?'слева':'справа'):'меняется по участкам';
  }
  return {
   axleIndex:axle.axleIndex,
   centerDistance:axle.center.sampledTravel,
   leftWheelDistance:axle.left.sampledTravel,
   rightWheelDistance:axle.right.sampledTravel,
   integratedCenterDistance:axle.center.integratedTravelEstimate,
   integratedLeftWheelDistance:axle.left.integratedTravelEstimate,
   integratedRightWheelDistance:axle.right.integratedTravelEstimate,
   integratedCoveredDistance:axle.center.integratedTravelCoveredDistance,
   innerSideSummary,undeterminedTurnSegments,stationaryTurnSegments,straightTurnSegments,
   maxOuterMinusInnerPerSample:differences.length?Math.max(0,...differences):0
  };
 });
 let wheelClearance=null,wheelClearanceError=null;
 if(showObstacles&&routeObstacles.length&&clearanceGeometryCalibration.errors.length){
  wheelClearanceError='Геометрия автопоезда для оценки зазора не подтверждена: '+clearanceGeometryCalibration.errors.join(' ');
 }else if(showObstacles){
  try{
   const wheelObstacles=routeObstacles.map(obstacle=>({
    name:obstacle.name||'препятствие',polygon:obstacleEnvelopePolygon(obstacle),
    ...(Number.isFinite(obstacle.zMin)&&Number.isFinite(obstacle.zMax)?{
     zMin:obstacle.zMin,zMax:obstacle.zMax,zUncertainty:obstacle.zUncertainty
    }: {})
   }));
   wheelClearance=planner.analyzeWheelTrajectoryClearance(path,wheelObstacles,{
    ...cfg,footprintUncertainty:cfg.vehicleFootprintUncertainty
   },{requireMeasuredTrackBounds:true});
  }catch(error){
   wheelClearanceError=error&&error.message?error.message:String(error);
  }
 }
 const limitingWheelClearance=wheelClearance?.limitingWheel||null;
 const intermediateWheelContact=Array.isArray(wheelClearance?.wheels)&&
  wheelClearance.wheels.some(wheel=>
   Number.isFinite(wheel.minimumIntermediatePolygonClearance)&&
   wheel.minimumIntermediatePolygonClearance<=1e-9
  );
 if(intermediateWheelContact)collision=true;
 const wheelLowerBounds=Array.isArray(wheelClearance?.wheels)?
  wheelClearance.wheels.map(wheel=>wheel.minimumClearanceLowerBound).filter(Number.isFinite):[];
 const turns=routeControlMetadata.turns;
 const clearanceByPart=Array.isArray(trajectoryClearance?.parts)?trajectoryClearance.parts:[];
 const partLowerBounds=clearanceByPart.map(part=>part.minimumClearanceLowerBound).filter(Number.isFinite);
 const clearanceForAssessment=clearanceGeometryCalibrationIncomplete?
  NaN:Math.min(minClearance,minimumClearanceLowerBound,...partLowerBounds,...wheelLowerBounds);
 const limitingPartClearance=clearanceByPart.reduce((best,part)=>
  !best||part.minimumClearanceLowerBound<best.minimumClearanceLowerBound?part:best,null);
 const effectiveClearance=Number.isFinite(clearanceForAssessment)?clearanceForAssessment-2*Math.max(0,cfg.measurementUncertainty):NaN;
 const finalErrors=planner.goalErrors(path[path.length-1],routeGoal);
 const terminalHeadingMismatch=finalErrors.headingError!==null&&finalErrors.headingError>routeGoal.headingTolerance;
 const terminalArticulationMismatch=finalErrors.articulation>routeGoal.maxTerminalArticulation;
 const reached=path.length>1&&finalErrors.position<=routeGoal.positionTolerance&&
  !terminalHeadingMismatch&&!terminalArticulationMismatch;
 const finalHeadingErrorDeg=(finalErrors.headingError??0)*180/Math.PI;
 const finalArticulationDeg=finalErrors.articulation*180/Math.PI;
 const wheelClearanceIncomplete=!!wheelClearance&&wheelClearance.segmentsWithoutIntermediateKinematicSamples>0;
 const wheelClearanceSpacingUncertaintyIncomplete=!!wheelClearance&&routeObstacles.length>0&&
  wheelClearance.axleSpacingUncertaintyStatus!=='complete';
 const clearanceInsufficientForOtherReasons=!!clearanceError||!!wheelClearanceError||wheelClearanceIncomplete||
  wheelClearanceSpacingUncertaintyIncomplete||perceptionRouteCoverageIncomplete||articulationBoundIncomplete||
  (Number.isFinite(effectiveClearance)&&effectiveClearance<0.35);
 const clearanceInsufficient=clearanceInsufficientForOtherReasons||!routeControlMetadataComplete;
 const articulationClassification=classifyArticulationAngle(maxBeta);
 const articulationWarning=articulationClassification.warning;
 const articulationBlocked=articulationClassification.blocked;
 const score=routeControlMetadataComplete?
  gearChanges*1.2+(steeringChanges+initialSteeringActions)*0.4+(reverseDistance>0?1.5:0)+(articulationWarning?3:maxBeta>30?1.5:0)+
   (effectiveClearance<0.35?4:effectiveClearance<0.75?2:effectiveClearance<1.5?1:0)+(!reached?3:0)+(collision?8:0):
  null;
 const reasons=[];
 const vehicleGeometryCalibration=typeof physics.vehicleGeometryCalibrationStatus==='function'?
  physics.vehicleGeometryCalibrationStatus(cfg):
  {status:'diagnostic-unavailable',missingBounds:[],positiveBoundsPresent:false,measurementProvenanceVerified:false};
 if(vehicleGeometryCalibration.missingBounds.length){
  const missingNames=vehicleGeometryCalibration.missingBounds.map(item=>item.label).filter(Boolean);
  const missingSummary=missingNames.slice(0,8).join(', ')+
   (missingNames.length>8?' и ещё '+(missingNames.length-8)+' параметров':'');
  reasons.push('геометрия модели Volvo FH 4×2 и трёхосного полуприцепа предварительная: нет положительных измерительных допусков для '+missingSummary+
   '. Нулевой допуск означает «не задан», а не точность; рекомендация стороны и направления начала манёвра не подтверждена для реального автопоезда.');
 }else if(vehicleGeometryCalibration.status==='positive-bounds-present'){
  reasons.push('положительные границы неопределённости ключевой геометрии введены оператором, но источник и методика измерений приложением не проверяются');
 }else{
  reasons.push('диагностика калибровки геометрии недоступна; рекомендация остаётся предварительной');
 }
 const routeAxleSpacingFallbacks=Array.isArray(wheelClearance?.axleSpacingFallbacks)?
  wheelClearance.axleSpacingFallbacks:[];
 if(routeAxleSpacingFallbacks.length){
  reasons.push('для шагов '+routeAxleSpacingFallbacks.map(item=>item.spacing).join(' и ')+
   ' используется общий резервный trailerAxleSpacing; индивидуальные значения для указанных шагов не введены, поэтому равенство каждого из них общему резервному параметру является допущением, а не подтверждённой геометрией полуприцепа');
 }
 if(Array.isArray(cfg.auxiliaryEnvelopes)&&cfg.auxiliaryEnvelopes.length){
  reasons.push('дополнительные измеренные оболочки осевых узлов: '+cfg.auxiliaryEnvelopes.length+'; их размеры и опорные точки заданы вручную');
 }else{
  reasons.push('оболочки ступиц, подвески и кронштейнов не откалиброваны и не входят отдельно в проверку столкновений');
 }
 const verticalObstacleCount=sceneObstacles().filter(obstacle=>Number.isFinite(obstacle.zMin)&&Number.isFinite(obstacle.zMax)).length;
 if(verticalObstacleCount){
  const unverifiedVerticalChecks=(trajectoryClearance?.verticalUnverifiedChecks||0)+(wheelClearance?.verticalUnverifiedChecks||0);
  if(wheelClearance?.roadSurfaceStatus==='road-surface-unverified-horizontal-only'){
   reasons.push('вертикальные препятствия: '+verticalObstacleCount+'; плоскость дороги не откалибрована, поэтому вертикальное разделение отключено и все такие препятствия учитываются только по горизонтальной 2D-проекции');
  }else if(unverifiedVerticalChecks>0){
   reasons.push('вертикальные препятствия: '+verticalObstacleCount+'; для части компонентов высота не откалибрована, поэтому используется только консервативная нижняя оценка по горизонтальной проекции');
  }else{
   const suspensionStatus=physics.suspensionTravelStatus(cfg);
   if(suspensionStatus==='bounded-rigid-plane-support-envelope'){
    reasons.push('вертикальные препятствия проверены по измеренным профилям; учтён ограниченный статический диапазон heave/pitch/roll по независимым интервалам опорных точек; динамика, демпфирование, нелинейная кинематика подвески и изменение под нагрузкой не моделируются');
   }else{
    reasons.push('вертикальные препятствия проверены по измеренным профилям, но диапазоны хода подвески не откалиброваны; изменение высоты и наклона кузова не подтверждено');
   }
  }
  if(wheelClearance?.roadSurfaceStatus==='road-surface-unverified-horizontal-only'){
   reasons.push('вертикальное разделение отключено: нет откалиброванной плоскости дороги; препятствия остаются горизонтальными 2D-оболочками');
  }else if(wheelClearance?.roadSurfaceStatus==='configured-planar-surface-with-bounds'){
   reasons.push('учтена заданная плоскость дороги с указанными границами неопределённости; локальные неровности вне этого диапазона не моделируются');
  }
  const verticalProfiles=cfg.vehicleVerticalProfiles||{};
  if(verticalProfiles['tractor-cab']&&(!cfg.suspensionTravel||!cfg.cabMountVerticalTravel)){
   reasons.push('вертикальный зазор кабины не подтверждён: требуется измеренный ход подвески шасси и отдельный интервал вертикального перемещения крепления кабины; используется только горизонтальная нижняя оценка');
  }
  if(cfg.mirrorOutboard>0&&verticalProfiles.mirror&&(!cfg.suspensionTravel||!cfg.cabMountVerticalTravel||!cfg.mirrorVerticalDeflection)){
   reasons.push('вертикальный зазор зеркал не подтверждён: требуются ход подвески шасси, ход крепления кабины и отдельные интервалы податливости левого/правого зеркал; используется только горизонтальная нижняя оценка');
  }
  if(!cfg.cabMountHorizontalMotion){
   reasons.push('горизонтальный зазор кабины не подтверждён: отсутствуют измеренные интервалы продольного/поперечного смещения и поворота относительно рамы; используется только номинальный контур');
  }
  if(cfg.mirrorOutboard>0&&!cfg.mirrorHorizontalDeflection){
   reasons.push('горизонтальный зазор зеркал не подтверждён: требуются отдельные измеренные интервалы движения левого и правого кронштейнов относительно кабины');
  }
 }
 if(!routeControlMetadataComplete){
  reasons.push('сложность манёвра не оценена: '+routeControlMetadata.summary+
   '; значения передачи и рулевого угла не подставляются по умолчанию, виртуальный автопроезд заблокирован');
 }
 else if(!routeControlMetadata.initialGearKnown||!routeControlMetadata.initialSteeringKnown){
  reasons.push('исходное состояние управления частично неизвестно: '+routeControlMetadata.summary+
   '; оценка отражает команды сегментов, но не подтверждает фактическое переключение или изменение от неизвестного начального состояния');
 }
 if(routeControlMetadata.gearComplete&&reverseDistance>0)reasons.push('задний ход: '+reverseSegments+' участков, '+reverseDistance.toFixed(1)+' м');
 if(routeControlMetadata.gearComplete&&gearChanges)reasons.push('переключений передачи: '+gearChanges);
 if(routeControlMetadata.steeringComplete&&steeringChanges)reasons.push('изменений рулевого режима: '+steeringChanges);
 if(routeControlMetadata.steeringComplete&&initialSteeringActions)reasons.push('первое рулевое действие при начале маршрута');
 if(clearanceGeometryCalibration.errors.length)reasons.push('Проверка геометрии для оценки зазора не выполнена: '+clearanceGeometryCalibration.errors.join(' '));
 if(clearanceError)reasons.push('Проверка зазора по контуру не подтверждена: '+clearanceError+'; нижняя оценка зазора не считается действительной, виртуальный автопроезд заблокирован');
 if(collision)reasons.push('пересечение с препятствием');
 if(intermediateWheelContact)reasons.push('промежуточная RK4-выборка контура шины пересекает препятствие; виртуальный автопроезд заблокирован');
 if(!reached)reasons.push('конечное положение не достигнуто в заданных допусках');
 if(terminalHeadingMismatch)reasons.push('конечный курс тягача вне допуска');
 if(terminalArticulationMismatch)reasons.push('полуприцеп не выровнен в заданном допуске');
 if(articulationClassification.status==='unknown'){
  reasons.push('угол сочленения не определён; виртуальный автопроезд заблокирован');
 }else if(articulationClassification.stop){
  reasons.push('пиковая оценка угла сочленения достигла программного порога '+ARTICULATION_STOP_DEMO_DEG+
   '° около '+articulationLimitDistance.toFixed(1)+' м пути');
 }else if(articulationWarning){
  reasons.push('повышенная оценка пикового угла сочленения '+maxBeta.toFixed(1)+'° около '+
   articulationLimitDistance.toFixed(1)+' м пути');
 }
 const sampledAngleGradientText=Number.isFinite(articulationPeak.maxSampledAngleChangePerMeterDegrees)?
  'максимальное выборочное изменение угла на метр пути '+
   articulationPeak.maxSampledAngleChangePerMeterDegrees.toFixed(2)+'°/м на сегменте '+
   (articulationPeak.maxSampledAngleChangePerMeterSegmentIndex+1):
  'выборочное изменение угла на метр не оценено из-за отсутствия ненулевых интервалов';
 const articulationBoundText=articulationPeak.articulationUpperBoundComplete===true?
  'межузловая верхняя оценка '+articulationPeak.conservativeUpperBoundDegrees.toFixed(1)+
   '° по двухконцевой Lipschitz-границе при постоянных передаче и рулевом угле; это оценка внутри кинематической модели, без границы ошибки интегрирования и физических отклонений':
  'межузловая верхняя оценка не рассчитана ('+(articulationPeak.boundFailureReasons||[]).slice(0,3).join('; ')+
   '); виртуальный автопроезд заблокирован';
 reasons.push('пиковый угол сочленения по '+articulationPeak.sampleCount+
  ' узлам маршрута: '+articulationPeak.maxAngleDegrees.toFixed(1)+'°; максимальный шаг узлов '+
  articulationPeak.maxSampleSpacing.toFixed(3)+' м; максимальное изменение угла между узлами '+
  articulationPeak.maxAdjacentAngleChangeDegrees.toFixed(1)+'°; '+sampledAngleGradientText+
  '; '+articulationBoundText+
  (articulationPeak.zeroDistanceAngleChangeCount>0?
   '; обнаружено изменений угла без перемещения: '+articulationPeak.zeroDistanceAngleChangeCount:''));
 if(perceptionRouteCoverageIncomplete)reasons.push('маршрут не подтверждён по заявленным дальностям угловых секторов датчиков: '+(perceptionRouteCoverage.reason||perceptionRouteCoverage.note||perceptionRouteCoverage.status)+'; виртуальный автопроезд заблокирован');
 if(articulationBoundIncomplete)reasons.push('межузловая оценка угла сочленения неполная; виртуальный автопроезд заблокирован');
 if(clearanceInsufficient)reasons.push('недостаточный зазор или неполная проверка маршрута после учёта погрешности');
 if(wheelClearanceIncomplete)reasons.push('промежуточная кинематическая проверка колёс не завершена для '+wheelClearance.segmentsWithoutIntermediateKinematicSamples+' сегментов; виртуальный автопроезд заблокирован');
 if(wheelClearanceSpacingUncertaintyIncomplete)reasons.push('нижняя оценка зазора по колёсам условна: отсутствует положительная погрешность расстояния между осями 1–2 и/или 2–3; для препятствий виртуальный автопроезд заблокирован до ввода обеих границ');
 if(wheelClearanceError)reasons.push('индивидуальная проверка колёс не подтверждена: '+wheelClearanceError);
 if(limitingWheelClearance&&Number.isFinite(limitingWheelClearance.minimumClearanceLowerBound)){
  const wheelDetail=limitingWheelClearance.limitingDetail||{};
  const wheelObstacle=wheelDetail.obstacleAtReference||wheelDetail.obstacle||'не выделено';
  reasons.push('ограничивающее колесо: '+limitingWheelClearance.name+'; нижняя оценка описанной оболочки '+
   limitingWheelClearance.minimumClearanceLowerBound.toFixed(2)+' м; препятствие «'+wheelObstacle+'»');
 }
 const axleScrubExposureComplete=scrubExposure.integratedExposureComplete===true;
 if(axleScrubExposureComplete&&Number.isFinite(scrubExposure.maxAbsLateralVelocity)&&scrubExposure.maxAbsLateralVelocity>1e-3){
  const axleScrubDetails=scrubExposure.maxAbsLateralVelocityByAxle.map((velocity,index)=>
   (index+1)+'-я ось: '+velocity.toFixed(3)+' м/с, интегральный proxy '+
   scrubExposure.cumulativeAbsoluteLateralTravelByAxle[index].toFixed(2)+' м'
  ).join('; ');
  reasons.push('геометрический индикатор бокового перемещения трёхосной тележки: '+axleScrubDetails+
   '; общий интегральный proxy '+scrubExposure.totalAbsoluteLateralTravel.toFixed(2)+
   ' м. Это кинематическая несовместимость жёстких осей, не модель скольжения, сил или износа шин');
 }else if(!axleScrubExposureComplete){
  const incompleteSegments=Number.isFinite(scrubExposure.segmentsWithoutKinematicEstimate)?
   scrubExposure.segmentsWithoutKinematicEstimate:'неизвестное число';
  reasons.push('интегральный геометрический индикатор бокового перемещения трёхосной тележки не оценён полностью: '+
   incompleteSegments+' сегментов не прошли проверку RK4/stepDistance; полные числовые скорости и перемещения не публикуются');
 }
 if(axleScrubExposureComplete&&scrubExposure.spacingUncertaintyStatus==='complete'){
  const velocityBounds=scrubExposure.maxAbsLateralVelocityUncertaintyBoundByAxle.map(value=>value.toFixed(3)+' м/с').join(' / ');
  const travelBounds=scrubExposure.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle.map(value=>value.toFixed(3)+' м').join(' / ');
  reasons.push('границы вклада погрешности шагов осей (1-я / средняя / 3-я): до ±'+velocityBounds+
   ' по скорости и ±'+travelBounds+' по интегральному proxy; учтены только допуски расстояний между осями, не погрешность угловой скорости, позы, шкворня, седла или интегрирования');
 }else if(!axleScrubExposureComplete){
  reasons.push('границы неопределённости интегрального бокового proxy не публикуются до восстановления RK4-реконструкции всех сегментов');
 }else{
  reasons.push('положительные границы неопределённости обоих шагов осей не заданы; боковой геометрический proxy не имеет полной численной границы по погрешности расстояний');
 }
 if(cfg.mirrorOutboard<=0)reasons.push('геометрия зеркал не задана; зеркала не входят в проверку зазоров');
 if(!reasons.length)reasons.push('в проверенной модели препятствия не пересечены');
 return {length,turns,gearChanges,steeringChanges,initialSteeringActions,reverseDistance,reverseSegments,
  maxAxleScrubSpeed:scrubExposure.maxAbsLateralVelocity,
  axleScrubTravelProxy:scrubExposure.totalAbsoluteLateralTravel,
  axleScrubTravelByAxle:scrubExposure.cumulativeAbsoluteLateralTravelByAxle,
  axleScrubSpeedByAxle:scrubExposure.maxAbsLateralVelocityByAxle,
  axleScrubVelocityUncertaintyBoundByAxle:scrubExposure.maxAbsLateralVelocityUncertaintyBoundByAxle,
  axleScrubTravelUncertaintyBoundByAxle:scrubExposure.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle,
  axleScrubSpacingUncertaintyStatus:scrubExposure.spacingUncertaintyStatus,
  axleScrubUncertaintyScope:scrubExposure.uncertaintyScope,
  axleScrubDistanceMethod:scrubExposure.distanceMethod,
  axleScrubIntegratedExposureComplete:scrubExposure.integratedExposureComplete===true,
  axleScrubSegmentsUsingStepDistance:scrubExposure.segmentsUsingStepDistance,
  axleScrubSegmentsUsingChordFallback:scrubExposure.segmentsUsingChordFallback,
  axleScrubSegmentsWithoutKinematicEstimate:scrubExposure.segmentsWithoutKinematicEstimate,
  axleScrubSegmentsMissingStepDistance:scrubExposure.segmentsMissingStepDistance,
  axleScrubSegmentsMissingControlMetadata:scrubExposure.segmentsMissingControlMetadata,
  axleScrubPartialMaxLateralVelocity:scrubExposure.partialMaxAbsLateralVelocity,
  axleScrubPartialTravelProxy:scrubExposure.partialTotalAbsoluteLateralTravel,
  wheelTrackTravelMethod:wheelTrajectory.wheelTravelMethod,
  wheelTrackSegmentsWithKinematicEstimate:wheelTrajectory.segmentsWithKinematicEstimate,
  wheelTrackSegmentsWithoutKinematicEstimate:wheelTrajectory.segmentsWithoutKinematicEstimate,
  wheelTrackSegmentsMissingControlMetadata:wheelTrajectory.segmentsMissingControlMetadata,
  wheelTrackSummary,tireTrajectory,tireTrajectoryError,
  level:collision||!reached||articulationBlocked||clearanceInsufficientForOtherReasons?'Не пройден':
   !routeControlMetadataComplete?'Не определена':score>=7?'Высокая':score>=3?'Средняя':'Низкая',
  maneuverControlMetadataComplete:routeControlMetadataComplete,
  maneuverControlMetadata:routeControlMetadata,
  maneuverControlMetadataSummary:routeControlMetadata.summary,
  maxBeta,articulationPeak,articulationWarning,
  articulationSampling:{
   sampleCount:articulationPeak.sampleCount,
   maxSampleSpacing:articulationPeak.maxSampleSpacing,
   maxSampleChordSpacing:articulationPeak.maxSampleChordSpacing,
   distanceSource:articulationPeak.distanceSource,
   stepDistanceSegmentCount:articulationPeak.stepDistanceSegmentCount,
   chordFallbackSegmentCount:articulationPeak.chordFallbackSegmentCount,
   maxAdjacentAngleChangeDegrees:articulationPeak.maxAdjacentAngleChangeDegrees,
   maxSampledAngleChangePerMeterDegrees:articulationPeak.maxSampledAngleChangePerMeterDegrees,
   maxSampledAngleChangePerMeterSegmentIndex:articulationPeak.maxSampledAngleChangePerMeterSegmentIndex,
   maxSampledAngleChangePerMeterDistanceAlongRoute:articulationPeak.maxSampledAngleChangePerMeterDistanceAlongRoute,
   zeroDistanceAngleChangeCount:articulationPeak.zeroDistanceAngleChangeCount,
   articulationUpperBoundStatus:articulationPeak.articulationUpperBoundStatus,
   articulationUpperBoundComplete:articulationPeak.articulationUpperBoundComplete,
   conservativeUpperBoundDegrees:articulationPeak.conservativeUpperBoundDegrees,
   maxRateBoundDegreesPerMeter:articulationPeak.maxRateBoundDegreesPerMeter,
   maxInterSegmentUpperBoundSegmentIndex:articulationPeak.maxInterSegmentUpperBoundSegmentIndex,
   maxInterSegmentUpperBoundDistanceAlongRoute:articulationPeak.maxInterSegmentUpperBoundDistanceAlongRoute,
   segmentsWithBound:articulationPeak.segmentsWithBound,
   segmentsWithoutBound:articulationPeak.segmentsWithoutBound,
   boundFailureReasons:articulationPeak.boundFailureReasons,
   continuousPeakVerified:articulationPeak.continuousPeakVerified
  },
  clearance:minClearance,clearanceDetail:minClearanceDetail,
  clearanceLowerBound:clearanceForAssessment,effectiveClearance,
  clearanceByPart,limitingPartClearance,trajectoryClearance,sweptClearanceDetail,clearanceError,
  perceptionRouteCoverage,
  wheelClearance,limitingWheelClearance,wheelClearanceError,intermediateWheelContact,wheelClearanceIncomplete,
  wheelClearanceSpacingUncertaintyIncomplete,
  articulationBoundIncomplete,
  vehicleGeometryCalibration,clearanceGeometryCalibration,clearanceGeometryCalibrationIncomplete,
  gearTransitionEvents:Array.isArray(wheelClearance?.temporalEvents)?wheelClearance.temporalEvents:[],
  timeModelComplete:false,totalDurationSeconds:null,
  collision,reached,finalHeadingErrorDeg,finalArticulationDeg,clearanceInsufficient,articulationBlocked,reasons};
}


function mirrorClearanceSummaryText(metrics){
 const trajectory=metrics?.trajectoryClearance||null;
 if(!trajectory)return '';
 const status=trajectory.mirrorClearanceStatus;
 if(status==='not-configured')return '';
 if(status==='no-obstacles'){
  return ' Зазоры левого и правого зеркал не оценивались: в наборе нет препятствий.';
 }
 const items=Array.isArray(trajectory.mirrorClearances)?trajectory.mirrorClearances:[];
 if(status!=='computed'||items.length!==2){
  return ' ВНИМАНИЕ: раздельная проверка левого и правого зеркал неполная; не считайте её подтверждённой.';
 }
 const formatDistance=value=>Number.isFinite(value)?value.toFixed(2)+' м':
  value===Infinity?'нет ограничивающего препятствия':'не оценено';
 const format=item=>{
  const combined=formatDistance(item.minimumClearanceLowerBound);
  const horizontal=formatDistance(item.minimumHorizontalClearanceLowerBound);
  const detail=item.limitingClearanceDetail||item.minimumSampledClearanceDetail||{};
  const obstacle=detail.distanceObstacleAtReference||detail.obstacle||null;
  const verticalStatus=detail.verticalStatus||item.minimumSampledClearanceDetail?.verticalStatus||null;
  const vertical=verticalStatus==='vertical-separated'?
   'вертикальные интервалы раздельны в опорной позе':
   verticalStatus==='vertical-overlap'?'вертикальные интервалы перекрываются':
   verticalStatus==='road-surface-unverified'||verticalStatus==='vehicle-height-unverified'?
    'вертикальное разделение не подтверждено; используется горизонтальная дистанция':
    verticalStatus==='2d-obstacle'?'препятствие задано только в 2D':'вертикальный статус не подтверждён';
  const boundWarning=Number.isFinite(item.minimumClearanceLowerBound)&&item.minimumClearanceLowerBound<=0?
   ' нижняя граница не подтверждает положительный зазор':'';
  const motion=item.horizontalMotionStatus==='not-assessed'?'подвижность зеркала не оценена':
   item.horizontalMotionStatus==='partial-mirror-motion-only'?'учтено только движение кронштейна зеркала':
   item.horizontalMotionStatus==='partial-cab-motion-only'?'учтено только движение кабины':
   item.horizontalMotionStatus==='bounded-composed-cab-and-mirror-motion-envelope'?'учтены заданные границы движения кабины и зеркала':
   'модель движения: '+(item.horizontalMotionStatus||'неизвестна');
  return item.name+' — нижняя оценка комбинированной дистанции '+combined+
   '; горизонтальная нижняя оценка '+horizontal+
   (obstacle?' у препятствия «'+obstacle+'»':'')+'; '+vertical+boundWarning+'; '+motion;
 };
 return ' Зазоры левого и правого зеркал: '+items.map(format).join('; ')+
  '. Сегментная нижняя граница комбинированной дистанции использует общую границу перемещения кабины и зеркал и заданный уклон плоской дороги; динамика кронштейнов и вибрация не моделируются.';
}

function wheelClearanceSummaryText(metrics){
 const mirrorSummary=mirrorClearanceSummaryText(metrics);
 if(metrics?.wheelClearanceError){
  return 'Проверка отдельных колёс не подтверждена: '+metrics.wheelClearanceError+mirrorSummary;
 }
 const wheelClearance=metrics?.wheelClearance||null;
 const adaptive=wheelClearance?
  ' Адаптивная проверка: '+wheelClearance.intermediateSamplesAnalyzed+
  ' промежуточных поз на '+wheelClearance.segmentsWithIntermediateKinematicSamples+
  ' сегментах; максимальная модельная граница перемещения центра колеса между выборками '+
  Number(wheelClearance.maximumWheelCenterDisplacementBound||0).toFixed(3)+' м.':'';
 const cap=wheelClearance?.segmentsAtAdaptiveSamplingCap>0?
  ' На '+wheelClearance.segmentsAtAdaptiveSamplingCap+' сегментах достигнут предел '+
  wheelClearance.maxAdaptiveIntervals+' интервалов; плотность выборки ограничена.':'';
 const incomplete=wheelClearance?.segmentsWithoutIntermediateKinematicSamples>0?
  ' Промежуточная проверка не завершена на '+wheelClearance.segmentsWithoutIntermediateKinematicSamples+
  ' сегментах; виртуальный автопроезд заблокирован.':'';
 const axleSpacingFallbacks=Array.isArray(wheelClearance?.axleSpacingFallbacks)?
  wheelClearance.axleSpacingFallbacks:[];
 const axleSpacingFallbackNotice=axleSpacingFallbacks.length?
  ' ВНИМАНИЕ: шаги '+axleSpacingFallbacks.map(item=>item.spacing).join(' и ')+
  ' рассчитаны через общий резервный trailerAxleSpacing; отдельные значения '+ 
  axleSpacingFallbacks.map(item=>item.spacing).join(' и ')+
  ' не введены. Для указанных участков используется допущение об общем шаге, а не индивидуальные измерения. Проверьте именно указанные расстояния отдельно.':'';
 const axleSpacingReference=!wheelClearance?'':(wheelClearance.axleSpacingUncertaintyStatus==='complete'?
  (wheelClearance.axleSpacingGeometryStatus==='common-spacing-fallback-assumption'?
   ' Границы неопределённости общего шага учтены, но положение одной или обеих крайних осей основано на допущении общего шага; остальные неопределённости модели остаются отдельными.':
   ' Продольные интервалы крайних осей расширены по отдельно введённым допускам расстояний 1–2 и 2–3; остальные неопределённости модели остаются отдельными.'):
  ' Внимание: положительные допуски расстояний между осями 1–2 и 2–3 не заданы; численная нижняя оценка условна для номинальных положений крайних осей.')+
  axleSpacingFallbackNotice;
 const surfaceReference=wheelClearance?.roadSurfaceStatus==='road-surface-unverified-horizontal-only'?
  ' Плоскость дороги не откалибрована: вертикальное разделение отключено, все вертикальные препятствия учитываются как горизонтальные 2D-оболочки.':
  wheelClearance?.roadSurfaceStatus==='configured-planar-surface-with-bounds'?
   ' Учтена заданная плоскость дороги с границами неопределённости; это не 3D-карта рельефа.':'';
 const controlTransitions=wheelClearance?[
  wheelClearance.segmentsWithInitialGearSelection>0?
   ' Исходная передача не измерялась; первое направление рассматривается как выбранное действие планировщика.':'',
  wheelClearance.initialSteeringOrientationUnknown?
   ' Исходная ориентация передних покрышек не подтверждена; в неподвижной начальной позе использована круговая оболочка, а первое заданное рулевое воздействие проверяется отдельно.':'',
  wheelClearance.segmentsWithGearChangeAtStart>0?
   ' Переключений передачи на границах пространственных сегментов: '+wheelClearance.segmentsWithGearChangeAtStart+
   '; пространственная модель не задаёт их длительность, а виртуальное воспроизведение требует отдельного подтверждения после модельной остановки.':'',
  wheelClearance.controlStartPosesAnalyzed>0?
   ' Проверено статических положений при выборе рулевого воздействия: '+wheelClearance.controlStartPosesAnalyzed+
   ' (проверок колёс: '+wheelClearance.controlStartWheelChecks+').':''
 ].join(''):'';
 const trailerAxleItems=Array.isArray(wheelClearance?.trailerAxleClearances)?
  wheelClearance.trailerAxleClearances:[];
 const formatAxleClearance=(value,status)=>{
  if(status==='no-obstacles')return 'нет препятствий в наборе';
  return Number.isFinite(value)?value.toFixed(2)+' м':
   value===Infinity?'нет ограничивающего препятствия':'не оценено';
 };
 const perAxle=trailerAxleItems.length===3?
  ' Минимальные нижние оценки по трём осям полуприцепа (минимум среди расчётных шинных оболочек): '+
  trailerAxleItems.map(axle=>{
   const spacing=axle.axleSpacingUncertaintyStatus==='reference-axis'?
    ' (эквивалентная средняя ось)':
    axle.axleSpacingUncertaintyStatus==='missing'?
     ' (допуск положения оси не задан)':
     axle.axleSpacingUncertaintySource==='common-fallback'?
      ' (общий резервный шаг)':' (индивидуальный шаг)';
   const limiting=axle.limitingWheelName?
    '; ограничивающая шина '+axle.limitingWheelName+
    (axle.limitingObstacle?' у препятствия «'+axle.limitingObstacle+'»':''):'';
   return 'ось '+axle.axleIndex+' — '+
    formatAxleClearance(axle.minimumClearanceLowerBound,axle.status)+
    '; слева '+formatAxleClearance(axle.leftMinimumClearanceLowerBound,axle.status)+
    '; справа '+formatAxleClearance(axle.rightMinimumClearanceLowerBound,axle.status)+
    spacing+limiting;
  }).join('; ')+'.'+
  (wheelClearance.trailerAxleClearanceStatus==='conditional'?
   ' Положение одной или обеих крайних осей условно: положительный допуск шага не задан.':'')+
  (wheelClearance.trailerAxleClearanceStatus==='incomplete'?
   ' Не все три оси имеют полную шинную геометрию для оценки.':'')+
  ' Это агрегация шинных оболочек, а не независимая динамическая модель каждой оси.':'';
 const wheelItems=Array.isArray(wheelClearance?.wheels)?wheelClearance.wheels:[];
 const perWheelLabel=wheelItems.length===10?
  ' Нижние оценки по каждому из 10 колёс: ':
  ' Нижние оценки по каждой из '+wheelItems.length+' расчётных шинных оболочек: ';
 const perWheel=wheelItems.length>=10?
  perWheelLabel+wheelItems.map(item=>
   item.name+' — '+(Number.isFinite(item.minimumHorizontalClearanceLowerBound)?item.minimumHorizontalClearanceLowerBound.toFixed(2)+' м':'не ограничен')+
   (Number.isFinite(item.minimumIntermediatePolygonClearance)?
    '; промежуточная выборка '+item.minimumIntermediatePolygonClearance.toFixed(2)+' м':'')
  ).join('; ')+'.':'';
 const wheel=metrics?.limitingWheelClearance;
 if(!wheel||!Number.isFinite(wheel.minimumClearanceLowerBound)){
  return 'Индивидуальный зазор колёс не определён.'+perAxle+perWheel+adaptive+cap+incomplete+axleSpacingReference+controlTransitions+surfaceReference+mirrorSummary;
 }
 const detail=wheel.limitingDetail||{};
 const obstacle=detail.obstacleAtReference||detail.obstacle||'не выделено';
 const location=detail.kind==='segment-circumscribed-envelope-lower-bound'||
  detail.kind==='adaptive-segment-circumscribed-envelope-lower-bound'?
  ' на сегменте от '+Number(detail.distanceAlongRoute).toFixed(1)+' м, '+(detail.gear<0?'задний ход':'вперёд'):
  detail.kind==='sampled-circumscribed-envelope'?
   ' в позе около '+Number(detail.distanceAlongRoute).toFixed(1)+' м пути':'';
 return 'Ограничивающее колесо: '+wheel.name+'; нижняя оценка по описанной оболочке '+
  wheel.minimumClearanceLowerBound.toFixed(2)+' м; препятствие «'+obstacle+'»'+location+
  ' (консервативная геометрическая оценка в пределах заданных параметров).'+perAxle+perWheel+adaptive+cap+incomplete+axleSpacingReference+controlTransitions+surfaceReference+mirrorSummary;
}

function wheelTrackSummaryText(metrics){
 const items=Array.isArray(metrics?.wheelTrackSummary)?metrics.wheelTrackSummary:[];
 if(!items.length)return 'выборочные траектории колёс трёх осей не определены';
 const sampled='выборочные длины траекторий (центр/левое/правое, м): '+
  items.map(item=>'ось '+item.axleIndex+' '+
   item.centerDistance.toFixed(2)+'/'+item.leftWheelDistance.toFixed(2)+'/'+item.rightWheelDistance.toFixed(2)+
   '; внутренняя сторона '+item.innerSideSummary+
   '; максимальная разница внешнего и внутреннего колеса по хордам на сегменте '+
   item.maxOuterMinusInnerPerSample.toFixed(3)).join('; ');
 const integratedAvailable=items.every(item=>
  [item.integratedCenterDistance,item.integratedLeftWheelDistance,item.integratedRightWheelDistance].every(Number.isFinite)
 );
 if(!integratedAvailable){
  const reason=metrics.wheelTrackSegmentsMissingControlMetadata>0?
   'передача и/или угол руля отсутствуют в '+metrics.wheelTrackSegmentsMissingControlMetadata+' сегментах':
   (metrics.wheelTrackTravelMethod==='sampled-chords-only'?
    'stepDistance отсутствует':
    'не все сегменты прошли проверку реконструкции RK4');
  return sampled+'; интегрированная оценка длины пути не выдана ('+reason+').';
 }
 const integrated='оценка длины пути по RK4 и Симпсону (центр/левое/правое, м): '+
  items.map(item=>'ось '+item.axleIndex+' '+
   item.integratedCenterDistance.toFixed(2)+'/'+item.integratedLeftWheelDistance.toFixed(2)+'/'+item.integratedRightWheelDistance.toFixed(2)).join('; ');
 return sampled+'; '+integrated+'; численная оценка внутри кинематической модели, не измерение шин.';
}

function tireTrajectorySummaryText(metrics){
 const result=metrics?.tireTrajectory;
 if(metrics?.tireTrajectoryError)return 'не рассчитаны: '+metrics.tireTrajectoryError;
 if(!result||!Array.isArray(result.tires)||result.tires.length===0)return 'не определены';
 const tires=result.tires.map(tire=>{
  const sampled=Number.isFinite(tire.sampledTravel)?tire.sampledTravel.toFixed(2):'не определена';
  const integrated=Number.isFinite(tire.integratedTravelEstimate)?
   tire.integratedTravelEstimate.toFixed(2):'не выдана';
  return tire.name+' '+sampled+'/'+integrated;
 });
 const integration=result.integratedTravelComplete?
  'RK4 + составной Симпсон, все сегменты реконструированы':
  (result.segmentsMissingControlMetadata>0?
   'интегральная оценка не выдана: передача отсутствует в '+result.segmentsMissingControlMetadata+' сегментах':
   'интегральная оценка не выдана: не все сегменты прошли проверку RK4 или не имеют stepDistance');
 return result.tires.length+' оболочек (выборочная хорда / интегральная оценка, м): '+tires.join('; ')+
  '; '+integration+'; максимальный индикатор уточнения Симпсона '+
  Number(result.maxSegmentRefinementDelta||0).toFixed(6)+' м (не граница ошибки).';
}

function updateRecommendationCard(data={}){
 const fields={
  recommendationStatus:data.status||'Ожидает расчёта',
  recommendationLevel:data.level||'Не рассчитана',
  recommendationStart:data.start||'Сначала постройте маршрут',
  recommendationTurn:data.turn||'Пока не определено',
  recommendationReasons:data.reasons||'Нужен расчёт полной траектории и зазоров',
  recommendationCheck:data.check||'Рекомендация относится только к виртуальной модели'
 };
 for(const [id,value] of Object.entries(fields)){
  const element=$(id);
  if(element)element.textContent=value;
 }
}

function cancelPlannerWorker(reason='Расчёт маршрута отменён.'){
 const reject=plannerReject;
 plannerReject=null;
 if(plannerWorker){plannerWorker.terminate();plannerWorker=null;}
 plannerRequestId++;
 if(reject)reject(new Error(reason));
}

function runPlannerWorker(options,onProgress){
 cancelPlannerWorker('Запущен новый расчёт маршрута.');
 if(typeof Worker==='undefined')return Promise.reject(new Error('Этот браузер не поддерживает фоновый расчёт маршрута. Сцена симулятора сохранена; путь не построен.'));
 const requestId=plannerRequestId;
 return new Promise((resolve,reject)=>{
  let settled=false;
  let worker;
  let timeout;
  const finish=(error,value)=>{
   if(settled)return;
   settled=true;
   clearTimeout(timeout);
   if(worker)worker.terminate();
   if(plannerWorker===worker)plannerWorker=null;
   if(plannerReject===cancel)plannerReject=null;
   if(error)reject(error);else resolve(value);
  };
  const cancel=reason=>finish(new Error(reason));
  try{
   worker=new Worker('./planner-worker.js?v=20261202-02');
   plannerWorker=worker;
   plannerReject=cancel;
   timeout=setTimeout(()=>finish(new Error('Фоновый расчёт превысил 90 секунд и был остановлен. Попробуйте более близкую конечную точку.')),90000);
   worker.onmessage=event=>{
    const data=event.data||{};
    if(data.id!==requestId)return;
    if(data.type==='progress'){
     if(onProgress)onProgress(data.progress);
    }else if(data.type==='result')finish(null,data.result);
    else if(data.type==='error')finish(new Error(data.message||'Ошибка фонового планировщика.'));
   };
   worker.onerror=event=>finish(new Error('Ошибка фонового расчёта: '+(event.message||'не удалось запустить worker.')));
   worker.onmessageerror=()=>finish(new Error('Не удалось прочитать ответ планировщика.'));
   worker.postMessage({id:requestId,options});
  }catch(error){
   finish(error);
  }
 });
}

async function buildRoute(){
 const token=++routeBuildToken;
 cancelPlannerWorker('Предыдущий расчёт заменён новым.');
 const settings=readSettings();
 $('planRoute').disabled=false;
 if(!settings.ok){
  if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: параметры модели некорректны.');
  plannedRoute=[];alternativeRoutes=[];routeGoal=null;routeAssessment=null;
  $('alternativeRouteSelect').style.display='none';
  $('alternativeRouteSelect').value='';
  $('routeAdvice').textContent='Расчёт заблокирован: проверьте параметры модели. '+settings.errors.join(' ');
  $('difficultyAdvice').textContent='Сложность не рассчитана из-за некорректных параметров.';
  draw();
  return;
 }
 if(!showObstacles){
  if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: проверка препятствий отключена.');
  plannedRoute=[];alternativeRoutes=[];routeGoal=null;routeAssessment=null;
  $('alternativeRouteSelect').style.display='none';
  $('alternativeRouteSelect').value='';
  $('routeAdvice').textContent='Нельзя рассчитать готовность к автопроезду: включите «Препятствия» и повторно постройте маршрут.';
  $('difficultyAdvice').textContent='Сложность не рассчитана: проверка препятствий отключена.';
  updateRecommendationCard({status:'Проверка препятствий отключена',level:'Не рассчитана',start:'Начало манёвра не назначается',turn:'Автопроезд заблокирован',reasons:'Контроль препятствий выключен; прежний маршрут очищен',check:'Включите препятствия и постройте новый маршрут.'});
  draw();
  return;
 }

 const currentSceneObstacles=sceneObstacles();
 if(perceptionModeActive&&perceptionFrameStale){
  if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: кадр LiDAR/камер устарел.');
  plannedRoute=[];alternativeRoutes=[];routeGoal=null;routeAssessment=null;
  $('alternativeRouteSelect').style.display='none';
  $('alternativeRouteSelect').value='';
  $('planRoute').disabled=false;
  $('routeAdvice').textContent='Расчёт заблокирован: данные LiDAR/камер устарели или были очищены. демонстрационные препятствия не подставляются вместо реальной сцены. Получите новый корректный кадр датчиков.';
  $('difficultyAdvice').textContent='Сложность и зазор не оцениваются без свежих данных окружающей среды. Виртуальный автопроезд заблокирован до поступления нового кадра.';
  updateRecommendationCard({status:'Данные датчиков устарели',level:'Не рассчитана',start:'Ожидание нового кадра',turn:'Рекомендация заблокирована',reasons:'Актуальная карта препятствий отсутствует',check:'Не используйте демонстрационную карту вместо реальных данных датчиков.'});
  draw();
  return;
 }
 const liveScanSampling=perceptionObjectVisibilitySummary?.lidarRayEvidence?.scanSampling||null;
 const scanReadinessBlocker=perceptionScanReadinessBlocker(liveScanSampling);
 if(perceptionModeActive&&scanReadinessBlocker){
  invalidateRouteForSettingsChange();
  $('routeAdvice').textContent='Расчёт заблокирован: '+scanReadinessBlocker+'. Получите согласованные актуальные сканы обязательных LiDAR и плоскостей.';
  $('difficultyAdvice').textContent='Сложность и зазоры не оцениваются: временная согласованность обязательных измерений не подтверждена.';
  updateRecommendationCard({status:'Синхронизация датчиков не подтверждена',level:'Не рассчитана',start:'Ожидание актуальных сканов',turn:'Рекомендация заблокирована',reasons:scanReadinessBlocker,check:'Не используйте предыдущую карту для оценки маршрута.'});
  draw();
  return;
 }

 if(perceptionModeActive){
  if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: физическая модель автопоезда не подтверждена.');
  plannedRoute=[];alternativeRoutes=[];routeGoal=null;routeAssessment=null;
  $('alternativeRouteSelect').style.display='none';
  $('alternativeRouteSelect').value='';
  $('planRoute').disabled=false;
  $('routeAdvice').textContent='Рекомендация для реального движения заблокирована: физическая модель конкретного тягача и трёхосного полуприцепа не прошла проверку и калибровку. Диагностический расчёт в виртуальном режиме не является разрешением на движение.';
  $('difficultyAdvice').textContent='Сложность реального манёвра не оценивается: отсутствует подтверждённая модель трёхосной тележки и проверенная калибровка габаритов.';
  updateRecommendationCard({status:'Реальная рекомендация заблокирована',level:'Не подтверждена',start:'Начало манёвра не назначается',turn:'Не давать команду водителю',reasons:'Не подтверждены динамика тележки, геометрия конкретного автопоезда и испытания на закрытой площадке',check:'Используйте только диагностический режим. Не начинайте движение по расчёту TruckVision.'});
  draw();
  return;
 }
 const gx=Number($('goalX').value);
 const gy=Number($('goalY').value);
 const headingDegrees=Number($('goalHeading').value);
 const headingToleranceDegrees=Number($('goalHeadingTolerance').value);
 const articulationLimitDegrees=Number($('goalArticulationLimit').value);
 if(![gx,gy,headingDegrees,headingToleranceDegrees,articulationLimitDegrees].every(Number.isFinite)||
    headingDegrees< -180||headingDegrees>180||
    headingToleranceDegrees<1||headingToleranceDegrees>45||
    articulationLimitDegrees<1||articulationLimitDegrees>45){
  $('routeAdvice').textContent='Проверьте координаты и допуски конечного положения: курс от −180° до 180°, допуски от 1° до 45°.';
  return;
 }

 alternativeRoutes=[];
 $('alternativeRouteSelect').style.display='none';
 $('alternativeRouteSelect').value='';
 const startState={...state};
 const heading=headingDegrees*Math.PI/180;
 const headingTolerance=headingToleranceDegrees*Math.PI/180;
 const maxTerminalArticulation=articulationLimitDegrees*Math.PI/180;
 const goal={x:gx,y:gy,heading};
 routeGoal={...goal,positionTolerance:0.9,headingTolerance,maxTerminalArticulation};
 plannedRoute=[];
 routeAssessment=null;
 $('planRoute').disabled=true;
 $('routeAdvice').textContent='Запускаю фоновый расчёт траектории…';
 $('difficultyAdvice').textContent='Проверяю полный контур тягача и полуприцепа, включая задний ход…';
 updateRecommendationCard({status:'Идёт расчёт',start:'Сравниваю варианты движения вперёд и назад',turn:'Определяется планировщиком',reasons:'Проверяются контуры тягача, кабины и полуприцепа',check:'Окончательная рекомендация появится после проверки зазоров и погрешностей'});
 draw();

 const mobile=window.matchMedia&&window.matchMedia('(max-width: 600px)').matches;
 try{
  const result=await runPlannerWorker({
   // Live sensor geometry must fail closed until the trailer model is safety-validated.
   requireSafetyGrade:perceptionModeActive,
   start:startState,
   goal,
   positionTolerance:routeGoal.positionTolerance,
   headingTolerance:routeGoal.headingTolerance,
   maxTerminalArticulation:routeGoal.maxTerminalArticulation,
   params:{...cfg},
   obstacles:currentSceneObstacles,
   gateGeometry:gateGeometryForPlanner(),
   maxExpansions:mobile?4500:12000,
   alternativeMaxExpansions:mobile?2200:4500,
   maxCandidatePoseReplayStates:mobile?120000:300000,
   maxJointUncertaintyReplayStates:mobile?120000:300000,
   maxJointReplanExpansions:mobile?750000:1500000,
   maxArticulationDegrees:ARTICULATION_STOP_DEMO_DEG,
   costTolerance:0.25,
   minClearance:0.65,
   measurementUncertainty:cfg.measurementUncertainty,
   obstaclePositionUncertainty:cfg.obstaclePositionUncertainty,
   obstacleSizeUncertainty:cfg.obstacleSizeUncertainty,
   vehicleFootprintUncertainty:cfg.vehicleFootprintUncertainty,
   vehicleParameterBounds:vehicleParameterBoundsFromSettings(),
   initialPoseUncertainty:{
    positionX:cfg.initialPositionXUncertainty,
    positionY:cfg.initialPositionYUncertainty,
    tractorHeadingDeg:cfg.initialTractorHeadingUncertaintyDeg,
    trailerHeadingDeg:cfg.initialTrailerHeadingUncertaintyDeg
   },
   bounds:{minX:-20,maxX:42,minY:-20,maxY:20}
  },progress=>{
   if(token!==routeBuildToken)return;
   const parameterText=progress.parameterScenario?'параметры: '+progress.parameterScenario+' ('+progress.parameterScenarioIndex+'/'+progress.parameterScenarioCount+'); ':'';
   const geometryText=progress.geometryScenario==='expanded-geometry-envelope'?'расширенная геометрия; ':progress.geometryScenario==='nominal-geometry'?'номинальная геометрия; ':'';
   const replanText=progress.phase==='joint-replan'?
    'повторная оптимизация '+progress.jointReplanGeometryScenario+'/'+progress.jointReplanPoseScenario+
     ' ('+progress.jointReplanScenarioIndex+'/'+progress.jointReplanScenarioCount+'); ':'';
   const searchModeText=progress.phase==='joint-replan'?'поиск первых действий: ':
    progress.scenario==='reserve'?'поиск с резервом неопределённости: ':'базовый поиск: ';
   const scenarioText=replanText+parameterText+geometryText+searchModeText;
   const candidateText=progress.candidateIndex?'кандидат '+progress.candidateIndex+'/'+progress.candidateCount+'; суммарно проверено ':'проверено ';
   $('routeAdvice').textContent='Рассчитываю варианты траектории… '+scenarioText+candidateText+progress.expanded+
    ' из '+progress.maxExpansions+' состояний; до цели '+
    progress.goalDistance.toFixed(1)+' м; ошибка курса '+
    (Number.isFinite(progress.headingError)?(progress.headingError*180/Math.PI).toFixed(1)+'°':'не задана')+
    '; угол сочленения '+(progress.articulationAngle*180/Math.PI).toFixed(1)+'°.';
  });
  if(token!==routeBuildToken)return;
  const jointCoverage=result.jointUncertaintyCoverage||{
   status:'not-evaluated',evaluated:false,passed:false,
   note:'Worker не вернул совместную проверку геометрии и исходной позы.'
  };
  const jointRecommendationSensitivity=result.jointRecommendationSensitivity||{
   ok:false,status:jointCoverage.status==='not-applicable'?'not-applicable':'not-assessed',
   stable:false,recommendation:null,
   note:'Worker не вернул сравнение первых действий по совместным сценариям.'
  };
  const jointReplanSensitivity=result.jointReplanSensitivity||{
   ok:false,status:jointCoverage.status==='not-applicable'?'not-applicable':'not-assessed',
   stable:false,recommendation:null,reason:'missing-worker-result',
   note:'Повторная оптимизация не вернула результат.'
  };
  const jointRecommendationRequired=jointCoverage.status!=='not-applicable';
  const jointReplanResolved=!jointRecommendationRequired||
   (jointReplanSensitivity.ok===true&&
    jointReplanSensitivity.status==='stable-across-sampled-joint-reoptimized-scenarios'&&
    !!jointReplanSensitivity.recommendation);
  const matchesJointReplanAction=candidate=>{
   if(!jointRecommendationRequired)return true;
   if(!jointReplanResolved||!candidate||!Array.isArray(candidate.states))return false;
   const action=candidate.recommendation||planner.recommendStart(candidate.states);
   const expected=jointReplanSensitivity.recommendation;
   if(!action||!expected)return false;
   const fields=['initialGear','firstTurn','steeringWheelDirection','firstTurnGear','tractorYawDirection','firstTurnAfterGearChange'];
   if(fields.some(field=>(action[field]??null)!==(expected[field]??null)))return false;
   const actualDistance=Number.isFinite(action.firstTurnDistance)?action.firstTurnDistance:null;
   const expectedDistance=Number.isFinite(expected.firstTurnDistance)?expected.firstTurnDistance:null;
   return actualDistance===null||expectedDistance===null?
    actualDistance===expectedDistance:
    Math.abs(actualDistance-expectedDistance)<=0.25+1e-9;
  };
  const fixedCandidateJointRecommendationSensitivity=result.fixedCandidateJointRecommendationSensitivity||
   jointRecommendationSensitivity;
  const fixedCandidateChangedScenarios=Array.isArray(fixedCandidateJointRecommendationSensitivity.changedScenarios)?
   fixedCandidateJointRecommendationSensitivity.changedScenarios:[];
  const fixedCandidateAmbiguousScenarios=Array.isArray(fixedCandidateJointRecommendationSensitivity.ambiguousScenarios)?
   fixedCandidateJointRecommendationSensitivity.ambiguousScenarios:[];
  const describeJointScenario=item=>[item.geometryScenario,item.scenario].filter(Boolean).join('/');
  const changedFixedScenarioNames=[...new Set(fixedCandidateChangedScenarios.map(describeJointScenario).filter(Boolean))].slice(0,5);
  const ambiguousFixedScenarioNames=[...new Set(fixedCandidateAmbiguousScenarios.map(describeJointScenario).filter(Boolean))].slice(0,5);
  const jointRecommendationNote=
   (fixedCandidateJointRecommendationSensitivity.note?
    ' Сравнение исходных фиксированных кандидатов: '+fixedCandidateJointRecommendationSensitivity.note:'')+
   (fixedCandidateChangedScenarios.length?
    ' В сравнении фиксированных кандидатов первое действие меняется'+
     (changedFixedScenarioNames.length?' в сценариях '+changedFixedScenarioNames.join(', '):' в '+fixedCandidateChangedScenarios.length+' сценариях')+'.':'')+
   (fixedCandidateAmbiguousScenarios.length?
    ' В сравнении фиксированных кандидатов первое действие неоднозначно'+
     (ambiguousFixedScenarioNames.length?' в сценариях '+ambiguousFixedScenarioNames.join(', '):' в '+fixedCandidateAmbiguousScenarios.length+' сценариях')+'.':'');
  const jointReplanNote=jointReplanSensitivity.note?
   ' Повторная оптимизация каждого совместного сценария: '+jointReplanSensitivity.note:
   jointRecommendationRequired?
    ' Повторная оптимизация каждого совместного сценария не подтверждена ('+jointReplanSensitivity.status+').':'';
  const jointCoverageNote=(result.reason==='uncertainty-sensitive-start'?
   ' Совместная проверка зазора выполняется отдельно для каждого консервативного кандидата; показываются только прошедшие.':
   result.reason==='ambiguous-start'?
    ' Совместная проверка зазора доступна отдельно для каждого кандидатного маршрута; единого выбранного маршрута пока нет.':
    (jointCoverage.note?' Совместная проверка зазора: '+jointCoverage.note:'')); 
  const jointAdviceNote=jointRecommendationNote+jointReplanNote+jointCoverageNote;

  const positionChange=Math.hypot(state.x-startState.x,state.y-startState.y);
  const headingChange=Math.abs(norm(state.psi-startState.psi));
  if(positionChange>0.05||headingChange>0.01){
   $('routeAdvice').textContent='Расчёт отменён: положение или курс тягача изменились во время поиска. Остановите модель и постройте путь заново.';
   $('difficultyAdvice').textContent='Сложность не рассчитана: исходное положение изменилось.';
   return;
  }


  
if(result.reason==='search-incomplete'||result.reason==='geometry-search-incomplete'){
 if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: поиск начальных действий не завершён.');
 plannedRoute=[];
 alternativeRoutes=[];
 routeAssessment=null;
 const chooser=$('alternativeRouteSelect');
 if(chooser){chooser.innerHTML='<option value="">Поиск не завершён</option>';chooser.style.display='none';}
 const incomplete=result.incompleteActions||
  result.reserveFailure?.incompleteActions||
  result.envelopeFailure?.incompleteActions||[];
 const actionNames=incomplete.map(item=>item.label).filter(Boolean);
 const actionNote=actionNames.length?
  ' Не завершены проверки: '+actionNames.join('; ')+'.':'';
 const geometrySearch=result.reason==='geometry-search-incomplete'||
  result.geometrySensitivity?.status==='envelope-search-incomplete';
 $('routeAdvice').textContent=geometrySearch?
  'Поиск в расширенной геометрической оболочке не завершён: достигнут лимит расширений до проверки всех необходимых начальных действий. Рекомендация и виртуальный автопроезд заблокированы.'+actionNote:
  'Поиск не завершён: достигнут лимит расширений до проверки всех необходимых начальных действий. Найденные варианты не считаются полным сравнением; сторона и передача не рекомендованы.'+actionNote;
 $('difficultyAdvice').textContent='Это ограничение вычислительного поиска, а не доказательство отсутствия маршрута. Увеличьте допустимый вычислительный бюджет или уточните сцену и повторите расчёт. Не уменьшайте геометрические и измерительные резервы ради получения рекомендации.';
 draw();
 return;
}

if(result.reason==='geometry-sensitive-start'||result.reason==='geometry-envelope-no-route'){
 if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: геометрическая неопределённость не подтверждает выбранный старт.');
 plannedRoute=[];
 routeAssessment=null;
 const geometry=result.geometrySensitivity||{};
 const gate=geometry.gateGeometryUncertainty;
 const gateNote=gate&&gate.enabled?
  ' Совместная оболочка ворот: чистая ширина '+Number(gate.nominalClearWidth).toFixed(2)+' → '+Number(gate.conservativeClearWidth).toFixed(2)+' м; толщина косяка '+Number(gate.nominalPostWidth).toFixed(2)+' → '+Number(gate.conservativePostWidth).toFixed(2)+' м; глубина '+Number(gate.nominalDepth).toFixed(2)+' → '+Number(gate.conservativeDepth).toFixed(2)+' м; центр ±'+Number(gate.positionUncertaintyPerAxis).toFixed(2)+' м по X/Y; курс ±'+Number(gate.headingUncertaintyDeg).toFixed(2)+'°.':
  '';
 const perObstacleCount=Math.max(0,Number(geometry.perObstaclePoseEnvelopeCount)||0);
 const perObstacleNote=perObstacleCount?
  ' Отдельно сравнивались номинальные и консервативные контуры '+perObstacleCount+' препятствий с индивидуальной погрешностью.':
  '';
 const describeStartAction=action=>{
  if(!action)return 'не определено';
  const gear=action.initialGear===1?'вперёд':action.initialGear===-1?'назад':'передача не определена';
  const steering=action.steeringWheelDirection??action.firstTurn;
  const turn=steering==='left'?'руль влево':
   steering==='right'?'руль вправо':'направление руля не определено';
  const yaw=action.tractorYawDirection==='left'?'курс тягача меняется влево':
   action.tractorYawDirection==='right'?'курс тягача меняется вправо':'направление курса не определено';
  const distance=Number.isFinite(action.firstTurnDistance)?
   ' через '+action.firstTurnDistance.toFixed(2)+' м':'';
  const turnGear=action.firstTurnGear===1?'вперёд':
   action.firstTurnGear===-1?'назад':'';
  const after=action.firstTurnAfterGearChange?' после переключения передачи':'';
  return gear+', '+turn+distance+(turnGear?' (на '+turnGear+after+')':'')+'; '+yaw;
 };
 const comparison=geometry.comparison;
 const comparisonLabels=geometry.status==='start-action-changed-under-clearance-reserve'?
  {nominal:'В расширенной геометрии при обычном требуемом зазоре',
   reserve:'В расширенной геометрии с резервом зазора'}:
  {nominal:'Номинально',reserve:'С учётом ограниченной геометрии'};
 const comparisonNote=comparison&&comparison.nominalAction&&comparison.reserveAction?
  ' '+comparisonLabels.nominal+': '+describeStartAction(comparison.nominalAction)+
  '. '+comparisonLabels.reserve+': '+describeStartAction(comparison.reserveAction)+
  '. Изменились поля: '+(comparison.changedFields||[]).map(field=>({
    firstTurn:'сторона поворота руля',
    tractorYawDirection:'направление изменения курса тягача',
    firstTurnDistance:'расстояние до первого рулевого действия',
    initialGear:'начальная передача',
    turnGear:'передача при первом рулевом действии'
   }[field]||field)).join(', ')+'.':
  '';
 const clearanceEvidence=comparison?.clearanceEvidence;
 const describeClearanceEvidence=(label,evidence)=>{
  if(!evidence)return '';
  const obstacle=evidence.limitingObstacle;
  const part=evidence.limitingVehiclePart;
  const lowerBound=evidence.minimumClearanceLowerBound;
  if(!obstacle&&!part&&!Number.isFinite(lowerBound))return '';
  return ' '+label+': ближайшее ограничение — '+
   (obstacle?'«'+obstacle+'»':'препятствие не идентифицировано')+
   (part?' ('+part+')':'')+
   (Number.isFinite(lowerBound)?', нижняя оценка зазора '+lowerBound.toFixed(2)+' м':'')+'.';
 };
 const nominalClearanceNote=describeClearanceEvidence('Номинальный маршрут',clearanceEvidence?.nominal);
 const reserveClearanceNote=describeClearanceEvidence('Маршрут с учётом погрешности',clearanceEvidence?.reserve);
 const obstacleChangeNote=clearanceEvidence?.limitingObstacleChanged&&
  clearanceEvidence.nominal?.limitingObstacle&&clearanceEvidence.reserve?.limitingObstacle?
  ' Ограничивающее препятствие в двух сценариях различается: «'+
   clearanceEvidence.nominal.limitingObstacle+'» → «'+
   clearanceEvidence.reserve.limitingObstacle+'».':'';
 const clearanceNote=nominalClearanceNote+reserveClearanceNote+obstacleChangeNote;
 if(result.reason==='geometry-sensitive-start'){
  $('routeAdvice').textContent='Начальное действие меняется при одновременном учёте заданной геометрической неопределённости. Сторона и передача не выбраны; номинальный и консервативный маршруты требуют разных действий.'+comparisonNote+clearanceNote+gateNote+perObstacleNote;
  $('difficultyAdvice').textContent='Рекомендация неустойчива к заданным границам погрешности препятствий и внешних габаритов автопоезда. Уточните геометрию рулеткой и повторите расчёт. Проверяется ограниченная оболочка, не все возможные комбинации ошибок.'+comparisonNote+clearanceNote+gateNote+perObstacleNote;
 }else if(geometry.status==='ambiguous-under-envelope'){
  $('routeAdvice').textContent='В расширенной геометрической оболочке остаются несколько близких вариантов с разными начальными действиями. Однозначная сторона и передача не выбраны; виртуальный автопроезд заблокирован.'+gateNote+perObstacleNote;
  $('difficultyAdvice').textContent='Погрешность оставляет неоднозначность между вариантами манёвра. Уточните положение препятствий и геометрию автопоезда; отсутствие единственной рекомендации не означает, что другие траектории невозможны.'+gateNote+perObstacleNote;
 }else{
  $('routeAdvice').textContent='Поиск в расширенной геометрической оболочке не подтвердил маршрут в заданном лимите вычислений. Это не доказывает невозможность других маршрутов; рекомендация не выдаётся.'+gateNote+perObstacleNote;
  $('difficultyAdvice').textContent='Автопроезд заблокирован: выбранный маршрут не подтверждён при расширении геометрии препятствий и автопоезда. Не уменьшайте резерв только ради получения маршрута.'+gateNote+perObstacleNote;
 }
 $('difficultyAdvice').textContent+=' Границы проверки: положение препятствия ±'+Number(geometry.obstaclePositionUncertainty||0).toFixed(2)+' м по каждой оси; ошибка полного размера препятствия ±'+Number(geometry.obstacleSizeUncertainty||0).toFixed(2)+' м; расширение каждой внешней грани автопоезда '+Number(geometry.vehicleFootprintUncertainty||0).toFixed(2)+' м. Кинематические размеры проверяются отдельно при ненулевых допусках: совместные крайние сценарии плюс середины диапазонов по одному параметру; это не полный перебор всех комбинаций и не непрерывный worst-case анализ.';
 draw();
 return;
}

if(result.reason==='parameter-sensitive-start'||result.reason==='parameter-scenario-unavailable'){
 if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: совместная неопределённость физических размеров не подтверждает начальное действие.');
 plannedRoute=[];
 routeAssessment=null;
 const sensitivity=result.parameterSensitivity||{};
 const scenarioName=sensitivity.failedScenario||'совместная комбинация параметров';
 const values=(sensitivity.failedParameters||[]).map(item=>
  item.key+'='+Number(item.value).toFixed(3)+' м ('+item.side+')'
 ).join('; ');
 const coverageText=sensitivity.coverage==='pairwise-endpoint-covering-array'?
  'Проверено парное покрытие крайних значений для каждой пары активных параметров; дополнительно проверены середины отдельных диапазонов по одному параметру. Все многопараметрические внутренние сочетания не проверялись.':
  sensitivity.coverage==='full-endpoint-combinations'?
  'Проверены все сочетания нижних и верхних границ активных параметров (до трёх параметров), а также середина каждого диапазона отдельно. Совместные внутренние сочетания не проверялись.':
  'Покрытие неопределённости физических размеров не подтверждено.';
 if(result.reason==='parameter-sensitive-start'){
  $('routeAdvice').textContent='Начальное действие меняется в сценарии «'+scenarioName+'»'+
   (values?': '+values:'')+'. Изменились поля: '+(sensitivity.changedFields||[]).join(', ')+
   '. Сторона и передача не выбраны; виртуальный автопроезд заблокирован.';
  $('difficultyAdvice').textContent='Рекомендация зависит от совместного изменения физических размеров тягача/полуприцепа. Уточните геометрию по документам и контрольным измерениям, затем повторите расчёт.';
 }else{
  const validation=(sensitivity.validationErrors||[]).join(' ');
  $('routeAdvice').textContent='Для сценария «'+scenarioName+'»'+
   (values?' ('+values+')':'')+' планировщик не подтвердил допустимую геометрию или маршрут. Причина: '+
   (validation||sensitivity.failureReason||'нет результата')+
   '. Это не доказывает невозможность других траекторий; рекомендация не выдаётся.';
  $('difficultyAdvice').textContent='Проверка диапазона физических параметров не завершена для всех сценариев. Уточните совместимость размеров по документации/измерениям и повторите расчёт; номинальный маршрут не считается устойчивым.';
 }
 $('difficultyAdvice').textContent+=' '+coverageText;
 draw();
 return;
}

if(result.reason==='uncertainty-sensitive-start'){
   if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: рекомендация меняется при учёте погрешности измерений.');
   plannedRoute=[];
   routeAssessment=null;
   const conservativeCandidates=Array.isArray(result.conservativeCandidateRoutes)?result.conservativeCandidateRoutes:[];
   const hasPoseUnverifiedCandidate=conservativeCandidates.some(candidate=>
    Array.isArray(candidate?.states)&&candidate.states.length>=2&&
    candidate.initialPoseSensitivity?.ok!==true
   );
   alternativeRoutes=conservativeCandidates.filter(candidate=>
    Array.isArray(candidate?.states)&&candidate.states.length>=2&&
    candidate.initialPoseSensitivity?.ok===true&&
    (!jointRecommendationRequired||
     (jointReplanResolved&&matchesJointReplanAction(candidate)&&
      candidate.jointUncertaintyCoverage?.evaluated===true&&
      candidate.jointUncertaintyCoverage?.passed===true))
   );
   const chooser=$('alternativeRouteSelect');
   chooser.innerHTML='<option value="">Выберите консервативный вариант…</option>';
   alternativeRoutes.forEach((candidate,index)=>{
    const option=document.createElement('option');
    option.value=String(index);
    option.textContent='Консервативный вариант '+(index+1)+' — '+candidate.label;
    chooser.appendChild(option);
   });
   chooser.style.display=alternativeRoutes.length?'block':'none';
   const sensitivity=result.sensitivity||{};
   const describeAction=action=>{
    if(!action)return 'не выбрано';
    const gear=action.initialGear<0?'назад':'вперёд';
    const steering=action.steeringWheelDirection??action.firstTurn;
    const turn=steering==='left'?'руль влево':
     steering==='right'?'руль вправо':'без значимого поворота руля';
    const yaw=action.tractorYawDirection==='left'?'курс тягача влево':
     action.tractorYawDirection==='right'?'курс тягача вправо':'курс не определён';
    return gear+', '+turn+'; '+yaw;
   };
   $('routeAdvice').textContent='Рекомендация чувствительна к погрешности: базовый поиск ('+
    Number(sensitivity.nominalRequiredClearance||0).toFixed(2)+' м требуемого зазора) дал '+describeAction(sensitivity.comparison?.nominalAction)+
    ', а повторный поиск с резервом '+Number(sensitivity.measurementUncertainty||0).toFixed(2)+
    ' м на каждую сторону ('+Number(sensitivity.reserveRequiredClearance||0).toFixed(2)+
    ' м требуемого зазора) дал '+describeAction(sensitivity.comparison?.reserveAction)+
    '. Однозначная сторона и передача не выбраны.'+
    (hasPoseUnverifiedCandidate&&!alternativeRoutes.length?
     ' Ни один консервативный кандидат не прошёл сценарную проверку исходной позы; ручной выбор и виртуальный автопроезд заблокированы.':'')+
    jointAdviceNote;
   $('difficultyAdvice').textContent=alternativeRoutes.length?
    (jointRecommendationRequired?
     'Показаны только консервативные варианты, которые совпадают с устойчивым первым действием повторной оптимизации всех проверенных совместных сценариев и прошли собственную проверку зазора/цели. После выбора траектория будет проверена ещё раз.':
     'Найден консервативный вариант с увеличенным запасом зазора. Выберите его в списке: после выбора программа отдельно проверит траекторию.')+
     ' Различие базового и резервного поиска остаётся отмеченным; это конечная проверка, а не полный анализ распределения ошибок камеры и геометрии автомобиля.'+
     jointAdviceNote:
    hasPoseUnverifiedCandidate?
     'Консервативные кандидаты скрыты: их сценарная проверка исходной позы не завершена или не пройдена. Уточните положение тягача и полуприцепа и положительные допуски X/Y и обоих курсов; затем постройте маршрут заново.':
    (jointRecommendationRequired&&!jointReplanResolved?
     'Консервативные кандидаты скрыты: совместная повторная оптимизация не подтвердила одно и то же первое действие. '+(jointReplanSensitivity.note||''):
     'Маршрут не подтверждён даже консервативным поиском. Уточните размеры ворот и препятствий и повторите расчёт.')+
     ' Это ограниченная проверка погрешности, а не полный анализ распределения ошибок камеры и геометрии автомобиля.';
   updateRecommendationCard({
    status:alternativeRoutes.length?'Требуется ручной выбор':'Рекомендация заблокирована',
    level:alternativeRoutes.length?'Консервативные кандидаты':'Не подтверждена',
    start:alternativeRoutes.length?'Выберите проверенный вариант':'Нужны новые измерения или другая сцена',
    turn:'Сторона и направление не выбираются автоматически',
    reasons:jointReplanSensitivity.note||sensitivity.note||'Базовый и резервный поиск дали разные первые действия.',
    check:'После выбора будет выполнена повторная проверка. Не считайте виртуальную модель гарантией безопасного проезда.'
   });
   draw();
   return;
  }
  if(result.reason==='uncertainty-no-route'){
   if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: маршрут не подтверждён с резервом неопределённости.');
   plannedRoute=[];
   routeAssessment=null;
   const sensitivity=result.sensitivity||{};
   $('routeAdvice').textContent='В базовом сценарии маршрут-кандидат найден, но повторный поиск с резервом '+
    Number(sensitivity.measurementUncertainty||0).toFixed(2)+' м на каждую сторону потребовал зазор '+
    Number(sensitivity.reserveRequiredClearance||result.requiredClearance||0).toFixed(2)+
    ' м и не нашёл допустимого пути в заданном лимите вычислений. Это не доказывает невозможность других маршрутов. Маршрут не выбран.';
   $('difficultyAdvice').textContent='Сложность и рекомендация не подтверждены с учётом заданной погрешности. Увеличивать допуски или уменьшать резерв только ради получения маршрута нельзя считать подтверждением безопасности.';
   draw();
   return;
  }
  if(result.reason==='ambiguous-start'){
   if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: начальные варианты манёвра неоднозначны.');
   plannedRoute=[];
   alternativeRoutes=Array.isArray(result.candidateRoutes)?result.candidateRoutes.filter(candidate=>
    Array.isArray(candidate.states)&&candidate.states.length>=2&&candidate.initialPoseSensitivity?.ok===true&&
    (!jointRecommendationRequired||
     (jointReplanResolved&&matchesJointReplanAction(candidate)&&
      candidate.jointUncertaintyCoverage?.evaluated===true&&candidate.jointUncertaintyCoverage?.passed===true))
   ):[];
   routeAssessment=null;
   const chooser=$('alternativeRouteSelect');
   chooser.innerHTML='<option value="">Выберите вариант траектории…</option>';
   alternativeRoutes.forEach((candidate,index)=>{
    const option=document.createElement('option');
    option.value=String(index);
    option.textContent='Вариант '+(index+1)+' — '+candidate.label+' · балл '+candidate.cost.toFixed(2);
    chooser.appendChild(option);
   });
   chooser.style.display=alternativeRoutes.length?'block':'none';
   if(!alternativeRoutes.length){
    const poseBudgetExceeded=result.recommendationPoseSensitivity?.status==='candidate-pose-screen-budget-exceeded';
    const jointNotAssessed=jointRecommendationRequired&&!jointReplanResolved;
    $('routeAdvice').textContent=jointNotAssessed?
     'Номинальные варианты найдены, но ни один не имеет полной совместной проверки геометрии и исходной позы. Сторона и направление не рекомендуются; виртуальный автопроезд заблокирован.'+jointAdviceNote:
     poseBudgetExceeded?
      'Номинальные варианты найдены, но сравнение исходной позы не выполнено из-за вычислительного лимита. Сторона и направление не рекомендуются; виртуальный автопроезд заблокирован.':
      'Номинально найдено несколько вариантов с разными первыми действиями, но ни один не прошёл собственную проверку зазора и достижения цели во всех 17 сценариях исходной позы. Сторона и направление не рекомендуются; виртуальный автопроезд заблокирован.';
    $('difficultyAdvice').textContent=jointNotAssessed?
     (jointReplanSensitivity.note||jointRecommendationSensitivity.note||'Уменьшите сложность сцены или используйте более короткий маршрут; не уменьшайте резервы погрешности.'):
     poseBudgetExceeded?
      (result.recommendationPoseSensitivity?.note||'Уменьшите сложность сцены или используйте более короткий маршрут; не уменьшайте резервы погрешности.'):
      'Уточните начальное положение и независимые допуски X/Y и курсов тягача/полуприцепа, затем постройте маршрут заново. Конечная сценарная проверка не является непрерывной гарантией.';
    updateRecommendationCard({
     status:'Нет устойчивого варианта',level:'Не определена',
     start:'Сторона начала не выбрана',turn:'Ни один вариант не прошёл все совместные сценарии',
     reasons:(jointReplanSensitivity.note||jointRecommendationSensitivity.note||result.recommendationPoseSensitivity?.note||'Начальные действия неоднозначны или сценарная проверка неполна'),
     check:'Виртуальный автопроезд заблокирован.'
    });
    draw();
    return;
   }
   const poseRecommendationNote=result.recommendationPoseSensitivity?.note||'';
   const alternatives=alternativeRoutes.map(candidate=>{
    const action=candidate.recommendation||planner.recommendStart(candidate.states);
    const gear=action.initialGear<0?'задний ход':'вперёд';
    const steering=action.steeringWheelDirection??action.firstTurn;
    const turn=steering==='left'?'руль влево':
     steering==='right'?'руль вправо':'без значимого поворота';
    const yaw=action.tractorYawDirection==='left'?'курс тягача влево':
     action.tractorYawDirection==='right'?'курс тягача вправо':'курс не определён';
    return candidate.label+': '+gear+', '+turn+', '+yaw+', эвристический балл '+Number(candidate.cost).toFixed(2);
   }).join('; ');
   const geometrySensitivity=result.geometrySensitivity||{};
   const gateUncertainty=geometrySensitivity.gateGeometryUncertainty;
   const gateEnvelopeNote=gateUncertainty?.enabled&&geometrySensitivity.status==='nominal-ambiguous'?
    ' Совместная оболочка погрешности ворот не проверялась: номинальный поиск уже неоднозначен. Сначала нужно устранить неоднозначность стартовых действий; отсутствие проверки оболочки не трактуется как устойчивость.':'';
   $('routeAdvice').textContent='Найдено несколько близких по эвристической стоимости вариантов с разными начальными действиями. Однозначная сторона и передача не выбраны. '+alternatives+'. Балл объединяет длину пути, переключения, пиковый угол и запас зазора; это не вероятность безопасности и не доказательство глобального оптимума. '+poseRecommendationNote+gateEnvelopeNote+jointAdviceNote;
   const reserveNote=result.sensitivity?.status==='reserve-ambiguous'?' Повторный поиск с резервом неопределённости также дал неоднозначные варианты.':'';
   $('difficultyAdvice').textContent='Показаны '+alternativeRoutes.length+' траекторий, прошедших собственную проверку исходной позы и совместную геометрию/позу. Выбор и автопроезд заблокированы до ручного выбора. '+reserveNote+' '+poseRecommendationNote+gateEnvelopeNote+jointAdviceNote;
   updateRecommendationCard({status:'Несколько вариантов',level:'Не определена',start:'Сторона начала не выбрана: варианты близки по оценке',turn:alternatives||'Сравните варианты в списке',reasons:'Разные варианты требуют разных первых действий; автоматически выбирать сторону нельзя',check:'Выберите вариант вручную; после выбора программа повторно оценит маршрут.'+jointAdviceNote});
   draw();
   return;
  }
  plannedRoute=result.ok?result.states:[];
  if(plannedRoute.length<2){
   routeAssessment=null;
   const closestText=result.closest?
    ' Ближайшее найденное положение: '+result.goalDistance.toFixed(1)+' м до цели'+
    (Number.isFinite(result.headingError)?', ошибка курса '+(result.headingError*180/Math.PI).toFixed(1)+'°':'')+
    ', угол сочленения '+(result.articulationAngle*180/Math.PI).toFixed(1)+'°.':'';
   $('routeAdvice').textContent=result.reason==='start-collision'?
    'Маршрут не построен: текущая модель уже пересекается с препятствием. Сначала измените начальное положение.':
    result.reason==='start-clearance-insufficient'?
    'Маршрут не построен: начальный зазор '+result.startClearance.toFixed(2)+' м меньше требуемого резерва '+result.requiredClearance.toFixed(2)+' м. Увеличьте расстояние до препятствий и повторите расчёт.':
    'Не найден путь, который одновременно достигает координат, заданного курса тягача и допустимого угла полуприцепа. Проверено '+result.expanded+
    ' состояний.'+closestText+' Попробуйте изменить конечный курс, допуски или начальное положение.';
   $('difficultyAdvice').textContent='Автопроезд не разрешён: кинематический планировщик не подтвердил траекторию.';
   draw();
   return;
  }

  const m=routeMetrics(plannedRoute,result.minimumClearanceLowerBound,result.sweptClearanceDetail,result.trajectoryClearance);
  const poseSensitivity=result.initialPoseSensitivity||{
   ok:false,status:'not-assessed',reason:'missing-worker-result',
   note:'Проверка неопределённости исходной позы не вернула результат.'
  };
  m.initialPoseSensitivity=poseSensitivity;
  const poseRawClearance=Number(poseSensitivity.minimumClearanceLowerBound);
  if(Number.isFinite(poseRawClearance)){
   const poseEffectiveClearance=poseRawClearance-2*cfg.measurementUncertainty;
   m.clearanceLowerBound=Math.min(Number.isFinite(m.clearanceLowerBound)?m.clearanceLowerBound:Infinity,poseRawClearance);
   m.effectiveClearance=Math.min(Number.isFinite(m.effectiveClearance)?m.effectiveClearance:Infinity,poseEffectiveClearance);
   m.poseScenarioEffectiveClearance=poseEffectiveClearance;
   m.reasons.push('минимальная комбинированная нижняя оценка в сценариях исходной позы '+poseRawClearance.toFixed(2)+' м; после резерва измерения '+poseEffectiveClearance.toFixed(2)+' м; ограничивающий сценарий '+(poseSensitivity.limitingScenario||'не определён'));
  }
  if(!poseSensitivity.ok){
   m.clearanceInsufficient=true;
   m.level='Не пройден';
   m.reasons.push('неопределённость исходной позы не подтверждена: '+
    (poseSensitivity.note||poseSensitivity.reason||poseSensitivity.status||'нет результата'));
  }else{
   m.reasons.push('фиксированный маршрут повторно интегрирован для номинала и 16 угловых сценариев; проверены контуры и колёса по расширенным геометрическим границам, но это не непрерывная граница и не повторная оптимизация начального действия');
  }
  routeAssessment=m;
  routeAssessment.jointUncertaintyCoverage=jointCoverage;
  const jointRawClearance=jointCoverage.minimumClearanceLowerBound;
  if(Number.isFinite(jointRawClearance)){
   const jointEffectiveClearance=jointRawClearance-2*cfg.measurementUncertainty;
   m.clearanceLowerBound=Math.min(Number.isFinite(m.clearanceLowerBound)?m.clearanceLowerBound:Infinity,jointRawClearance);
   m.effectiveClearance=Math.min(Number.isFinite(m.effectiveClearance)?m.effectiveClearance:Infinity,jointEffectiveClearance);
   m.jointScenarioEffectiveClearance=jointEffectiveClearance;
   m.reasons.push('минимальная нижняя оценка зазора в совместных сценариях геометрии и исходной позы '+jointRawClearance.toFixed(2)+' м; после резерва измерения '+jointEffectiveClearance.toFixed(2)+' м');
  }
  if(jointCoverage.status!=='not-applicable'&&
     !(jointCoverage.evaluated===true&&jointCoverage.passed===true)){
   m.clearanceInsufficient=true;
   m.level='Не пройден';
   m.reasons.push('совместная проверка диапазонов геометрии и исходной позы не завершена или выявила отказ: '+
    (jointCoverage.note||jointCoverage.reason||jointCoverage.status||'нет результата'));
  }else if(jointCoverage.status==='stable-across-sampled-joint-geometry-pose-scenarios'){
   m.reasons.push(jointCoverage.note);
  }
  const recommendationPoseSensitivity=result.recommendationPoseSensitivity||{
   ok:false,status:'not-assessed',stable:false,reason:'missing-worker-result',
   note:'Сравнение первых действий по сценариям исходной позы не вернуло результат.'
  };
  routeAssessment.recommendationPoseSensitivity=recommendationPoseSensitivity;
  routeAssessment.jointRecommendationSensitivity=jointRecommendationSensitivity;
  routeAssessment.fixedCandidateJointRecommendationSensitivity=fixedCandidateJointRecommendationSensitivity;
  routeAssessment.jointReplanSensitivity=jointReplanSensitivity;
  routeAssessment.jointReplannedRoute=result.jointReplannedRoute||null;
  const summarizeFixedCandidate=candidate=>({
   index:candidate?.index??null,label:candidate?.label||null,
   cost:Number.isFinite(candidate?.cost)?candidate.cost:null,
   recommendation:candidate?.recommendation||null,
   initialPoseSensitivity:candidate?.initialPoseSensitivity?{
    ok:candidate.initialPoseSensitivity.ok===true,
    status:candidate.initialPoseSensitivity.status||'not-assessed',
    scenarioCount:candidate.initialPoseSensitivity.scenarioCount??null,
    scenariosEvaluated:candidate.initialPoseSensitivity.scenariosEvaluated??null
   }:null,
   jointUncertaintyCoverage:candidate?.jointUncertaintyCoverage?{
    evaluated:candidate.jointUncertaintyCoverage.evaluated===true,
    passed:candidate.jointUncertaintyCoverage.passed===true,
    status:candidate.jointUncertaintyCoverage.status||'not-assessed',
    minimumClearanceLowerBound:candidate.jointUncertaintyCoverage.minimumClearanceLowerBound??null,
    completedCrossProductScenarioCount:candidate.jointUncertaintyCoverage.completedCrossProductScenarioCount??0
   }:null,
   jointReplanSensitivity:candidate?.jointReplanSensitivity?{
    stable:candidate.jointReplanSensitivity.stable===true,
    status:candidate.jointReplanSensitivity.status||'not-assessed',
    reason:candidate.jointReplanSensitivity.reason||null
   }:null
  });
  routeAssessment.fixedCandidateRoutes=Array.isArray(result.fixedCandidateRoutes)?
   result.fixedCandidateRoutes.map(summarizeFixedCandidate):[];
  routeAssessment.fixedConservativeCandidateRoutes=Array.isArray(result.fixedConservativeCandidateRoutes)?
   result.fixedConservativeCandidateRoutes.map(summarizeFixedCandidate):[];
  const jointRecommendationUnstable=jointRecommendationRequired&&!jointReplanResolved;
  const jointRouteCoverageUnverified=jointRecommendationRequired&&
   !(jointCoverage.evaluated===true&&jointCoverage.passed===true);
  const jointRecommendationBlocked=jointRecommendationUnstable||jointRouteCoverageUnverified;
  const routeControlMetadataComplete=routeAssessment?.maneuverControlMetadataComplete===true;
  const routeControlMetadataSummary=routeAssessment?.maneuverControlMetadataSummary||
   'передача и/или рулевой угол отсутствуют либо не подтверждены в движущихся сегментах';
  const legacyRecommendationUnstable=!recommendationPoseSensitivity.ok||
   ['changed','ambiguous','no-feasible-candidate-in-pose-scenario'].includes(recommendationPoseSensitivity.status);
  const unstableRecommendation=!routeControlMetadataComplete||!poseSensitivity.ok||jointRecommendationBlocked||
   (!jointRecommendationRequired&&legacyRecommendationUnstable);
  if(unstableRecommendation){
   if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: первое действие меняется или неоднозначно при проверке исходной позы.');
   const robustCandidates=routeControlMetadataComplete&&Array.isArray(result.candidateRoutes)?
    result.candidateRoutes.filter(candidate=>
     Array.isArray(candidate?.states)&&candidate.states.length>=2&&candidate.initialPoseSensitivity?.ok===true&&
     (!jointRecommendationRequired||
      (jointReplanResolved&&matchesJointReplanAction(candidate)&&
       candidate.jointUncertaintyCoverage?.evaluated===true&&candidate.jointUncertaintyCoverage?.passed===true))
    ):[];
   alternativeRoutes=robustCandidates;
   plannedRoute=[];
   routeAssessment=null;
   const chooser=$('alternativeRouteSelect');
   chooser.innerHTML='<option value="">Выберите вручную вариант, прошедший 17 сценариев…</option>';
   robustCandidates.forEach((candidate,index)=>{
    const action=candidate.recommendation||planner.recommendStart(candidate.states);
    const gear=action?.initialGear<0?'назад':'вперёд';
    const steering=action?.steeringWheelDirection??action?.firstTurn;
    const turn=steering==='left'?'руль влево':steering==='right'?'руль вправо':'без значимого поворота';
    const option=document.createElement('option');
    option.value=String(index);
    option.textContent=(candidate.label||'вариант '+(index+1))+' — '+gear+', '+turn+
     '; балл '+Number(candidate.cost).toFixed(2);
    chooser.appendChild(option);
   });
   chooser.style.display=robustCandidates.length?'block':'none';
   chooser.value='';
   const changed=(recommendationPoseSensitivity.changedScenarios||[]).slice(0,5);
   const ambiguous=(recommendationPoseSensitivity.ambiguousScenarios||[]).slice(0,5);
   const jointChanged=(jointRecommendationSensitivity.changedScenarios||[]).slice(0,5);
   const jointAmbiguous=(jointRecommendationSensitivity.ambiguousScenarios||[]).slice(0,5);
   const replanChanged=(jointReplanSensitivity.changedScenarios||[]).slice(0,5);
   const replanAmbiguous=(jointReplanSensitivity.ambiguousScenarios||[]).slice(0,5);
   const scenarioNames=[...new Set([
    ...changed.map(item=>item.scenario),
    ...ambiguous.map(item=>item.scenario),
    ...jointChanged.map(item=>(item.geometryScenario||'геометрия')+'/'+(item.scenario||'поза')),
    ...jointAmbiguous.map(item=>(item.geometryScenario||'геометрия')+'/'+(item.scenario||'поза')),
    ...replanChanged.map(item=>(item.geometryScenario||'геометрия')+'/'+(item.poseScenario||'поза')),
    ...replanAmbiguous.map(item=>(item.geometryScenario||'геометрия')+'/'+(item.poseScenario||'поза'))
   ])];
   const scenarioText=scenarioNames.length?' Сценарии: '+scenarioNames.join(', ')+
    ((changed.length+ambiguous.length)>5?' и другие.':'.'):'';
   const nominal=recommendationPoseSensitivity.nominalAction;
   const actionText=action=>{
    if(!action)return 'не определено';
    const gear=action.initialGear<0?'назад':'вперёд';
    const steering=action.steeringWheelDirection??action.firstTurn;
    const turn=steering==='left'?'руль влево':steering==='right'?'руль вправо':'без значимого поворота';
    const yaw=action.tractorYawDirection==='left'?'курс тягача влево':
     action.tractorYawDirection==='right'?'курс тягача вправо':'курс тягача не определён';
    return gear+', '+turn+'; '+yaw;
   };
   const nominalText=nominal?' Номинальный сценарий: '+actionText(nominal)+'.':'';
   const poseBudgetExceeded=recommendationPoseSensitivity.status==='candidate-pose-screen-budget-exceeded';
   const jointBudgetExceeded=jointReplanSensitivity.reason==='joint-replan-budget-exceeded'||
    jointRecommendationSensitivity.reason==='joint-replay-budget-exceeded'||
    jointCoverage.reason==='joint-replay-budget-exceeded';
   const selectedPoseFailed=!poseSensitivity.ok;
   const instabilityReason=!routeControlMetadataComplete?
    'Сторона и направление начала манёвра не выдаются: '+routeControlMetadataSummary+'.':
    jointRecommendationBlocked?
    'Единая сторона и направление начала манёвра не подтверждены: повторная оптимизация совместных сценариев геометрии и исходной позы не завершилась, изменила действие или не подтвердила зазор.':
    selectedPoseFailed?
     'Номинально выбранная траектория не прошла сценарную проверку исходной позы; автоматически её не запускаю.':
     'Единую сторону и направление начала манёвра автоматически не выбираю: сравнение фиксированных вариантов меняется или остаётся неоднозначным при изменении исходной позы.';
   $('routeAdvice').textContent=!routeControlMetadataComplete?
    'Рекомендация стороны и направления заблокирована: '+routeControlMetadataSummary+'. Уточните и подтвердите управляющие данные каждого движущегося сегмента; значения по умолчанию не используются.':
    robustCandidates.length?
    instabilityReason+nominalText+scenarioText+
     ' Выберите вручную вариант, который прошёл собственную проверку зазора и цели во всех 17 сценариях исходной позы и совместной геометрии.':
    jointBudgetExceeded?
     'Маршрут и рекомендация заблокированы: совместное сравнение первых действий превысило вычислительный бюджет. Используйте более короткую траекторию/меньше альтернатив; не уменьшайте допуски.'+scenarioText:
    jointRecommendationBlocked?
     'Маршрут и рекомендация заблокированы: сравнение первых действий по совместным сценариям неустойчиво/не завершено либо выбранная траектория не прошла собственную совместную проверку зазора и цели. Уточните измерения и повторите расчёт; не уменьшайте резервы погрешности.'+scenarioText:
    poseBudgetExceeded?
     'Маршрут и рекомендация заблокированы: сравнение кандидатов по исходной позе не выполнено из-за вычислительного лимита. Уменьшите сложность сцены или используйте более короткий маршрут; не уменьшайте резервы погрешности.'+scenarioText:
     selectedPoseFailed?
      'Номинально выбранная траектория не прошла сценарную проверку исходной позы, и ни один альтернативный вариант не прошёл все 17 сценариев. Уточните измерения или начальное положение и повторите расчёт.'+scenarioText:
      'Маршрут и рекомендация заблокированы: ни один найденный вариант не прошёл все 17 сценариев исходной позы. Уточните измерения или исходное положение и повторите расчёт.'+scenarioText;
   $('difficultyAdvice').textContent=!routeControlMetadataComplete?
    'Сложность манёвра и первое действие не оценены: '+routeControlMetadataSummary+'. Виртуальный автопроезд заблокирован до получения подтверждённых данных передачи и рулевого угла.'+
     (routeAssessment?.reasons?.length?' '+routeAssessment.reasons.filter(reason=>reason.includes('сложность манёвра не оценена')).join(' '):''):
    'Для каждого конечного совместного сценария выполнен отдельный ограниченный поиск вариантов первых действий; сравнение использует эвристический балл длины, переключений, угла сочленения и зазора. Это не глобальный оптимум, не непрерывная граница и не доказательство безопасности.'+
     (recommendationPoseSensitivity.note?' '+recommendationPoseSensitivity.note:'')+jointRecommendationNote+jointReplanNote;
   updateRecommendationCard({
    status:!routeControlMetadataComplete?'Управляющие данные неполные':
     jointRecommendationBlocked?'Совместная рекомендация не подтверждена':
     !poseSensitivity.ok?'Номинальный маршрут не прошёл проверку':
     robustCandidates.length?'Рекомендация неоднозначна':'Нет подтверждённого варианта',
    level:'Не определена',
    start:'Сторона начала автоматически не выбрана',
    turn:!routeControlMetadataComplete?'Подтвердите передачу и рулевой угол каждого движущегося сегмента':
     robustCandidates.length?'Выберите вариант вручную':'Ни один вариант не прошёл все сценарии',
    reasons:!routeControlMetadataComplete?routeControlMetadataSummary:
     (jointReplanSensitivity.note||jointRecommendationSensitivity.note||recommendationPoseSensitivity.note||'Сравнение первых действий не подтверждено')+scenarioText,
    check:!routeControlMetadataComplete?'Виртуальный автопроезд заблокирован: управляющие данные неполные.':
     'Не выдаю единую рекомендацию. Даже ручной вариант остаётся только результатом ограниченной виртуальной проверки.'
   });
   draw();
   return;
  }
  const recommendationComparison=result.recommendationComparison||
   planner.compareStartCandidates([{states:plannedRoute,cost:result.length,label:'одиночный маршрут'}],{costTolerance:0.25});
  const recommendation=result.recommendation||
   (recommendationComparison.ok?
    (recommendationComparison.recommendation||recommendationComparison.bestCandidate.recommendation):
    planner.recommendStart(plannedRoute));
  const ambiguousFields=recommendationComparison.ok?recommendationComparison.ambiguousFields:[];
  const firstGear=recommendation.initialGear;
  const gearText=ambiguousFields.includes('initialGear')?
   'передача начала не выбрана: близкие варианты расходятся':
   firstGear<0?'начать задним ходом':'начать движением вперёд';
  let firstTurnText='первый участок пройти прямо; значимого поворота руля в рассчитанном маршруте не найдено';
  if(ambiguousFields.includes('firstTurn')){
   firstTurnText='сторона первого рулевого действия не выбрана: близкие по стоимости варианты расходятся';
  }else if(recommendation.firstTurn){
   const steering=recommendation.steeringWheelDirection??recommendation.firstTurn;
   const side=steering==='left'?'повернуть руль влево':'повернуть руль вправо';
   const timing=recommendation.firstTurnDistance<=0.3?'сразу':'примерно через '+recommendation.firstTurnDistance.toFixed(1)+' м';
   const turnGear=ambiguousFields.includes('turnGear')?'при неоднозначной передаче':
    recommendation.firstTurnGear<0?'задним ходом':'вперёд';
   const gearNote=recommendation.firstTurnAfterGearChange?' после переключения на движение '+turnGear:' при движении '+turnGear;
   const yawSide=ambiguousFields.includes('tractorYawDirection')?'направление изменения курса неоднозначно':
    recommendation.tractorYawDirection==='left'?'курс тягача начнёт меняться влево':'курс тягача начнёт меняться вправо';
   firstTurnText=side+' '+timing+gearNote+'; '+yawSide;
  }
  const recommendationNote=recommendationComparison.status==='single-candidate'?
   ' Найден только '+(result.candidatesFound||1)+' из '+(result.candidatesAttempted||1)+' проверенных стартовых вариантов; остальные не подтвердили путь в заданном лимите поиска, поэтому преимущество стороны не доказано.':
   recommendationComparison.status==='preferred'?
   ' Выбран меньший эвристический балл среди '+(result.candidatesFound||1)+' найденных стартовых вариантов из '+(result.candidatesAttempted||1)+'; это ограниченное сравнение, не доказательство глобального оптимума.':
   ' Показано начальное действие найденного маршрута без подтверждённого сравнения альтернатив.';
  const selectionEvidence=result.recommendationEvidence||null;
  const describeEvidenceAction=action=>{
   if(!action)return 'действие не определено';
   const gear=action.initialGear<0?'назад':'вперёд';
   const steering=action.steeringWheelDirection??action.firstTurn;
   const turn=steering==='left'?'руль влево':steering==='right'?'руль вправо':'без значимого поворота руля';
   const yaw=action.tractorYawDirection==='left'?'курс тягача влево':
    action.tractorYawDirection==='right'?'курс тягача вправо':'курс тягача не определён';
   const distance=Number.isFinite(action.firstTurnDistance)?' через '+action.firstTurnDistance.toFixed(2)+' м':'';
   return gear+', '+turn+distance+'; '+yaw;
  };
  const scoreComponentLabels={
   pathLength:'длина маршрута',
   gearChangePenalty:'штраф за переключения',
   articulationPenalty:'штраф за пиковый угол',
   clearancePenalty:'штраф за малый запас зазора'
  };
  const selectionEvidenceText=selectionEvidence?.status==='compared-different-action'?
   (()=>{
    const deltas=Object.entries(selectionEvidence.componentDeltas||{}).map(([key,delta])=>{
     const amount=Math.abs(delta).toFixed(2)+(key==='pathLength'?' м':' балла');
     return (scoreComponentLabels[key]||key)+': '+(delta>1e-9?
      'в пользу выбранного варианта на '+amount:
      delta< -1e-9?'в пользу альтернативы на '+amount:'разницы нет');
    }).join('; ');
    return ' Ближайшая найденная альтернатива с другим первым действием ('+
     describeEvidenceAction(selectionEvidence.alternative.action)+') получила '+
     selectionEvidence.alternative.cost.toFixed(2)+' условных балла против '+
     selectionEvidence.selected.cost.toFixed(2)+' у выбранного варианта; разница '+
     selectionEvidence.scoreDelta.toFixed(2)+' балла. Разложение: '+deltas+
     '. Это объяснение эвристического балла, а не причинное доказательство или вероятность безопасности.';
   })():
   selectionEvidence?.status==='no-different-action-alternative'?
    ' Среди найденных вариантов нет альтернативы с другим первым действием; преимущество стороны отдельно не сравнивалось.':
   selectionEvidence?.status==='score-breakdown-unavailable'?
    ' Найдена альтернатива с другим первым действием, но разложение её эвристического балла недоступно.':'';
  const axleScrubEvidence=selectionEvidence?.axleScrubExposureComparison||{};
  const axleScrubSpacing=axleScrubEvidence.spacingUncertaintyComparison||{};
  const formatScrubInterval=interval=>
   interval&&Number.isFinite(interval.lower)&&Number.isFinite(interval.upper)?
    '['+interval.lower.toFixed(2)+'; '+interval.upper.toFixed(2)+'] м':'не оценено';
  const scrubSpacingStatusLabel=status=>({
   'alternative-lower-within-spacing-bounds':'интервал альтернативы ниже',
   'selected-lower-within-spacing-bounds':'интервал выбранного варианта ниже',
   'ordering-overlaps-within-spacing-bounds':'интервалы перекрываются, порядок не установлен',
   'not-assessed':'не оценено'
  }[status]||'не оценено');
  const axleScrubSpacingText=['complete','partial'].includes(axleScrubSpacing.status)&&
   Array.isArray(axleScrubSpacing.perAxle)?
   ' Интервальное сравнение только по заданным допускам соседних межосевых расстояний: '+
    axleScrubSpacing.perAxle.map(item=>
     'ось '+item.axleIndex+': '+scrubSpacingStatusLabel(item.status)+
     ' (выбранный '+formatScrubInterval(item.selectedInterval)+
     ', альтернатива '+formatScrubInterval(item.alternativeInterval)+')'
    ).join('; ')+
    '. Оно не учитывает неопределённость позы, курса, шкворня, рулевой геометрии и интегрирования.':
   axleScrubSpacing.status==='not-assessed'?
    ' Интервальное сравнение по допускам межосевых расстояний не оценено: границы отсутствуют или некорректны.':'';
  const axleScrubEvidenceText=axleScrubEvidence.status==='diagnostic-only'?
   ' Отдельная геометрическая диагностика бокового перемещения трёх осей (не включена в эвристический балл): выбранный вариант '+
    (Number.isFinite(axleScrubEvidence.selectedTotal)?axleScrubEvidence.selectedTotal.toFixed(2)+' м':'не оценён')+
    ', альтернатива '+(Number.isFinite(axleScrubEvidence.alternativeTotal)?axleScrubEvidence.alternativeTotal.toFixed(2)+' м':'не оценена')+
    '; разница альтернатива минус выбранный по осям 1/2/3: '+
    axleScrubEvidence.alternativeMinusSelectedByAxle.map(value=>value.toFixed(2)).join('/')+
    ' м. Это proxy жёсткой геометрии тележки, не фактическое скольжение шин и не критерий безопасности.'+
    axleScrubSpacingText:
   axleScrubEvidence.status==='not-assessed'?
    ' Сравнение бокового перемещения осей между вариантами не оценено полностью и не влияет на выбор первого действия.':'';
  const poseRecommendationNote=recommendationPoseSensitivity.status==='stable'?
   ' Первое действие совпало среди найденных фиксированных кандидатов во всех 17 сценариях исходной позы; это ограниченное сравнение, не повторная оптимизация и не глобальный оптимум.':
   recommendationPoseSensitivity.status==='single-candidate-unverified'?
   ' Найден один допустимый фиксированный кандидат; его действие прошло 17 сценариев, но устойчивость преимущества перед альтернативной стороной не подтверждена.':'';
  const sensitivity=result.sensitivity||{};
  const sensitivityNote=sensitivity.status==='stable-start-action'?
   ' При повторном поиске с дополнительным резервом '+sensitivity.measurementUncertainty.toFixed(2)+
   ' м на каждую сторону (требуемый зазор '+sensitivity.nominalRequiredClearance.toFixed(2)+' → '+
   sensitivity.reserveRequiredClearance.toFixed(2)+' м) начальное действие совпало среди найденных кандидатов.'+
   (sensitivity.candidateCoverageChanged?' Число найденных кандидатов при этом изменилось; сравнение остаётся ограниченным.':''):
   sensitivity.status==='zero-reserve'?' Дополнительный резерв неопределённости равен нулю; повторный поиск не выполнялся.':'';
const geometrySensitivity=result.geometrySensitivity||{};
const gateUncertainty=geometrySensitivity.gateGeometryUncertainty;
const gateGeometryNote=gateUncertainty&&gateUncertainty.enabled?
 ' Геометрия ворот проверена совместной ограниченной оболочкой: чистая ширина '+Number(gateUncertainty.nominalClearWidth).toFixed(2)+' → '+Number(gateUncertainty.conservativeClearWidth).toFixed(2)+' м; толщина косяка '+Number(gateUncertainty.nominalPostWidth).toFixed(2)+' → '+Number(gateUncertainty.conservativePostWidth).toFixed(2)+' м; глубина '+Number(gateUncertainty.nominalDepth).toFixed(2)+' → '+Number(gateUncertainty.conservativeDepth).toFixed(2)+' м; центр ±'+Number(gateUncertainty.positionUncertaintyPerAxis).toFixed(2)+' м по X/Y; курс ±'+Number(gateUncertainty.headingUncertaintyDeg).toFixed(2)+'°. Это сравнение номинального проёма с консервативно расширенными косяками, а не перебор всех независимых реализаций ошибок.':'';
const geometryNote=geometrySensitivity.status==='stable-within-bounded-envelope'?
 ' Дополнительно проверена расширенная геометрия: положение препятствий ±'+geometrySensitivity.obstaclePositionUncertainty.toFixed(2)+' м по каждой оси, ошибка полного размера ±'+geometrySensitivity.obstacleSizeUncertainty.toFixed(2)+' м, внешний контур автопоезда расширен на '+geometrySensitivity.vehicleFootprintUncertainty.toFixed(2)+' м с каждой грани. Параметры wheelbase, hitchOffset и kingpinAxles не варьировались; это ограниченная проверка оболочки, не полный анализ неопределённости.'+gateGeometryNote:
 geometrySensitivity.status==='zero-geometry-bounds'?' Геометрические границы неопределённости заданы нулевыми; расширенная проверка не выполнялась.'+gateGeometryNote:'';
const parameterSensitivity=result.parameterSensitivity||{};
const parameterRanges=Object.entries(parameterSensitivity.suppliedBounds||{}).map(([key,bound])=>
 key+' '+Number(bound.min).toFixed(3)+'–'+Number(bound.max).toFixed(3)+' м'
).join('; ');
const stableParameterStatuses=[
 'stable-across-joint-endpoint-combinations',
 'stable-across-pairwise-endpoint-scenarios',
 'stable-across-one-at-a-time-bounds'
];
const parameterNote=stableParameterStatuses.includes(parameterSensitivity.status)?
 ' Проверено '+parameterSensitivity.testedScenarioCount+' сценариев физических размеров ('+parameterRanges+'); начальное действие совпало среди найденных кандидатов. '+
 (parameterSensitivity.note||'Проверка ограничена заданными сценариями.') :
 parameterSensitivity.status==='not-varied'?
 ' Неопределённости физических размеров не заданы (нулевые допуски означают «не оценивалось», а не доказанную точность).':
 ' Устойчивость к диапазонам физических размеров не подтверждена.';
const parameterAxleScrub=parameterSensitivity.axleScrubSensitivity||{};
const parameterAxleScrubRanges=(parameterAxleScrub.perAxle||[]).map(axle=>
 axle&&axle.status==='sampled'&&Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)?
  'ось '+axle.axleIndex+' '+axle.minimum.toFixed(2)+'–'+axle.maximum.toFixed(2)+' м':
  'ось '+(axle?.axleIndex??'?')+' не оценена'
).join('; ');
const parameterAxleScrubNote=parameterAxleScrub.status==='sampled-envelope-complete'?
 ' Диапазон геометрического бокового proxy по конечным сценариям физических размеров для повторно оптимизированных маршрутов с тем же первым действием: '+parameterAxleScrubRanges+'. Последующие участки маршрутов могли различаться; это не непрерывная граница и не измерение скольжения шин.':
 parameterAxleScrub.status==='partial'?
 ' Диапазон бокового proxy по физическим сценариям оценён частично: '+parameterAxleScrubRanges+'. Неполные сценарии не заменялись нулём.':
 parameterAxleScrub.status==='not-assessed'?
 ' Диапазон бокового proxy по физическим сценариям не оценён; отсутствующие результаты не считаются нулевыми.':'';
const parameterMirrorSensitivity=parameterSensitivity.mirrorClearanceSensitivity||{};
const parameterMirrorRanges=(parameterMirrorSensitivity.perSide||[]).map(side=>
 side&&side.status==='sampled'&&
 Number.isFinite(side.combined3D?.minimum)&&Number.isFinite(side.combined3D?.maximum)&&
 Number.isFinite(side.horizontal?.minimum)&&Number.isFinite(side.horizontal?.maximum)?
  side.name+' 3D '+side.combined3D.minimum.toFixed(2)+'–'+side.combined3D.maximum.toFixed(2)+
   ' м; XY '+side.horizontal.minimum.toFixed(2)+'–'+side.horizontal.maximum.toFixed(2)+' м':
  (side?.name||'зеркало')+' не оценено'
).join('; ');
const parameterMirrorNote=parameterMirrorSensitivity.status==='sampled-envelope-complete'?
 ' Диапазоны комбинированных 3D-нижних и горизонтальных нижних оценок зазора зеркал по конечным сценариям физических размеров: '+parameterMirrorRanges+'. Это выборка сценариев, не непрерывная граница.':
 parameterMirrorSensitivity.status==='partial'?
 ' Диапазоны 3D- и горизонтальных зазоров зеркал по сценариям физических размеров оценены частично: '+parameterMirrorRanges+
  (parameterMirrorSensitivity.notConfiguredScenarioCount>0?
   '; геометрия зеркал отсутствовала в '+parameterMirrorSensitivity.notConfiguredScenarioCount+' сценариях и не считалась свободным зазором':'')+
  (parameterMirrorSensitivity.noObstacleScenarioCount>0?
   '; в '+parameterMirrorSensitivity.noObstacleScenarioCount+' сценариях набор препятствий был пуст':'')+
  '. Отдельный штраф к эвристическому баллу за зеркала не добавлялся.':
 parameterMirrorSensitivity.status==='not-configured'?
  ' Геометрия зеркал не была настроена ни в одном сценарии физических размеров; зазоры зеркал не подтверждены.':
 parameterMirrorSensitivity.status==='no-obstacles'?
  ' В сценариях проверки зеркал не было препятствий; это не является измерением свободного пространства.':'';
const parameterTrailerAxleSensitivity=parameterSensitivity.trailerAxleClearanceSensitivity||{};
const parameterTrailerAxleRanges=(parameterTrailerAxleSensitivity.perAxle||[]).map(axle=>
 axle&&['sampled','partial'].includes(axle.status)&&
 Number.isFinite(axle.minimum)&&Number.isFinite(axle.maximum)&&
 Number.isFinite(axle.left?.minimum)&&Number.isFinite(axle.left?.maximum)&&
 Number.isFinite(axle.right?.minimum)&&Number.isFinite(axle.right?.maximum)?
  'ось '+axle.axleIndex+' общий '+axle.minimum.toFixed(2)+'–'+axle.maximum.toFixed(2)+
   ' м; слева '+axle.left.minimum.toFixed(2)+'–'+axle.left.maximum.toFixed(2)+
   ' м; справа '+axle.right.minimum.toFixed(2)+'–'+axle.right.maximum.toFixed(2)+' м'+
   (axle.axleSpacingUncertaintySources?.includes('common-fallback')?' (общий резервный шаг — допущение)':''):
  'ось '+(axle?.axleIndex??'?')+' не оценена'+
   (axle?.reason==='conditional-on-nominal-axle-position'?' из-за отсутствующего допуска шага':'')
).join('; ');
const hasCommonAxleSpacingFallback=(parameterTrailerAxleSensitivity.perAxle||[]).some(axle=>
 axle?.axleSpacingUncertaintySources?.includes('common-fallback')
);
const axleVerticalUnverifiedNote=parameterTrailerAxleSensitivity.verticalUnverifiedScenarioCount>0?
 ' Вертикальное разделение не подтверждено в '+parameterTrailerAxleSensitivity.verticalUnverifiedScenarioCount+
 ' сценариях; для этих проверок использована горизонтальная оценка без высотного преимущества.':'';
const axleSpacingFallbackNote=hasCommonAxleSpacingFallback?
 ' В части сценариев шаги крайних осей получены из общего резервного параметра; это допущение, а не два независимых измерения.':'';
const parameterTrailerAxleClearanceNote=parameterTrailerAxleSensitivity.status==='sampled-envelope-complete'?
 ' Диапазоны нижних оценок зазора по каждой из трёх осей и отдельно слева/справа для конечных сценариев физических размеров: '+parameterTrailerAxleRanges+'. Это выборка повторно оптимизированных маршрутов, не непрерывная граница.'+axleSpacingFallbackNote+axleVerticalUnverifiedNote:
 parameterTrailerAxleSensitivity.status==='partial'?
 ' Диапазоны зазоров трёх осей по физическим сценариям оценены частично: '+parameterTrailerAxleRanges+
  '. Неполные колейные/шинные калибровки и сценарии с изменившимся первым действием не включались в числовые диапазоны.'+axleSpacingFallbackNote+axleVerticalUnverifiedNote:
 parameterTrailerAxleSensitivity.status==='no-obstacles'?
 ' В сценариях параметрической проверки не было препятствий; зазоры трёх осей не измерялись и не считаются свободными.':
 parameterTrailerAxleSensitivity.status==='not-assessed'?
 ' Параметрические диапазоны зазоров трёх осей не оценены; требуются положительные допуски колей и измеренная ширина групп шин каждой оси. Отсутствующие данные не заменяются нулевым зазором.':'';
 const poseSensitivityNote=poseSensitivity.ok?
  ' Исходная поза повторно интегрирована для номинала и 16 угловых сочетаний X/Y и курсов тягача/полуприцепа; минимальная комбинированная нижняя оценка зазора '+(Number.isFinite(poseSensitivity.minimumClearanceLowerBound)?poseSensitivity.minimumClearanceLowerBound.toFixed(2)+' м':'не определена')+'; проверены контуры и колёса на расширенных геометрических границах. Это конечная проверка фиксированных команд, не непрерывная граница и не повторная оптимизация стороны.':
  ' Неопределённость исходной позы не оценена: задайте положительные допуски X/Y и курсов тягача/полуприцепа; до этого виртуальный автопроезд заблокирован.';

  const peakGearText=m.articulationPeak.gear<0?'задним ходом':'вперёд';
  const sampledAngleGradientText=Number.isFinite(m.articulationPeak.maxSampledAngleChangePerMeterDegrees)?
   'максимальное выборочное изменение на метр пути '+
    m.articulationPeak.maxSampledAngleChangePerMeterDegrees.toFixed(2)+'°/м':
   'изменение на метр не оценено';
  const zeroDistanceAngleText=m.articulationPeak.zeroDistanceAngleChangeCount>0?
   '; изменения угла без перемещения: '+m.articulationPeak.zeroDistanceAngleChangeCount:'';
  const articulationUpperBoundText=m.articulationPeak.articulationUpperBoundComplete===true?
   'межузловая верхняя оценка '+m.articulationPeak.conservativeUpperBoundDegrees.toFixed(1)+
    '° около '+(Number.isFinite(m.articulationPeak.maxInterSegmentUpperBoundDistanceAlongRoute)?
     m.articulationPeak.maxInterSegmentUpperBoundDistanceAlongRoute.toFixed(1):m.articulationPeak.distanceAlongRoute.toFixed(1))+
    ' м пути; Lipschitz-граница предполагает постоянные передачу и рулевой угол, не включает ошибку интегрирования и физические отклонения':
   'межузловая верхняя оценка не рассчитана; виртуальный автопроезд заблокирован';
  const articulationPeakText='выборочный пик угла сочленения '+m.articulationPeak.maxAngleDegrees.toFixed(1)+
   '° на '+m.articulationPeak.distanceAlongRoute.toFixed(1)+' м пути (X '+
   m.articulationPeak.state.x.toFixed(1)+' м, Y '+m.articulationPeak.state.y.toFixed(1)+' м), '+peakGearText+
   '; узлов маршрута '+m.articulationPeak.sampleCount+', максимальный шаг '+
   m.articulationPeak.maxSampleSpacing.toFixed(3)+' м (источник: '+m.articulationPeak.distanceSource+'); максимальная хорда '+
   m.articulationPeak.maxSampleChordSpacing.toFixed(3)+' м; максимальное изменение угла между соседними узлами '+
   m.articulationPeak.maxAdjacentAngleChangeDegrees.toFixed(1)+'°; '+sampledAngleGradientText+
   '; '+articulationUpperBoundText+zeroDistanceAngleText;
  $('routeAdvice').textContent=
   'Начало манёвра: '+gearText+'; первое рулевое действие: '+firstTurnText+
   '. Сторона определяется по первому значимому управляющему углу планировщика (порог 0,08 рад), а не по одному лишь направлению на цель.'+jointAdviceNote+recommendationNote+selectionEvidenceText+axleScrubEvidenceText+sensitivityNote+parameterNote+parameterAxleScrubNote+parameterMirrorNote+parameterTrailerAxleClearanceNote+' Маршрут до точки ('
   gx.toFixed(1)+', '+gy.toFixed(1)+') м; длина '+m.length.toFixed(1)+
   ' м; '+(m.maneuverControlMetadataComplete?
    'переключений передачи: '+m.gearChanges+'; изменений руля: '+m.steeringChanges+
     '; задний ход: '+m.reverseDistance.toFixed(1)+' м':
    'сложность управления не оценена ('+m.maneuverControlMetadataSummary+')')+
   '. Заданный конечный курс '+headingDegrees.toFixed(0)+
   '°; ошибка курса '+m.finalHeadingErrorDeg.toFixed(1)+'°; угол сочленения у цели '+
   m.finalArticulationDeg.toFixed(1)+'° (допуск '+articulationLimitDegrees.toFixed(0)+'°); '+articulationPeakText+'.'+geometryNote+parameterNote+poseSensitivityNote+poseRecommendationNote+jointAdviceNote;

  const closestLocationText=m.clearanceDetail?
   m.clearanceDetail.vehiclePart+(m.clearanceDetail.component?' · '+m.clearanceDetail.component:'')+
   ' рядом с препятствием «'+m.clearanceDetail.obstacle+
   '» около X '+m.clearanceDetail.state.x.toFixed(1)+' м, Y '+
   m.clearanceDetail.state.y.toFixed(1)+' м':
   'не определена (препятствия выключены или зазор бесконечен)';
  const sweptLocationText=m.sweptClearanceDetail&&m.sweptClearanceDetail.kind==='segment-lower-bound'?
   'сегмент X '+m.sweptClearanceDetail.from.x.toFixed(1)+', Y '+m.sweptClearanceDetail.from.y.toFixed(1)+
   ' → X '+m.sweptClearanceDetail.to.x.toFixed(1)+', Y '+m.sweptClearanceDetail.to.y.toFixed(1):
   'отдельный ограничивающий сегмент не выделен';
  const routePartClearanceText=m.clearanceByPart.length?
   m.clearanceByPart.map(part=>{
    const lower=Number.isFinite(part.minimumClearanceLowerBound)?
     part.minimumClearanceLowerBound.toFixed(2)+' м':'не определён';
    const sampled=Number.isFinite(part.minimumSampledClearance)?
     part.minimumSampledClearance.toFixed(2)+' м':'не определён';
    const detail=part.limitingDetail;
    const obstacle=detail?.obstacleAtReference||detail?.obstacle||'препятствие не выделено';
    const component=detail?.componentAtReference||detail?.component;
    const componentText=component?' · '+component:'';
    const obstacleText=detail?.kind==='segment-lower-bound'?
     'препятствие у начала сегмента «'+obstacle+'»'+componentText:
     'препятствие «'+obstacle+'»'+componentText;
    const location=detail?.kind==='segment-lower-bound'?
     'сегмент около '+Number(detail.distanceAlongRoute).toFixed(1)+' м, '+(detail.gear<0?'задний ход':'вперёд'):
     detail?.kind==='sampled-pose'?'поза около '+Number(detail.distanceAlongRoute).toFixed(1)+' м пути':'положение не определено';
    return part.vehiclePart+': выборочный минимум '+sampled+', нижняя оценка '+lower+
     ', '+obstacleText+', '+location;
   }).join('; '):'персональная оценка частей маршрута отсутствует';
  const startActionText=ambiguousFields.includes('initialGear')?
   'Передача начала не выбрана: близкие варианты расходятся':
   firstGear<0?'Начать задним ходом':'Начать движением вперёд';
  const confidenceText=recommendationComparison.status==='single-candidate'?
   'Найден только один подтверждённый вариант; преимущество стороны не доказано.':
   recommendationComparison.status==='preferred'?
   'Сторона выбрана сравнением '+recommendationComparison.candidatesCompared+' найденных вариантов; сравнение ограничено эвристической оценкой.':
   'Сторона показана по найденному маршруту без полного сравнения альтернатив.';
  const clearanceText=Number.isFinite(m.effectiveClearance)?
   'Минимальный эффективный зазор '+m.effectiveClearance.toFixed(2)+' м.':
   'Минимальный эффективный зазор не определён.';
  updateRecommendationCard({
   status:recommendationComparison.status==='single-candidate'?'Предварительная рекомендация':
    recommendationComparison.status==='preferred'?'Сравнение вариантов выполнено':'Оценка маршрута',
   level:m.level,
   start:startActionText,
   turn:firstTurnText,
   reasons:m.reasons.slice(0,4).join('; ')+'. Пиковый угол сочленения '+m.maxBeta.toFixed(1)+'°. '+clearanceText+selectionEvidenceText+axleScrubEvidenceText+parameterAxleScrubNote+parameterTrailerAxleClearanceNote,
   check:confidenceText+geometryNote+parameterNote+parameterTrailerAxleClearanceNote+poseRecommendationNote+jointAdviceNote+' Это учебный расчёт виртуальной модели, не гарантия безопасности.'
  });
  const axleScrubSummaryText=m.axleScrubIntegratedExposureComplete===true&&
   Number.isFinite(m.maxAxleScrubSpeed)&&Array.isArray(m.axleScrubSpeedByAxle)&&
   Array.isArray(m.axleScrubTravelByAxle)&&Number.isFinite(m.axleScrubTravelProxy)?
   'геометрический индикатор боковой скорости крайних осей при расчётной скорости 0,7 м/с '+
    m.maxAxleScrubSpeed.toFixed(3)+' м/с; по осям (передняя/средняя/задняя): '+
    m.axleScrubSpeedByAxle.map(value=>value.toFixed(3)).join('/')+' м/с; накопленный proxy по осям: '+
    m.axleScrubTravelByAxle.map(value=>value.toFixed(2)).join('/')+' м; суммарный proxy '+
    m.axleScrubTravelProxy.toFixed(2)+' м (не модель шин; база длины сегмента: '+
    (m.axleScrubDistanceMethod==='rk4-reconstructed-planner-stepDistance'?'RK4-реконструкция по stepDistance':
     m.axleScrubDistanceMethod==='no-segments'?'маршрут без перемещения':'не подтверждена')+')':
   'геометрический индикатор бокового перемещения трёхосной тележки не оценён полностью; '+
    (Number.isFinite(m.axleScrubSegmentsWithoutKinematicEstimate)?m.axleScrubSegmentsWithoutKinematicEstimate:'неизвестное число')+
    ' сегментов без подтверждённой RK4-реконструкции, полный итог и максимум не выводятся';
  $('difficultyAdvice').textContent=
   'Сложность: '+m.level+'. Причины: '+m.reasons.join('; ')+
   '. Максимальный угол сочленения '+m.maxBeta.toFixed(1)+'°; '+articulationPeakText+'; конечная ошибка курса '+m.finalHeadingErrorDeg.toFixed(1)+
   '°; конечный угол тягач–полуприцеп '+m.finalArticulationDeg.toFixed(1)+'°; '+axleScrubSummaryText+'; выборочные траектории колёс трёх осей (центр/левое/правое, м): '+m.wheelTrackSummary.map(item=>'ось '+item.axleIndex+' '+item.centerDistance.toFixed(2)+'/'+item.leftWheelDistance.toFixed(2)+'/'+item.rightWheelDistance.toFixed(2)+'; внутренняя сторона '+item.innerSideSummary+'; max разница внешнего и внутреннего колеса на сегменте '+item.maxOuterMinusInnerPerSample.toFixed(3)).join('; ')+'; отдельные траектории покрышек: '+tireTrajectorySummaryText(m)+'; длины групп — хорды между узлами маршрута, не непрерывная оценка; минимальный зазор до тестовых препятствий '+
   (Number.isFinite(m.clearance)?m.clearance.toFixed(2)+' м':'не определён')+
   '; ближайшая проверенная часть автопоезда: '+closestLocationText+
   '; нижняя оценка между узлами '+(Number.isFinite(m.clearanceLowerBound)?m.clearanceLowerBound.toFixed(2)+' м':'не ограничена')+
   ' на '+sweptLocationText+' (общая оценка движения контура; точная часть в середине сегмента не атрибутируется)'+
   '; оценки частей вдоль маршрута: '+routePartClearanceText+
   '; '+wheelClearanceSummaryText(m)+
   '; после резерва погрешности: '+(Number.isFinite(m.effectiveClearance)?m.effectiveClearance.toFixed(2)+' м':'не определено')+
   '; устойчивость стартового действия: '+(sensitivity.status==='stable-start-action'?'сохранилось при повторном поиске с увеличенным требуемым зазором':sensitivity.status==='zero-reserve'?'не проверялась из-за нулевого резерва':'не подтверждена')+
   '; столкновение: '+(m.collision?'да':'не выявлено')+
   '. Курс у цели проверен относительно заданного угла и допуска; учебный расчёт, не гарантия безопасности.'+geometryNote+parameterNote+poseRecommendationNote+jointAdviceNote+axleScrubEvidenceText;
  draw();
 }catch(error){
  if(token!==routeBuildToken)return;
  routeAssessment=null;
  plannedRoute=[];
  $('routeAdvice').textContent='Фоновый расчёт не завершён: '+(error&&error.message?error.message:String(error));
  $('difficultyAdvice').textContent='Сложность не рассчитана; автоматический проезд заблокирован.';
  draw();
 }finally{
  if(token===routeBuildToken)$('planRoute').disabled=false;
 }
}
function drawRoute(){
 if(alternativeRoutes.length){
  const colors=['#35c8ef','#ffb74d','#ce93d8','#80cbc4','#ef9a9a'];
  alternativeRoutes.forEach((candidate,index)=>{
   drawLine(candidate.states,colors[index%colors.length],4,[9,6]);
   const point=toScreen(candidate.states[0]);
   ctx.fillStyle=colors[index%colors.length];
   ctx.font='bold 14px system-ui';
   ctx.fillText('Вариант '+(index+1),point.x+10,point.y-10);
  });
  return;
 }
 if(plannedRoute.length<2)return;

 drawLine(plannedRoute,'#ffe082',4,[9,6]);

 // Overlay the sampled center paths of individual tire footprints.
 const tireTracks=routeAssessment?.tireTrajectory?.tires||[];
 tireTracks.forEach(track=>{
  if(!Array.isArray(track.points)||track.points.length<2)return;
  ctx.beginPath();
  track.points.forEach((point,index)=>{
   const screen=toScreen(point);
   if(index===0)ctx.moveTo(screen.x,screen.y);
   else ctx.lineTo(screen.x,screen.y);
  });
  const axleColors=['#81c784','#ffb74d','#ce93d8'];
  ctx.strokeStyle=track.vehiclePart==='тягач'?'#4fc3f7':axleColors[(track.axleIndex-1)%axleColors.length];
  ctx.lineWidth=1.35;
  ctx.globalAlpha=0.72;
  ctx.setLineDash(track.pairPosition==='inner'?[3,3]:[]);
  ctx.stroke();
 });
 ctx.setLineDash([]);
 ctx.globalAlpha=1;

 const swept=routeAssessment&&routeAssessment.sweptClearanceDetail;
 if(swept&&swept.kind==='segment-lower-bound'&&swept.from&&swept.to){
  drawLine([swept.from,swept.to],'#ff8585',3,[4,4]);
 }
 const peak=routeAssessment&&routeAssessment.articulationPeak;
 if(peak&&peak.state){
  const marker=toScreen(peak.state);
  ctx.beginPath();
  ctx.moveTo(marker.x,marker.y-10);
  ctx.lineTo(marker.x+10,marker.y);
  ctx.lineTo(marker.x,marker.y+10);
  ctx.lineTo(marker.x-10,marker.y);
  ctx.closePath();
  ctx.fillStyle='#ffb74d';
  ctx.fill();
  ctx.strokeStyle='#172536';
  ctx.lineWidth=2;
  ctx.stroke();
  ctx.fillStyle='#fff';
  ctx.font='12px system-ui';
  ctx.fillText('β MAX '+peak.maxAngleDegrees.toFixed(1)+'°',marker.x+12,marker.y+16);
 }
 const closest=routeAssessment&&routeAssessment.clearanceDetail;
 if(closest&&closest.state&&Number.isFinite(closest.distance)){
  const marker=toScreen(closest.state);
  ctx.beginPath();
  ctx.arc(marker.x,marker.y,8,0,Math.PI*2);
  ctx.fillStyle='#ff8585';
  ctx.fill();
  ctx.strokeStyle='#fff';
  ctx.lineWidth=2;
  ctx.stroke();
  ctx.fillStyle='#fff';
  ctx.font='12px system-ui';
  ctx.fillText('MIN '+closest.distance.toFixed(2)+' м',marker.x+11,marker.y-9);
 }

 if(routeGoal){
  const z=toScreen(routeGoal);
  ctx.beginPath();
  ctx.arc(z.x,z.y,9,0,Math.PI*2);
  ctx.fillStyle='#ffe082';
  ctx.fill();
  ctx.strokeStyle='#172536';
  ctx.lineWidth=2;
  ctx.stroke();

  ctx.fillStyle='#fff';
  ctx.font='13px system-ui';
  ctx.fillText('ЦЕЛЬ',z.x+12,z.y-10);
  if(Number.isFinite(routeGoal.heading)){
   drawLine([routeGoal,{x:routeGoal.x+1.5*Math.cos(routeGoal.heading),y:routeGoal.y+1.5*Math.sin(routeGoal.heading)}],'#ffe082',3);
  }
 }
}

function drawVehicleDetails(){
 // If steering geometry is unavailable, keep the map responsive and omit
 // the unverified wheel outlines instead of throwing during rendering.
 try{
  if(state.steerKnown!==false&&Number.isFinite(state.steer)){
   physics.wheelFootprints(state,cfg,state.steer).forEach(wheel=>{
    drawPolygon(wheel.polygon,'#050b11');
   });
  }
 }catch(_){}
 // Отдельные зеркальные оболочки отображаются только при введённом измеренном выносе.
 try{
  physics.mirrorPolygons(state,{...cfg,footprintUncertainty:0}).forEach(mirror=>{
   drawPolygon(mirror.polygon,'#143b50');
  });
 }catch(_){} 
 // Кабина: контрастное ветровое стекло и нос автомобиля.
 const windshield=bodyCorners(
  localPoint(state,state.psi,cfg.cabOffset),state.psi,
  cfg.cabFront-0.2,cfg.cabFront-1.1,cfg.cabWidth-0.05
 ).map(toScreen);
 ctx.beginPath();
 windshield.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));
 ctx.closePath();
 ctx.fillStyle='#a7e8f7';
 ctx.globalAlpha=.82;
 ctx.fill();
 ctx.globalAlpha=1;
 ctx.strokeStyle='#e4fbff';
 ctx.lineWidth=2;
 ctx.stroke();
 // Направление движения вперёд.
 const nose=toScreen(localPoint(state,state.psi,5.7));
 const arrowBase=toScreen(localPoint(state,state.psi,4.4));
 ctx.strokeStyle='#fff';
 ctx.fillStyle='#fff';
 ctx.lineWidth=3;
 ctx.beginPath();ctx.moveTo(arrowBase.x,arrowBase.y);ctx.lineTo(nose.x,nose.y);ctx.stroke();
 const left=toScreen(localPoint(state,state.psi,4.7,.28));
 const right=toScreen(localPoint(state,state.psi,4.7,-.28));
 ctx.beginPath();ctx.moveTo(nose.x,nose.y);ctx.lineTo(left.x,left.y);ctx.lineTo(right.x,right.y);ctx.closePath();ctx.fill();
}

function fitSceneCamera(){
 const points=[];
 const add=poly=>{if(Array.isArray(poly))poly.forEach(p=>{if(Number.isFinite(p.x)&&Number.isFinite(p.y))points.push(p);});};
 try{
  add(vehicleCollisionParts(state).flatMap(group=>group.components.map(component=>component.polygon)));
 }catch(_){
  try{physics.vehiclePolygons(state,{...cfg,footprintUncertainty:cfg.vehicleFootprintUncertainty}).forEach(add);}catch(_){}
 }
 if(showObstacles)sceneObstacles().forEach(o=>add(obstaclePolygon(o)));
 if(plannedRoute.length>1)plannedRoute.forEach(p=>points.push({x:p.x,y:p.y}));
 const tireTracks=routeAssessment?.tireTrajectory?.tires||[];
 tireTracks.forEach(track=>track.points?.forEach(point=>points.push({x:point.x,y:point.y})));
 if(!points.length)return;
 const xs=points.map(p=>p.x),ys=points.map(p=>p.y);
 const minX=Math.min(...xs)-2.5,maxX=Math.max(...xs)+2.5;
 const minY=Math.min(...ys)-2.5,maxY=Math.max(...ys)+2.5;
 const spanX=Math.max(8,maxX-minX),spanY=Math.max(5,maxY-minY);
 camera={x:(minX+maxX)/2,y:(minY+maxY)/2};
 SCALE=Math.max(8,Math.min(36,canvas.width/spanX,canvas.height/spanY));
}

function draw(){
 ctx.clearRect(0,0,canvas.width,canvas.height);
 ctx.fillStyle='#102235';
 ctx.fillRect(0,0,canvas.width,canvas.height);

 fitSceneCamera();
 const left=camera.x-canvas.width/(2*SCALE);
 const top=camera.y-canvas.height/(2*SCALE);

 ctx.strokeStyle='#20394e';
 ctx.lineWidth=1;

 for(let x=Math.floor(left/5)*5;
     x<left+canvas.width/SCALE;x+=5){
  const p=toScreen({x,y:camera.y});
  ctx.beginPath();
  ctx.moveTo(p.x,0);
  ctx.lineTo(p.x,canvas.height);
  ctx.stroke();
 }

 for(let y=Math.floor(top/5)*5;
     y<top+canvas.height/SCALE;y+=5){
  const p=toScreen({x:camera.x,y});
  ctx.beginPath();
  ctx.moveTo(0,p.y);
  ctx.lineTo(canvas.width,p.y);
  ctx.stroke();
 }

 drawObstacles();
 drawRoute();
 if(trace.length>1)drawSweptCorridor(trace,'actual');
 if(plannedRoute.length>1)drawSweptCorridor(plannedRoute,'planned');

 if(showTrace&&trace.length>1){
  drawLine(
   trace.map(p=>({x:p.x,y:p.y})),
   '#35c8ef',2
  );
  drawLine(
   trace.map(p=>({x:p.ax,y:p.ay})),
   '#f6bd60',2,[6,4]
  );
 }

 const h=hitchPoint(state);

 physics.vehiclePolygons(state,{...cfg,footprintUncertainty:cfg.vehicleFootprintUncertainty})
  .forEach(poly=>drawEnvelopePolygon(poly,'#ffd18b'));
 const trailerKingpinToFront=cfg.trailerKingpinToFront??1.5;
 drawBody(h,state.psiT,trailerKingpinToFront,-(cfg.trailerLength-trailerKingpinToFront),cfg.trailerWidth,'#315b78');
 drawBody(state,state.psi,cfg.tractorFrontOverhang,-cfg.tractorRearOverhang,cfg.tractorBodyWidth,'#087fa5');
 drawBody(localPoint(state,state.psi,cfg.cabOffset),state.psi,cfg.cabFront,-cfg.cabRear,cfg.cabWidth,'#35c8ef');
 drawVehicleDetails();

 const hp=toScreen(h);
 ctx.beginPath();
 ctx.arc(hp.x,hp.y,5,0,Math.PI*2);
 ctx.fillStyle='#ffd166';
 ctx.fill();

 const rp=toScreen(state);
 ctx.beginPath();
 ctx.arc(rp.x,rp.y,4,0,Math.PI*2);
 ctx.fillStyle='#fff';
 ctx.fill();

 const partClearances=clearanceForVehicleParts(state);
 let liveCollisionParts=[];
 try{liveCollisionParts=vehicleCollisionParts(state);}catch(_){}
 liveCollisionParts.forEach(group=>group.components.forEach(component=>
  drawEnvelopePolygon(component.polygon,partClearances[group.bodyIndex]?.color||'#8ba5b8')
 ));
 ctx.save();
 ctx.textAlign='center';
 ctx.font='bold 16px system-ui';
 ctx.fillStyle='#f3fbff';
 ctx.fillText('VOLVO FH 4×2',rp.x+20,rp.y-27);
 ctx.font='bold 14px system-ui';
 const trailerLabel=toScreen(localPoint(h,state.psiT,-cfg.trailerLength*.48));
 ctx.fillStyle='#f3fbff';
 ctx.fillText('ПОЛУПРИЦЕП · 3 ОСИ',trailerLabel.x,trailerLabel.y+24);
 ctx.restore();
 const mapAlert=partClearances.reduce((best,item)=>item.effective<best.effective?item:best,partClearances[0]||{effective:NaN,name:'геометрия не рассчитана'});
 const hasNumericClearance=Number.isFinite(mapAlert.effective);
 ctx.save();
 ctx.font='bold 15px system-ui';
 ctx.fillStyle=hasNumericClearance?
  (mapAlert.effective<0.45?'#ff7777':mapAlert.effective<1?'#ffd078':'#83e5bb'):
  '#d7b56d';
 const steeringOrientationWarning=mapAlert.steeringOrientationStatus==='unknown-circumscribed-envelope'?
  ' · ориентация передних шин не подтверждена; показана описанная оболочка':'';
 const clearanceLabel=hasNumericClearance?
  mapAlert.effective.toFixed(2)+' м · '+mapAlert.vehiclePart+
  (mapAlert.component?' / '+mapAlert.component:'')+' / '+mapAlert.name+steeringOrientationWarning:
  (mapAlert.name==='нет препятствий'?'ПРЕПЯТСТВИЙ НЕТ':'ЗАЗОР НЕ РАССЧИТАН: '+mapAlert.name)+steeringOrientationWarning;
 ctx.fillText(showObstacles?
  (hasNumericClearance?'НОМИНАЛЬНЫЙ ЗАЗОР: ':'')+clearanceLabel:
  'ПРЕПЯТСТВИЯ НЕ ПРОВЕРЯЮТСЯ',18,28);
 ctx.restore();

 updateReadouts();
 updateAssistant();
}

function updateReadouts(){
 const beta=norm(state.psi-state.psiT);
 const axleDiagnostics=physics.trailerAxleDiagnostics(state,speed,steer,cfg);
 const lateral=Math.abs(
  speed*speed/cfg.wheelbase*Math.tan(steer)
 );
 const gripLimit=cfg.mu*G;
 const brakeLimit=Math.max(
  0.1,Math.min(cfg.brakeDecel,gripLimit)
 );
 const brakeDistance=speed*speed/(2*brakeLimit);

 $('vOut').textContent=Math.abs(speed).toFixed(2)+' м/с';
 $('betaOut').textContent=(beta*180/Math.PI).toFixed(1)+'°';
 $('steerOut').textContent=(steer*180/Math.PI).toFixed(0)+'°';
 $('accelOut').textContent=
  (braking?-brakeLimit:(drive?cfg.maxAccel:0)).toFixed(2)+' м/с²';
 $('latOut').textContent=lateral.toFixed(2)+' м/с²';
 $('stopOut').textContent=brakeDistance.toFixed(1)+' м';
 $('gripOut').textContent=
  lateral>gripLimit?'Предел превышен':'В пределах заданного μ';
 $('distanceOut').textContent=distance.toFixed(1)+' м';
 $('axleScrubOut').textContent=axleDiagnostics.maxAbsLateralVelocity.toFixed(3)+' м/с';
 const cockpitValues={
  cockpitSpeed:Math.abs(speed).toFixed(1)+' м/с',
  cockpitSpeedLarge:Math.abs(speed).toFixed(1)+' м/с',
  cockpitBeta:(beta*180/Math.PI).toFixed(1)+'°',
  cockpitBetaLarge:(beta*180/Math.PI).toFixed(1)+'°',
  cockpitSteer:(steer*180/Math.PI).toFixed(0)+'°'
 };
 Object.entries(cockpitValues).forEach(([id,value])=>{const el=$(id);if(el)el.textContent=value;});
 const cockpitClearance=$('cockpitClearance');
 if(cockpitClearance){
  const assessment=assessScene();
  const nearestLabel=$('cockpitNearest');
  if(!showObstacles){
   cockpitClearance.textContent='—';
   cockpitClearance.style.color='#9bb2c3';
   if(nearestLabel)nearestLabel.textContent='Проверка препятствий отключена';
  }else if(assessment.perceptionDataUnavailable){
   cockpitClearance.textContent='—';
   cockpitClearance.style.color=assessment.collision?'#ff6262':'#ffc45f';
   if(nearestLabel)nearestLabel.textContent='Свежая карта LiDAR/камер недоступна; зазор не рассчитывается'+(assessment.collision?' · пересечение с известным объектом':'');
  }else if(assessment.clearanceGeometryCalibrationIncomplete){
   cockpitClearance.textContent='—';
   cockpitClearance.style.color=assessment.collision?'#ff6262':'#ffc45f';
   if(nearestLabel)nearestLabel.textContent='Геометрия автопоезда не откалибрована; зазор не подтверждён'+(assessment.collision?' · номинальное пересечение':'');
  }else{
   const partClearances=clearanceForVehicleParts(state);
   const nearestPart=partClearances.reduce((best,item)=>item.effective<best.effective?item:best,partClearances[0]||{effective:Infinity});
   const effectiveClearance=nearestPart.effective;
   cockpitClearance.textContent=Number.isFinite(effectiveClearance)?effectiveClearance.toFixed(2)+' м':'—';
   cockpitClearance.style.color=!showObstacles?'#9bb2c3':assessment.collision||effectiveClearance<=0||effectiveClearance<0.45?'#ff6262':effectiveClearance<1?'#ffc45f':'#42d6a0';
   const steeringOrientationWarning=nearestPart.steeringOrientationStatus==='unknown-circumscribed-envelope'?
    ' · ориентация передних шин не подтверждена; использована описанная оболочка':'';
   if(nearestLabel)nearestLabel.textContent=showObstacles&&Number.isFinite(effectiveClearance)?
    nearestPart.name+' · '+nearestPart.vehiclePart+' · после допусков'+steeringOrientationWarning:
    'Проверка препятствий отключена'+steeringOrientationWarning;
  }
 }
 const cockpitStatus=$('cockpitStatus');
 if(cockpitStatus)cockpitStatus.textContent=perceptionModeActive?
  (perceptionFrameStale?'Данные датчиков устарели · автопроезд заблокирован':
   perceptionDataQualityBlocked?'Синхронизация/качество данных датчиков не подтверждены · автопроезд и числовые зазоры заблокированы':
   'Датчики передали '+perceptionObstacles.length+' объектов'):
  'Система готова · демонстрационный режим';
 const cockpitDifficulty=$('cockpitDifficulty');
 if(cockpitDifficulty)cockpitDifficulty.textContent=$('recommendationLevel')?.textContent||'Не рассчитана';

 $('mode').textContent=braking?'Торможение':
  drive>0?'Движение вперёд':
  drive<0?'Движение задним ходом':'Остановлен';

 $('speedLabel').textContent=targetSpeed.toFixed(1)+' м/с';
 $('steerLabel').textContent=(steer*180/Math.PI).toFixed(0)+'°';

 const angle=Math.abs(beta*180/Math.PI);

 const articulationClassification=classifyArticulationAngle(angle);
  if(articulationClassification.status==='unknown'){
  $('mode').textContent='ВНИМАНИЕ: угол сочленения не определён';
  $('mode').style.color='#ff8585';
 }else if(articulationClassification.stop){
  $('mode').textContent='ВНИМАНИЕ: большой угол сочленения';
  $('mode').style.color='#ff8585';
 }else if(articulationClassification.warning){
  $('mode').textContent='Предупреждение: угол сочленения';
  $('mode').style.color='#ffd18b';
 }else{
  $('mode').style.color='#83d6a8';
 }
}

function updateSpeed(dt){
 if($('model').value==='kinematic'){
  speed=drive*targetSpeed;
  if(braking)speed=0;
  return;
 }

 const totalMass=cfg.tractorMass+cfg.trailerMass;
 const rolling=cfg.crr*G;
 const brakeLimit=Math.min(cfg.brakeDecel,cfg.mu*G);
 const driveLimit=Math.min(
  cfg.maxAccel,cfg.engineForce/Math.max(1000,totalMass)
 );

 if(braking){
  const amount=Math.min(Math.abs(speed),brakeLimit*dt);
  speed-=Math.sign(speed)*amount;
  if(Math.abs(speed)<0.01)speed=0;
  return;
 }

 if(drive!==0){
  const desired=drive*targetSpeed;
  const error=desired-speed;
  const accel=clamp(error*1.5,-brakeLimit,driveLimit);

  const lateral=Math.abs(
   speed*speed/cfg.wheelbase*Math.tan(steer)
  );
  const available=Math.sqrt(
   Math.max(0,(cfg.mu*G)**2-lateral*lateral)
  );

  speed+=clamp(accel,-available,available)*dt;
 }else{
  const coast=Math.min(Math.abs(speed),rolling*dt);
  speed-=Math.sign(speed)*coast;
 }

 if(Math.abs(speed)<0.005)speed=0;
}

function stopRoutePlayback(reason){
 routePlayback.active=false;
 routePlayback.paused=false;
 routePlayback.awaitingGearConfirmation=false;
 routePlayback.pendingGear=null;
 routePlayback.currentGear=null;
 $('routeConfirmGear').hidden=true;
 $('routeConfirmGear').disabled=true;
 drive=0;
 braking=false;
 speed=0;
 steer=0;
 if(state&&typeof state==='object'&&!perceptionModeActive){
  state.steer=0;state.steerKnown=true;
 }
 $('steer').value='0';
 $('steerLabel').textContent='0°';
 $('routePause').textContent='Ⅱ Пауза';
 $('mode').textContent='Автопроезд остановлен';
 if(reason){
  routePlayback.stopReason=reason;
  $('routeAdvice').textContent=reason;
 }
 draw();
}

function updateRoutePlayback(){
 if(!routePlayback.active||routePlayback.paused)return;
 if(plannedRoute.length<2){stopRoutePlayback('Нет рассчитанной траектории автопоезда.');return;}
 if(routePlayback.currentGear!==1&&routePlayback.currentGear!==-1){
  stopRoutePlayback('Автопроезд остановлен: текущая передача не подтверждена в состоянии виртуального воспроизведения.');
  return;
 }
 let index=clamp(routePlayback.index||1,1,plannedRoute.length-1);
 const nextGearTransition=planner.nextGearTransitionBoundary(
  plannedRoute,index,routePlayback.currentGear
 );
 if(nextGearTransition&&nextGearTransition.invalid){
  stopRoutePlayback('Автопроезд остановлен: невозможно определить границу передачи — '+nextGearTransition.reason+'. Проверьте управляющие данные маршрута.');
  return;
 }
 const shiftBoundaryIndex=nextGearTransition?
  nextGearTransition.boundaryIndex:plannedRoute.length-1;
 if(nextGearTransition&&shiftBoundaryIndex<index){
  stopRoutePlayback('Автопроезд остановлен: граница смены передачи уже оказалась позади текущего индекса траектории.');
  return;
 }
 while(index<plannedRoute.length-2&&index<shiftBoundaryIndex&&
  Math.hypot(plannedRoute[index].x-state.x,plannedRoute[index].y-state.y)<0.22)index++;
 const controlState=plannedRoute[index];
 if(!controlState||controlState.gearKnown===false||controlState.gear!==routePlayback.currentGear||
    controlState.steerKnown===false||!Number.isFinite(controlState.steer)||Math.abs(controlState.steer)>=Math.PI/2){
  stopRoutePlayback('Автопроезд остановлен: текущий узел не содержит подтверждённые передачу и угол руля.');
  return;
 }
 routePlayback.index=index;
 const gear=routePlayback.currentGear;
 if(nextGearTransition&&index>=shiftBoundaryIndex){
  const boundary=plannedRoute[shiftBoundaryIndex];
  const boundaryDistance=Math.hypot(boundary.x-state.x,boundary.y-state.y);
  if(boundaryDistance<0.025){
   if(Math.abs(speed)>0.02){
    drive=0;braking=true;steer=0;$('steer').value='0';
    $('routeAdvice').textContent='Переключение передачи: виртуальная модель тормозит у границы сегмента до скорости не выше 0,02 м/с. После остановки потребуется отдельное подтверждение; длительность реального переключения неизвестна.';
    return;
   }
   routePlayback.awaitingGearConfirmation=true;
   routePlayback.pendingGear=nextGearTransition.to;
   routePlayback.paused=true;
   drive=0;braking=false;speed=0;steer=0;
   $('steer').value='0';
   $('routeConfirmGear').hidden=false;
   $('routeConfirmGear').disabled=false;
   $('routeAdvice').textContent='Модельная остановка достигнута на границе смены передачи. Нажмите «Подтвердить виртуальное переключение», чтобы продолжить только симуляцию. Реальная передача, сцепление и длительность переключения не измеряются.';
   return;
  }
 }
 let nearest=Infinity;
 for(let i=Math.max(1,index-8);i<Math.min(plannedRoute.length,index+18);i++){
  nearest=Math.min(nearest,Math.hypot(plannedRoute[i].x-state.x,plannedRoute[i].y-state.y));
 }
 if(nearest>1.25){
  stopRoutePlayback('Автопроезд остановлен: модель отклонилась от рассчитанной траектории автопоезда.');
  return;
 }
 const goal=plannedRoute[plannedRoute.length-1];
 if(Math.hypot(goal.x-state.x,goal.y-state.y)<0.65&&nearest<0.8){
  const terminal=planner.goalErrors(state,routeGoal);
  if(terminal.headingError!==null&&terminal.headingError>routeGoal.headingTolerance){
   stopRoutePlayback('Автопроезд остановлен: конечная точка близка, но курс тягача не попал в заданный допуск ('+(terminal.headingError*180/Math.PI).toFixed(1)+'° ошибки).');
  }else if(terminal.articulation>routeGoal.maxTerminalArticulation){
   stopRoutePlayback('Автопроезд остановлен: конечная точка близка, но полуприцеп не выровнен ('+(terminal.articulation*180/Math.PI).toFixed(1)+'°).');
  }else{
   stopRoutePlayback('Виртуальный автопроезд завершён: конечные координаты и ориентация достигнуты в заданных допусках.');
  }
  return;
 }
 let targetIndex=Math.min(plannedRoute.length-1,index+6,shiftBoundaryIndex);
 const target=plannedRoute[targetIndex];
 const dx=target.x-state.x,dy=target.y-state.y;
 const distance=Math.max(0.5,Math.hypot(dx,dy));
 const desiredHeading=Math.atan2(dy,dx)+(gear<0?Math.PI:0);
 const alpha=norm(desiredHeading-state.psi);
 const command=gear*Math.atan2(2*cfg.wheelbase*Math.sin(alpha),distance);
 steer=clamp(command,-28*Math.PI/180,28*Math.PI/180);
 $('steer').value=String(Math.round(steer*180/Math.PI));
 drive=gear;
 braking=false;
 targetSpeed=0.35;
 $('speedSet').value='0.35';
 const safety=assessScene(state);
 const effective=safety.nearest.distance-2*Math.max(0,cfg.measurementUncertainty);
 if(safety.collision||classifyArticulationAngle(safety.beta).blocked||(Number.isFinite(effective)&&effective<0.35)){
  stopRoutePlayback(safety.collision?
   'Автопроезд остановлен перед расчётным столкновением с '+safety.nearest.name+'.':
   classifyArticulationAngle(safety.beta).status==='unknown'?'Автопроезд остановлен: угол сочленения не определён.':
   classifyArticulationAngle(safety.beta).stop?'Автопроезд остановлен: угол сочленения достиг программного порога '+ARTICULATION_STOP_DEMO_DEG+'°.':
   'Автопроезд остановлен: зазор меньше установленного резерва.');
 }
}

function simulationStep(dt){
 if(routePlayback.active&&!routePlayback.paused)updateRoutePlayback();
 updateSpeed(dt);

 const oldX=state.x;
 const oldY=state.y;
 const steps=Math.max(1,Math.ceil(dt/0.01));
 const h=dt/steps;

 for(let i=0;i<steps;i++){
  const previous=state;
  const next=rk4(state,speed,steer,h);
  state={...next,steer,steerKnown:true};
  if(routePlayback.active){
   const safety=assessScene(state);
   const effective=safety.nearest.distance-2*Math.max(0,cfg.measurementUncertainty);
   if(safety.collision||classifyArticulationAngle(safety.beta).blocked||(Number.isFinite(effective)&&effective<0.35)){
    state=previous;
    stopRoutePlayback(safety.collision?
     'Автопроезд остановлен перед расчётным столкновением с препятствием '+safety.nearest.name+'.':
     classifyArticulationAngle(safety.beta).status==='unknown'?
     'Автопроезд остановлен: угол сочленения не определён.':
     classifyArticulationAngle(safety.beta).stop?
     'Автопроезд остановлен: опасный угол сочленения '+safety.beta.toFixed(1)+'°.':
     'Автопроезд остановлен перед зоной недостаточного расчётного зазора.');
    break;
   }
  }
 }

 distance+=Math.hypot(state.x-oldX,state.y-oldY);

 const a=axlePoint(state);
 trace.push({x:state.x,y:state.y,psi:state.psi,psiT:state.psiT,ax:a.x,ay:a.y});
 if(trace.length>2500)trace.shift();

 camera={x:state.x,y:state.y};
}

function frame(timestamp){
 if(!lastTime)lastTime=timestamp;
 const dt=Math.min((timestamp-lastTime)/1000,0.04);
 lastTime=timestamp;

 try{
  if(drive!==0||braking||(routePlayback.active&&!routePlayback.paused))simulationStep(dt);
  draw();
 }catch(error){
  console.error('TruckVision render loop failed:',error);
  routePlayback.active=false;
  drive=0;
  braking=false;
  const advice=$('routeAdvice');
  if(advice)advice.textContent='Ошибка отрисовки: '+(error&&error.message?error.message:String(error))+'. Перезагрузите страницу; сообщение сохранено для диагностики.';
  const status=$('mode');
  if(status){status.textContent='Ошибка симулятора';status.style.color='#ff8585';}
  return;
 }
 requestAnimationFrame(frame);
}

function updateSteeringControlAvailability(){
 const measured=Number.isFinite(cfg.tractorSteeringTrack)&&cfg.tractorSteeringTrack>=1&&cfg.tractorSteeringTrack<=3.5;
 ['steer','left','right'].forEach(id=>{
  const control=$(id);
  if(control)control.disabled=!measured;
 });
 if(!measured){
  steer=0;
  const slider=$('steer');
  if(slider)slider.value='0';
  const label=$('steerLabel');
  if(label)label.textContent='0°';
  if(state&&typeof state==='object'&&!perceptionModeActive){
   state.steer=0;state.steerKnown=true;
  }
 }else if(state&&typeof state==='object'&&!perceptionModeActive){
  state.steer=steer;state.steerKnown=true;
 }
 const bounded=Number.isFinite(cfg.tractorSteeringTrackUncertainty)&&cfg.tractorSteeringTrackUncertainty>0;
 const status=$('steeringCalibrationStatus');
 if(status){
  status.textContent=!measured
   ?'Рулевой ввод заблокирован: измерьте расстояние между осями поворота передних колёс. Колея шин его не заменяет.'
   :!bounded
    ?'Номинальное расстояние введено, но его положительная погрешность не задана: углы остаются предварительными.'
    :'Номинал и положительная погрешность рулевой оси введены оператором; точность измерения приложением не подтверждается.';
 }
}

function setSteer(){
 if(!Number.isFinite(cfg.tractorSteeringTrack)||cfg.tractorSteeringTrack<1||cfg.tractorSteeringTrack>3.5){
  updateSteeringControlAvailability();
  return;
 }
 steer=Number($('steer').value)*Math.PI/180;
 if(state&&typeof state==='object'&&!perceptionModeActive){
  state.steer=steer;state.steerKnown=true;
 }
 draw();
}

function startDrive(direction){
 drive=direction;
 braking=false;
}

function validateGateMeasurementProvenance(provenance){
 if(!provenance||typeof provenance!=='object'||provenance.schemaVersion!==3||
    provenance.source!=='browser-camera'||provenance.method!=='planar-homography-four-corner-reference'||
    !Number.isFinite(Date.parse(provenance.recordedAt)))return false;
 const recordedAt=Date.parse(provenance.recordedAt);
 const camera=provenance.camera,reference=provenance.reference,coplanarity=provenance.coplanarity;
 if(!coplanarity||coplanarity.confirmed!==true||coplanarity.source!=='operator-checkbox'||
    coplanarity.referenceAndTargetSamePlane!==true||coplanarity.visionVerified!==false)return false;
 const independent=provenance.independentMeasurementVerification;
 if(!independent||independent.confirmed!==true||independent.source!=='operator-checkbox'||
    independent.method!=='tape-or-laser-cross-check'||independent.visionVerified!==false)return false;
 if(!camera||camera.requestedFacingMode!=='environment'||
    (camera.reportedFacingMode&&camera.reportedFacingMode!=='environment')||
    !Number.isFinite(camera.videoWidth)||camera.videoWidth<=0||
    !Number.isFinite(camera.videoHeight)||camera.videoHeight<=0||
    typeof camera.deviceLabelPresent!=='boolean'||
    camera.lensModuleIdentification!=='unverified'||camera.opticalZoomVerification!=='unverified'||
    camera.lensDistortionCorrection!=='not-applied'||camera.rollingShutterCorrection!=='not-applied'||
    camera.intrinsicsCalibration!=='not-calibrated'||
    Object.prototype.hasOwnProperty.call(camera,'deviceId')||
    Object.prototype.hasOwnProperty.call(camera,'deviceLabel'))return false;
 if((camera.reportedWidth!=null&&(!Number.isInteger(camera.reportedWidth)||camera.reportedWidth<=0))||
    (camera.reportedHeight!=null&&(!Number.isInteger(camera.reportedHeight)||camera.reportedHeight<=0))||
    ((camera.reportedWidth==null)!==(camera.reportedHeight==null))||
    (camera.reportedFrameRate!=null&&(!Number.isFinite(camera.reportedFrameRate)||camera.reportedFrameRate<=0)))return false;
 if(!reference||![reference.referenceWidth,reference.referenceHeight,reference.sigmaPixels,reference.sigmaReference].every(Number.isFinite)||
    reference.referenceWidth<=0||reference.referenceHeight<=0||reference.sigmaPixels<0.5||reference.sigmaReference<=0)return false;
 if(!Array.isArray(provenance.samples)||provenance.samples.length!==3)return false;
 let previousFrameId=0,previousVideoTime=-Infinity,previousCapturedAt=-Infinity;
 for(const sample of provenance.samples){
  const capturedAt=sample&&Date.parse(sample.capturedAt);
  if(!sample||sample.coplanarityConfirmed!==true||sample.independentMeasurementConfirmed!==true||!Number.isInteger(sample.frameId)||sample.frameId<=previousFrameId||
     !Number.isFinite(capturedAt)||capturedAt<=previousCapturedAt||
     !Number.isFinite(sample.videoTimeSeconds)||sample.videoTimeSeconds<=previousVideoTime+0.005||
     ![sample.frameWidth,sample.frameHeight,sample.width,sample.height,sample.sigmaWidth,sample.sigmaHeight].every(Number.isFinite)||
     sample.frameWidth!==camera.videoWidth||sample.frameHeight!==camera.videoHeight||
     sample.width<=0||sample.height<=0||sample.sigmaWidth<=0||sample.sigmaHeight<=0)return false;
  previousFrameId=sample.frameId;previousVideoTime=sample.videoTimeSeconds;previousCapturedAt=capturedAt;
 }
 if(recordedAt<previousCapturedAt)return false;
 const measurement=provenance.measurement,repeatability=provenance.repeatability;
 if(!measurement||![measurement.width,measurement.height,measurement.sigmaWidth,measurement.sigmaHeight,
    measurement.jointMismatchWidth,measurement.jointMismatchHeight].every(Number.isFinite)||
    measurement.width<=0||measurement.height<=0||measurement.sigmaWidth<=0||measurement.sigmaHeight<=0||
    measurement.jointMismatchWidth<0||measurement.jointMismatchHeight<0||
    typeof measurement.nonlinearSensitivityModel!=='string'||!measurement.nonlinearSensitivityModel||
    measurement.jointSensitivityChecks!==33||typeof measurement.jointSensitivityModel!=='string'||!measurement.jointSensitivityModel)return false;
 const lastSample=provenance.samples[2];
 const close=(a,b)=>Number.isFinite(a)&&Number.isFinite(b)&&Math.abs(a-b)<=1e-8;
 if(!close(measurement.width,lastSample.width)||!close(measurement.height,lastSample.height)||
    !close(measurement.sigmaWidth,lastSample.sigmaWidth)||!close(measurement.sigmaHeight,lastSample.sigmaHeight))return false;
 if(!repeatability||repeatability.count!==3||repeatability.withinTolerance!==true||
    ![repeatability.meanWidth,repeatability.meanHeight,repeatability.rangeWidth,repeatability.rangeHeight,
      repeatability.sampleStdDevWidth,repeatability.sampleStdDevHeight,
      repeatability.widthTolerance,repeatability.heightTolerance,repeatability.widthEnvelopeBound,
      repeatability.heightEnvelopeBound].every(Number.isFinite)||
    repeatability.rangeWidth<0||repeatability.rangeHeight<0||
    repeatability.sampleStdDevWidth<0||repeatability.sampleStdDevHeight<0||
    repeatability.widthTolerance<=0||repeatability.heightTolerance<=0||
    repeatability.widthEnvelopeBound<=0||repeatability.heightEnvelopeBound<=0)return false;
 const stats=key=>{
  const values=provenance.samples.map(sample=>sample[key]);
  const mean=values.reduce((sum,value)=>sum+value,0)/values.length;
  const variance=values.reduce((sum,value)=>sum+(value-mean)**2,0)/(values.length-1);
  return {mean,range:Math.max(...values)-Math.min(...values),sampleStdDev:Math.sqrt(variance)};
 };
 const width=stats('width'),height=stats('height');
 const expectedWidthEnvelope=Math.max(...provenance.samples.map(sample=>Math.abs(sample.width-width.mean)+2*sample.sigmaWidth));
 const expectedHeightEnvelope=Math.max(...provenance.samples.map(sample=>Math.abs(sample.height-height.mean)+2*sample.sigmaHeight));
 if(!close(repeatability.meanWidth,width.mean)||!close(repeatability.meanHeight,height.mean)||
    !close(repeatability.rangeWidth,width.range)||!close(repeatability.rangeHeight,height.range)||
    !close(repeatability.sampleStdDevWidth,width.sampleStdDev)||!close(repeatability.sampleStdDevHeight,height.sampleStdDev)||
    repeatability.widthEnvelopeBound+1e-8<expectedWidthEnvelope||
    repeatability.heightEnvelopeBound+1e-8<expectedHeightEnvelope)return false;
 const map=provenance.mapRegistration;
 if(!map||map.positionSource!=='operator-manual'||map.headingSource!=='operator-manual'||
    !map.anchor||![map.anchor.x,map.anchor.y,map.headingDeg].every(Number.isFinite)||
    !map.poseUncertainty||!Number.isFinite(map.poseUncertainty.position)||map.poseUncertainty.position<=0||
    !Number.isFinite(map.poseUncertainty.headingDeg)||map.poseUncertainty.headingDeg<=0||
    !map.jambGeometry||![map.jambGeometry.postWidth,map.jambGeometry.depth,
      map.jambGeometry.postWidthUncertainty,map.jambGeometry.depthUncertainty].every(Number.isFinite)||
    map.jambGeometry.postWidth<=0||map.jambGeometry.depth<=0||
    map.jambGeometry.postWidthUncertainty<=0||map.jambGeometry.depthUncertainty<=0||
    !map.lintelGeometry||typeof map.lintelGeometry.enabled!=='boolean')return false;
 if(map.lintelGeometry.enabled&&(
    map.lintelGeometry.alignmentConfirmed!==true||
    ![map.lintelGeometry.floorDatumUncertainty,map.lintelGeometry.thickness,
      map.lintelGeometry.thicknessUncertainty,map.lintelGeometry.span,
      map.lintelGeometry.spanUncertainty,map.lintelGeometry.depth,
      map.lintelGeometry.depthUncertainty].every(Number.isFinite)||
    map.lintelGeometry.floorDatumUncertainty<=0||map.lintelGeometry.thickness<=0||
    map.lintelGeometry.thicknessUncertainty<=0||map.lintelGeometry.span<=0||
    map.lintelGeometry.spanUncertainty<=0||map.lintelGeometry.depth<=0||
    map.lintelGeometry.depthUncertainty<=0))return false;
 return provenance.imagesStored===false&&provenance.deviceIdentifiersStored===false&&provenance.independenceClaimed===false;
}
function snapshotGateMeasurementSettings(){
 return Object.fromEntries(GATE_MEASUREMENT_SNAPSHOT_KEYS.map(key=>{
  const input=$(key);
  const value=key==='gateLintelEnabled'?!!(input&&input.checked):input?Number(input.value):cfg[key];
  return [key,value];
 }));
}

function renderGateMeasurementProvenance(){
 const output=$('gateMeasurementProvenance');
 if(!output)return;
 if(!gateMeasurementProvenance){
  output.textContent='Происхождение измерения не записано. Текущие параметры ворот могут быть введены вручную; источник и точность не подтверждены.';
  return;
 }
 const metadata=gateMeasurementProvenance.metadata;
 if(gateMeasurementProvenance.status==='stale-after-manual-edit'){
  output.textContent='Историческая запись камеры от '+metadata.recordedAt+': после измерения изменены вручную: '+gateMeasurementProvenance.staleFields.join(', ')+'. Эта запись больше не описывает текущие параметры ворот; повторите камерное измерение, если нужна новая привязка.';
  return;
 }
 const reported=metadata.camera.reportedFacingMode||'не сообщено браузером';
 output.textContent='Источник: браузерная камера, запрошена задняя камера; getSettings(): '+reported+'. Серия: 3 отдельных кадра, диапазон ширины '+metadata.repeatability.rangeWidth.toFixed(3)+' м, высоты '+metadata.repeatability.rangeHeight.toFixed(3)+' м. Центр, курс, толщина и глубина косяков введены вручную. Запись '+metadata.recordedAt+'. Метаданные не удостоверяют точность; кадры и идентификаторы устройства не сохраняются.';
}

function applyCameraGateRegistration(registration){
 const measurementProvenance=registration&&registration.measurementProvenance;
 if(measurementProvenance!==undefined&&!validateGateMeasurementProvenance(measurementProvenance))return false;
 const centerX=registration&&registration.centerX;
 const centerY=registration&&registration.centerY;
 const clearWidth=registration&&registration.clearWidth;
 const headingDeg=registration&&registration.headingDeg;
 const widthUncertaintyBound=registration&&registration.widthUncertaintyBound!==undefined?
  registration.widthUncertaintyBound:0;
 const clearHeight=registration&&registration.clearHeight;
 const heightUncertaintyBound=registration&&registration.heightUncertaintyBound;
 const readGateSetting=(id,key)=>{
  const input=$(id);
  if(!input)return cfg[key];
  if(String(input.value).trim()==='')return NaN;
  return Number(input.value);
 };
 const postWidth=readGateSetting('gatePostWidth','gatePostWidth');
 const depth=readGateSetting('gateDepth','gateDepth');
 const postWidthUncertainty=readGateSetting('gatePostWidthUncertainty','gatePostWidthUncertainty');
 const depthUncertainty=readGateSetting('gateDepthUncertainty','gateDepthUncertainty');
 const positionUncertainty=readGateSetting('gatePositionUncertainty','gatePositionUncertainty');
 const headingUncertaintyDeg=readGateSetting('gateHeadingUncertaintyDeg','gateHeadingUncertaintyDeg');
 const lintelEnabled=!!($('gateLintelEnabled')&&$('gateLintelEnabled').checked);
 const lintelAlignmentConfirmed=!!($('gateLintelAlignmentConfirmed')&&$('gateLintelAlignmentConfirmed').checked);
 const lintel=lintelEnabled?{
  clearHeight,
  clearHeightUncertainty:heightUncertaintyBound,
  floorDatumUncertainty:readGateSetting('gateLintelFloorUncertainty','gateLintelFloorUncertainty'),
  thickness:readGateSetting('gateLintelThickness','gateLintelThickness'),
  thicknessUncertainty:readGateSetting('gateLintelThicknessUncertainty','gateLintelThicknessUncertainty'),
  span:readGateSetting('gateLintelSpan','gateLintelSpan'),
  spanUncertainty:readGateSetting('gateLintelSpanUncertainty','gateLintelSpanUncertainty'),
  depth:readGateSetting('gateLintelDepth','gateLintelDepth'),
  depthUncertainty:readGateSetting('gateLintelDepthUncertainty','gateLintelDepthUncertainty')
 }:null;
 if(measurementProvenance){
  const map=measurementProvenance.mapRegistration;
  const repeatability=measurementProvenance.repeatability;
  const close=(a,b)=>Number.isFinite(a)&&Number.isFinite(b)&&Math.abs(a-b)<=1e-8;
  const angleDifference=((map.headingDeg-headingDeg+540)%360)-180;
  if(!close(map.anchor.x,centerX)||!close(map.anchor.y,centerY)||
     Math.abs(angleDifference)>1e-8||
     !close(repeatability.meanWidth,clearWidth)||!close(repeatability.meanHeight,clearHeight)||
     !close(repeatability.widthEnvelopeBound,widthUncertaintyBound)||
     !close(repeatability.heightEnvelopeBound,heightUncertaintyBound)||
     !close(map.poseUncertainty.position,positionUncertainty)||
     !close(map.poseUncertainty.headingDeg,headingUncertaintyDeg)||
     !close(map.jambGeometry.postWidth,postWidth)||!close(map.jambGeometry.depth,depth)||
     !close(map.jambGeometry.postWidthUncertainty,postWidthUncertainty)||
     !close(map.jambGeometry.depthUncertainty,depthUncertainty)||
     map.lintelGeometry.enabled!==lintelEnabled)return false;
  if(lintelEnabled&&(
     map.lintelGeometry.alignmentConfirmed!==lintelAlignmentConfirmed||
     !close(map.lintelGeometry.floorDatumUncertainty,lintel.floorDatumUncertainty)||
     !close(map.lintelGeometry.thickness,lintel.thickness)||
     !close(map.lintelGeometry.thicknessUncertainty,lintel.thicknessUncertainty)||
     !close(map.lintelGeometry.span,lintel.span)||
     !close(map.lintelGeometry.spanUncertainty,lintel.spanUncertainty)||
     !close(map.lintelGeometry.depth,lintel.depth)||
     !close(map.lintelGeometry.depthUncertainty,lintel.depthUncertainty)))return false;
 }
 if(lintelEnabled&&!lintelAlignmentConfirmed)return false;
 if(![centerX,centerY,clearWidth,headingDeg,widthUncertaintyBound,
      postWidth,depth,postWidthUncertainty,depthUncertainty,positionUncertainty,headingUncertaintyDeg].every(Number.isFinite)||
    Math.abs(centerX)>100||Math.abs(centerY)>100||
    clearWidth<1||clearWidth>20||headingDeg<-180||headingDeg>180||
    widthUncertaintyBound<0.001||widthUncertaintyBound>2||
    widthUncertaintyBound>=clearWidth-0.05||
    postWidth<0.05||postWidth>2||depth<0.05||depth>10||
    postWidthUncertainty<0.001||postWidthUncertainty>1||postWidth+postWidthUncertainty>3||
    depthUncertainty<0.001||depthUncertainty>2||depth+depthUncertainty>12||
    positionUncertainty<0.001||positionUncertainty>2||
    headingUncertaintyDeg<0.001||headingUncertaintyDeg>45||
    !Number.isFinite(clearHeight)||clearHeight<=0.5||clearHeight>15||
    !Number.isFinite(heightUncertaintyBound)||heightUncertaintyBound<=0||heightUncertaintyBound>2){
  return false;
 }
 try{
  const gate={
   centerX,centerY,clearWidth,
   postWidth,depth,postWidthUncertainty,depthUncertainty,
   heading:headingDeg*Math.PI/180,
   widthUncertainty:widthUncertaintyBound,
   positionUncertainty,
   headingUncertaintyDeg
  };
  if(lintelEnabled)gate.lintel=lintel;
  planner.createGateObstacles(gate);
 }catch(error){
  return false;
 }
 cfg.gateWidth=clearWidth;
 cfg.gateWidthUncertainty=widthUncertaintyBound;
 cfg.gateCenterX=centerX;
 cfg.gateCenterY=centerY;
 cfg.gateHeadingDeg=headingDeg;
 cfg.gatePostWidth=postWidth;
 cfg.gateDepth=depth;
 cfg.gatePostWidthUncertainty=postWidthUncertainty;
 cfg.gateDepthUncertainty=depthUncertainty;
 cfg.gatePositionUncertainty=positionUncertainty;
 cfg.gateHeadingUncertaintyDeg=headingUncertaintyDeg;
 cfg.gateLintelEnabled=lintelEnabled;
 cfg.gateLintelClearHeight=clearHeight;
 cfg.gateLintelCameraHeightUncertainty=heightUncertaintyBound;
 if(lintelEnabled){
  cfg.gateLintelFloorUncertainty=lintel.floorDatumUncertainty;
  cfg.gateLintelThickness=lintel.thickness;
  cfg.gateLintelThicknessUncertainty=lintel.thicknessUncertainty;
  cfg.gateLintelSpan=lintel.span;
  cfg.gateLintelSpanUncertainty=lintel.spanUncertainty;
  cfg.gateLintelDepth=lintel.depth;
  cfg.gateLintelDepthUncertainty=lintel.depthUncertainty;
 }
 $('gateWidth').value=clearWidth.toFixed(2);
 $('gateWidthUncertainty').value=widthUncertaintyBound.toFixed(3);
 $('gateCenterX').value=centerX.toFixed(2);
 $('gateCenterY').value=centerY.toFixed(2);
 $('gateHeadingDeg').value=headingDeg.toFixed(2);
 $('gateLintelClearHeight').value=clearHeight.toFixed(3);
 $('gateLintelCameraHeightUncertainty').value=heightUncertaintyBound.toFixed(3);
 $('gateEnabled').checked=true;
 gateMeasurementProvenance=measurementProvenance?{
  status:'current',metadata:measurementProvenance,
  snapshot:snapshotGateMeasurementSettings()
 }:null;
 renderGateMeasurementProvenance();
 invalidateRouteForSettingsChange();
 draw();
 return true;
}
window.TruckVisionApplyGateRegistration=applyCameraGateRegistration;
window.TruckVisionGetGateMeasurementProvenance=()=>gateMeasurementProvenance?JSON.parse(JSON.stringify(gateMeasurementProvenance)):null;

function validateCameraObstacleMeasurementProvenance(provenance,measurement,anchor,headingRadians,name,poseUncertainty,repeatability,verticalMeasurement){
 if(!provenance||typeof provenance!=='object'||provenance.schemaVersion!==3||
    provenance.source!=='browser-camera'||provenance.method!=='planar-homography-four-corner-reference'||
    !Number.isFinite(Date.parse(provenance.recordedAt)))return false;
 const recordedAt=Date.parse(provenance.recordedAt);
 const camera=provenance.camera,reference=provenance.reference,coplanarity=provenance.coplanarity;
 if(!coplanarity||coplanarity.confirmed!==true||coplanarity.source!=='operator-checkbox'||
    coplanarity.referenceAndTargetSamePlane!==true||coplanarity.visionVerified!==false)return false;
 const independent=provenance.independentMeasurementVerification;
 if(!independent||independent.confirmed!==true||independent.source!=='operator-checkbox'||
    independent.method!=='tape-or-laser-cross-check'||independent.visionVerified!==false)return false;
 if(!camera||camera.requestedFacingMode!=='environment'||
    (camera.reportedFacingMode&&camera.reportedFacingMode!=='environment')||
    !Number.isFinite(camera.videoWidth)||camera.videoWidth<=0||
    !Number.isFinite(camera.videoHeight)||camera.videoHeight<=0||
    typeof camera.deviceLabelPresent!=='boolean'||
    camera.lensModuleIdentification!=='unverified'||camera.opticalZoomVerification!=='unverified'||
    camera.lensDistortionCorrection!=='not-applied'||camera.rollingShutterCorrection!=='not-applied'||
    camera.intrinsicsCalibration!=='not-calibrated'||
    Object.prototype.hasOwnProperty.call(camera,'deviceId')||
    Object.prototype.hasOwnProperty.call(camera,'deviceLabel'))return false;
 if(!reference||![reference.referenceWidth,reference.referenceHeight,reference.sigmaPixels,reference.sigmaReference].every(Number.isFinite)||
    reference.referenceWidth<0.05||reference.referenceWidth>20||
    reference.referenceHeight<0.05||reference.referenceHeight>20||
    reference.sigmaPixels<0.5||reference.sigmaPixels>20||
    reference.sigmaReference<0.0001||reference.sigmaReference>0.05)return false;
 if((camera.reportedWidth!=null&&(!Number.isInteger(camera.reportedWidth)||camera.reportedWidth<=0))||
    (camera.reportedHeight!=null&&(!Number.isInteger(camera.reportedHeight)||camera.reportedHeight<=0))||
    ((camera.reportedWidth==null)!==(camera.reportedHeight==null))||
    (camera.reportedFrameRate!=null&&(!Number.isFinite(camera.reportedFrameRate)||camera.reportedFrameRate<=0)))return false;
 if(!Array.isArray(provenance.samples)||provenance.samples.length!==3)return false;
 let previousFrameId=0,previousVideoTime=-Infinity,previousCapturedAt=-Infinity;
 for(const sample of provenance.samples){
  const capturedAt=sample&&Date.parse(sample.capturedAt);
  if(!sample||sample.coplanarityConfirmed!==true||sample.independentMeasurementConfirmed!==true||!Number.isInteger(sample.frameId)||sample.frameId<=previousFrameId||
     !Number.isFinite(capturedAt)||capturedAt<=previousCapturedAt||
     !Number.isFinite(sample.videoTimeSeconds)||sample.videoTimeSeconds<=previousVideoTime+0.005||
     ![sample.frameWidth,sample.frameHeight,sample.referenceWidth,sample.referenceHeight,
       sample.sigmaPixels,sample.sigmaReference,sample.width,sample.height,sample.sigmaWidth,sample.sigmaHeight].every(Number.isFinite)||
     sample.frameWidth!==camera.videoWidth||sample.frameHeight!==camera.videoHeight||
     sample.referenceWidth!==reference.referenceWidth||sample.referenceHeight!==reference.referenceHeight||
     sample.sigmaPixels!==reference.sigmaPixels||sample.sigmaReference!==reference.sigmaReference||
     sample.width<=0||sample.height<=0||sample.sigmaWidth<=0||sample.sigmaHeight<=0)return false;
  previousFrameId=sample.frameId;previousVideoTime=sample.videoTimeSeconds;previousCapturedAt=capturedAt;
 }
 if(recordedAt<previousCapturedAt)return false;
 const lastSample=provenance.samples[2];
 const close=(a,b)=>Number.isFinite(a)&&Number.isFinite(b)&&Math.abs(a-b)<=1e-8;
 const recordedMeasurement=provenance.measurement;
 const recordedMeasurementMatches=!!recordedMeasurement&&
  ['width','height','sigmaWidth','sigmaHeight','jointMismatchWidth','jointMismatchHeight']
   .every(key=>close(recordedMeasurement[key],measurement?.[key]))&&
  recordedMeasurement.nonlinearSensitivityAvailable===measurement?.nonlinearSensitivityAvailable&&
  recordedMeasurement.nonlinearWarning===measurement?.nonlinearWarning&&
  recordedMeasurement.jointSensitivityAvailable===measurement?.jointSensitivityAvailable&&
  recordedMeasurement.jointSensitivityFailure===measurement?.jointSensitivityFailure&&
  recordedMeasurement.nonlinearSensitivityModel===measurement?.nonlinearSensitivityModel&&
  recordedMeasurement.jointSensitivityModel===measurement?.jointSensitivityModel&&
  recordedMeasurement.jointSensitivityChecks===measurement?.jointSensitivityChecks;
 if(!recordedMeasurementMatches||!measurement||!close(measurement.width,lastSample.width)||
    !close(measurement.height,lastSample.height)||
    !close(measurement.sigmaWidth,lastSample.sigmaWidth)||
    !close(measurement.sigmaHeight,lastSample.sigmaHeight)||
    measurement.nonlinearSensitivityAvailable!==true||measurement.nonlinearWarning===true||
    measurement.jointSensitivityAvailable!==true||measurement.jointSensitivityFailure!==null||
    typeof measurement.nonlinearSensitivityModel!=='string'||
    typeof measurement.jointSensitivityModel!=='string'||
    measurement.jointSensitivityChecks!==33||
    ![measurement.jointMismatchWidth,measurement.jointMismatchHeight].every(Number.isFinite)||
    measurement.jointMismatchWidth<0||measurement.jointMismatchHeight<0||
    measurement.jointMismatchWidth>0.25||measurement.jointMismatchHeight>0.25)return false;
 const stats=key=>{
  const values=provenance.samples.map(sample=>sample[key]);
  const mean=values.reduce((sum,value)=>sum+value,0)/values.length;
  const variance=values.reduce((sum,value)=>sum+(value-mean)**2,0)/(values.length-1);
  return {
   mean,
   range:Math.max(...values)-Math.min(...values),
   sampleStdDev:Math.sqrt(variance),
   maxDeviation:Math.max(...values.map(value=>Math.abs(value-mean)))
  };
 };
 const width=stats('width'),height=stats('height');
 const recordedRepeatability=provenance.repeatability;
 const repeatabilityKeys=[
  'meanWidth','meanHeight','rangeWidth','rangeHeight','sampleStdDevWidth','sampleStdDevHeight',
  'maxDeviationWidth','maxDeviationHeight','widthTolerance','heightTolerance',
  'maxSigmaWidth','maxSigmaHeight','widthEnvelopeBound','heightEnvelopeBound'
 ];
 if(!repeatability||!recordedRepeatability||
    recordedRepeatability.count!==repeatability.count||
    recordedRepeatability.withinTolerance!==repeatability.withinTolerance||
    recordedRepeatability.status!==repeatability.status||
    recordedRepeatability.uncertaintyModel!==repeatability.uncertaintyModel||
    repeatabilityKeys.some(key=>!close(recordedRepeatability[key],repeatability[key])))return false;
 const maxSigmaWidth=Math.max(...provenance.samples.map(sample=>sample.sigmaWidth));
 const maxSigmaHeight=Math.max(...provenance.samples.map(sample=>sample.sigmaHeight));
 const expectedWidthEnvelope=Math.max(...provenance.samples.map(sample=>Math.abs(sample.width-width.mean)+2*sample.sigmaWidth));
 const expectedHeightEnvelope=Math.max(...provenance.samples.map(sample=>Math.abs(sample.height-height.mean)+2*sample.sigmaHeight));
 if(!repeatability||repeatability.count!==3||repeatability.withinTolerance!==true||
    repeatability.status!=='repeatable-within-operator-tolerance'||
    ![repeatability.meanWidth,repeatability.meanHeight,repeatability.rangeWidth,repeatability.rangeHeight,
      repeatability.sampleStdDevWidth,repeatability.sampleStdDevHeight,
      repeatability.maxDeviationWidth,repeatability.maxDeviationHeight,
      repeatability.widthTolerance,repeatability.heightTolerance,
      repeatability.maxSigmaWidth,repeatability.maxSigmaHeight,
      repeatability.widthEnvelopeBound,repeatability.heightEnvelopeBound].every(Number.isFinite)||
    !close(repeatability.meanWidth,width.mean)||!close(repeatability.meanHeight,height.mean)||
    !close(repeatability.rangeWidth,width.range)||!close(repeatability.rangeHeight,height.range)||
    !close(repeatability.sampleStdDevWidth,width.sampleStdDev)||
    !close(repeatability.sampleStdDevHeight,height.sampleStdDev)||
    !close(repeatability.maxDeviationWidth,width.maxDeviation)||
    !close(repeatability.maxDeviationHeight,height.maxDeviation)||
    !close(repeatability.maxSigmaWidth,maxSigmaWidth)||!close(repeatability.maxSigmaHeight,maxSigmaHeight)||
    repeatability.widthEnvelopeBound+1e-8<expectedWidthEnvelope||
    repeatability.heightEnvelopeBound+1e-8<expectedHeightEnvelope)return false;
 const map=provenance.mapRegistration;
 const angleDifference=((Number(map?.headingDeg)*Math.PI/180-headingRadians+3*Math.PI)%(2*Math.PI))-Math.PI;
 if(!anchor||!poseUncertainty||!verticalMeasurement||!map||map.positionSource!=='operator-manual'||map.headingSource!=='operator-manual'||
    map.name!==String(name||'').trim()||!map.anchor||
    ![map.anchor.x,map.anchor.y,map.headingDeg].every(Number.isFinite)||
    Math.abs(map.anchor.x-anchor.x)>1e-8||Math.abs(map.anchor.y-anchor.y)>1e-8||
    !Number.isFinite(angleDifference)||Math.abs(angleDifference)>1e-8||
    !map.poseUncertainty||
    !close(map.poseUncertainty.positionX,poseUncertainty?.positionX)||
    !close(map.poseUncertainty.positionY,poseUncertainty?.positionY)||
    !close(map.poseUncertainty.headingDeg,poseUncertainty?.headingDeg))return false;
 const vertical=provenance.verticalMeasurement;
 if(!vertical||vertical.confirmed!==true||
    !close(vertical.height,verticalMeasurement?.height)||
    !close(vertical.heightUncertainty,verticalMeasurement?.heightUncertainty)||
    !close(vertical.baseDatumUncertainty,verticalMeasurement?.baseDatumUncertainty)||
    !close(vertical.totalUncertainty,verticalMeasurement?.totalUncertainty)||
    vertical.datum!==verticalMeasurement?.datum||vertical.source!==verticalMeasurement?.source)return false;
 return provenance.imagesStored===false&&provenance.deviceIdentifiersStored===false&&provenance.independenceClaimed===false;
}

function applyCameraObstacleRegistration(measurement,anchor,headingRadians,name,poseUncertainty,repeatability,verticalMeasurement,measurementProvenance){
 const sigmaWidth=Number(measurement?.sigmaWidth);
 const sigmaDepth=Number(measurement?.sigmaHeight);
 const mapPoseUncertainty={
  positionX:poseUncertainty?.positionX,
  positionY:poseUncertainty?.positionY,
  headingDeg:poseUncertainty?.headingDeg
 };
 const verticalHeight=verticalMeasurement?.height;
 const verticalHeightUncertainty=verticalMeasurement?.heightUncertainty;
 const verticalBaseDatumUncertainty=verticalMeasurement?.baseDatumUncertainty;
 const verticalTotalUncertainty=verticalMeasurement?.totalUncertainty;
 if(measurementProvenance!==undefined&&!validateCameraObstacleMeasurementProvenance(measurementProvenance,measurement,anchor,headingRadians,name,poseUncertainty,repeatability,verticalMeasurement))return false;
 if(!measurement||!Number.isFinite(measurement.width)||!Number.isFinite(measurement.height)||
    measurement.width<0.08||measurement.width>20||measurement.height<0.08||measurement.height>20||
    !Number.isFinite(sigmaWidth)||!Number.isFinite(sigmaDepth)||sigmaWidth<=0||sigmaDepth<=0||
    sigmaWidth>2||sigmaDepth>2||
    measurement.conditioningWarning===true||measurement.shapeWarning===true||
    measurement.nonlinearSensitivityAvailable!==true||measurement.nonlinearWarning===true||
    !repeatability||repeatability.withinTolerance!==true||
    repeatability.status!=='repeatable-within-operator-tolerance'||
    !Number.isInteger(repeatability.count)||repeatability.count<3||repeatability.count>10||
    ![
     repeatability.meanWidth,repeatability.meanHeight,
     repeatability.maxDeviationWidth,repeatability.maxDeviationHeight,
     repeatability.rangeWidth,repeatability.rangeHeight,
     repeatability.widthTolerance,repeatability.heightTolerance,
     repeatability.maxSigmaWidth,repeatability.maxSigmaHeight,
     repeatability.widthEnvelopeBound,repeatability.heightEnvelopeBound
    ].every(Number.isFinite)||
    repeatability.meanWidth<0.08||repeatability.meanWidth>20||
    repeatability.meanHeight<0.08||repeatability.meanHeight>20||
    repeatability.maxDeviationWidth<0||repeatability.maxDeviationHeight<0||
    repeatability.widthTolerance<0.001||repeatability.widthTolerance>0.5||
    repeatability.heightTolerance<0.001||repeatability.heightTolerance>0.5||
    repeatability.maxSigmaWidth<=0||repeatability.maxSigmaWidth>2||
    repeatability.maxSigmaHeight<=0||repeatability.maxSigmaHeight>2||
    repeatability.maxSigmaWidth+1e-9<sigmaWidth||repeatability.maxSigmaHeight+1e-9<sigmaDepth||
    repeatability.widthEnvelopeBound+1e-9<2*repeatability.maxSigmaWidth||
    repeatability.heightEnvelopeBound+1e-9<2*repeatability.maxSigmaHeight||
    repeatability.maxDeviationWidth>repeatability.rangeWidth+1e-8||
    repeatability.maxDeviationHeight>repeatability.rangeHeight+1e-8||
    repeatability.maxDeviationWidth>repeatability.widthTolerance||
    repeatability.maxDeviationHeight>repeatability.heightTolerance||
    repeatability.rangeWidth<0||repeatability.rangeWidth>repeatability.widthTolerance||
    repeatability.rangeHeight<0||repeatability.rangeHeight>repeatability.heightTolerance||
    repeatability.widthEnvelopeBound<=0||repeatability.widthEnvelopeBound>2||
    repeatability.heightEnvelopeBound<=0||repeatability.heightEnvelopeBound>2||
    Math.abs(repeatability.meanWidth-measurement.width)+2*sigmaWidth>repeatability.widthEnvelopeBound+1e-9||
    Math.abs(repeatability.meanHeight-measurement.height)+2*sigmaDepth>repeatability.heightEnvelopeBound+1e-9||
    Math.abs(repeatability.meanWidth-measurement.width)>repeatability.maxDeviationWidth+1e-8||
    Math.abs(repeatability.meanHeight-measurement.height)>repeatability.maxDeviationHeight+1e-8||
    repeatability.widthEnvelopeBound>=repeatability.meanWidth-0.05||
    repeatability.heightEnvelopeBound>=repeatability.meanHeight-0.05||
    repeatability.meanWidth<0.08||repeatability.meanHeight<0.08||
    typeof name!=='string'||!name.trim()||name.trim().length>48||
    !anchor||![anchor.x,anchor.y,headingRadians].every(Number.isFinite)||
    Math.abs(anchor.x)>100||Math.abs(anchor.y)>100||
    Math.abs(headingRadians)>Math.PI+1e-9||
    ![mapPoseUncertainty.positionX,mapPoseUncertainty.positionY,mapPoseUncertainty.headingDeg].every(Number.isFinite)||
    mapPoseUncertainty.positionX<0.001||mapPoseUncertainty.positionX>2||
    mapPoseUncertainty.positionY<0.001||mapPoseUncertainty.positionY>2||
    mapPoseUncertainty.headingDeg<0.001||mapPoseUncertainty.headingDeg>45||
    !verticalMeasurement||verticalMeasurement.confirmed!==true||
    verticalMeasurement.datum!=='local-road-surface'||
    verticalMeasurement.source!=='manual-independent-measurement'||
    ![verticalHeight,verticalHeightUncertainty,verticalBaseDatumUncertainty,verticalTotalUncertainty].every(Number.isFinite)||
    verticalHeight<0.05||verticalHeight>15||
    verticalHeightUncertainty<0.001||verticalHeightUncertainty>1||
    verticalBaseDatumUncertainty<0.001||verticalBaseDatumUncertainty>1||
    verticalTotalUncertainty>2||
    Math.abs(verticalTotalUncertainty-(verticalHeightUncertainty+verticalBaseDatumUncertainty))>1e-9||
    cameraObstacles.length>=30)return false;
 const meanWidth=repeatability.meanWidth,meanDepth=repeatability.meanHeight;
 const ux=Math.cos(headingRadians),uy=Math.sin(headingRadians);
 const nx=-uy,ny=ux,hw=meanWidth/2,hh=meanDepth/2;
 const nominalPolygon=[
  {x:anchor.x-hw*ux-hh*nx,y:anchor.y-hw*uy-hh*ny},
  {x:anchor.x+hw*ux-hh*nx,y:anchor.y+hw*uy-hh*ny},
  {x:anchor.x+hw*ux+hh*nx,y:anchor.y+hw*uy+hh*ny},
  {x:anchor.x-hw*ux+hh*nx,y:anchor.y-hw*uy+hh*ny}
 ];
 // The repeatability envelope is a bound on each full dimension. A uniform
 // half-margin using the larger bound is conservative for both axes.
 const measurementInflation=Math.max(repeatability.widthEnvelopeBound,repeatability.heightEnvelopeBound)/2;
 let poseEnvelope,conservativePolygon;
 try{
  poseEnvelope=planner.inflateObstaclePoseUncertainty(nominalPolygon,anchor,mapPoseUncertainty);
  conservativePolygon=planner.inflateConvexPolygon(poseEnvelope.polygon,measurementInflation);
 }catch(_){return false;}
 const roadSurfaceText=$('roadSurface')?.value.trim()||'';
 let enteredRoadSurface=null;
 try{enteredRoadSurface=JSON.parse(roadSurfaceText||'null');}catch(_){}
 const roadSurfaceKeys=[
  'originX','originY','originZ','gradeX','gradeY',
  'originZUncertainty','gradeXUncertainty','gradeYUncertainty','surfaceResidualUncertainty'
 ];
 const roadSurfaceMatchesApplied=!!cfg.roadSurface&&!!enteredRoadSurface&&
  roadSurfaceKeys.every(key=>Number.isFinite(enteredRoadSurface[key])&&
   Math.abs(enteredRoadSurface[key]-cfg.roadSurface[key])<=1e-12);
 const roadSurfaceErrors=cfg.roadSurface&&typeof physics.validateRoadSurface==='function'?
  physics.validateRoadSurface(cfg.roadSurface):['Калибровка поверхности дороги отсутствует.'];
 const verticalDatumCalibrated=roadSurfaceMatchesApplied&&
  Array.isArray(roadSurfaceErrors)&&roadSurfaceErrors.length===0;
 const obstacle={
  kind:'camera-obstacle',
  name:String(name||'Препятствие камеры').trim().slice(0,48)||'Препятствие камеры',
  polygon:conservativePolygon,
  nominalPolygon,
  anchor:{x:anchor.x,y:anchor.y},
  mapPoseUncertainty,
  positionUncertaintyX:mapPoseUncertainty.positionX,
  positionUncertaintyY:mapPoseUncertainty.positionY,
  headingUncertaintyDeg:mapPoseUncertainty.headingDeg,
  positionInflation:poseEnvelope.positionInflation,
  headingInflation:poseEnvelope.headingInflation,
  poseInflation:poseEnvelope.totalInflation,
  measuredWidth:meanWidth,
  measuredDepth:meanDepth,
  sigmaWidth,
  sigmaDepth,
  widthUncertaintyBound:repeatability.widthEnvelopeBound,
  depthUncertaintyBound:repeatability.heightEnvelopeBound,
  repeatability:{
   count:repeatability.count,
   widthTolerance:repeatability.widthTolerance,
   depthTolerance:repeatability.heightTolerance,
   rangeWidth:repeatability.rangeWidth,
   rangeDepth:repeatability.rangeHeight
  },
  measurementInflation,
  verticalHeightMeasurement:{
   height:verticalHeight,
   heightUncertainty:verticalHeightUncertainty,
   baseDatumUncertainty:verticalBaseDatumUncertainty,
   totalUncertainty:verticalTotalUncertainty,
   datum:'local-road-surface',
   source:'manual-independent-measurement',
   confirmed:true
  },
  verticalClearanceMode:verticalDatumCalibrated?
   'calibrated-road-surface-relative-height-range':
   'horizontal-only-until-road-surface-calibrated',
  ...(verticalDatumCalibrated?{
   zMin:0,zMax:verticalHeight,zUncertainty:verticalTotalUncertainty
  }:{}),
  uncertaintyModel:'observed-range-plus-per-frame-2sigma-screening-plus-bounded-map-pose-plus-manual-height',
  measurementProvenance:measurementProvenance?JSON.parse(JSON.stringify(measurementProvenance)):null
 };
 try{if(planner.validateObstacles([obstacle]).length)return false;}catch(_){return false;}
 window.TruckVisionCameraObstacleVerticalStatus=verticalDatumCalibrated?
  'Высота введена вручную. Вертикальный диапазон привязан к откалиброванной плоскости дороги; вертикальное разделение проверяется только для компонентов с измеренными профилями.':
  'Высота введена вручную, но плоскость дороги не откалибрована. Препятствие учитывается только по горизонтальной 2D-оболочке; вертикальное разделение не используется.';
 cameraObstacles.push(obstacle);
 invalidateRouteForSettingsChange();
 draw();
 return true;
}
window.TruckVisionAddCameraObstacle=applyCameraObstacleRegistration;
window.TruckVisionGetCameraObstacleProvenance=()=>cameraObstacles.map(obstacle=>({
 name:obstacle.name,
 status:obstacle.measurementProvenance?'recorded':'not-recorded',
 metadata:obstacle.measurementProvenance?JSON.parse(JSON.stringify(obstacle.measurementProvenance)):null
}));
window.TruckVisionClearCameraObstacles=()=>{
 if(!cameraObstacles.length)return true;
 cameraObstacles.length=0;
 invalidateRouteForSettingsChange();
 draw();
 return true;
};

function applySettings(){
 const result=readSettings();
 if(!result.ok){
  $('routeAdvice').textContent='Параметры не применены: '+result.errors.join(' ');
  $('difficultyAdvice').textContent='Построение маршрута заблокировано до исправления параметров.';
  draw();
  return;
 }
 if(result.changed)invalidateRouteForSettingsChange();
 else $('routeAdvice').textContent='Параметры модели проверены. Предыдущий маршрут сохраняет актуальность.';
 draw();
}

$('forward').onpointerdown=()=>startDrive(1);
$('reverse').onpointerdown=()=>startDrive(-1);

['forward','reverse'].forEach(id=>{
 const button=$(id);
 button.onpointerup=()=>{drive=0;};
 button.onpointerleave=()=>{drive=0;};
 button.onpointercancel=()=>{drive=0;};
});

$('brake').onclick=()=>{
 drive=0;
 braking=true;
};

$('left').onclick=()=>{
 $('steer').value=clamp(Number($('steer').value)-3,-35,35);
 setSteer();
};

$('right').onclick=()=>{
 $('steer').value=clamp(Number($('steer').value)+3,-35,35);
 setSteer();
};

$('straight').onclick=()=>{
 $('steer').value=0;
 setSteer();
};

$('steer').oninput=setSteer;

$('speedSet').oninput=()=>{
 targetSpeed=Number($('speedSet').value);
 draw();
};

$('reset').onclick=()=>{
 routeBuildToken++;cancelPlannerWorker('Расчёт отменён сбросом симулятора.');$('planRoute').disabled=false;
 stopRoutePlayback('');
 resetState();
 plannedRoute=[];
 routeGoal=null;
 routeAssessment=null;
 draw();
};

$('center').onclick=()=>{
 camera={x:state.x,y:state.y};
 draw();
};

$('trace').onclick=()=>{
 showTrace=!showTrace;
 $('trace').textContent='Траектория: '+(showTrace?'вкл.':'выкл.');
 draw();
};

$('apply').onclick=applySettings;

$('gateEnabled').onchange=()=>{
 invalidateRouteForSettingsChange();
 draw();
};
$('gateLintelEnabled').onchange=()=>{
 const result=readSettings();
 invalidateRouteForSettingsChange();
 if(!result.ok){
  $('routeAdvice').textContent='Параметры верхней перемычки не применены: '+result.errors.join(' ');
  $('difficultyAdvice').textContent='Построение маршрута заблокировано до проверки измерений перемычки.';
 }
 draw();
};
$('gateLintelAlignmentConfirmed').onchange=()=>{
 const result=readSettings();
 invalidateRouteForSettingsChange();
 if(!result.ok){
  $('routeAdvice').textContent='Подтверждение геометрии перемычки отсутствует или настройки невалидны: '+result.errors.join(' ');
  $('difficultyAdvice').textContent='Построение маршрута заблокировано до повторной проверки вертикальной геометрии.';
 }
 draw();
};

$('obstaclesToggle').onclick=()=>{
 showObstacles=!showObstacles;
 $('obstaclesToggle').textContent=
  'Препятствия: '+(showObstacles?'вкл.':'выкл.');
 if(!showObstacles){
  routeBuildToken++;cancelPlannerWorker('Расчёт отменён: препятствия отключены.');$('planRoute').disabled=false;
  if(routePlayback.active)stopRoutePlayback('Автопроезд остановлен: проверка препятствий отключена.');
  plannedRoute=[];alternativeRoutes=[];routeGoal=null;routeAssessment=null;
  $('alternativeRouteSelect').style.display='none';
  $('alternativeRouteSelect').value='';
  $('routeAdvice').textContent='Препятствия отключены. Автопроезд заблокирован; предыдущий маршрут удалён. Включите препятствия и заново постройте маршрут.';
  $('difficultyAdvice').textContent='Сложность не подтверждена: препятствия отключены.';
  updateRecommendationCard({status:'Проверка препятствий отключена',level:'Не рассчитана',start:'Начало манёвра не назначается',turn:'Автопроезд заблокирован',reasons:'Контроль препятствий выключен; прежний маршрут очищен',check:'Включите препятствия и постройте новый маршрут.'});
 }
 draw();
};

$('helperToggle').onclick=()=>{
 helperEnabled=!helperEnabled;
 $('helperToggle').textContent=
  'Помощник: '+(helperEnabled?'вкл.':'выкл.');
 updateAssistant();
};

$('scenarioReset').onclick=()=>{
 routeBuildToken++;cancelPlannerWorker('Расчёт отменён сбросом площадки.');$('planRoute').disabled=false;
 stopRoutePlayback('');
 resetState();
 showObstacles=true;
 helperEnabled=true;
 if($('gateEnabled'))$('gateEnabled').checked=false;
 $('obstaclesToggle').textContent='Препятствия: вкл.';
 $('helperToggle').textContent='Помощник: вкл.';
 draw();
};

$('assess').onclick=()=>{
 const settings=readSettings();
 if(!settings.ok){
  $('gateResult').textContent='Оценка заблокирована: '+settings.errors.join(' ');
  return;
 }
 if(settings.changed)invalidateRouteForSettingsChange();

 const uncertainty=Math.max(0,cfg.measurementUncertainty);
 const usable=cfg.gateWidth-2*(cfg.margin+uncertainty);
 const difference=usable-cfg.trailerWidth;

 let result;

 if(difference<0)result='Проём уже ширины полуприцепа';
 else if(difference<0.3)result='Очень малый боковой запас';
 else if(difference<0.8)result='Ограниченный запас: нужен точный манёвр';
 else result='По ширине имеется предварительный запас';

 $('gateResult').textContent=
  result+'. Полезная ширина: '+usable.toFixed(2)+
  ' м; ширина полуприцепа: '+cfg.trailerWidth.toFixed(2)+
  ' м; дополнительный резерв неопределённости: '+uncertainty.toFixed(2)+' м с каждой стороны; остаточный запас: '+difference.toFixed(2)+
  ' м. '+($('gateEnabled').checked?
   'Косяки ворот включены в карту как два ориентированных препятствия; они проверяются вместе со всем автопоездом.'+
   (cfg.gateLintelEnabled?' Верхняя перемычка также добавлена как отдельная вертикальная призма; вертикальное разделение подтверждается только для компонентов с измеренными высотными профилями.':' Верхняя перемычка не включена в проверку.') :
   'Косяки ворот не включены в карту: включите переключатель и задайте положение/курс проёма. Камера не определяет мировую позу ворот автоматически.')+' Это не гарантия проезда.';
};

$('alternativeRouteSelect').onchange=()=>{
 const selectedValue=String($('alternativeRouteSelect').value??'').trim();
 const clearSelection=message=>{
  if(routePlayback.active)stopRoutePlayback('Виртуальный автопроезд остановлен: '+message);
  plannedRoute=[];
  routeAssessment=null;
  $('routeAdvice').textContent=message;
  $('difficultyAdvice').textContent='Сложность не рассчитана. Выберите допустимый вариант и постройте маршрут заново.';
  draw();
 };
 // The empty placeholder must never coerce to index 0 (Number('') === 0).
 if(selectedValue===''){
  clearSelection('Выбор альтернативной траектории снят. Маршрут очищен; выберите вариант заново.');
  return;
 }
 if(!/^\d+$/.test(selectedValue)){
  clearSelection('Выбор отклонён: индекс варианта имеет неверный формат. Маршрут очищен.');
  return;
 }
 const index=Number(selectedValue);
 if(!Number.isSafeInteger(index)||index<0||index>=alternativeRoutes.length){
  clearSelection('Выбор отклонён: такого варианта нет. Маршрут очищен; выполните расчёт заново.');
  return;
 }
 const candidate=alternativeRoutes[index];
 if(!candidate||!Array.isArray(candidate.states)||candidate.states.length<2){
  clearSelection('Выбор отклонён: траектория кандидата неполная. Маршрут очищен.');
  return;
 }
 if(routePlayback.active){
  stopRoutePlayback('Виртуальный автопроезд остановлен: выбран другой вариант траектории.');
 }
 plannedRoute=candidate.states;
 routeAssessment=routeMetrics(
  plannedRoute,
  Number(candidate.metrics?.minimumClearanceLowerBound??Infinity),
  candidate.metrics?.sweptClearanceDetail??null,
  candidate.trajectoryClearance??null
 );
 const candidatePoseSensitivity=candidate.initialPoseSensitivity||{
  ok:false,status:'not-assessed',reason:'missing-candidate-pose-screen',
  note:'Для выбранной альтернативы отсутствует проверка исходной позы.'
 };
 routeAssessment.initialPoseSensitivity=candidatePoseSensitivity;
 routeAssessment.recommendationPoseSensitivity=candidate.recommendationPoseSensitivity||null;
 const candidateJointCoverage=candidate.jointUncertaintyCoverage||{
  status:'not-evaluated',evaluated:false,passed:false,
  note:'Для выбранной альтернативы отсутствует совместная проверка геометрии и исходной позы.'
 };
 routeAssessment.jointUncertaintyCoverage=candidateJointCoverage;
 routeAssessment.jointRecommendationSensitivity=candidate.jointRecommendationSensitivity||null;
 routeAssessment.jointReplanSensitivity=candidate.jointReplanSensitivity||{
  status:candidateJointCoverage.status==='not-applicable'?'not-applicable':'not-assessed',
  stable:false,note:'Для выбранной альтернативы отсутствует результат повторной оптимизации совместных сценариев.'
 };
 if(candidateJointCoverage.status!=='not-applicable'&&
    routeAssessment.jointReplanSensitivity.status!=='stable-across-sampled-joint-reoptimized-scenarios'){
  routeAssessment.clearanceInsufficient=true;
  routeAssessment.level='Не пройден';
  routeAssessment.reasons.push('повторная оптимизация совместных сценариев не подтверждена: '+
   (routeAssessment.jointReplanSensitivity.note||routeAssessment.jointReplanSensitivity.status));
 }
 const candidateJointRawClearance=candidateJointCoverage.minimumClearanceLowerBound;
 if(Number.isFinite(candidateJointRawClearance)){
  const candidateJointEffectiveClearance=candidateJointRawClearance-2*cfg.measurementUncertainty;
  routeAssessment.clearanceLowerBound=Math.min(Number.isFinite(routeAssessment.clearanceLowerBound)?routeAssessment.clearanceLowerBound:Infinity,candidateJointRawClearance);
  routeAssessment.effectiveClearance=Math.min(Number.isFinite(routeAssessment.effectiveClearance)?routeAssessment.effectiveClearance:Infinity,candidateJointEffectiveClearance);
  routeAssessment.jointScenarioEffectiveClearance=candidateJointEffectiveClearance;
  routeAssessment.reasons.push('минимальная нижняя оценка зазора в совместных сценариях выбранной альтернативы '+candidateJointRawClearance.toFixed(2)+' м; после резерва измерения '+candidateJointEffectiveClearance.toFixed(2)+' м');
 }
 if(candidateJointCoverage.status!=='not-applicable'&&
    !(candidateJointCoverage.evaluated===true&&candidateJointCoverage.passed===true)){
  routeAssessment.clearanceInsufficient=true;
  routeAssessment.level='Не пройден';
  routeAssessment.reasons.push('совместная проверка выбранной альтернативы не завершена или выявила отказ: '+
   (candidateJointCoverage.note||candidateJointCoverage.reason||candidateJointCoverage.status));
 }else if(candidateJointCoverage.status==='stable-across-sampled-joint-geometry-pose-scenarios'){
  routeAssessment.reasons.push(candidateJointCoverage.note);
 }
 routeAssessment.recommendationManuallySelected=true;
 routeAssessment.recommendationSelectionRequired=false;
 routeAssessment.reasons.push('вариант траектории выбран вручную после неоднозначного сравнения первых действий; это не доказательство оптимальности');
 if(candidate.jointRecommendationSensitivity?.note){
  routeAssessment.reasons.push('совместная устойчивость первого действия: '+candidate.jointRecommendationSensitivity.note);
 }
 const candidatePoseRawClearance=Number(candidatePoseSensitivity.minimumClearanceLowerBound);
 if(Number.isFinite(candidatePoseRawClearance)){
  const candidatePoseEffectiveClearance=candidatePoseRawClearance-2*cfg.measurementUncertainty;
  routeAssessment.clearanceLowerBound=Math.min(Number.isFinite(routeAssessment.clearanceLowerBound)?routeAssessment.clearanceLowerBound:Infinity,candidatePoseRawClearance);
  routeAssessment.effectiveClearance=Math.min(Number.isFinite(routeAssessment.effectiveClearance)?routeAssessment.effectiveClearance:Infinity,candidatePoseEffectiveClearance);
  routeAssessment.poseScenarioEffectiveClearance=candidatePoseEffectiveClearance;
  routeAssessment.reasons.push('минимальная комбинированная нижняя оценка в сценариях исходной позы '+candidatePoseRawClearance.toFixed(2)+' м; после резерва измерения '+candidatePoseEffectiveClearance.toFixed(2)+' м');
 }
 if(!candidatePoseSensitivity.ok){
  routeAssessment.clearanceInsufficient=true;
  routeAssessment.level='Не пройден';
  routeAssessment.reasons.push('неопределённость исходной позы для выбранной альтернативы не подтверждена: '+
   (candidatePoseSensitivity.note||candidatePoseSensitivity.reason||candidatePoseSensitivity.status));
 }else{
  routeAssessment.reasons.push('выбранная фиксированная последовательность повторно интегрирована для 17 сценариев; проверены контуры и колёса на расширенных геометрических границах, без непрерывной гарантии и повторной оптимизации');
 }
 const passed=!routeAssessment.collision&&routeAssessment.reached&&
  !routeAssessment.articulationBlocked&&!routeAssessment.clearanceInsufficient&&
  Number.isFinite(routeAssessment.effectiveClearance);
 $('routeAdvice').textContent='Выбран вариант '+(index+1)+'. '+(passed?'Повторная проверка пройдена по текущей модели.':'Проверка не пройдена: '+routeAssessment.reasons.join('; '));
 const selectedPartClearanceText=routeAssessment.clearanceByPart.map(part=>{
  const lower=Number.isFinite(part.minimumClearanceLowerBound)?part.minimumClearanceLowerBound.toFixed(2)+' м':'не определён';
  const detail=part.limitingDetail;
  const obstacle=detail?.obstacleAtReference||detail?.obstacle||'препятствие не выделено';
  const obstacleText=detail?.kind==='segment-lower-bound'?
   'препятствие у начала сегмента «'+obstacle+'»':'препятствие «'+obstacle+'»';
  const location=detail?.kind==='segment-lower-bound'?
   'сегмент '+Number(detail.distanceAlongRoute).toFixed(1)+' м, '+(detail.gear<0?'задний ход':'вперёд'):
   detail?.kind==='sampled-pose'?'поза '+Number(detail.distanceAlongRoute).toFixed(1)+' м':'положение не определено';
  return part.vehiclePart+': '+lower+', '+obstacleText+', '+location;
 }).join('; ');
 $('difficultyAdvice').textContent='Сложность: '+routeAssessment.level+'. Длина '+routeAssessment.length.toFixed(1)+' м; пиковый угол сочленения '+routeAssessment.maxBeta.toFixed(1)+'°; минимальный эффективный зазор '+(routeAssessment.clearanceGeometryCalibrationIncomplete?'не определён':(Number.isFinite(routeAssessment.effectiveClearance)?routeAssessment.effectiveClearance.toFixed(2)+' м':'не определён'))+'. Зазоры по частям вдоль маршрута: '+selectedPartClearanceText+'. '+wheelClearanceSummaryText(routeAssessment)+'. '+wheelTrackSummaryText(routeAssessment)+'. Причины: '+routeAssessment.reasons.join('; ')+'. '+(passed?'Автопроезд разрешён только в виртуальной модели.':'Автопроезд остаётся заблокирован.');
 const selectedRecommendation=planner.recommendStart(plannedRoute);
 updateRecommendationCard({
  status:'Вариант '+(index+1)+' выбран',
  level:routeAssessment.level,
  start:selectedRecommendation.initialGear<0?'Начать задним ходом':'Начать движением вперёд',
  turn:selectedRecommendation.firstTurn?
   (selectedRecommendation.steeringWheelDirection==='left'?'Руль влево':'Руль вправо')+' примерно через '+selectedRecommendation.firstTurnDistance.toFixed(1)+' м'+(selectedRecommendation.firstTurnGear<0?' задним ходом':' вперёд')+'; '+(selectedRecommendation.tractorYawDirection==='left'?'курс тягача влево':'курс тягача вправо'):
   'Значимого первого поворота руля не найдено',
  reasons:routeAssessment.reasons.slice(0,4).join('; ')+'. Пиковый угол '+routeAssessment.maxBeta.toFixed(1)+'°; эффективный зазор '+(routeAssessment.clearanceGeometryCalibrationIncomplete?'не определён':(Number.isFinite(routeAssessment.effectiveClearance)?routeAssessment.effectiveClearance.toFixed(2)+' м':'не определён'))+'.',
  check:passed?'Вариант выбран вручную после сравнения неоднозначных первых действий; проверка относится только к виртуальной модели и не доказывает оптимальность.':'Проверка не пройдена; виртуальный автопроезд остаётся заблокирован.'
 });

 draw();
};

$('routeStart').onclick=()=>{
 const settings=readSettings();
 if(!settings.ok){
  stopRoutePlayback('Автопроезд заблокирован: '+settings.errors.join(' '));
  $('difficultyAdvice').textContent='Сложность не подтверждена из-за некорректных параметров модели.';
  return;
 }
 if(settings.changed){
  invalidateRouteForSettingsChange();
  $('routeAdvice').textContent='Автопроезд не запущен: параметры изменились. Постройте маршрут заново.';
  return;
 }
 if(!showObstacles){
  $('routeAdvice').textContent='Автопроезд заблокирован: сначала включите отображение и проверку препятствий.';
  return;
 }
 if(plannedRoute.length<2||!routeAssessment){
  const previousAdvice=$('routeAdvice').textContent||'';
  if(/исходной позы|сценарную проверку исходной позы|совместная повторная оптимизация|рекомендация чувствительна/i.test(previousAdvice)){
   $('routeAdvice').textContent='Автопроезд заблокирован: '+previousAdvice;
  }else{
   $('routeAdvice').textContent='Сначала нажмите «Построить путь» и дождитесь оценки маршрута.';
  }
  return;
 }
 const clearance=routeAssessment.effectiveClearance;
 const wheelCheckUnverified=!routeAssessment.wheelClearance||
  !!routeAssessment.wheelClearanceError||!!routeAssessment.wheelClearanceIncomplete;
 if(wheelCheckUnverified){
  $('routeAdvice').textContent='Автопроезд не запущен: проверка отдельных колёс не завершена или не подтверждена. Исправьте входные данные и постройте маршрут заново.';
  return;
 }
 if(routeAssessment.recommendationSelectionRequired&&!routeAssessment.recommendationManuallySelected){
  $('routeAdvice').textContent='Автопроезд не запущен: первые действия неоднозначны при изменении исходной позы. Выберите вариант вручную после просмотра его отдельной проверки.';
  return;
 }
 if(!routeAssessment.initialPoseSensitivity?.ok){
  $('routeAdvice').textContent='Автопроезд не запущен: исходная поза тягача и полуприцепа не прошла сценарную проверку. Введите положительные допуски X/Y и обоих курсов, затем перестройте маршрут. Даже успешная проверка покрывает только 16 угловых сценариев и не является непрерывной гарантией.';
  return;
 }
 if(routeAssessment.collision||!routeAssessment.reached||routeAssessment.clearanceInsufficient||
    wheelCheckUnverified||classifyArticulationAngle(routeAssessment.maxBeta).blocked||
    (Number.isFinite(clearance)&&clearance<0.35)){
  $('routeAdvice').textContent=wheelCheckUnverified?
   'Автопроезд не запущен: проверка отдельных колёс не завершена или не подтверждена. Исправьте входные данные и постройте маршрут заново.':
   'Автопроезд не запущен: предварительная проверка маршрута выявила риск или не смогла подтвердить прохождение. Перестройте маршрут и проверьте препятствия, угол сочленения и зазоры.';
  return;
 }
 const invalidControlIndex=plannedRoute.findIndex((sample,index)=>
  index>0&&(!sample||sample.gearKnown===false||![-1,1].includes(sample.gear)||
   sample.steerKnown===false||!Number.isFinite(sample.steer)||Math.abs(sample.steer)>=Math.PI/2)
 );
 if(invalidControlIndex>=0){
  $('routeAdvice').textContent='Автопроезд заблокирован: в узле маршрута '+invalidControlIndex+
   ' отсутствует подтверждённая передача или конечный угол руля. Перестройте маршрут.';
  return;
 }
 const initialPlaybackGear=plannedRoute[1]&&plannedRoute[1].gear;
 if(initialPlaybackGear!==1&&initialPlaybackGear!==-1){
  $('routeAdvice').textContent='Автопроезд заблокирован: начальная передача первого движущегося сегмента неизвестна.';
  return;
 }
 if(routePlayback.active&&routePlayback.awaitingGearConfirmation){
  $('routeAdvice').textContent='Сначала подтвердите виртуальное переключение отдельной кнопкой. Кнопка «Старт» не обходит это подтверждение.';
  return;
 }
 if(routePlayback.active&&routePlayback.paused){
  routePlayback.paused=false;
  $('routePause').textContent='Ⅱ Пауза';
  return;
 }
 routePlayback={active:true,paused:false,index:1,stopReason:'',currentGear:initialPlaybackGear,
  pendingGear:null,awaitingGearConfirmation:false,confirmedGearChanges:0};
 $('routeConfirmGear').hidden=true;
 $('routeConfirmGear').disabled=true;
 speed=0;drive=0;braking=false;
 targetSpeed=0.6;
 $('speedSet').value='0.6';
 $('routeAdvice').textContent='Виртуальный автопроезд начат. Начальная передача выбрана только для симуляции; фактическая КПП автомобиля не подключена.';
};
$('routePause').onclick=()=>{
 if(!routePlayback.active)return;
 if(routePlayback.awaitingGearConfirmation){
  $('routeAdvice').textContent='Переключение ожидает отдельного подтверждения. Используйте кнопку «Подтвердить виртуальное переключение».';
  return;
 }
 routePlayback.paused=!routePlayback.paused;
 if(routePlayback.paused){drive=0;braking=false;speed=0;$('routePause').textContent='▶ Продолжить';}
 else $('routePause').textContent='Ⅱ Пауза';
};
$('routeConfirmGear').onclick=()=>{
 if(!routePlayback.active||!routePlayback.awaitingGearConfirmation||
    ![-1,1].includes(routePlayback.pendingGear))return;
 const confirmedGear=routePlayback.pendingGear;
 routePlayback.currentGear=confirmedGear;
 routePlayback.pendingGear=null;
 routePlayback.awaitingGearConfirmation=false;
 routePlayback.paused=false;
 routePlayback.confirmedGearChanges=(routePlayback.confirmedGearChanges||0)+1;
 $('routeConfirmGear').hidden=true;
 $('routeConfirmGear').disabled=true;
 $('routePause').textContent='Ⅱ Пауза';
 $('routeAdvice').textContent='Виртуальное переключение подтверждено для симуляции ('+
  (confirmedGear<0?'задний ход':'движение вперёд')+
  '). Реальная передача, сцепление и время переключения не измеряются.';
};
$('routeStop').onclick=()=>stopRoutePlayback('Виртуальный автопроезд остановлен пользователем.');
$('planRoute').onclick=()=>{
 stopRoutePlayback('');
 return buildRoute();
};

$('clearRoute').onclick=()=>{
 routeBuildToken++;cancelPlannerWorker('Расчёт отменён: маршрут удалён.');$('planRoute').disabled=false;
 stopRoutePlayback('');
 plannedRoute=[];
 alternativeRoutes=[];
 $('alternativeRouteSelect').style.display='none';
 $('alternativeRouteSelect').value='';
 routeGoal=null;
 routeAssessment=null;
 $('routeAdvice').textContent='Маршрут удалён.';
 $('difficultyAdvice').textContent='Сложность: пока не рассчитана.';
 updateRecommendationCard({status:'Маршрут удалён'});
 draw();
};

$('model').onchange=draw;

window.addEventListener('keydown',event=>{
 if(event.key==='ArrowLeft'){
  $('steer').value=clamp(Number($('steer').value)-1,-35,35);
  setSteer();
 }
 if(event.key==='ArrowRight'){
  $('steer').value=clamp(Number($('steer').value)+1,-35,35);
  setSteer();
 }
 if(event.key==='ArrowUp')startDrive(1);
 if(event.key==='ArrowDown')startDrive(-1);
 if(event.code==='Space'){
  event.preventDefault();
  drive=0;
  braking=true;
 }
});

window.addEventListener('keyup',event=>{
 if(event.key==='ArrowUp'||event.key==='ArrowDown')drive=0;
});

const initialSettings=readSettings();
if(!initialSettings.ok)console.error('Invalid initial TruckVision configuration:',initialSettings.errors);
targetSpeed=Number($('speedSet').value);
resetState();
draw();
requestAnimationFrame(frame);

})();
