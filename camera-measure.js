(()=>{'use strict';
const $=id=>document.getElementById(id),v=$('measureVideo'),c=$('measureOverlay'),ctx=c.getContext('2d'),status=$('cameraStatus'),streamInfo=$('cameraStreamInfo'),geometry=window.TruckVisionCameraGeometry;
let stream=null,streamRequestId=0,startPending=false,mode=null,pts=[],Hcal=null,referencePoints=null,referenceWidth=0,referenceHeight=0,fw=0,fh=0,frameLocked=false,frameCaptureId=0,frameCaptureTime=null,lastGateMeasurementFrameId=-1,lastGateFrameTime=null,gateRepeatabilityTolerances=null,gateRepeatabilityPose=null,gateRepeatabilityMeasurementConfig=null,gateRepeatabilityComplete=false,lastObstacleMeasurementFrameId=-1,lastObstacleFrameTime=null,obstacleRepeatabilityTolerances=null,obstacleRepeatabilityPose=null,obstacleRepeatabilityMeasurementConfig=null,obstacleRepeatabilityVerticalMeasurement=null,obstacleRepeatabilityComplete=false;
let cameraCaptureInfo=null,frameCapturedAt=null,planeConfirmationMode=null,planeConfirmationFrameId=-1;
const frameMonitorApi=window.TruckVisionFrameFreshness;
const frameMonitor=frameMonitorApi&&typeof frameMonitorApi.createFrameFreshnessMonitor==='function'?frameMonitorApi.createFrameFreshnessMonitor({staleAfterMs:750,startupGraceMs:1500}):null;
let frameCallbackHandle=null,frameCallbackKind=null,frameObservationStream=null;
const gateReadings=[],obstacleReadings=[];
const say=s=>status.textContent=s,setStreamInfo=s=>{if(streamInfo)streamInfo.textContent=s;},dist=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
function clearPlaneConfirmation(){planeConfirmationMode=null;planeConfirmationFrameId=-1;['cameraGateCoplanarConfirmed','cameraObstacleCoplanarConfirmed'].forEach(id=>{const input=$(id);if(input)input.checked=false;});}
function requirePlaneConfirmation(target){
 const independentId=target==='gate'?'cameraGateIndependentCheckConfirmed':'cameraObstacleIndependentCheckConfirmed';
 const independentInput=$(independentId);
 if(!independentInput||independentInput.checked!==true){
  clearPlaneConfirmation();
  say(target==='gate'?'Перед измерением ворот подтвердите, что ширина и высота отдельно сверены рулеткой или лазерным дальномером. Это заявление оператора, не автоматическая проверка.':'Перед измерением препятствия подтвердите, что ширина и глубина отдельно сверены рулеткой или лазерным дальномером. Это заявление оператора, не автоматическая проверка.');
  return false;
 }
 const id=target==='gate'?'cameraGateCoplanarConfirmed':'cameraObstacleCoplanarConfirmed';
 const input=$(id);
 if(!input||input.checked!==true){
  clearPlaneConfirmation();
  say(target==='gate'?'Подтвердите, что эталон и все четыре угла ворот находятся в одной плоскости. Гомография не исправляет параллакс между разными плоскостями.':'Подтвердите, что эталон и четыре угла основания препятствия находятся в одной плоскости пола. Гомография не исправляет параллакс между разными плоскостями.');
  return false;
 }
 planeConfirmationMode=target;planeConfirmationFrameId=frameCaptureId;input.checked=false;return true;
}
function readCameraTrackDiagnostics(mediaStream){
 const tracks=typeof mediaStream.getVideoTracks==='function'
  ?mediaStream.getVideoTracks()
  :mediaStream.getTracks().filter(track=>track.kind==='video');
 const track=tracks&&tracks[0];
 if(!track){const error=new Error('Браузер не вернул видеодорожку камеры. Измерение остановлено.');error.name='CameraVideoTrackError';throw error;}
 let settings={};
 if(typeof track.getSettings==='function'){
  try{settings=track.getSettings()||{};}catch(_){}
 }
 const facingMode=typeof settings.facingMode==='string'?settings.facingMode.toLowerCase():'';
 if(facingMode&&facingMode!=='environment'){
  const error=new Error('Браузер сообщил, что выбрано не заднее направление камеры. Видеопоток остановлен; измерение запрещено.');
  error.name='CameraFacingMismatchError';
  throw error;
 }
 const parts=[];
 const label=String(track.label||'').trim().slice(0,80);
 if(label)parts.push('метка браузера: '+label);
 if(facingMode)parts.push('направление: environment (задняя камера)');
 else parts.push('направление не возвращено getSettings(); строгий запрос environment принят');
 const width=Number(settings.width),height=Number(settings.height);
 if(Number.isFinite(width)&&width>0&&Number.isFinite(height)&&height>0)parts.push('кадр '+Math.round(width)+'×'+Math.round(height)+' px');
 else parts.push('размер кадра не сообщён');
 const frameRate=Number(settings.frameRate);
 if(Number.isFinite(frameRate)&&frameRate>0)parts.push(frameRate.toFixed(1)+' кадр/с');
 cameraCaptureInfo={requestedFacingMode:'environment',reportedFacingMode:facingMode||null,
  reportedWidth:Number.isFinite(width)&&width>0?Math.round(width):null,
  reportedHeight:Number.isFinite(height)&&height>0?Math.round(height):null,
  reportedFrameRate:Number.isFinite(frameRate)&&frameRate>0?frameRate:null,
  deviceLabelPresent:!!label,
  lensModuleIdentification:'unverified',opticalZoomVerification:'unverified',
  lensDistortionCorrection:'not-applied',rollingShutterCorrection:'not-applied',
  intrinsicsCalibration:'not-calibrated'};
 setStreamInfo('Параметры активной камеры: '+parts.join(' · ')+'. Safari не подтверждает основной объектив 1×. Дисторсия объектива и rolling shutter не корректируются; используйте основной объектив, избегайте 0,5× и сверяйте размеры с рулеткой.');
 return track;
}
function readMeasurementUncertainty(){
 const pointText=$('cameraPointSigma').value.trim();
 const referenceText=$('cameraReferenceSigma').value.trim();
 if(!pointText||!referenceText)throw new Error('Введите положительную неопределённость отметки угла и погрешность размера эталона. Пустые поля не считаются нулевой погрешностью.');
 const sigmaPixels=Number(pointText),referenceSigmaMm=Number(referenceText);
 if(!Number.isFinite(sigmaPixels)||sigmaPixels<0.5||sigmaPixels>20||
    !Number.isFinite(referenceSigmaMm)||referenceSigmaMm<0.1||referenceSigmaMm>50){
  throw new Error('Допуски измерения должны быть в пределах 0,5–20 px для отметки угла и 0,1–50 мм для размера эталона.');
 }
 return {sigmaPixels,sigmaReference:referenceSigmaMm/1000};
}
function readGateRepeatabilityTolerance(){
 const widthText=$('cameraRepeatabilityWidthTolerance').value.trim();
 const heightText=$('cameraRepeatabilityHeightTolerance').value.trim();
 if(!widthText||!heightText)throw new Error('Введите операторские допуски разброса ширины и высоты для серии повторных измерений.');
 const widthTolerance=Number(widthText),heightTolerance=Number(heightText);
 if(!Number.isFinite(widthTolerance)||widthTolerance<0.001||widthTolerance>0.5||
    !Number.isFinite(heightTolerance)||heightTolerance<0.001||heightTolerance>0.5){
  throw new Error('Допуски повторяемости должны быть в диапазоне 0,001–0,5 м.');
 }
 return {widthTolerance,heightTolerance};
}
function readGateMapPose(){
 const xText=$('gateCenterX').value.trim(),yText=$('gateCenterY').value.trim(),headingText=$('gateHeadingDeg').value.trim();
 const positionUncertaintyText=$('gatePositionUncertainty').value.trim();
 const headingUncertaintyText=$('gateHeadingUncertaintyDeg').value.trim();
 const postWidthText=$('gatePostWidth').value.trim();
 const depthText=$('gateDepth').value.trim();
 const postWidthUncertaintyText=$('gatePostWidthUncertainty').value.trim();
 const depthUncertaintyText=$('gateDepthUncertainty').value.trim();
 if(!xText||!yText||!headingText)throw new Error('Введите центр ворот X/Y и направление линии ворот до начала серии повторов.');
 if(!positionUncertaintyText||!headingUncertaintyText)throw new Error('Введите положительные допуски ручного положения и направления ворот. Камера не определяет привязку к карте.');
 if(!postWidthText||!depthText||!postWidthUncertaintyText||!depthUncertaintyText)throw new Error('Введите измеренные толщину и глубину косяков и их положительные допуски. Камера не измеряет эти размеры.');
 const anchor={x:Number(xText),y:Number(yText)},headingDeg=Number(headingText);
 const poseUncertainty={
  position:Number(positionUncertaintyText),
  headingDeg:Number(headingUncertaintyText)
 };
 const jambGeometry={
  postWidth:Number(postWidthText),
  depth:Number(depthText),
  postWidthUncertainty:Number(postWidthUncertaintyText),
  depthUncertainty:Number(depthUncertaintyText)
 };
 const lintelEnabled=!!($('gateLintelEnabled')&&$('gateLintelEnabled').checked);
 const lintelAlignmentConfirmed=!!($('gateLintelAlignmentConfirmed')&&$('gateLintelAlignmentConfirmed').checked);
 const lintelGeometry={enabled:lintelEnabled};
 if(lintelEnabled){
  const readLintel=id=>{
   const input=$(id);
   return input&&String(input.value).trim()!==''?Number(input.value):NaN;
  };
  Object.assign(lintelGeometry,{
   alignmentConfirmed:lintelAlignmentConfirmed,
   floorDatumUncertainty:readLintel('gateLintelFloorUncertainty'),
   thickness:readLintel('gateLintelThickness'),
   thicknessUncertainty:readLintel('gateLintelThicknessUncertainty'),
   span:readLintel('gateLintelSpan'),
   spanUncertainty:readLintel('gateLintelSpanUncertainty'),
   depth:readLintel('gateLintelDepth'),
   depthUncertainty:readLintel('gateLintelDepthUncertainty')
  });
  if(!lintelAlignmentConfirmed)throw new Error('Для измерения ворот с включённой перемычкой подтвердите её центрирование, параллельность и горизонтальность.');
  if(![
   lintelGeometry.floorDatumUncertainty,lintelGeometry.thickness,
   lintelGeometry.thicknessUncertainty,lintelGeometry.span,
   lintelGeometry.spanUncertainty,lintelGeometry.depth,
   lintelGeometry.depthUncertainty
  ].every(Number.isFinite)||
     lintelGeometry.floorDatumUncertainty<0.001||lintelGeometry.floorDatumUncertainty>1||
     lintelGeometry.thickness<=0.02||lintelGeometry.thickness>2||
     lintelGeometry.thicknessUncertainty<0.001||lintelGeometry.thicknessUncertainty>1||
     lintelGeometry.span<=0||lintelGeometry.span>30||
     lintelGeometry.spanUncertainty<0.001||lintelGeometry.spanUncertainty>2||
     lintelGeometry.depth<=0.05||lintelGeometry.depth>10||
     lintelGeometry.depthUncertainty<0.001||lintelGeometry.depthUncertainty>2||
     lintelGeometry.depth-lintelGeometry.depthUncertainty<=0.05||
     lintelGeometry.depth+lintelGeometry.depthUncertainty>10){
   throw new Error('Для включённой перемычки задайте измеренные толщину, пролёт и глубину, а также положительные допуски datum, толщины, пролёта и глубины.');
  }
 }
 if(![anchor.x,anchor.y,headingDeg].every(Number.isFinite)||
    Math.abs(anchor.x)>10000||Math.abs(anchor.y)>10000||headingDeg< -180||headingDeg>180){
  throw new Error('Проверьте координаты центра ворот и направление линии ворот.');
 }
 if(!Number.isFinite(poseUncertainty.position)||poseUncertainty.position<0.001||poseUncertainty.position>2||
    !Number.isFinite(poseUncertainty.headingDeg)||poseUncertainty.headingDeg<0.001||poseUncertainty.headingDeg>45){
  throw new Error('Допуски привязки ворот должны быть положительными: 0,001–2 м по X/Y и 0,001–45° по направлению. Ноль не считается точностью.');
 }
 if(!Number.isFinite(jambGeometry.postWidth)||jambGeometry.postWidth<0.05||jambGeometry.postWidth>2||
    !Number.isFinite(jambGeometry.depth)||jambGeometry.depth<0.05||jambGeometry.depth>10||
    !Number.isFinite(jambGeometry.postWidthUncertainty)||jambGeometry.postWidthUncertainty<0.001||jambGeometry.postWidthUncertainty>1||
    !Number.isFinite(jambGeometry.depthUncertainty)||jambGeometry.depthUncertainty<0.001||jambGeometry.depthUncertainty>2||
    jambGeometry.postWidth+jambGeometry.postWidthUncertainty>3||
    jambGeometry.depth+jambGeometry.depthUncertainty>12){
  throw new Error('Толщина косяка должна быть 0,05–2 м, глубина — 0,05–10 м; допуски толщины — 0,001–1 м, глубины — 0,001–2 м. Ноль не считается точностью.');
 }
 return {anchor,headingDeg,poseUncertainty,jambGeometry,lintelGeometry};
}
function readObstacleRepeatabilityTolerance(){
 const widthText=$('cameraObstacleRepeatabilityWidthTolerance').value.trim();
 const depthText=$('cameraObstacleRepeatabilityDepthTolerance').value.trim();
 if(!widthText||!depthText)throw new Error('Введите операторские допуски разброса ширины и глубины основания препятствия.');
 const widthTolerance=Number(widthText),heightTolerance=Number(depthText);
 if(!Number.isFinite(widthTolerance)||widthTolerance<0.001||widthTolerance>0.5||
    !Number.isFinite(heightTolerance)||heightTolerance<0.001||heightTolerance>0.5){
  throw new Error('Допуски повторяемости препятствия должны быть в диапазоне 0,001–0,5 м.');
 }
 return {widthTolerance,heightTolerance};
}
function readObstacleMapPose(){
 const xText=$('cameraObstacleX').value.trim(),yText=$('cameraObstacleY').value.trim();
 const headingText=$('cameraObstacleHeading').value.trim();
 const name=$('cameraObstacleName').value.trim();
 const xUncertaintyText=$('cameraObstaclePositionUncertaintyX').value.trim();
 const yUncertaintyText=$('cameraObstaclePositionUncertaintyY').value.trim();
 const headingUncertaintyText=$('cameraObstacleHeadingUncertaintyDeg').value.trim();
 if(!xText||!yText||!headingText||!name)throw new Error('Введите название, центр X/Y и направление препятствия на карте до начала серии повторов.');
 if(!xUncertaintyText||!yUncertaintyText||!headingUncertaintyText)throw new Error('Введите отдельные допуски положения X/Y и направления препятствия на карте.');
 const anchor={x:Number(xText),y:Number(yText)},headingDeg=Number(headingText);
 const poseUncertainty={
  positionX:Number(xUncertaintyText),
  positionY:Number(yUncertaintyText),
  headingDeg:Number(headingUncertaintyText)
 };
 if(![anchor.x,anchor.y,headingDeg].every(Number.isFinite)||
    Math.abs(anchor.x)>100||Math.abs(anchor.y)>100||headingDeg< -180||headingDeg>180){
  throw new Error('Проверьте координаты центра и направление препятствия на карте.');
 }
 if(![poseUncertainty.positionX,poseUncertainty.positionY,poseUncertainty.headingDeg].every(Number.isFinite)||
    poseUncertainty.positionX<0.001||poseUncertainty.positionX>2||
    poseUncertainty.positionY<0.001||poseUncertainty.positionY>2||
    poseUncertainty.headingDeg<0.001||poseUncertainty.headingDeg>45){
  throw new Error('Допуски привязки препятствия должны быть положительными: 0,001–2 м по X/Y и 0,001–45° по направлению.');
 }
 return {anchor,headingDeg,name,poseUncertainty};
}
function readObstacleVerticalMeasurement(){
 const confirmed=$('cameraObstacleVerticalDatumConfirmed').checked===true;
 const heightText=$('cameraObstacleHeight').value.trim();
 const heightUncertaintyText=$('cameraObstacleHeightUncertainty').value.trim();
 const baseDatumUncertaintyText=$('cameraObstacleBaseDatumUncertainty').value.trim();
 if(!confirmed)throw new Error('Подтвердите независимое измерение высоты от местной поверхности дороги до верхней точки препятствия. Камера измеряет только основание.');
 if(!heightText||!heightUncertaintyText||!baseDatumUncertaintyText){
  throw new Error('Введите высоту препятствия, допуск её измерения и допуск привязки основания к местной поверхности.');
 }
 const height=Number(heightText);
 const heightUncertainty=Number(heightUncertaintyText);
 const baseDatumUncertainty=Number(baseDatumUncertaintyText);
 const totalUncertainty=heightUncertainty+baseDatumUncertainty;
 if(!Number.isFinite(height)||height<0.05||height>15||
    !Number.isFinite(heightUncertainty)||heightUncertainty<0.001||heightUncertainty>1||
    !Number.isFinite(baseDatumUncertainty)||baseDatumUncertainty<0.001||baseDatumUncertainty>1||
    !Number.isFinite(totalUncertainty)||totalUncertainty>2){
  throw new Error('Высота должна быть 0,05–15 м; оба абсолютных допуска — 0,001–1 м, их сумма — не более 2 м.');
 }
 return {
  height,heightUncertainty,baseDatumUncertainty,totalUncertainty,
  datum:'local-road-surface',
  source:'manual-independent-measurement',
  confirmed:true
 };
}
function clearGateRepeatability(resetFrameTracking=false){
 gateReadings.length=0;
 const independentCheck=$('cameraGateIndependentCheckConfirmed');
 if(independentCheck)independentCheck.checked=false;
 gateRepeatabilityTolerances=null;
 gateRepeatabilityPose=null;
 gateRepeatabilityMeasurementConfig=null;
 gateRepeatabilityComplete=false;
 if(resetFrameTracking){
  frameCaptureId=0;frameCaptureTime=null;frameCapturedAt=null;lastGateMeasurementFrameId=-1;lastGateFrameTime=null;
 }
 const output=$('cameraRepeatabilityStatus');
 if(output)output.textContent='Повторяемость не оценена. Нужны минимум три отдельно зафиксированных кадра.';
}
function clearObstacleRepeatability(resetFrameTracking=false){
 obstacleReadings.length=0;
 const independentCheck=$('cameraObstacleIndependentCheckConfirmed');
 if(independentCheck)independentCheck.checked=false;
 obstacleRepeatabilityTolerances=null;
 obstacleRepeatabilityPose=null;
 obstacleRepeatabilityMeasurementConfig=null;
 obstacleRepeatabilityVerticalMeasurement=null;
 obstacleRepeatabilityComplete=false;
 if(resetFrameTracking){lastObstacleMeasurementFrameId=-1;lastObstacleFrameTime=null;}
 const output=$('cameraObstacleRepeatabilityStatus');
 if(output)output.textContent='Повторяемость препятствия не оценена. Нужны минимум три отдельно зафиксированных кадра.';
}
function stopFrameObservation(){
 if(frameCallbackHandle!==null){
  if(frameCallbackKind==='video'&&typeof v.cancelVideoFrameCallback==='function')v.cancelVideoFrameCallback(frameCallbackHandle);
  else if(frameCallbackKind==='raf')cancelAnimationFrame(frameCallbackHandle);
 }
 frameCallbackHandle=null;frameCallbackKind=null;frameObservationStream=null;
 frameMonitor?.stop();
}
function scheduleFrameObservation(activeStream){
 if(!frameMonitor||stream!==activeStream||frameLocked||document.visibilityState==='hidden')return;
 if(typeof v.requestVideoFrameCallback==='function'){
  frameCallbackKind='video';
  frameCallbackHandle=v.requestVideoFrameCallback((_,metadata)=>{
   frameCallbackHandle=null;
   if(stream!==activeStream||frameLocked)return;
   const frameId=Number.isFinite(metadata?.presentedFrames)?metadata.presentedFrames:Math.round(Number(v.currentTime)*1000);
   try{frameMonitor.observe(frameId,performance.now());}catch(_){stopFrameObservation();say('Не удалось проверить последовательность видеокадров. Измерение остановлено.');return;}
   scheduleFrameObservation(activeStream);
  });
  return;
 }
 frameCallbackKind='raf';
 frameCallbackHandle=requestAnimationFrame(()=>{
  frameCallbackHandle=null;
  if(stream!==activeStream||frameLocked)return;
  const time=Number(v.currentTime);
  if(Number.isFinite(time)){
   try{frameMonitor.observe(Math.round(time*1000),performance.now());}catch(_){stopFrameObservation();say('Не удалось проверить последовательность видеокадров. Измерение остановлено.');return;}
  }
  scheduleFrameObservation(activeStream);
 });
}
function startFrameObservation(activeStream){
 stopFrameObservation();
 if(!frameMonitor)return false;
 frameObservationStream=activeStream;
 frameMonitor.start(performance.now());
 scheduleFrameObservation(activeStream);
 return true;
}
function lockFrame(){
 if(frameLocked)return true;
 if(!stream||!v.videoWidth||!v.videoHeight)return false;
 const freshness=frameMonitor?frameMonitor.snapshot(performance.now()):{state:'unavailable',fresh:false};
 if(!freshness.fresh){say('Измерение заблокировано: браузер не подтвердил поступление свежих видеокадров. Подождите восстановления изображения или перезапустите камеру.');return false;}
 if(!stream||!v.videoWidth||!v.videoHeight)return false;
 const captureTime=Number(v.currentTime);
 if(!Number.isFinite(captureTime)){
  say('Браузер не сообщил время видеокадра. Дождитесь стабильного изображения и повторите калибровку.');
  return false;
 }
 const lastAcceptedFrameTime=Math.max(lastGateFrameTime===null?-Infinity:lastGateFrameTime,lastObstacleFrameTime===null?-Infinity:lastObstacleFrameTime);
 if(Number.isFinite(lastAcceptedFrameTime)&&captureTime<=lastAcceptedFrameTime+0.005){
  say('Дождитесь следующего видеокадра после сброса калибровки.');
  return false;
 }
 v.pause();frameLocked=true;frameCaptureId++;frameCaptureTime=captureTime;frameCapturedAt=new Date().toISOString();return true;
}
function resumeFrame(){if(!frameLocked)return;frameLocked=false;if(stream){const activeStream=stream;v.play().then(()=>{if(stream===activeStream)scheduleFrameObservation(activeStream);}).catch(()=>say('Не удалось возобновить видеопоток. Выключите и снова включите камеру.'));}}
function draw(){if(!v.videoWidth)return;const w=v.videoWidth,h=v.videoHeight;if(c.width!==w||c.height!==h){if(fw&&(w!==fw||h!==fh)){Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];clearPlaneConfirmation();clearGateRepeatability(true);clearObstacleRepeatability(true);resumeFrame();say('Изменился размер видеокадра. Калибровка и серия повторов сброшены; повторите её.');}c.width=w;c.height=h;fw=w;fh=h;}c.style.left=v.offsetLeft+'px';c.style.top=v.offsetTop+'px';c.style.width=v.clientWidth+'px';c.style.height=v.clientHeight+'px';ctx.clearRect(0,0,w,h);if(pts.length){ctx.strokeStyle='#ffe082';ctx.fillStyle='#ffe082';ctx.lineWidth=Math.max(3,w/500);ctx.beginPath();pts.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));if(pts.length===4)ctx.closePath();ctx.stroke();pts.forEach((p,i)=>{ctx.beginPath();ctx.arc(p.x,p.y,Math.max(8,w/160),0,7);ctx.fill();ctx.fillStyle='#081321';ctx.font='bold '+Math.max(16,w/40)+'px system-ui';ctx.fillText((mode==='reference'?['1','2','3','4']:['A','B','C','D'])[i],p.x+8,p.y-8);ctx.fillStyle='#ffe082';});}}
async function start(){
 if(stream||startPending)return;
 if(document.visibilityState==='hidden'){say('Страница находится в фоне. Вернитесь в приложение и нажмите «Включить камеру».');return;}
 if(!geometry){say('Модуль геометрии камеры не загрузился. Обновите страницу и повторите попытку.');return;}
 if(!frameMonitor){say('Контроль свежести видеокадров не загрузился. Измерение камеры заблокировано. Обновите страницу.');return;}
 if(!isSecureContext||!navigator.mediaDevices?.getUserMedia){say('Камера доступна только на защищённой HTTPS-странице в Safari.');return;}
 let facingModeSupported=false;
 try{
  facingModeSupported=typeof navigator.mediaDevices.getSupportedConstraints==='function'&&
   navigator.mediaDevices.getSupportedConstraints()?.facingMode===true;
 }catch(_){}
 if(!facingModeSupported){
  setStreamInfo('Параметры потока недоступны: камера не запущена.');
  say('Браузер не подтверждает поддержку выбора задней камеры. Обновите Safari или используйте совместимый браузер; измерение не запускается.');
  return;
 }
 const requestId=++streamRequestId;
 startPending=true;
 let acquiredStream=null;
 try{
  acquiredStream=await navigator.mediaDevices.getUserMedia({audio:false,video:{facingMode:{exact:'environment'},width:{ideal:1920},height:{ideal:1080}}});
  if(requestId!==streamRequestId||document.visibilityState==='hidden'){
   acquiredStream.getTracks().forEach(t=>t.stop());
   if(document.visibilityState==='hidden')say('Страница перешла в фон. Запрошенный поток остановлен; вернитесь и нажмите «Включить камеру».');
   return;
  }
  const activeVideoTrack=readCameraTrackDiagnostics(acquiredStream);
  stream=acquiredStream;
  const activeStream=stream;
  let trackMuted=activeVideoTrack.muted===true;
  let cameraReady=false;
  const invalidateMutedFrame=()=>{
   if(stream!==activeStream)return;
   stopFrameObservation();
   trackMuted=true;
   Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];frameLocked=false;clearPlaneConfirmation();
   clearGateRepeatability(true);
   clearObstacleRepeatability(true);
   v.pause();
   ctx.clearRect(0,0,c.width,c.height);
   setStreamInfo('Параметры активной камеры: видеодорожка временно не передаёт кадры. Повторная калибровка обязательна после восстановления.');
   say('Видеодорожка камеры временно перестала передавать кадры. Калибровка и серии повторов сброшены; измерение заблокировано до восстановления потока.');
  };
  const handleMuted=()=>invalidateMutedFrame();
  const handleUnmuted=()=>{
   if(stream!==activeStream)return;
   trackMuted=false;
   if(!cameraReady)return;
   try{
    readCameraTrackDiagnostics(activeStream);
   }catch(error){
    stop();
    say('Параметры восстановившейся камеры не прошли проверку. Поток остановлен; включите камеру заново.');
    return;
   }
   v.play().then(()=>{
    if(stream!==activeStream||trackMuted)return;
    startFrameObservation(activeStream);
    draw();
    say('Поток камеры возобновлён. Прежняя калибровка недействительна; выполните калибровку заново.');
   }).catch(()=>{
    if(stream!==activeStream)return;
    stop();
    say('Не удалось возобновить видеопоток. Камера остановлена; включите её заново.');
   });
  };
  const handleEnded=()=>{
   if(stream!==activeStream)return;
   stream=null;cameraCaptureInfo=null;frameCapturedAt=null;
   stopFrameObservation();
   streamRequestId++;
   startPending=false;
   cameraReady=false;
   trackMuted=true;
   clearPlaneConfirmation();
   v.pause();
   v.srcObject=null;
   setStreamInfo('Параметры потока недоступны: видеопоток завершён.');
   Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];frameLocked=false;
   ctx.clearRect(0,0,c.width,c.height);
   clearGateRepeatability(true);
   clearObstacleRepeatability(true);
   say('Видеопоток камеры завершился или был прерван. Калибровка сброшена; нажмите «Включить камеру» и повторите измерение.');
  };
  for(const track of activeStream.getTracks()){
   if(typeof track.addEventListener==='function'){
    track.addEventListener('ended',handleEnded,{once:true});
    if(track===activeVideoTrack){
     track.addEventListener('mute',handleMuted);
     track.addEventListener('unmute',handleUnmuted);
    }
   }else{
    track.onended=handleEnded;
    if(track===activeVideoTrack){
     track.onmute=handleMuted;
     track.onunmute=handleUnmuted;
    }
   }
  }
  v.srcObject=activeStream;
  if(trackMuted){
   invalidateMutedFrame();
   throw new Error('Видеодорожка камеры уже находится в состоянии mute.');
  }
  await v.play();
  if(stream!==activeStream||requestId!==streamRequestId)throw new Error('Видеопоток камеры завершился до запуска.');
  if(trackMuted)throw new Error('Видеодорожка камеры была прервана до завершения запуска.');
  cameraReady=true;
  startFrameObservation(activeStream);
  Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];frameLocked=false;clearGateRepeatability(true);clearObstacleRepeatability(true);
  say('Камера включена. Установите прямоугольный эталон в ту же плоскость, что и объект. При нажатии «Калибровать» текущий кадр будет зафиксирован: отметьте эталон и объект на одном неподвижном изображении.');
  draw();
 }catch(e){
  if(requestId!==streamRequestId){
   acquiredStream?.getTracks().forEach(t=>t.stop());
   return;
  }
  const failedStream=stream||acquiredStream;stream=null;cameraCaptureInfo=null;frameCapturedAt=null;failedStream?.getTracks().forEach(t=>t.stop());v.srcObject=null;
  setStreamInfo('Параметры потока не получены: камера не запущена.');
  const messages={
   CameraFacingMismatchError:'Браузер сообщил не заднее направление камеры. Поток остановлен; измерение запрещено.',
   CameraVideoTrackError:'Браузер не вернул видеодорожку камеры. Поток остановлен; измерение запрещено.',
   NotAllowedError:'Доступ к камере запрещён. Проверьте разрешение камеры для сайта в Safari. Если это установленная Home Screen PWA и запрос сразу отклоняется без диалога после открытия и закрытия внешней ссылки, полностью закройте PWA через переключатель приложений и запустите её заново либо откройте сайт в Safari. Затем отдельно нажмите «Включить камеру». Автоматический повтор запроса не выполняется.',
   NotFoundError:'Задняя камера не найдена. Проверьте доступность задней камеры iPhone и повторите запуск.',
   NotReadableError:'Камера занята другим приложением или недоступна. Закройте другие приложения, использующие камеру.',
   OverconstrainedError:'Браузер не смог выбрать заднюю камеру. Проверьте, что задняя камера доступна, и повторите запуск; фронтальная камера для измерений не используется.',
   SecurityError:'Браузер заблокировал камеру. Откройте приложение по HTTPS и проверьте разрешения сайта.'
  };
  say(messages[e.name]||('Не удалось включить камеру: '+(e.message||e.name)));
 }finally{
  if(requestId===streamRequestId)startPending=false;
 }
}
function refreshVideoLayer(){
 if(!stream){say('Активного потока нет. Нажмите «Включить камеру» и подтвердите доступ, если Safari запросит разрешение.');return;}
 const activeStream=stream;
 const tracks=typeof activeStream.getVideoTracks==='function'?activeStream.getVideoTracks():[];
 const track=tracks[0];
 if(!track||track.readyState!=='live'){
  say('Видеодорожка завершена. Нажмите «Выключить камеру», затем отдельно «Включить камеру». Новый запрос доступа выполняется только после явного нажатия.');
  return;
 }
 stopFrameObservation();
 Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;
 mode=null;pts=[];frameLocked=false;frameCaptureTime=null;frameCapturedAt=null;
 clearPlaneConfirmation();clearGateRepeatability(true);clearObstacleRepeatability(true);
 v.pause();v.srcObject=null;
 say('Видеослой отсоединён. Выполняется однократное восстановление существующего потока; дождитесь проверки новых кадров и повторите калибровку.');
 setTimeout(()=>{
  if(stream!==activeStream||track.readyState!=='live'){
   say('Исходный поток больше не активен. Нажмите «Включить камеру» вручную; автоматический повторный запрос разрешения не выполняется.');
   return;
  }
  v.srcObject=activeStream;
  v.play().then(()=>{
   if(stream!==activeStream)return;
   startFrameObservation(activeStream);
   draw();
   say('Видеослой повторно подключён. Измерения остаются заблокированными до подтверждения свежих кадров; прежняя калибровка и серии повторов сброшены. Выполните калибровку заново.');
  }).catch(()=>{
   if(stream===activeStream)say('Не удалось восстановить изображение. Выключите камеру и затем включите её отдельным нажатием. Разрешение автоматически не запрашивается.');
  });
 },100);
}
function stop(){stopFrameObservation();streamRequestId++;startPending=false;const activeStream=stream;stream=null;cameraCaptureInfo=null;frameCapturedAt=null;v.pause();activeStream?.getTracks().forEach(t=>t.stop());v.srcObject=null;setStreamInfo('Параметры потока недоступны: камера выключена.');Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];frameLocked=false;clearPlaneConfirmation();clearGateRepeatability(true);clearObstacleRepeatability(true);ctx.clearRect(0,0,c.width,c.height);say('Камера выключена. При следующем запуске нужна новая калибровка.');}
function choose(m){
 if(!stream||!v.videoWidth){if(m==='gate'||m==='obstacle')clearPlaneConfirmation();say('Сначала включите камеру.');return;}
 if((m==='gate'||m==='obstacle')&&!Hcal){clearPlaneConfirmation();say('Сначала выполните калибровку.');return;}
 if(m==='gate'&&gateRepeatabilityComplete){clearPlaneConfirmation();say('Серия ворот уже завершена. Очистите повторные измерения для новой серии.');return;}
 if(m==='gate'&&lastGateMeasurementFrameId===frameCaptureId){clearPlaneConfirmation();say('Этот кадр уже использован. Сбросьте калибровку, дождитесь нового кадра и повторите измерение.');return;}
 if(m==='obstacle'&&obstacleRepeatabilityComplete){clearPlaneConfirmation();say('Серия препятствия уже завершена. Очистите повторы для нового объекта.');return;}
 if(m==='obstacle'&&lastObstacleMeasurementFrameId===frameCaptureId){clearPlaneConfirmation();say('Этот кадр уже использован. Сбросьте калибровку, дождитесь нового кадра и повторите измерение.');return;}
 if(m==='reference'){
  clearPlaneConfirmation();Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;
  if(!lockFrame())return;
 }else if(!frameLocked){
  clearPlaneConfirmation();say('Кадр измерения не зафиксирован. Сбросьте калибровку и выполните её заново.');return;
 }else if(!requirePlaneConfirmation(m))return;
 mode=m;pts=[];draw();
 say(m==='reference'
  ?'Кадр зафиксирован. Коснитесь четырёх углов эталона по часовой стрелке: верхний левый, верхний правый, нижний правый, нижний левый. Не перемещайте телефон.'
  :m==='obstacle'
   ?'Отметьте четыре угла основания препятствия на том же зафиксированном кадре. Эталон и основание должны находиться в одной плоскости пола.'
   :'Отметьте четыре угла проёма на том же зафиксированном кадре. Все точки эталона и ворот будут взяты из одного изображения.');
}
c.addEventListener('pointerdown',e=>{if(!stream||!mode)return;let r=c.getBoundingClientRect();pts.push({x:(e.clientX-r.left)*c.width/r.width,y:(e.clientY-r.top)*c.height/r.height});draw();if(pts.length!==4)return;try{if(mode==='gate'||mode==='obstacle'){if(planeConfirmationMode!==mode||planeConfirmationFrameId!==frameCaptureId)throw Error('Подтверждение общей плоскости отсутствует или относится к другому кадру. Повторите калибровку и подтвердите плоскость заново.');}if(mode==='reference'){let W=+$('cameraReferenceWidth').value,H=+$('cameraReferenceHeight').value;if(!(W>.05&&H>.05&&W<=20&&H<=20))throw Error('Введите ширину и высоту эталона от 0,05 до 20 м.');if(!geometry.validQuad(pts))throw Error('Углы эталона должны образовывать чёткий прямоугольник по часовой стрелке.');Hcal=geometry.homography(pts,W,H);referencePoints=pts.map(p=>({...p}));referenceWidth=W;referenceHeight=H;mode=null;pts=[];say('Плоскость откалибрована. Не двигайте телефон и эталон. Теперь выберите измерение ворот или основания препятствия в этой же плоскости.');}else if(mode==='obstacle'){
if(c.width!==fw||c.height!==fh)throw Error('Размер кадра изменился. Повторите калибровку.');
if(!geometry.validQuad(pts,1000,20))throw Error('Четыре угла основания препятствия должны образовывать чёткий четырёхугольник по часовой стрелке.');
if(obstacleRepeatabilityComplete)throw Error('Серия измерений препятствия уже завершена. Очистите её для нового объекта.');
if(lastObstacleMeasurementFrameId===frameCaptureId)throw Error('Этот кадр уже использован. Сбросьте калибровку и дождитесь нового кадра.');
const {sigmaPixels,sigmaReference}=readMeasurementUncertainty();
const measurement=geometry.estimateUncertainty({referencePoints,referenceWidth,referenceHeight,measuredPoints:pts,sigmaPixels,sigmaReferenceWidth:sigmaReference,sigmaReferenceHeight:sigmaReference});
if(measurement.conditioningWarning)throw Error('Калибровка численно неустойчива. Увеличьте эталон в кадре и повторите.');
if(measurement.shapeWarning)throw Error('Основание объекта не похоже на прямоугольник. Проверьте точки, плоскость пола и эталон.');
if(measurement.nonlinearSensitivityAvailable!==true||measurement.nonlinearWarning===true||measurement.jointSensitivityAvailable!==true||measurement.jointSensitivityChecks!==33)throw Error('Нелинейная проверка неопределённости не пройдена. Основание не добавлено на карту; повторите калибровку с более крупным эталоном и устойчивым ракурсом.');
const tolerances=readObstacleRepeatabilityTolerance();
const mapPose=readObstacleMapPose();
const verticalMeasurement=readObstacleVerticalMeasurement();
if(obstacleRepeatabilityTolerances&&
   (Math.abs(tolerances.widthTolerance-obstacleRepeatabilityTolerances.widthTolerance)>1e-12||
    Math.abs(tolerances.heightTolerance-obstacleRepeatabilityTolerances.heightTolerance)>1e-12)){
 throw Error('Допуски повторяемости препятствия изменились внутри серии. Очистите серию и начните заново.');
}
if(obstacleRepeatabilityPose&&(
   Math.abs(mapPose.anchor.x-obstacleRepeatabilityPose.anchor.x)>1e-9||
   Math.abs(mapPose.anchor.y-obstacleRepeatabilityPose.anchor.y)>1e-9||
   Math.abs(mapPose.headingDeg-obstacleRepeatabilityPose.headingDeg)>1e-9||
   mapPose.name!==obstacleRepeatabilityPose.name||
   Math.abs(mapPose.poseUncertainty.positionX-obstacleRepeatabilityPose.poseUncertainty.positionX)>1e-12||
   Math.abs(mapPose.poseUncertainty.positionY-obstacleRepeatabilityPose.poseUncertainty.positionY)>1e-12||
   Math.abs(mapPose.poseUncertainty.headingDeg-obstacleRepeatabilityPose.poseUncertainty.headingDeg)>1e-12)){
 throw Error('Название, координаты, курс или допуски привязки препятствия изменились внутри серии. Очистите серию и начните заново.');
}
const measurementConfig={referenceWidth,referenceHeight,sigmaPixels,sigmaReference};
if(obstacleRepeatabilityMeasurementConfig&&(
   Math.abs(measurementConfig.referenceWidth-obstacleRepeatabilityMeasurementConfig.referenceWidth)>1e-12||
   Math.abs(measurementConfig.referenceHeight-obstacleRepeatabilityMeasurementConfig.referenceHeight)>1e-12||
   Math.abs(measurementConfig.sigmaPixels-obstacleRepeatabilityMeasurementConfig.sigmaPixels)>1e-12||
   Math.abs(measurementConfig.sigmaReference-obstacleRepeatabilityMeasurementConfig.sigmaReference)>1e-12)){
 throw Error('Размер эталона или допущения неопределённости изменились внутри серии препятствия. Очистите серию и начните заново.');
}
if(!obstacleRepeatabilityTolerances)obstacleRepeatabilityTolerances=tolerances;
if(!obstacleRepeatabilityPose)obstacleRepeatabilityPose=mapPose;
if(obstacleRepeatabilityVerticalMeasurement&&(
   Math.abs(verticalMeasurement.height-obstacleRepeatabilityVerticalMeasurement.height)>1e-12||
   Math.abs(verticalMeasurement.heightUncertainty-obstacleRepeatabilityVerticalMeasurement.heightUncertainty)>1e-12||
   Math.abs(verticalMeasurement.baseDatumUncertainty-obstacleRepeatabilityVerticalMeasurement.baseDatumUncertainty)>1e-12||
   verticalMeasurement.confirmed!==obstacleRepeatabilityVerticalMeasurement.confirmed||
   verticalMeasurement.datum!==obstacleRepeatabilityVerticalMeasurement.datum||
   verticalMeasurement.source!==obstacleRepeatabilityVerticalMeasurement.source)){
 throw Error('Высота препятствия или допуски вертикального datum изменились внутри серии. Очистите серию и начните заново.');
}
if(!obstacleRepeatabilityVerticalMeasurement)obstacleRepeatabilityVerticalMeasurement=verticalMeasurement;
if(!obstacleRepeatabilityMeasurementConfig)obstacleRepeatabilityMeasurementConfig=measurementConfig;
obstacleReadings.push({frameId:frameCaptureId,capturedAt:frameCapturedAt,videoTimeSeconds:frameCaptureTime,frameWidth:v.videoWidth,frameHeight:v.videoHeight,referenceWidth,referenceHeight,sigmaPixels,sigmaReference,width:measurement.width,height:measurement.height,sigmaWidth:measurement.sigmaWidth,sigmaHeight:measurement.sigmaHeight,
 independentMeasurementConfirmed:$('cameraObstacleIndependentCheckConfirmed')?.checked===true,
 coplanarityConfirmed:planeConfirmationMode==='obstacle'&&planeConfirmationFrameId===frameCaptureId});
lastObstacleMeasurementFrameId=frameCaptureId;
lastObstacleFrameTime=frameCaptureTime;
if(obstacleReadings.length<3){
 $('cameraObstacleRepeatabilityStatus').textContent='Собрано '+obstacleReadings.length+'/3 отдельных кадров. Для следующего повтора нажмите «Сбросить калибровку», дождитесь нового кадра, заново отметьте эталон и основание.';
 say('Повтор основания препятствия '+obstacleReadings.length+' из 3 сохранён только в текущей серии. Сбросьте калибровку, дождитесь нового кадра и повторите измерение.');
 mode=null;pts=[];draw();return;
}
if(!obstacleReadings.every(sample=>sample.independentMeasurementConfirmed===true)){
 obstacleRepeatabilityComplete=true;
 const warning='Независимая проверка ширины и глубины отсутствует хотя бы в одном кадре. Препятствие не добавлено; очистите серию и повторите все три кадра.';
 $('cameraObstacleRepeatabilityStatus').textContent=warning;
 say(warning);
 mode=null;pts=[];draw();return;
}
const repeatability=geometry.summarizeRepeatability(obstacleReadings,obstacleRepeatabilityTolerances);
const repeatabilityText=' Повторяемость основания по '+repeatability.count+' отдельным кадрам: средняя ширина '+repeatability.meanWidth.toFixed(3)+' м, диапазон '+repeatability.rangeWidth.toFixed(3)+' м (допуск '+repeatability.widthTolerance.toFixed(3)+' м); средняя глубина '+repeatability.meanHeight.toFixed(3)+' м, диапазон '+repeatability.rangeHeight.toFixed(3)+' м (допуск '+repeatability.heightTolerance.toFixed(3)+' м). Screening-оболочки: ширина ±'+repeatability.widthEnvelopeBound.toFixed(3)+' м, глубина ±'+repeatability.heightEnvelopeBound.toFixed(3)+' м.';
if(!repeatability.withinTolerance){
 obstacleRepeatabilityComplete=true;
 $('cameraObstacleRepeatabilityStatus').textContent=repeatabilityText+' Разброс превышает допуск. Объект не добавлен; очистите серию и повторите измерения.';
 say('Повторяемость основания препятствия не подтверждена. Объект не добавлен на карту.');
 mode=null;pts=[];draw();return;
}
const applyObstacle=window.TruckVisionAddCameraObstacle;
const obstacleMeasurementProvenance={
 schemaVersion:3,source:'browser-camera',method:'planar-homography-four-corner-reference',
 recordedAt:new Date().toISOString(),
 coplanarity:{confirmed:obstacleReadings.every(sample=>sample.coplanarityConfirmed===true),source:'operator-checkbox',referenceAndTargetSamePlane:true,visionVerified:false},
 independentMeasurementVerification:{
  confirmed:obstacleReadings.every(sample=>sample.independentMeasurementConfirmed===true),
  source:'operator-checkbox',method:'tape-or-laser-cross-check',visionVerified:false
 },
 camera:cameraCaptureInfo?{...cameraCaptureInfo,videoWidth:v.videoWidth,videoHeight:v.videoHeight}:null,
 reference:{...obstacleRepeatabilityMeasurementConfig},
 samples:obstacleReadings.map(sample=>({...sample})),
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
  positionSource:'operator-manual',headingSource:'operator-manual',name:mapPose.name,
  anchor:{...mapPose.anchor},headingDeg:mapPose.headingDeg,
  poseUncertainty:{...mapPose.poseUncertainty}
 },
 verticalMeasurement:{...verticalMeasurement},
 imagesStored:false,deviceIdentifiersStored:false,independenceClaimed:false
};
if(typeof applyObstacle!=='function'||applyObstacle(measurement,mapPose.anchor,mapPose.headingDeg*Math.PI/180,mapPose.name,mapPose.poseUncertainty,repeatability,verticalMeasurement,obstacleMeasurementProvenance)!==true){
 obstacleRepeatabilityComplete=true;
 throw Error('Препятствие не прошло проверку повторяемости, неопределённости и геометрии привязки. Оно не добавлено на карту.');
}
obstacleRepeatabilityComplete=true;
const obstacleIndependentCheck=$('cameraObstacleIndependentCheckConfirmed');
if(obstacleIndependentCheck)obstacleIndependentCheck.checked=false;
const verticalStatus=window.TruckVisionCameraObstacleVerticalStatus||'Высота введена вручную; вертикальное разделение не подтверждено.';
$('cameraObstacleRepeatabilityStatus').textContent=repeatabilityText+' Допуск повторяемости выполнен; основание добавлено с консервативной оболочкой. Происхождение: 3 кадра; координаты, курс и высота введены вручную; кадры и идентификаторы устройства не сохраняются. '+verticalStatus;
say('Основание добавлено после трёх отдельных кадров: '+repeatability.meanWidth.toFixed(2)+' × '+repeatability.meanHeight.toFixed(2)+' м. Нелинейная проверка включает совместный парный screen '+measurement.jointSensitivityChecks+' сценариев. Высота '+verticalMeasurement.height.toFixed(2)+' м введена вручную, а не измерена камерой. '+verticalStatus+' Положение и курс введены вручную; перепроверьте размеры рулеткой.');
}else{if(c.width!==fw||c.height!==fh)throw Error('Размер кадра изменился. Повторите калибровку.');if(!geometry.validQuad(pts,1000,20))throw Error('Углы ворот должны образовывать чёткий четырёхугольник по часовой стрелке.');const {sigmaPixels,sigmaReference}=readMeasurementUncertainty();const measurement=geometry.estimateUncertainty({referencePoints,referenceWidth,referenceHeight,measuredPoints:pts,sigmaPixels,sigmaReferenceWidth:sigmaReference,sigmaReferenceHeight:sigmaReference});const w=measurement.width,h=measurement.height;const conditioningWarning=measurement.conditioningWarning===true;const nonlinearWarning=measurement.nonlinearSensitivityAvailable!==true||measurement.nonlinearWarning===true||measurement.jointSensitivityAvailable!==true||measurement.jointSensitivityChecks!==33;const shape=measurement.shapeDiagnostics||{};const shapeWarning=measurement.shapeWarning===true;const nonlinearText=' Нелинейная проверка ±1σ: '+(measurement.nonlinearSensitivityAvailable?'выполнена; осевое расхождение ширины '+(100*Number(measurement.nonlinearMismatchWidth||0)).toFixed(1)+'%, чётный сдвиг '+(100*Number(measurement.maxAxisAsymmetryRatio||0)).toFixed(1)+'%; совместный парный screen '+measurement.jointSensitivityChecks+' сценариев: расхождение ширины '+(100*Number(measurement.jointMismatchWidth||0)).toFixed(1)+'%, высоты '+(100*Number(measurement.jointMismatchHeight||0)).toFixed(1)+'%, порог 25%.':'недоступна; результат не переносится на карту.');const shapeText=' Геометрия проёма: разброс ширины '+(100*Number(shape.widthSpreadRatio||0)).toFixed(1)+'%, разброс высоты '+(100*Number(shape.heightSpreadRatio||0)).toFixed(1)+'%, отклонение угла '+Number(shape.maxOrthogonalityErrorDeg||0).toFixed(1)+'°, расхождение диагоналей '+(100*Number(shape.diagonalSpreadRatio||0)).toFixed(1)+'%.';const dimensions='Предварительный результат: ширина ≈ '+w.toFixed(2)+' м (локальная оценка чувствительности ±'+measurement.sigmaWidth.toFixed(3)+' м, 1σ); высота ≈ '+h.toFixed(2)+' м (±'+measurement.sigmaHeight.toFixed(3)+' м, 1σ).'+shapeText+nonlinearText;if(conditioningWarning){$('gateResult').textContent='Калибровка численно неустойчива. '+dimensions+' Результат не передан в настройки ворот. Увеличьте эталон в кадре, измените угол съёмки и выполните калибровку заново.';say('Калибровка плохо обусловлена. Предварительные размеры показаны только для диагностики; ширина ворот не обновлена. Увеличьте площадь эталона в кадре и повторите калибровку.');}else if(nonlinearWarning){$('gateResult').textContent='Нелинейная проверка неопределённости не прошла. '+dimensions+' Результат не передан в настройки ворот. Повторите калибровку с более крупным эталоном, меньшей перспективной деформацией или обоснованно меньшей погрешностью отметки.';say('Нелинейная проверка погрешности не пройдена. Ширина ворот не обновлена; повторите калибровку и измерение.');}else if(shapeWarning){$('gateResult').textContent='Форма измеренного проёма не соответствует прямоугольнику в заданных пределах. '+dimensions+' Результат не передан в настройки ворот. Проверьте порядок четырёх углов, плоскость эталона и проёма, затем повторите измерение.';say('Форма измеренного проёма заметно отличается от прямоугольника. Ширина ворот не обновлена; проверьте четыре угла и положение эталона в той же плоскости.');}else{
 if(gateReadings.length>=10)throw Error('Достигнут предел 10 повторных кадров. Очистите серию и начните заново.');
 const tolerances=readGateRepeatabilityTolerance();
 if(gateRepeatabilityTolerances&&
    (Math.abs(tolerances.widthTolerance-gateRepeatabilityTolerances.widthTolerance)>1e-12||
     Math.abs(tolerances.heightTolerance-gateRepeatabilityTolerances.heightTolerance)>1e-12)){
  throw Error('Допуски повторяемости изменились внутри серии. Очистите серию и начните заново.');
 }
 const mapPose=readGateMapPose();
 const lintelGeometryChanged=!!gateRepeatabilityPose&&(
  Object.keys(mapPose.lintelGeometry).length!==Object.keys(gateRepeatabilityPose.lintelGeometry).length||
  Object.entries(mapPose.lintelGeometry).some(([key,value])=>{
   const previous=gateRepeatabilityPose.lintelGeometry[key];
   return typeof value==='number'?
    !Number.isFinite(previous)||Math.abs(value-previous)>1e-12:
    value!==previous;
  })
 );
 if(gateRepeatabilityPose&&(
    Math.abs(mapPose.anchor.x-gateRepeatabilityPose.anchor.x)>1e-9||
    Math.abs(mapPose.anchor.y-gateRepeatabilityPose.anchor.y)>1e-9||
    Math.abs(mapPose.headingDeg-gateRepeatabilityPose.headingDeg)>1e-9||
    Math.abs(mapPose.poseUncertainty.position-gateRepeatabilityPose.poseUncertainty.position)>1e-12||
    Math.abs(mapPose.poseUncertainty.headingDeg-gateRepeatabilityPose.poseUncertainty.headingDeg)>1e-12||
    Math.abs(mapPose.jambGeometry.postWidth-gateRepeatabilityPose.jambGeometry.postWidth)>1e-12||
    Math.abs(mapPose.jambGeometry.depth-gateRepeatabilityPose.jambGeometry.depth)>1e-12||
    Math.abs(mapPose.jambGeometry.postWidthUncertainty-gateRepeatabilityPose.jambGeometry.postWidthUncertainty)>1e-12||
    Math.abs(mapPose.jambGeometry.depthUncertainty-gateRepeatabilityPose.jambGeometry.depthUncertainty)>1e-12||
    lintelGeometryChanged)){
  throw Error('Координаты, геометрия косяков или настройки верхней перемычки изменились внутри серии. Очистите серию и начните заново.');
 }
 const measurementConfig={referenceWidth,referenceHeight,sigmaPixels,sigmaReference};
 if(gateRepeatabilityMeasurementConfig&&(
    Math.abs(measurementConfig.referenceWidth-gateRepeatabilityMeasurementConfig.referenceWidth)>1e-12||
    Math.abs(measurementConfig.referenceHeight-gateRepeatabilityMeasurementConfig.referenceHeight)>1e-12||
    Math.abs(measurementConfig.sigmaPixels-gateRepeatabilityMeasurementConfig.sigmaPixels)>1e-12||
    Math.abs(measurementConfig.sigmaReference-gateRepeatabilityMeasurementConfig.sigmaReference)>1e-12)){
  throw Error('Размер эталона или допущения неопределённости изменились внутри серии. Очистите серию и начните заново.');
 }
 if(!gateRepeatabilityTolerances)gateRepeatabilityTolerances=tolerances;
 if(!gateRepeatabilityPose)gateRepeatabilityPose=mapPose;
 if(!gateRepeatabilityMeasurementConfig)gateRepeatabilityMeasurementConfig=measurementConfig;
 gateReadings.push({
  frameId:frameCaptureId,capturedAt:frameCapturedAt,videoTimeSeconds:frameCaptureTime,
  frameWidth:v.videoWidth,frameHeight:v.videoHeight,
  width:w,height:h,sigmaWidth:measurement.sigmaWidth,sigmaHeight:measurement.sigmaHeight,
  coplanarityConfirmed:planeConfirmationMode==='gate'&&planeConfirmationFrameId===frameCaptureId,
  independentMeasurementConfirmed:$('cameraGateIndependentCheckConfirmed')?.checked===true
 });
 lastGateMeasurementFrameId=frameCaptureId;
 lastGateFrameTime=frameCaptureTime;
 if(gateReadings.length<3){
  $('cameraRepeatabilityStatus').textContent='Собрано '+gateReadings.length+'/3 отдельных кадров. Для следующего повтора нажмите «Сбросить калибровку», дождитесь нового кадра и заново отметьте эталон и ворота.';
  $('gateResult').textContent=dimensions+' Повторяемость пока не оценена: собрано '+gateReadings.length+' из 3 отдельных кадров. На карту ничего не перенесено.';
  say('Повтор '+gateReadings.length+' из 3 сохранён только в текущей серии. Сбросьте калибровку, дождитесь нового кадра и повторите калибровку эталона и ворот.');
  mode=null;pts=[];draw();return;
 }
 if(!gateReadings.every(sample=>sample.independentMeasurementConfirmed===true)){
 gateRepeatabilityComplete=true;
 const warning='Независимая проверка ширины и высоты отсутствует хотя бы в одном кадре. Ворота не добавлены; очистите серию и повторите все три кадра.';
 $('cameraRepeatabilityStatus').textContent=warning;
 $('gateResult').textContent=warning;
 say(warning);
 mode=null;pts=[];draw();return;
}
const repeatability=geometry.summarizeRepeatability(gateReadings,gateRepeatabilityTolerances);
 const repeatabilityText=' Повторяемость по '+repeatability.count+' отдельным кадрам: средняя ширина '+repeatability.meanWidth.toFixed(3)+' м, диапазон '+repeatability.rangeWidth.toFixed(3)+' м, выборочное s '+repeatability.sampleStdDevWidth.toFixed(3)+' м (допуск '+repeatability.widthTolerance.toFixed(3)+' м); средняя высота '+repeatability.meanHeight.toFixed(3)+' м, диапазон '+repeatability.rangeHeight.toFixed(3)+' м, выборочное s '+repeatability.sampleStdDevHeight.toFixed(3)+' м (допуск '+repeatability.heightTolerance.toFixed(3)+' м). Screening-оболочки чувствительности: ширина ±'+repeatability.widthEnvelopeBound.toFixed(3)+' м, высота ±'+repeatability.heightEnvelopeBound.toFixed(3)+' м.';
 $('cameraRepeatabilityStatus').textContent=repeatabilityText+(repeatability.withinTolerance?' Допуск повторяемости выполнен; карта будет обновлена с консервативной оболочкой.':' Разброс превышает операторский допуск. Карта не обновлена; очистите серию и повторите измерения.');
 if(!repeatability.withinTolerance){
  gateRepeatabilityComplete=true;
  $('gateResult').textContent=dimensions+repeatabilityText+' Повторяемость не подтверждена; результат не передан в настройки ворот.';
  say('Повторяемость не подтверждена. Разброс ширины или высоты превышает введённый допуск. Ворота не обновлены; очистите серию и повторите измерения.');
  mode=null;pts=[];draw();return;
 }
 gateRepeatabilityComplete=true;
 const anchor=gateRepeatabilityPose.anchor;
 const headingDeg=gateRepeatabilityPose.headingDeg;
 const registration=geometry.registerGateOnMap(measurement,anchor,headingDeg*Math.PI/180,repeatability);
 if(!cameraCaptureInfo||gateReadings.length!==3||gateReadings.some(sample=>
    !Number.isInteger(sample.frameId)||!sample.capturedAt||!Number.isFinite(sample.videoTimeSeconds))){
  throw Error('Происхождение серии камерных измерений неполное. Очистите серию и выполните три новых отдельных кадра.');
 }
 registration.measurementProvenance={
  schemaVersion:3,source:'browser-camera',method:'planar-homography-four-corner-reference',
  recordedAt:new Date().toISOString(),
  coplanarity:{confirmed:gateReadings.every(sample=>sample.coplanarityConfirmed===true),source:'operator-checkbox',referenceAndTargetSamePlane:true,visionVerified:false},
  independentMeasurementVerification:{
   confirmed:gateReadings.every(sample=>sample.independentMeasurementConfirmed===true),
   source:'operator-checkbox',method:'tape-or-laser-cross-check',visionVerified:false
  },
  camera:{...cameraCaptureInfo,videoWidth:v.videoWidth,videoHeight:v.videoHeight},
  reference:{...gateRepeatabilityMeasurementConfig},
  samples:gateReadings.map(sample=>({...sample})),
  measurement:{
   width:measurement.width,height:measurement.height,
   sigmaWidth:measurement.sigmaWidth,sigmaHeight:measurement.sigmaHeight,
   nonlinearSensitivityModel:measurement.nonlinearSensitivityModel,
   jointSensitivityModel:measurement.jointSensitivityModel,
   jointSensitivityChecks:measurement.jointSensitivityChecks,
   jointMismatchWidth:measurement.jointMismatchWidth,jointMismatchHeight:measurement.jointMismatchHeight
  },
  repeatability:{
   count:repeatability.count,withinTolerance:repeatability.withinTolerance,
   meanWidth:repeatability.meanWidth,meanHeight:repeatability.meanHeight,
   rangeWidth:repeatability.rangeWidth,rangeHeight:repeatability.rangeHeight,
   sampleStdDevWidth:repeatability.sampleStdDevWidth,sampleStdDevHeight:repeatability.sampleStdDevHeight,
   widthTolerance:repeatability.widthTolerance,heightTolerance:repeatability.heightTolerance,
   widthEnvelopeBound:repeatability.widthEnvelopeBound,heightEnvelopeBound:repeatability.heightEnvelopeBound,
   uncertaintyModel:repeatability.uncertaintyModel
  },
  mapRegistration:{
   positionSource:'operator-manual',headingSource:'operator-manual',
   anchor:{...mapPose.anchor},headingDeg:mapPose.headingDeg,
   poseUncertainty:{...mapPose.poseUncertainty},jambGeometry:{...mapPose.jambGeometry},
   lintelGeometry:{...mapPose.lintelGeometry}
  },
  imagesStored:false,deviceIdentifiersStored:false,independenceClaimed:false
 };
 const applyRegistration=window.TruckVisionApplyGateRegistration;
 if(typeof applyRegistration!=='function')throw Error('Привязка ворот к карте недоступна. Обновите приложение и повторите измерение.');
 if(applyRegistration(registration)!==true)throw Error('Привязка ворот не прошла проверку. Координаты и ширина не применены.');
 const gateIndependentCheck=$('cameraGateIndependentCheckConfirmed');
 if(gateIndependentCheck)gateIndependentCheck.checked=false;
 $('gateResult').textContent=dimensions+repeatabilityText+' Измеренная средняя ширина, вручную заданные координаты центра ('+registration.centerX.toFixed(2)+', '+registration.centerY.toFixed(2)+' м) и курс линии ворот ('+registration.headingDeg.toFixed(1)+'°) перенесены в карту. Косяки ворот включены как препятствия. Ширина оболочки ±'+registration.widthUncertaintyBound.toFixed(3)+' м (наблюдаемый разброс плюс максимальная оценка 2σ на кадр, screening-оценка, не жёсткая граница); расчётный чистый проём сужен до '+(registration.clearWidth-registration.widthUncertaintyBound).toFixed(3)+' м. Центр и курс не определяются камерой — их нужно задать в разделе «Ворота» и указать их допуски. Перепроверьте рулеткой.';
 say('Измерение применено к карте: средняя ширина '+registration.clearWidth.toFixed(2)+' м; центр ('+registration.centerX.toFixed(2)+', '+registration.centerY.toFixed(2)+' м); направление линии '+registration.headingDeg.toFixed(1)+'°. Косяки включены. Оценка чувствительности (1σ): ширина ±'+measurement.sigmaWidth.toFixed(3)+' м; высота ±'+measurement.sigmaHeight.toFixed(3)+' м. Нелинейная осевая проверка ±1σ выполнена; расхождение ширины '+(100*Number(measurement.nonlinearMismatchWidth||0)).toFixed(1)+'%, асимметрия '+(100*Number(measurement.maxAxisAsymmetryRatio||0)).toFixed(1)+'%; совместный парный screen '+measurement.jointSensitivityChecks+' сценариев, расхождение ширины/высоты '+(100*Number(measurement.jointMismatchWidth||0)).toFixed(1)+'% / '+(100*Number(measurement.jointMismatchHeight||0)).toFixed(1)+'%. Для геометрии ворот применена отдельная оболочка ширины ±'+registration.widthUncertaintyBound.toFixed(3)+' м (наблюдаемый разброс плюс максимальная оценка 2σ на кадр; screening-оценка, не жёсткая граница); расчётный чистый проём сужен до '+(registration.clearWidth-registration.widthUncertaintyBound).toFixed(3)+' м. Повторяемая высота чистого проёма сохранена для необязательной модели верхней перемычки; верхняя перемычка включается в проверку только при активном переключателе и после ввода измеренных толщины, глубины и вертикального datum. Положение и курс введены вручную, их погрешность не определена камерой. Это не полная точность камеры и не гарантия безопасного проезда.');
}mode=null;pts=[];}}catch(err){const failedMode=mode;mode=null;pts=[];const unchanged=failedMode==='obstacle'?'Препятствие не добавлено. Проверьте координаты и повторите измерение.':'Ширина ворот не обновлена; очистите серию и повторите три кадра после исправления настроек. Сверьте результат с рулеткой.';say((err.message||'Ошибка измерения. Повторите калибровку.')+' '+unchanged);}finally{clearPlaneConfirmation();}draw();});
v.addEventListener('resize',draw);window.addEventListener('resize',draw);const invalidateCameraOrientation=()=>{Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];clearPlaneConfirmation();clearGateRepeatability(true);clearObstacleRepeatability(true);resumeFrame();draw();say('Ориентация телефона изменилась. Калибровка и серия повторов сброшены. Повторите калибровку.');};const screenOrientation=window.screen&&window.screen.orientation;if(screenOrientation&&typeof screenOrientation.addEventListener==='function')screenOrientation.addEventListener('change',invalidateCameraOrientation);else window.addEventListener('orientationchange',invalidateCameraOrientation);['cameraReferenceWidth','cameraReferenceHeight'].forEach(id=>$(id).addEventListener('input',()=>{Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];clearPlaneConfirmation();clearGateRepeatability(false);clearObstacleRepeatability(false);if(frameLocked)resumeFrame();draw();say('Размер эталона изменён. Калибровка и серия повторов сброшены; дождитесь нового кадра и повторите калибровку.');}));['cameraPointSigma','cameraReferenceSigma'].forEach(id=>$(id).addEventListener('input',()=>{Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];clearPlaneConfirmation();clearGateRepeatability(false);clearObstacleRepeatability(false);if(frameLocked)resumeFrame();draw();say('Допущения неопределённости изменены. Калибровка и серия повторов сброшены; дождитесь нового кадра и повторите калибровку.');}));$('cameraStart').addEventListener('click',start);$('cameraStop').addEventListener('click',stop);$('cameraRefresh')?.addEventListener('click',refreshVideoLayer);$('cameraCalibrate').addEventListener('click',()=>choose('reference'));$('cameraMeasureGate').addEventListener('click',()=>choose('gate'));$('cameraClearGateRepeats')?.addEventListener('click',()=>{clearGateRepeatability(false);say('Серия повторных измерений очищена. Для нового кадра сбросьте калибровку и дождитесь обновления изображения.');});$('cameraClearObstacleRepeats')?.addEventListener('click',()=>{clearObstacleRepeatability(false);say('Серия повторов препятствия очищена. Для нового кадра сбросьте калибровку и дождитесь обновления изображения.');});$('cameraMeasureObstacle')?.addEventListener('click',()=>choose('obstacle'));$('cameraClearObstacles')?.addEventListener('click',()=>{const clear=window.TruckVisionClearCameraObstacles;if(typeof clear==='function'&&clear()===true)say('Добавленные камерой препятствия удалены с карты.');});$('cameraReset').addEventListener('click',()=>{Hcal=null;referencePoints=null;referenceWidth=0;referenceHeight=0;mode=null;pts=[];clearPlaneConfirmation();draw();resumeFrame();say(stream?'Калибровка сброшена; видеопоток возобновлён. Серия повторов сохранена. Дождитесь нового кадра и выполните калибровку заново.':'Калибровка сброшена.');});v.addEventListener('loadedmetadata',draw);document.addEventListener('visibilitychange',()=>{if(document.visibilityState==='hidden'&&(stream||startPending)){stop();say('Страница перешла в фон. Камера остановлена, калибровка сброшена; вернитесь и нажмите «Включить камеру».');}});window.addEventListener('pagehide',stop);
})();