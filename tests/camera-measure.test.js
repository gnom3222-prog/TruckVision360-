'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');

function makeHarness(options={}){
 let monotonicNow=0,presentedFrames=0,callbackId=0;
 const elements={};
 const makeElement=id=>{
  const el={id,value:'',checked:false,textContent:'',style:{},listeners:{},addEventListener(type,fn){this.listeners[type]=fn;},fire(type,event={}){
   const video=elements.measureVideo;
   if(video?.pendingVideoFrameCallback){
    const callback=video.pendingVideoFrameCallback;
    video.pendingVideoFrameCallback=null;
    monotonicNow+=16;
    callback(monotonicNow,{presentedFrames:++presentedFrames});
   }
   if(type==='click'&&id==='cameraMeasureGate')elements.cameraGateIndependentCheckConfirmed.checked=true;
   if(type==='click'&&id==='cameraMeasureObstacle')elements.cameraObstacleIndependentCheckConfirmed.checked=true;
   return this.listeners[type]?.(event);
  }};
  elements[id]=el;return el;
 };
 const ids=['measureVideo','measureOverlay','cameraStatus','cameraStart','cameraStop','cameraReferenceWidth','cameraReferenceHeight','cameraPointSigma','cameraReferenceSigma','cameraCalibrate','cameraMeasureGate','cameraMeasureObstacle','cameraReset','cameraObstacleName','cameraObstacleHeading','cameraObstacleX','cameraObstacleY','cameraObstaclePositionUncertaintyX','cameraObstaclePositionUncertaintyY','cameraObstacleHeadingUncertaintyDeg','cameraObstacleRepeatabilityWidthTolerance','cameraObstacleRepeatabilityDepthTolerance','cameraObstacleVerticalDatumConfirmed','cameraObstacleHeight','cameraObstacleHeightUncertainty','cameraObstacleBaseDatumUncertainty','cameraObstacleRepeatabilityStatus','cameraStreamInfo','gateCenterX','gateCenterY','gateHeadingDeg','gatePostWidth','gateDepth','gatePositionUncertainty','gateHeadingUncertaintyDeg','gatePostWidthUncertainty','gateDepthUncertainty','gateLintelEnabled','gateLintelAlignmentConfirmed','gateLintelFloorUncertainty','gateLintelThickness','gateLintelThicknessUncertainty','gateLintelSpan','gateLintelSpanUncertainty','gateLintelDepth','gateLintelDepthUncertainty','gateResult','cameraRepeatabilityWidthTolerance','cameraRepeatabilityHeightTolerance','cameraRepeatabilityStatus','cameraClearGateRepeats','cameraGateCoplanarConfirmed','cameraObstacleCoplanarConfirmed','cameraGateIndependentCheckConfirmed','cameraObstacleIndependentCheckConfirmed'];
 ids.forEach(makeElement);
 const video=elements.measureVideo;
 Object.assign(video,{videoWidth:640,videoHeight:480,clientWidth:640,clientHeight:480,offsetLeft:0,offsetTop:0,readyState:4,currentTime:0.1,paused:true,srcObject:null,playCalls:0,pauseCalls:0,play(){this.playCalls++;this.currentTime+=0.1;this.paused=false;return Promise.resolve();},pause(){this.pauseCalls++;this.paused=true;},requestVideoFrameCallback(callback){this.pendingVideoFrameCallback=callback;return ++callbackId;},cancelVideoFrameCallback(){this.pendingVideoFrameCallback=null;}});
 const context={clearRect(){},beginPath(){},moveTo(){},lineTo(){},closePath(){},stroke(){},arc(){},fill(){},fillText(){}};
 const canvas=elements.measureOverlay;
 Object.assign(canvas,{width:0,height:0,getContext(){return context;},getBoundingClientRect(){return {left:0,top:0,width:this.width,height:this.height};}});
 Object.assign(elements.cameraReferenceWidth,{value:'0.297'});
 Object.assign(elements.cameraReferenceHeight,{value:'0.210'});
 Object.assign(elements.cameraPointSigma,{value:'2'});
 Object.assign(elements.cameraReferenceSigma,{value:'2'});
 Object.assign(elements.cameraRepeatabilityWidthTolerance,{value:'0.02'});
 Object.assign(elements.cameraRepeatabilityHeightTolerance,{value:'0.02'});
 Object.assign(elements.cameraObstacleRepeatabilityWidthTolerance,{value:'0.02'});
 Object.assign(elements.cameraObstacleRepeatabilityDepthTolerance,{value:'0.02'});
 Object.assign(elements.cameraObstacleName,{value:'Опорный столб'});
 Object.assign(elements.cameraObstacleHeading,{value:'90'});
 Object.assign(elements.cameraObstacleX,{value:'3'});
 Object.assign(elements.cameraObstacleY,{value:'4'});
 Object.assign(elements.cameraObstaclePositionUncertaintyX,{value:'0.1'});
 Object.assign(elements.cameraObstaclePositionUncertaintyY,{value:'0.15'});
 Object.assign(elements.cameraObstacleHeadingUncertaintyDeg,{value:'2'});
 Object.assign(elements.cameraObstacleVerticalDatumConfirmed,{checked:true});
 Object.assign(elements.cameraObstacleHeight,{value:'2.5'});
 Object.assign(elements.cameraObstacleHeightUncertainty,{value:'0.03'});
 Object.assign(elements.cameraObstacleBaseDatumUncertainty,{value:'0.02'});
 Object.assign(elements.gateCenterX,{value:'12'});
 Object.assign(elements.gateCenterY,{value:'0'});
 Object.assign(elements.gateHeadingDeg,{value:'90'});
 Object.assign(elements.gatePostWidth,{value:'0.25'});
 Object.assign(elements.gateDepth,{value:'0.6'});
 Object.assign(elements.gatePositionUncertainty,{value:'0.05'});
 Object.assign(elements.gateHeadingUncertaintyDeg,{value:'1'});
 Object.assign(elements.gatePostWidthUncertainty,{value:'0.02'});
 Object.assign(elements.gateDepthUncertainty,{value:'0.03'});
 let permissionCalls=0,registrationCalls=0,obstacleCalls=0,trackStops=0,requestedConstraints=null,gateRegistration=null;
 const obstacleArguments=[];
 const tracks=[];
 function createStream(){
  const listeners={};
  const track={
   kind:'video',
   label:'Back Camera',
   readyState:'live',
   muted:false,
   getSettings(){return {facingMode:options.reportedFacingMode??'environment',width:640,height:480,frameRate:30};},
   addEventListener(type,handler){(listeners[type]||(listeners[type]=[])).push(handler);},
   fire(type){
    if(type==='ended')this.readyState='ended';
    if(type==='mute')this.muted=true;
    if(type==='unmute')this.muted=false;
    for(const handler of listeners[type]||[])handler();
    if(type==='ended')delete listeners.ended;
   },
   stop(){
    if(this.readyState==='ended')return;
    trackStops++;
    this.fire('ended');
   }
  };
  tracks.push(track);
  return {getTracks(){return [track];},getVideoTracks(){return [track];}};
 }
 const geometry={
  validQuad(){return true;},
  homography(){return [1,0,0,0,1,0,0,0];},
  estimateUncertainty({measuredPoints}){return {width:4,height:2,points:measuredPoints.map(p=>({...p})),sigmaWidth:0.01,sigmaHeight:0.02,conditioningWarning:false,shapeWarning:false,nonlinearSensitivityAvailable:options.nonlinearSensitivityAvailable??true,nonlinearWarning:options.nonlinearWarning??false,nonlinearMismatchWidth:0.01,maxAxisAsymmetryRatio:0.02,jointSensitivityAvailable:options.jointSensitivityAvailable??true,jointSensitivityChecks:options.jointSensitivityChecks??33,jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',jointSensitivityFailure:null,jointRmsDeviationWidth:0.01,jointRmsDeviationHeight:0.02,jointMaxAbsDeviationWidth:0.02,jointMaxAbsDeviationHeight:0.04,jointMismatchWidth:0.01,jointMismatchHeight:0.01,shapeDiagnostics:{widthSpreadRatio:0,heightSpreadRatio:0,maxOrthogonalityErrorDeg:0,diagonalSpreadRatio:0}};},
  summarizeRepeatability(readings,options){
  const stats=key=>{const values=readings.map(r=>r[key]);const mean=values.reduce((a,b)=>a+b,0)/values.length;return{mean,range:Math.max(...values)-Math.min(...values),maxDeviation:Math.max(...values.map(v=>Math.abs(v-mean))),sampleStdDev:0};};
  const w=stats('width'),h=stats('height');
  return{count:readings.length,meanWidth:w.mean,meanHeight:h.mean,sampleStdDevWidth:w.sampleStdDev,sampleStdDevHeight:h.sampleStdDev,rangeWidth:w.range,rangeHeight:h.range,maxDeviationWidth:w.maxDeviation,maxDeviationHeight:h.maxDeviation,widthTolerance:options.widthTolerance,heightTolerance:options.heightTolerance,widthEnvelopeBound:Math.max(...readings.map(r=>Math.abs(r.width-w.mean)+2*r.sigmaWidth)),heightEnvelopeBound:Math.max(...readings.map(r=>Math.abs(r.height-h.mean)+2*r.sigmaHeight)),withinTolerance:w.range<=options.widthTolerance&&h.range<=options.heightTolerance,status:'repeatable-within-operator-tolerance',uncertaintyModel:'observed-range-plus-per-frame-2sigma-screening'};
 },
 registerGateOnMap(){return {centerX:12,centerY:0,headingDeg:90,clearWidth:4,clearHeight:2,widthUncertaintyBound:0.02,heightUncertaintyBound:0.04,openingStart:{x:12,y:-2},openingEnd:{x:12,y:2}};}
 };
 const windowListeners={},screenOrientationListeners={},visualViewportListeners={};
 const visualViewport={addEventListener(type,fn){(visualViewportListeners[type]||(visualViewportListeners[type]=[])).push(fn);}};
 const screenOrientation={addEventListener(type,fn){(screenOrientationListeners[type]||(screenOrientationListeners[type]=[])).push(fn);}};
 const window={screen:options.screenOrientation?{orientation:screenOrientation}:undefined,visualViewport:options.visualViewport?visualViewport:undefined,TruckVisionCameraGeometry:geometry,TruckVisionFrameFreshness:require('../camera-frame-freshness.js'),TruckVisionApplyGateRegistration(registration){registrationCalls++;gateRegistration=registration;return true;},TruckVisionAddCameraObstacle(...args){obstacleCalls++;obstacleArguments.push(args);return true;},addEventListener(type,fn){(windowListeners[type]||(windowListeners[type]=[])).push(fn);}};
 const documentListeners={};
 const document={visibilityState:'visible',getElementById(id){return elements[id]||null;},addEventListener(type,fn){(documentListeners[type]||(documentListeners[type]=[])).push(fn);},fire(type,event={}){for(const fn of documentListeners[type]||[])fn(event);}};
 const navigator={standalone:options.standalone===true,mediaDevices:{getSupportedConstraints(){return options.facingModeSupported===false?{}:{facingMode:true};},async getUserMedia(constraints){
  permissionCalls++;
  requestedConstraints=constraints;
  if(options.getUserMedia)return options.getUserMedia({createStream,constraints});
  return createStream();
 }}};
 const source=fs.readFileSync(require.resolve('../camera-measure.js'),'utf8');
 let fakeNow=Date.parse('2026-11-28T20:00:00.000Z');
 class TestDate extends Date{
  constructor(...args){if(args.length)super(...args);else{super(fakeNow);fakeNow+=10;}}
  static now(){const value=fakeNow;fakeNow+=10;return value;}
 }
 vm.runInNewContext(source,{document,window,navigator,isSecureContext:options.isSecureContext??true,performance:{now:()=>monotonicNow},console,Date:TestDate});
 const tapQuad=()=>{
  for(const [clientX,clientY] of [[10,10],[630,10],[630,470],[10,470]])canvas.fire('pointerdown',{clientX,clientY});
 };
 return {elements,video,tapQuad,tracks,obstacleArguments,get gateRegistration(){return gateRegistration;},setVisibility(state){document.visibilityState=state;for(const fn of documentListeners.visibilitychange||[])fn();},get permissionCalls(){return permissionCalls;},get requestedConstraints(){return requestedConstraints;},get registrationCalls(){return registrationCalls;},get obstacleCalls(){return obstacleCalls;},get trackStops(){return trackStops;},fireWindow(type){for(const fn of windowListeners[type]||[])fn();},fireScreenOrientation(type='change'){for(const fn of screenOrientationListeners[type]||[])fn();},fireVisualViewport(type='resize'){for(const fn of visualViewportListeners[type]||[])fn();},fireDocument(type,event={}){document.fire(type,event);}};
}

test('camera permission is requested only after an explicit user action and targets the rear camera',async()=>{
 const app=makeHarness();
 assert.equal(app.permissionCalls,0);
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 assert.equal(app.requestedConstraints.audio,false);
 assert.equal(app.requestedConstraints.video.facingMode.exact,'environment');
 assert.equal(app.requestedConstraints.video.width.ideal,1920);
 assert.equal(app.requestedConstraints.video.height.ideal,1080);
 assert.equal(app.video.paused,false);
});

test('camera permission is not requested when the browser cannot confirm facingMode support',async()=>{
 const app=makeHarness({facingModeSupported:false});
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,0);
 assert.equal(app.video.srcObject,null);
 assert.match(app.elements.cameraStatus.textContent,/не подтверждает поддержку выбора задней камеры/);
});

test('a front-facing stream is stopped and rejected for measurement',async()=>{
 const app=makeHarness({reportedFacingMode:'user'});
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 assert.equal(app.video.srcObject,null);
 assert.equal(app.trackStops,1);
 assert.match(app.elements.cameraStatus.textContent,/не заднее направление камеры/);
});

test('calibration and gate points use three separately frozen frames before map registration',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 assert.equal(app.video.paused,false);
 for(let index=0;index<3;index++){
  if(index)app.elements.cameraReset.fire('click');
  app.elements.cameraCalibrate.fire('click');
  assert.equal(app.video.paused,true,'calibration must freeze the live video frame');
  app.tapQuad();
  assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
  app.elements.cameraGateCoplanarConfirmed.checked=true;
  app.elements.cameraMeasureGate.fire('click');
  assert.equal(app.video.paused,true,'gate measurement must keep the calibration frame frozen');
  app.tapQuad();
  assert.equal(app.registrationCalls,index===2?1:0);
 }
 assert.equal(app.video.paused,true,'successful registration must not silently resume a moving image');
 app.elements.cameraReset.fire('click');
 assert.equal(app.video.paused,false,'reset must resume the live camera before a new calibration');
 app.elements.cameraGateCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/);
});

test('gate registration preserves three-frame camera provenance without storing images or device identifiers',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 for(let index=0;index<3;index++){
  if(index)app.elements.cameraReset.fire('click');
  app.elements.cameraCalibrate.fire('click');
  app.tapQuad();
  app.elements.cameraGateCoplanarConfirmed.checked=true;
  app.elements.cameraMeasureGate.fire('click');
  app.tapQuad();
 }
 const registration=app.gateRegistration;
 assert.ok(registration,'the accepted gate series must reach map registration');
 const provenance=registration.measurementProvenance;
 assert.ok(provenance,'gate registration must carry measurement provenance');
 assert.equal(provenance.schemaVersion,3);
 assert.equal(provenance.source,'browser-camera');
 assert.equal(provenance.method,'planar-homography-four-corner-reference');
 assert.equal(provenance.coplanarity.confirmed,true);
 assert.equal(provenance.coplanarity.visionVerified,false);
 assert.equal(provenance.independentMeasurementVerification.confirmed,true);
 assert.equal(provenance.independentMeasurementVerification.visionVerified,false);
 const camera=provenance.camera;
 assert.equal(camera.requestedFacingMode,'environment');
 assert.equal(camera.reportedFacingMode,'environment');
 assert.equal(camera.videoWidth,640);
 assert.equal(camera.videoHeight,480);
 assert.equal(camera.lensModuleIdentification,'unverified');
 assert.equal(camera.opticalZoomVerification,'unverified');
 assert.equal(camera.lensDistortionCorrection,'not-applied');
 assert.equal(camera.rollingShutterCorrection,'not-applied');
 assert.equal(camera.intrinsicsCalibration,'not-calibrated');
 assert.equal(Object.prototype.hasOwnProperty.call(camera,'deviceId'),false);
 assert.equal(Object.prototype.hasOwnProperty.call(camera,'deviceLabel'),false);
 assert.equal(provenance.samples.length,3);
 assert.equal(provenance.reference.referenceWidth,0.297);
 assert.equal(provenance.reference.referenceHeight,0.210);
 assert.equal(provenance.reference.sigmaPixels,2);
 assert.equal(provenance.reference.sigmaReference,0.002);
 for(const sample of provenance.samples){
  assert.equal(sample.frameWidth,640);
  assert.equal(sample.frameHeight,480);
  assert.equal(sample.width,4);
  assert.equal(sample.height,2);
  assert.equal(sample.sigmaWidth,0.01);
  assert.equal(sample.sigmaHeight,0.02);
  assert.equal(sample.coplanarityConfirmed,true);
  assert.equal(sample.independentMeasurementConfirmed,true);
 }
 assert.ok(provenance.samples[1].frameId>provenance.samples[0].frameId);
 assert.ok(provenance.samples[2].frameId>provenance.samples[1].frameId);
 assert.ok(provenance.samples[1].videoTimeSeconds>provenance.samples[0].videoTimeSeconds);
 assert.ok(provenance.samples[2].videoTimeSeconds>provenance.samples[1].videoTimeSeconds);
 assert.ok(Date.parse(provenance.samples[1].capturedAt)>Date.parse(provenance.samples[0].capturedAt));
 assert.ok(Date.parse(provenance.samples[2].capturedAt)>Date.parse(provenance.samples[1].capturedAt));
 assert.equal(provenance.repeatability.count,3);
 assert.equal(provenance.repeatability.withinTolerance,true);
 assert.equal(provenance.mapRegistration.positionSource,'operator-manual');
 assert.equal(provenance.mapRegistration.headingSource,'operator-manual');
 assert.equal(provenance.mapRegistration.anchor.x,12);
 assert.equal(provenance.mapRegistration.anchor.y,0);
 assert.equal(provenance.mapRegistration.headingDeg,90);
 assert.equal(provenance.imagesStored,false);
 assert.equal(provenance.deviceIdentifiersStored,false);
 assert.equal(provenance.independenceClaimed,false);
});

test('stopping the camera pauses video and releases every media track',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.elements.cameraStop.fire('click');
 assert.equal(app.video.paused,true);
 assert.equal(app.video.srcObject,null);
 assert.equal(app.trackStops,1);
 assert.match(app.elements.cameraStatus.textContent,/Камера выключена/);
 assert.doesNotMatch(app.elements.cameraStatus.textContent,/завершился или был прерван/);
});

test('a denied camera permission leaves no active stream and explains how to retry',async()=>{
 const denied=Object.assign(new Error('permission denied'),{name:'NotAllowedError'});
 const app=makeHarness({getUserMedia:async()=>{throw denied;}});
 await app.elements.cameraStart.fire('click');
 assert.equal(app.video.srcObject,null);
 assert.match(app.elements.cameraStatus.textContent,/Доступ к камере запрещён/);
});

test('a denied camera permission in standalone PWA explains the iOS recovery path without retrying automatically',async()=>{
 const denied=Object.assign(new Error('permission denied'),{name:'NotAllowedError'});
 const app=makeHarness({standalone:true,getUserMedia:async()=>{throw denied;}});
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1,'camera permission must be requested only once for the explicit tap');
 assert.equal(app.video.srcObject,null,'a denied request must not leave a media stream attached');
 assert.equal(app.trackStops,0,'no track exists when permission is denied');
 assert.match(app.elements.cameraStatus.textContent,/полностью закройте TruckVision в переключателе приложений и запустите снова/);
 assert.match(app.elements.cameraStatus.textContent,/обычной вкладке Safari/);
 assert.equal(app.permissionCalls,1,'recovery guidance must not trigger an automatic permission retry');
});

test('an unexpectedly ended camera track clears stale state and allows a fresh permission request',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 app.tracks[0].fire('ended');
 assert.equal(app.video.srcObject,null);
 assert.equal(app.video.paused,true);
 assert.match(app.elements.cameraStatus.textContent,/Видеопоток камеры завершился или был прерван/);
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,2);
 assert.match(app.elements.cameraStatus.textContent,/Камера включена/);
});


test('gate measurement is not transferred to the map when nonlinear uncertainty validation warns',async()=>{
 const app=makeHarness({nonlinearWarning:true});
 await app.elements.cameraStart.fire('click');
 for(let index=0;index<3;index++){
  if(index)app.elements.cameraReset.fire('click');
  app.elements.cameraCalibrate.fire('click');
  app.tapQuad();
  app.elements.cameraGateCoplanarConfirmed.checked=true;
  app.elements.cameraMeasureGate.fire('click');
  app.tapQuad();
 }
 assert.equal(app.registrationCalls,0);
 assert.match(app.elements.gateResult.textContent,/Нелинейная проверка неопределённости не прошла/);
 assert.match(app.elements.cameraStatus.textContent,/Ширина ворот не обновлена/);
});

test('obstacle capture records calibration inputs on each of three separately frozen frames',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 for(let index=0;index<3;index++){
  if(index)app.elements.cameraReset.fire('click');
  app.elements.cameraCalibrate.fire('click');
  app.tapQuad();
  app.elements.cameraObstacleCoplanarConfirmed.checked=true;
  app.elements.cameraMeasureObstacle.fire('click');
  app.tapQuad();
  assert.equal(app.obstacleCalls,index===2?1:0);
 }
 const provenance=app.obstacleArguments[0][7];
 assert.equal(provenance.samples.length,3);
 for(const sample of provenance.samples){
  assert.equal(sample.referenceWidth,0.297);
  assert.equal(sample.referenceHeight,0.210);
  assert.equal(sample.sigmaPixels,2);
  assert.equal(sample.sigmaReference,0.002);
  assert.equal(sample.frameWidth,640);
  assert.equal(sample.frameHeight,480);
 }
 assert.ok(provenance.samples[1].frameId>provenance.samples[0].frameId);
 assert.ok(provenance.samples[2].frameId>provenance.samples[1].frameId);
 assert.ok(provenance.samples[1].videoTimeSeconds>provenance.samples[0].videoTimeSeconds);
 assert.ok(provenance.samples[2].videoTimeSeconds>provenance.samples[1].videoTimeSeconds);
 assert.ok(Date.parse(provenance.samples[1].capturedAt)>Date.parse(provenance.samples[0].capturedAt));
 assert.ok(Date.parse(provenance.samples[2].capturedAt)>Date.parse(provenance.samples[1].capturedAt));
});

test('camera obstacle is not added when nonlinear uncertainty validation is unavailable',async()=>{
 const app=makeHarness({nonlinearSensitivityAvailable:false});
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 app.elements.cameraObstacleCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureObstacle.fire('click');
 app.tapQuad();
 assert.equal(app.obstacleCalls,0);
 assert.match(app.elements.cameraStatus.textContent,/Нелинейная проверка неопределённости не пройдена/);
});


test('gate measurement is not transferred when the joint uncertainty screen is unavailable',async()=>{
 const app=makeHarness({jointSensitivityAvailable:false});
 await app.elements.cameraStart.fire('click');
 for(let index=0;index<3;index++){
  if(index)app.elements.cameraReset.fire('click');
  app.elements.cameraCalibrate.fire('click');
  app.tapQuad();
  app.elements.cameraGateCoplanarConfirmed.checked=true;
  app.elements.cameraMeasureGate.fire('click');
  app.tapQuad();
 }
 assert.equal(app.registrationCalls,0);
 assert.match(app.elements.gateResult.textContent,/Нелинейная проверка неопределённости не прошла/);
});

test('camera obstacle is not added when the joint uncertainty screen is incomplete',async()=>{
 const app=makeHarness({jointSensitivityChecks:32});
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 app.elements.cameraObstacleCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureObstacle.fire('click');
 app.tapQuad();
 assert.equal(app.obstacleCalls,0);
 assert.match(app.elements.cameraStatus.textContent,/Нелинейная проверка неопределённости не пройдена/);
});

test('a muted video track invalidates the frozen frame and requires recalibration after unmute',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
 const playCallsBeforeMute=app.video.playCalls;

 app.tracks[0].fire('mute');
 assert.equal(app.video.paused,true);
 assert.match(app.elements.cameraStatus.textContent,/временно перестала передавать кадры/i);
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);

 app.tracks[0].fire('unmute');
 await new Promise(resolve=>setImmediate(resolve));
 assert.equal(app.video.paused,false);
 assert.ok(app.video.playCalls>playCallsBeforeMute);
 assert.match(app.elements.cameraStatus.textContent,/Прежняя калибровка недействительна/i);
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);
});


test('camera start is ignored while the first permission request is still pending',async()=>{
 let resolvePermission;
 const app=makeHarness({getUserMedia:({createStream})=>new Promise(resolve=>{resolvePermission=()=>resolve(createStream());})});
 const firstStart=app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 const duplicateStart=app.elements.cameraStart.fire('click');
 await duplicateStart;
 assert.equal(app.permissionCalls,1,'a second tap must not open another permission request');
 resolvePermission();
 await firstStart;
 assert.equal(app.video.paused,false);
 assert.equal(app.video.srcObject!==null,true);
 assert.equal(app.trackStops,0);
});

test('camera permission is not requested while the page is already hidden',async()=>{
 const app=makeHarness();
 app.setVisibility('hidden');
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,0);
 assert.equal(app.video.srcObject,null);
 assert.match(app.elements.cameraStatus.textContent,/Страница находится в фоне/);
});

test('a late camera stream is stopped when the page is backgrounded during the permission request',async()=>{
 let resolvePermission;
 const app=makeHarness({getUserMedia:({createStream})=>new Promise(resolve=>{resolvePermission=()=>resolve(createStream());})});
 const pendingStart=app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 app.setVisibility('hidden');
 resolvePermission();
 await pendingStart;
 assert.equal(app.trackStops,1,'the late stream must release its media track');
 assert.equal(app.video.srcObject,null);
 assert.equal(app.video.paused,true);
 assert.match(app.elements.cameraStatus.textContent,/Запрошенный поток остановлен/);
});


test('a late camera stream is stopped when the user stops a pending permission request',async()=>{
 let resolvePermission;
 const app=makeHarness({getUserMedia:({createStream})=>new Promise(resolve=>{resolvePermission=()=>resolve(createStream());})});
 const pendingStart=app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 app.elements.cameraStop.fire('click');
 resolvePermission();
 await pendingStart;
 assert.equal(app.trackStops,1,'the late stream must release its media track');
 assert.equal(app.video.srcObject,null);
 assert.equal(app.video.paused,true);
 assert.match(app.elements.cameraStatus.textContent,/Камера выключена/);
});


test('an active camera stream is stopped when the page becomes hidden',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 const activeTrack=app.tracks[0];
 assert.ok(activeTrack,'the rear-camera stream must expose its video track');
 assert.equal(activeTrack.readyState,'live');
 assert.notEqual(app.video.srcObject,null);
 assert.equal(app.permissionCalls,1);

 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.equal(app.video.paused,true,'calibration intentionally freezes the selected frame while the media track remains live');
 assert.equal(activeTrack.readyState,'live');
 const pauseCallsBeforeHidden=app.video.pauseCalls;

 app.setVisibility('hidden');
 assert.equal(app.video.pauseCalls,pauseCallsBeforeHidden+1,'backgrounding must invoke camera shutdown even when the calibration frame is already paused');
 assert.equal(app.video.paused,true);
 assert.equal(app.video.srcObject,null);
 assert.equal(activeTrack.readyState,'ended');
 assert.equal(app.trackStops,1);
 assert.match(app.elements.cameraStatus.textContent,/Страница перешла в фон/);

 app.setVisibility('visible');
 assert.equal(app.permissionCalls,1,'returning to the page must not silently request camera access again');
 assert.equal(app.video.srcObject,null);
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала включите камеру/);

 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,2,'a fresh permission request must follow a new explicit tap');
 assert.notEqual(app.video.srcObject,null);
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/,'a newly started stream must not reuse calibration from before backgrounding');
 app.elements.cameraStop.fire('click');
 assert.equal(app.trackStops,2);
});

test('pagehide releases an active camera stream and invalidates its calibration',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 app.fireWindow('pagehide');
 assert.equal(app.video.paused,true);
 assert.equal(app.video.srcObject,null);
 assert.equal(app.trackStops,1);
 assert.match(app.elements.cameraStatus.textContent,/Камера выключена/);
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала включите камеру/);
});


test('camera permission is not requested outside a secure context',async()=>{
 const app=makeHarness({isSecureContext:false});
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,0);
 assert.equal(app.video.srcObject,null);
 assert.match(app.elements.cameraStatus.textContent,/HTTPS/);
});


test('orientation change invalidates the frozen calibration before any gate measurement',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 assert.equal(app.permissionCalls,1);
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
 assert.equal(app.video.paused,true,'calibration must freeze the reference frame');

 app.fireWindow('orientationchange');
 await new Promise(resolve=>setImmediate(resolve));

 assert.match(app.elements.cameraStatus.textContent,/Ориентация телефона изменилась/i);
 assert.equal(app.video.paused,false,'orientation change must resume the live stream for a fresh calibration');
 assert.equal(app.trackStops,0,'orientation change must keep the active stream but invalidate its measurements');
 assert.equal(app.permissionCalls,1,'orientation change must not request a second camera permission');

 app.elements.cameraGateCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);
 assert.equal(app.registrationCalls,0,'a gate must not be registered from the pre-rotation calibration');
});


test('ScreenOrientation change event invalidates calibration without using legacy window event',async()=>{
 const app=makeHarness({screenOrientation:true});
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
 app.fireScreenOrientation();
 await new Promise(resolve=>setImmediate(resolve));
 assert.match(app.elements.cameraStatus.textContent,/Ориентация телефона изменилась/i);
 assert.equal(app.video.paused,false);
 assert.equal(app.permissionCalls,1);
 app.elements.cameraGateCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);
 assert.equal(app.registrationCalls,0);
});


test('visualViewport resize invalidates a frozen calibration without requesting camera permission again',async()=>{
 const app=makeHarness({visualViewport:true});
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
 assert.equal(app.video.paused,true);
 app.fireVisualViewport('resize');
 await new Promise(resolve=>setImmediate(resolve));
 assert.match(app.elements.cameraStatus.textContent,/Ориентация телефона изменилась/i);
 assert.equal(app.video.paused,false);
 assert.equal(app.trackStops,0);
 assert.equal(app.permissionCalls,1);
 app.elements.cameraGateCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);
 assert.equal(app.registrationCalls,0);
});

test('focusing a measurement input invalidates calibration before further gate measurements',async()=>{
 const app=makeHarness();
 await app.elements.cameraStart.fire('click');
 app.elements.cameraCalibrate.fire('click');
 app.tapQuad();
 assert.match(app.elements.cameraStatus.textContent,/Плоскость откалибрована/i);
 const focusedInput={matches(selector){return selector==='input,textarea,select';}};
 app.fireDocument('focusin',{target:focusedInput});
 await new Promise(resolve=>setImmediate(resolve));
 assert.match(app.elements.cameraStatus.textContent,/Ориентация телефона изменилась/i);
 assert.equal(app.video.paused,false);
 assert.equal(app.trackStops,0);
 assert.equal(app.permissionCalls,1);
 app.elements.cameraGateCoplanarConfirmed.checked=true;
 app.elements.cameraMeasureGate.fire('click');
 assert.match(app.elements.cameraStatus.textContent,/Сначала выполните калибровку/i);
 assert.equal(app.registrationCalls,0);
});

test('a Home Screen PWA permission failure is not retried until a new explicit user action',async()=>{
 let attempts=0;
 const denied=Object.assign(new Error('permission prompt unavailable'),{name:'NotAllowedError'});
 const app=makeHarness({getUserMedia:async({createStream})=>{
  attempts++;
  if(attempts===1)throw denied;
  return createStream();
 }});
 await app.elements.cameraStart.fire('click');
 assert.equal(attempts,1);
 assert.equal(app.permissionCalls,1);
 assert.equal(app.video.srcObject,null);
 assert.match(app.elements.cameraStatus.textContent,/Доступ к камере запрещён/);
 // The application must not silently retry a denied request.
 await Promise.resolve();
 assert.equal(attempts,1);
 assert.equal(app.permissionCalls,1);
 // A later explicit tap is the only event allowed to start another request.
 await app.elements.cameraStart.fire('click');
 assert.equal(attempts,2);
 assert.equal(app.permissionCalls,2);
 assert.notEqual(app.video.srcObject,null);
});

