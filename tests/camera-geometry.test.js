'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const camera=require('../camera-geometry.js');

const reference=[
 {x:100,y:100},{x:500,y:100},
 {x:500,y:300},{x:100,y:300}
];
const near=(actual,expected,tolerance=1e-8)=>
 assert.ok(Math.abs(actual-expected)<=tolerance, `${actual} is not within ${tolerance} of ${expected}`);
const stableUncertainty={
 sigmaWidth:0.01,sigmaHeight:0.02,
 uncertaintyModel:'linearized-independent-coordinate-errors',
 nonlinearSensitivityModel:'axiswise-one-sigma-finite-perturbations+pairwise-joint-screen',
 nonlinearSensitivityAvailable:true,axiswiseSensitivityAvailable:true,
 nonlinearSensitivityChecks:18,nonlinearSensitivityFailure:null,nonlinearWarning:false,
 nonlinearSigmaWidth:0.01,nonlinearSigmaHeight:0.02,
 nonlinearSigmaRatioWidth:1,nonlinearSigmaRatioHeight:1,
 nonlinearMismatchWidth:0,nonlinearMismatchHeight:0,maxAxisAsymmetryRatio:0,
 jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
 jointSensitivityAvailable:true,jointSensitivityChecks:33,jointSensitivityFailure:null,
 jointRmsDeviationWidth:0.01,jointRmsDeviationHeight:0.02,
 jointMaxAbsDeviationWidth:0.02,jointMaxAbsDeviationHeight:0.04,
 jointMismatchWidth:0,jointMismatchHeight:0
};
const repeatabilityFor=(sigmaWidth=0.01,sigmaHeight=0.02,width=4,height=2)=>camera.summarizeRepeatability([
 {width,height,sigmaWidth,sigmaHeight},
 {width,height,sigmaWidth,sigmaHeight},
 {width,height,sigmaWidth,sigmaHeight}
],{widthTolerance:0.02,heightTolerance:0.02});

test('camera calibration accepts a convex four-corner reference in clockwise order',()=>{
 assert.equal(camera.validQuad(reference),true);
});

test('camera calibration rejects crossed, degenerate and non-finite corner sets',()=>{
 assert.equal(camera.validQuad([{x:0,y:0},{x:100,y:100},{x:0,y:100},{x:100,y:0}],0,0),false);
 assert.equal(camera.validQuad([{x:0,y:0},{x:100,y:0},{x:200,y:0},{x:0,y:100}],0,0),false);
 assert.equal(camera.validQuad([{x:0,y:0},{x:100,y:0},{x:100,y:100},{x:NaN,y:100}],0,0),false);
});

test('perspective transform maps all four reference corners to the entered real dimensions',()=>{
 const H=camera.homography(reference,2.97,2.10);
 const expected=[{x:0,y:0},{x:2.97,y:0},{x:2.97,y:2.10},{x:0,y:2.10}];
 reference.forEach((point,i)=>{
  const mapped=camera.map(point,H);
  near(mapped.x,expected[i].x);
  near(mapped.y,expected[i].y);
 });
});

test('perspective transform preserves the center of a rectangular reference',()=>{
 const H=camera.homography(reference,2.97,2.10);
 const center=camera.map({x:300,y:200},H);
 near(center.x,1.485);
 near(center.y,1.05);
});

test('camera calibration rejects singular point arrangements and invalid dimensions',()=>{
 assert.throws(()=>camera.homography([{x:0,y:0},{x:10,y:0},{x:20,y:0},{x:30,y:0}],2,1));
 assert.throws(()=>camera.homography(reference,0,1));
});

test('perspective mapping rejects malformed input and non-finite results',()=>{
 assert.throws(()=>camera.map({x:0,y:0},[1,2]));
 assert.throws(()=>camera.map({x:1,y:0},[0,0,0,0,0,0,-1,0]));
});


const perspectiveReference=[
 {x:100,y:100},{x:500,y:130},
 {x:450,y:350},{x:80,y:320}
];
const measuredOpening=[
 {x:160,y:150},{x:430,y:165},
 {x:415,y:290},{x:145,y:280}
];

test('camera uncertainty requires explicit positive reference width and height uncertainty',()=>{
 const base={
  referencePoints:perspectiveReference,
  referenceWidth:0.297,
  referenceHeight:0.210,
  measuredPoints:measuredOpening,
  sigmaPixels:2
 };
 assert.throws(()=>camera.estimateUncertainty(base),/положительную неопределённость/);
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaReferenceWidth:0.001}),/положительную неопределённость/);
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaReferenceHeight:0.001}),/положительную неопределённость/);
 const result=camera.estimateUncertainty({...base,sigmaReferenceWidth:0.001,sigmaReferenceHeight:0.001});
 assert.ok(result.sigmaWidth>0&&result.sigmaHeight>0);
});

test('camera measurement reports finite point-selection and reference-size uncertainty',()=>{
 const result=camera.estimateUncertainty({
  referencePoints:perspectiveReference,
  referenceWidth:0.297,
  referenceHeight:0.210,
  measuredPoints:measuredOpening,
  sigmaPixels:2,
  sigmaReferenceWidth:0.001,
  sigmaReferenceHeight:0.001
 });
 assert.ok(Number.isFinite(result.sigmaWidth)&&result.sigmaWidth>0);
 assert.ok(Number.isFinite(result.sigmaHeight)&&result.sigmaHeight>0);
 assert.ok(result.sigmaWidth<result.width);
 assert.ok(result.sigmaHeight<result.height);
 assert.equal(result.uncertaintyModel,'linearized-independent-coordinate-errors');
});

test('camera uncertainty scales linearly when all assumed input uncertainties double',()=>{
 const base={
  referencePoints:perspectiveReference,
  referenceWidth:0.297,
  referenceHeight:0.210,
  measuredPoints:measuredOpening
 };
 const one=camera.estimateUncertainty({...base,sigmaPixels:1,sigmaReferenceWidth:0.001,sigmaReferenceHeight:0.001});
 const two=camera.estimateUncertainty({...base,sigmaPixels:2,sigmaReferenceWidth:0.002,sigmaReferenceHeight:0.002});
 near(two.sigmaWidth,one.sigmaWidth*2,1e-7);
 near(two.sigmaHeight,one.sigmaHeight*2,1e-7);
});

test('camera uncertainty rejects negative or non-finite assumptions',()=>{
 assert.throws(()=>camera.estimateUncertainty({
  referencePoints:perspectiveReference,referenceWidth:0.297,referenceHeight:0.210,
  measuredPoints:measuredOpening,sigmaPixels:-1,sigmaReferenceWidth:0.001,sigmaReferenceHeight:0.001
 }));
 assert.throws(()=>camera.estimateUncertainty({
  referencePoints:perspectiveReference,referenceWidth:0.297,referenceHeight:0.210,
  measuredPoints:measuredOpening,sigmaPixels:2,sigmaReferenceWidth:NaN,sigmaReferenceHeight:0.001
 }));
});

test('camera uncertainty refuses zero and implausibly small point/reference assumptions',()=>{
 const base={
  referencePoints:perspectiveReference,referenceWidth:0.297,referenceHeight:0.210,
  measuredPoints:measuredOpening,sigmaPixels:2,sigmaReferenceWidth:0.001,sigmaReferenceHeight:0.001
 };
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaPixels:0}),/положительную неопределённость/);
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaPixels:0.49}),/положительную неопределённость/);
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaReferenceWidth:0}),/положительную неопределённость/);
 assert.throws(()=>camera.estimateUncertainty({...base,sigmaReferenceHeight:0.00005}),/положительную неопределённость/);
});

const horizonCrossingOpening=[
 {x:100,y:2500},{x:500,y:2500},
 {x:500,y:3500},{x:100,y:3500}
];

test('camera measurement rejects a convex opening that crosses the projective horizon',()=>{
 assert.equal(camera.validQuad(horizonCrossingOpening,0,0),true);
 assert.throws(
  ()=>camera.measureQuad(perspectiveReference,0.297,0.210,horizonCrossingOpening),
  /пересекает линию вырождения/
 );
});

test('camera uncertainty estimation also fails closed for a projective-horizon crossing',()=>{
 assert.throws(
  ()=>camera.estimateUncertainty({
   referencePoints:perspectiveReference,
   referenceWidth:0.297,
   referenceHeight:0.210,
   measuredPoints:horizonCrossingOpening,
   sigmaPixels:2,
   sigmaReferenceWidth:0.001,
   sigmaReferenceHeight:0.001
  }),
  /пересекает линию вырождения/
 );
});

test('normalized homography is invariant to high-resolution image coordinate scaling',()=>{
 const scale=8;
 const scaledReference=perspectiveReference.map(point=>({x:point.x*scale,y:point.y*scale}));
 const scaledOpening=measuredOpening.map(point=>({x:point.x*scale,y:point.y*scale}));
 const original=camera.measureQuad(perspectiveReference,0.297,0.210,measuredOpening);
 const scaled=camera.measureQuad(scaledReference,0.297,0.210,scaledOpening);
 near(scaled.width,original.width,1e-8);
 near(scaled.height,original.height,1e-8);
 assert.ok(Number.isFinite(scaled.conditionEstimate));
 assert.ok(scaled.conditionEstimate>0);
});

test('camera calibration rejects a nearly degenerate reference by condition estimate',()=>{
 const narrowReference=[
  {x:0,y:0},{x:1000,y:0},
  {x:1000,y:0.0001},{x:0,y:0.0001}
 ];
 assert.equal(camera.validQuad(narrowReference,0,0),true);
 assert.throws(
  ()=>camera.homography(narrowReference,0.297,0.210),
  /плохо обусловлена/
 );
});

test('camera measurement exposes a conditioning warning for a very thin calibration quadrilateral',()=>{
 const thinReference=[
  {x:0,y:0},{x:1000,y:0},
  {x:1000,y:0.02},{x:0,y:0.02}
 ];
 const opening=[
  {x:100,y:0.004},{x:900,y:0.004},
  {x:900,y:0.016},{x:100,y:0.016}
 ];
 const result=camera.measureQuad(thinReference,0.297,0.210,opening);
 assert.ok(result.conditionEstimate>camera.CONDITION_WARNING_ESTIMATE);
 assert.equal(result.conditioningWarning,true);
});


test('camera-measured gate registers its clear opening on a manually anchored map axis',()=>{
 const points=[
  {x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}
 ];
 const result=camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty},
  {x:12,y:-3},
  Math.PI/2,
  repeatabilityFor()
 );
 near(result.centerX,12);
 near(result.centerY,-3);
 near(result.headingDeg,90);
 near(result.openingStart.x,12);
 near(result.openingStart.y,-5);
 near(result.openingEnd.x,12);
 near(result.openingEnd.y,-1);
 near(result.sourceAxisLength,4);
 near(result.clearHeight,2);
 assert.equal(result.mapRegistration,'manual-center-and-heading');
});

test('camera gate map registration rejects missing or invalid manual map pose',()=>{
 const measurement={width:4,height:2,points:[
  {x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2},
 ],...stableUncertainty};
 assert.throws(()=>camera.registerGateOnMap(measurement,{x:NaN,y:0},0));
 assert.throws(()=>camera.registerGateOnMap(measurement,{x:0,y:0},Infinity));
 assert.throws(()=>camera.registerGateOnMap({...measurement,points:[]},{x:0,y:0},0));
});


test('camera registration carries a two-sigma width envelope into gate geometry',()=>{
 const points=[
  {x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}
 ];
 const registration=camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty,sigmaWidth:0.03},
  {x:12,y:0},
  Math.PI/2,
  repeatabilityFor(0.03,0.02)
 );
 near(registration.widthSigma,0.03);
 near(registration.widthUncertaintyBound,0.06);
 assert.equal(registration.widthUncertaintyMultiplier,2);
 assert.equal(registration.widthUncertaintyModel,'observed-range-plus-per-frame-2sigma-screening');
 assert.throws(
  ()=>camera.registerGateOnMap({width:4,height:2,points,...stableUncertainty,sigmaWidth:-0.01},{x:0,y:0},0,repeatabilityFor()),
  /Оценки 1σ ширины и высоты/
 );
 assert.throws(
  ()=>camera.registerGateOnMap({width:4,height:2,points,...stableUncertainty,sigmaWidth:2.1},{x:0,y:0},0,repeatabilityFor(2.1,0.02)),
  /превышает поддерживаемый предел/
 );
});

const rectangularReference=[
 {x:0,y:0},{x:100,y:0},{x:100,y:50},{x:0,y:50}
];

test('camera measurement reports rectangularity diagnostics for a consistent gate opening',()=>{
 const result=camera.measureQuad(
  rectangularReference,4,2,
  [{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}]
 );
 assert.equal(result.shapeWarning,false);
 assert.equal(result.shapeDiagnostics.warning,false);
 near(result.shapeDiagnostics.widthSpreadRatio,0);
 near(result.shapeDiagnostics.heightSpreadRatio,0);
 near(result.shapeDiagnostics.maxOrthogonalityErrorDeg,0);
 near(result.shapeDiagnostics.diagonalSpreadRatio,0);
});

test('camera measurement flags a trapezoidal or skewed opening instead of silently averaging its edges',()=>{
 const result=camera.measureQuad(
  rectangularReference,4,2,
  [{x:20,y:10},{x:90,y:12},{x:80,y:40},{x:20,y:40}]
 );
 assert.equal(result.shapeWarning,true);
 assert.ok(
  result.shapeDiagnostics.widthSpreadRatio>camera.MAX_QUAD_EDGE_SPREAD_RATIO||
  result.shapeDiagnostics.heightSpreadRatio>camera.MAX_QUAD_EDGE_SPREAD_RATIO||
  result.shapeDiagnostics.maxOrthogonalityErrorDeg>camera.MAX_QUAD_ANGLE_ERROR_DEG
 );
});

test('map registration rejects a non-rectangular measured gate and inconsistent reported width',()=>{
 const skewed=camera.measureQuad(
  rectangularReference,4,2,
  [{x:20,y:10},{x:90,y:12},{x:80,y:40},{x:20,y:40}]
 );
 assert.throws(
  ()=>camera.registerGateOnMap(skewed,{x:12,y:0},Math.PI/2),
  /Форма измеренного проёма/
 );
 const rectangular=camera.measureQuad(
  rectangularReference,4,2,
  [{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}]
 );
 assert.throws(
  ()=>camera.registerGateOnMap({...rectangular,...stableUncertainty,width:rectangular.width+0.2},{x:12,y:0},Math.PI/2,repeatabilityFor()),
  /не совпадает с шириной/
 );
});


test('camera uncertainty cross-check agrees with finite one-sigma perturbations for an affine calibration',()=>{
 const result=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 assert.equal(result.nonlinearSensitivityAvailable,true);
 assert.equal(result.nonlinearSensitivityChecks,18);
 assert.equal(result.nonlinearSensitivityModel,'axiswise-one-sigma-finite-perturbations+pairwise-joint-screen');
 assert.equal(result.axiswiseSensitivityAvailable,true);
 assert.equal(result.jointSensitivityAvailable,true);
 assert.equal(result.jointSensitivityChecks,33);
 assert.equal(result.jointSensitivityModel,'32-row-pairwise-independent-±1σ-plus-all-high-stress-case');
 assert.ok(result.jointRmsDeviationWidth>0&&result.jointRmsDeviationHeight>0);
 assert.ok(result.jointMismatchWidth<0.05);
 assert.ok(result.jointMismatchHeight<0.05);
 assert.ok(result.jointMaxAbsDeviationWidth>=result.jointRmsDeviationWidth);
 assert.ok(result.jointMaxAbsDeviationHeight>=result.jointRmsDeviationHeight);
 assert.equal(camera.NONLINEAR_UNCERTAINTY_WARNING_RATIO,0.25);
 assert.ok(result.nonlinearSigmaWidth>0&&result.nonlinearSigmaHeight>0);
 assert.ok(result.nonlinearMismatchWidth<0.05);
 assert.ok(result.nonlinearMismatchHeight<0.05);
 assert.ok(result.maxAxisAsymmetryRatio<0.25);
 assert.equal(result.nonlinearWarning,false);
});

test('camera uncertainty flags a one-sigma perturbation that invalidates the reference dimensions',()=>{
 const result=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:4,
  sigmaReferenceHeight:0.002
 });
 assert.equal(result.nonlinearSensitivityAvailable,false);
 assert.equal(result.nonlinearWarning,true);
 assert.ok(result.nonlinearWarningReasons.includes('finite-perturbation-unavailable'));
 assert.match(result.nonlinearSensitivityFailure,/Размеры эталона|корректны/);
});

test('map registration rejects fabricated or inconsistent joint uncertainty metrics',()=>{
 const measurement=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 const repeatability=repeatabilityFor(measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height);
 const register=value=>camera.registerGateOnMap(value,{x:12,y:0},Math.PI/2,repeatability);
 assert.throws(()=>register({...measurement,jointMismatchWidth:0.26}),/Нелинейная проверка неопределённости/);
 assert.throws(()=>register({...measurement,jointMaxAbsDeviationHeight:measurement.jointRmsDeviationHeight/2}),/Нелинейная проверка неопределённости/);
 assert.throws(()=>register({...measurement,jointRmsDeviationWidth:NaN}),/Нелинейная проверка неопределённости/);
 assert.throws(()=>register({...measurement,jointSensitivityFailure:'joint-screen-failed'}),/Нелинейная проверка неопределённости/);
});

test('gate map registration refuses measurements without a successful nonlinear sensitivity cross-check',()=>{
 const measurement=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 assert.throws(
  ()=>camera.registerGateOnMap({...measurement,nonlinearWarning:true},{x:12,y:0},Math.PI/2,repeatabilityFor(measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height)),
  /Нелинейная проверка неопределённости/
 );
 assert.throws(
  ()=>camera.registerGateOnMap({...measurement,nonlinearSensitivityAvailable:undefined},{x:12,y:0},Math.PI/2,repeatabilityFor(measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height)),
  /Нелинейная проверка неопределённости/
 );
  assert.throws(
   ()=>camera.registerGateOnMap({...measurement,jointSensitivityAvailable:undefined},{x:12,y:0},Math.PI/2,repeatabilityFor(measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height)),
   /Нелинейная проверка неопределённости/
  );
  assert.throws(
   ()=>camera.registerGateOnMap({...measurement,jointSensitivityChecks:32},{x:12,y:0},Math.PI/2,repeatabilityFor(measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height)),
   /Нелинейная проверка неопределённости/
  );
});



test('map registration refuses a single frame without repeatability evidence',()=>{
 const points=[{x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}];
 const measurement={width:4,height:2,points,...stableUncertainty};
 assert.throws(()=>camera.registerGateOnMap(measurement,{x:12,y:0},Math.PI/2),/Повторяемость ворот не подтверждена/);
});

const repeatableReadings=[
 {width:4.001,height:2.000,sigmaWidth:0.01,sigmaHeight:0.015},
 {width:4.004,height:2.003,sigmaWidth:0.012,sigmaHeight:0.014},
 {width:3.999,height:1.998,sigmaWidth:0.011,sigmaHeight:0.016}
];

test('repeatability summary reports mean, sample spread and conservative per-frame envelope',()=>{
 const result=camera.summarizeRepeatability(repeatableReadings,{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(result.count,3);
 assert.equal(result.withinTolerance,true);
 assert.equal(result.status,'repeatable-within-operator-tolerance');
 near(result.meanWidth,4.001333333333333);
 near(result.meanHeight,2.000333333333333);
 near(result.rangeWidth,0.005);
 near(result.rangeHeight,0.005);
 near(result.widthEnvelopeBound,0.026666666666667);
 near(result.heightEnvelopeBound,0.034333333333333);
 assert.equal(result.uncertaintyModel,'observed-range-plus-per-frame-2sigma-screening');
});

test('repeatability summary fails when either observed range exceeds operator tolerance',()=>{
 const widthFailure=camera.summarizeRepeatability([
  ...repeatableReadings.slice(0,2),{width:4.08,height:2.001,sigmaWidth:0.01,sigmaHeight:0.01}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(widthFailure.withinTolerance,false);
 assert.equal(widthFailure.status,'repeatability-exceeds-operator-tolerance');
 const heightFailure=camera.summarizeRepeatability([
  ...repeatableReadings.slice(0,2),{width:4.002,height:2.08,sigmaWidth:0.01,sigmaHeight:0.01}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 assert.equal(heightFailure.withinTolerance,false);
});

test('repeatability summary rejects too few, too many, invalid readings and missing tolerances',()=>{
 assert.throws(()=>camera.summarizeRepeatability(repeatableReadings.slice(0,2),{widthTolerance:0.02,heightTolerance:0.02}),/от 3 до 10/);
 assert.throws(()=>camera.summarizeRepeatability([...repeatableReadings,...Array(8).fill(repeatableReadings[0])],{widthTolerance:0.02,heightTolerance:0.02}),/от 3 до 10/);
 assert.throws(()=>camera.summarizeRepeatability([...repeatableReadings.slice(0,2),{width:NaN,height:2,sigmaWidth:0.01,sigmaHeight:0.01}],{widthTolerance:0.02,heightTolerance:0.02}),/положительные размеры/);
 assert.throws(()=>camera.summarizeRepeatability(repeatableReadings,{widthTolerance:0,heightTolerance:0.02}),/положительными значениями/);
});

test('map registration refuses a repeated series that exceeds the operator tolerance',()=>{
 const points=[{x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}];
 const rejected=camera.summarizeRepeatability([
  {width:4,height:2,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:4.01,height:2,sigmaWidth:0.01,sigmaHeight:0.01},
  {width:4.08,height:2,sigmaWidth:0.01,sigmaHeight:0.01}
 ],{widthTolerance:0.02,heightTolerance:0.02});
 assert.throws(()=>camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty},{x:12,y:0},Math.PI/2,rejected
 ),/Повторяемость ворот не подтверждена/);
});

test('map registration uses repeat mean and range-plus-per-frame envelope only after accepted series',()=>{
 const points=[{x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}];
 const repeatability=camera.summarizeRepeatability(repeatableReadings,{widthTolerance:0.02,heightTolerance:0.02});
 const result=camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty,sigmaWidth:0.011,sigmaHeight:0.016},{x:12,y:0},Math.PI/2,repeatability
 );
 near(result.clearWidth,repeatability.meanWidth);
 near(result.widthUncertaintyBound,repeatability.widthEnvelopeBound);
 near(result.openingStart.y,-repeatability.meanWidth/2);
 near(result.openingEnd.y,repeatability.meanWidth/2);
 assert.equal(result.widthUncertaintyModel,'observed-range-plus-per-frame-2sigma-screening');
 assert.equal(result.repeatability.count,3);
});


test('gate registration requires the complete recognized axiswise and joint uncertainty contract',()=>{
 const measurement=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 const repeatability=repeatabilityFor(
  measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height
 );
 const register=value=>camera.registerGateOnMap(value,{x:12,y:0},Math.PI/2,repeatability);
 const invalid=[
  {...measurement,uncertaintyModel:'unrecognized-model'},
  {...measurement,nonlinearSensitivityModel:'unrecognized-model'},
  {...measurement,nonlinearSensitivityChecks:17},
  {...measurement,nonlinearSensitivityFailure:'finite-screen-failed'},
  {...measurement,axiswiseSensitivityAvailable:false},
  {...measurement,nonlinearWarning:undefined},
  {...measurement,nonlinearMismatchHeight:0.26},
  {...measurement,maxAxisAsymmetryRatio:0.26},
  {...measurement,nonlinearSigmaRatioWidth:Infinity}
 ];
 for(const candidate of invalid){
  assert.throws(
   ()=>register(candidate),
   /Нелинейная проверка неопределённости/,
   'incomplete or unsupported sensitivity evidence must not be registered'
  );
 }
});

test('gate registration rejects a fabricated repeatability model or an under-sized envelope',()=>{
 const measurement=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 const valid=repeatabilityFor(
  measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height
 );
 const register=value=>camera.registerGateOnMap(
  measurement,{x:12,y:0},Math.PI/2,value
 );
 const invalid=[
  {...valid,uncertaintyModel:'unrecognized-model'},
  {...valid,rangeWidth:valid.widthTolerance+0.01},
  {...valid,maxSigmaWidth:valid.widthEnvelopeBound},
  {...valid,widthEnvelopeBound:2*valid.maxSigmaWidth-0.001},
  {...valid,maxDeviationWidth:valid.rangeWidth+0.01},
  {...valid,maxSigmaHeight:undefined}
 ];
 for(const candidate of invalid){
  assert.throws(
   ()=>register(candidate),
   /Повторяемость ворот не подтверждена/,
   'a repeatability summary without the supported model and conservative per-frame envelope must be rejected'
  );
 }
});


test('gate registration rejects zero final-frame width or height uncertainty',()=>{
 const measurement=camera.estimateUncertainty({
  referencePoints:rectangularReference,
  referenceWidth:4,
  referenceHeight:2,
  measuredPoints:[{x:20,y:10},{x:80,y:10},{x:80,y:40},{x:20,y:40}],
  sigmaPixels:2,
  sigmaReferenceWidth:0.002,
  sigmaReferenceHeight:0.002
 });
 const repeatability=repeatabilityFor(
  measurement.sigmaWidth,measurement.sigmaHeight,measurement.width,measurement.height
 );
 const register=value=>camera.registerGateOnMap(value,{x:12,y:0},Math.PI/2,repeatability);
 assert.throws(
  ()=>register({...measurement,sigmaWidth:0}),
  /Оценки 1σ ширины и высоты должны быть конечными и положительными/
 );
 assert.throws(
  ()=>register({...measurement,sigmaHeight:0}),
  /Оценки 1σ ширины и высоты должны быть конечными и положительными/
 );
});
