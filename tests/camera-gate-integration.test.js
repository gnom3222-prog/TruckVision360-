'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const camera=require('../camera-geometry.js');
const planner=require('../articulated-planner.js');

const stableUncertainty={
 sigmaWidth:0.03,sigmaHeight:0.02,
 uncertaintyModel:'linearized-independent-coordinate-errors',
 nonlinearSensitivityModel:'axiswise-one-sigma-finite-perturbations+pairwise-joint-screen',
 nonlinearSensitivityAvailable:true,axiswiseSensitivityAvailable:true,
 nonlinearSensitivityChecks:18,nonlinearSensitivityFailure:null,nonlinearWarning:false,
 nonlinearSigmaWidth:0.03,nonlinearSigmaHeight:0.02,
 nonlinearSigmaRatioWidth:1,nonlinearSigmaRatioHeight:1,
 nonlinearMismatchWidth:0,nonlinearMismatchHeight:0,maxAxisAsymmetryRatio:0,
 jointSensitivityModel:'32-row-pairwise-independent-±1σ-plus-all-high-stress-case',
 jointSensitivityAvailable:true,jointSensitivityChecks:33,jointSensitivityFailure:null,
 jointRmsDeviationWidth:0.03,jointRmsDeviationHeight:0.02,
 jointMaxAbsDeviationWidth:0.04,jointMaxAbsDeviationHeight:0.03,
 jointMismatchWidth:0,jointMismatchHeight:0
};

function repeatabilityFor(){
 return camera.summarizeRepeatability([
  {width:4,height:2,sigmaWidth:0.03,sigmaHeight:0.02},
  {width:4,height:2,sigmaWidth:0.03,sigmaHeight:0.02},
  {width:4,height:2,sigmaWidth:0.03,sigmaHeight:0.02}
 ],{widthTolerance:0.02,heightTolerance:0.02});
}

function containsConvex(polygon,point){
 let sign=0;
 for(let index=0;index<polygon.length;index++){
  const a=polygon[index],b=polygon[(index+1)%polygon.length];
  const cross=(b.x-a.x)*(point.y-a.y)-(b.y-a.y)*(point.x-a.x);
  if(Math.abs(cross)<=1e-8)continue;
  const next=Math.sign(cross);
  if(sign&&next!==sign)return false;
  sign=next;
 }
 return true;
}

test('camera-derived width screening envelope reaches both gate-jamb obstacle envelopes',()=>{
 const points=[
  {x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}
 ];
 const registration=camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty},
  {x:12,y:-3},
  Math.PI/2,
  repeatabilityFor()
 );
 assert.equal(registration.mapRegistration,'manual-center-and-heading');
 assert.equal(registration.widthUncertaintyModel,'observed-range-plus-per-frame-2sigma-screening');
 assert.ok(Math.abs(registration.widthUncertaintyBound-0.06)<1e-9);

 const spec={
  centerX:registration.centerX,
  centerY:registration.centerY,
  clearWidth:registration.clearWidth,
  postWidth:0.25,
  depth:0.6,
  heading:registration.headingRadians,
  widthUncertainty:registration.widthUncertaintyBound,
  postWidthUncertainty:0.02,
  depthUncertainty:0.03,
  positionUncertainty:0.05,
  headingUncertaintyDeg:1
 };
 const envelope=planner.createGateObstacles(spec);
 assert.equal(envelope.length,2);
 for(const obstacle of envelope){
  assert.equal(obstacle.gateUncertainty.widthUncertainty,registration.widthUncertaintyBound);
  assert.equal(
   obstacle.gateUncertainty.conservativeJambEnvelopeWidth,
   obstacle.gateUncertainty.conservativePostWidth+registration.widthUncertaintyBound
  );
 }

 const actualJamb=(side,width,postWidth,depth,dx,dy,headingDeltaDeg)=>{
  const heading=spec.heading+headingDeltaDeg*Math.PI/180;
  const ux=Math.cos(heading),uy=Math.sin(heading),nx=-uy,ny=ux;
  const halfOffset=width/2+postWidth/2;
  const cx=spec.centerX+dx+side*halfOffset*ux;
  const cy=spec.centerY+dy+side*halfOffset*uy;
  const point=(along,across)=>({
   x:cx+along*ux+across*nx,
   y:cy+along*uy+across*ny
  });
  return [
   point(-postWidth/2,-depth/2),
   point(postWidth/2,-depth/2),
   point(postWidth/2,depth/2),
   point(-postWidth/2,depth/2)
  ];
 };

 for(const width of [
  registration.clearWidth-registration.widthUncertaintyBound,
  registration.clearWidth+registration.widthUncertaintyBound
 ]){
  for(const postWidth of [0.25-0.02,0.25+0.02]){
   for(const depth of [0.6-0.03,0.6+0.03]){
    for(const dx of [-0.05,0.05]){
     for(const dy of [-0.05,0.05]){
      for(const headingDelta of [-1,1]){
       for(const side of [-1,1]){
        const actual=actualJamb(side,width,postWidth,depth,dx,dy,headingDelta);
        const obstacle=envelope[side===-1?0:1];
        for(const vertex of actual){
         assert.ok(
          containsConvex(obstacle.polygon,vertex),
          'camera-derived width screening plus manual pose bounds must cover every tested jamb extreme'
         );
        }
       }
      }
     }
    }
   }
  }
 }

 const axis={x:Math.cos(spec.heading),y:Math.sin(spec.heading)};
 const projections=envelope.map(obstacle=>obstacle.polygon.map(point=>point.x*axis.x+point.y*axis.y));
 const remainingOpening=Math.min(...projections[1])-Math.max(...projections[0]);
 const expectedOpening=registration.clearWidth-registration.widthUncertaintyBound-
  2*envelope[0].gateUncertainty.totalInflation;
 assert.ok(Math.abs(remainingOpening-expectedOpening)<1e-8);
});


test('camera-derived height screening envelope reaches the gate lintel vertical obstacle',()=>{
 const points=[
  {x:0,y:0},{x:4,y:0},{x:4,y:2},{x:0,y:2}
 ];
 const registration=camera.registerGateOnMap(
  {width:4,height:2,points,...stableUncertainty},
  {x:12,y:-3},
  Math.PI/2,
  repeatabilityFor()
 );
 assert.ok(registration.heightUncertaintyBound>0);
 assert.ok(Math.abs(registration.heightUncertaintyBound-0.04)<1e-9);
 assert.equal(registration.clearHeight,2);

 const obstacles=planner.createGateObstacles({
  centerX:registration.centerX,
  centerY:registration.centerY,
  clearWidth:registration.clearWidth,
  postWidth:0.25,
  depth:0.6,
  heading:registration.headingRadians,
  widthUncertainty:registration.widthUncertaintyBound,
  postWidthUncertainty:0.02,
  depthUncertainty:0.03,
  positionUncertainty:0.05,
  headingUncertaintyDeg:1,
  lintel:{
   clearHeight:registration.clearHeight,
   clearHeightUncertainty:registration.heightUncertaintyBound,
   floorDatumUncertainty:0.02,
   thickness:0.25,
   thicknessUncertainty:0.01,
   span:4.6,
   spanUncertainty:0.1,
   depth:0.45,
   depthUncertainty:0.02
  }
 });
 const lintel=obstacles.find(obstacle=>obstacle.kind==='gate-lintel');
 assert.ok(lintel,'the measured lintel must be represented as a separate obstacle');
 assert.equal(lintel.zMin,registration.clearHeight);
 assert.equal(lintel.zMax,registration.clearHeight+0.25);
 assert.equal(lintel.gateUncertainty.clearHeightUncertainty,registration.heightUncertaintyBound);
 assert.ok(Math.abs(
  lintel.zUncertainty-
  (registration.heightUncertaintyBound+0.02+0.01)
 )<1e-9);
});
