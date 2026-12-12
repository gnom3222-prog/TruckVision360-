'use strict';

// Conservative composition of planar rigid transforms A->B and B->C.
// Bounds are axis-aligned absolute interval bounds in each transform's
// destination frame. This is geometry plumbing, not a safety certification.
function composeTransforms(first, firstBounds, second, secondBounds) {
 const {validateTransform}=require('./geometry-frame-transform.js');
 for (const [name,t,b] of [['first',first,firstBounds],['second',second,secondBounds]]) {
  const checked=validateTransform(t);
  if(!checked.valid) throw new TypeError(name+' transform: '+checked.errors.join('; '));
  if(!b||!Number.isFinite(b.x)||!Number.isFinite(b.y)||b.x<0||b.y<0)
   throw new TypeError(name+' translation bounds must be finite and non-negative');
 }
 if(first.toFrame!==second.fromFrame) throw new TypeError('transform frame chain does not match');
 const c=Math.cos(second.yawRad),s=Math.sin(second.yawRad);
 const rotated={x:c*first.translation.x-s*first.translation.y,y:s*first.translation.x+c*first.translation.y};
 const radius=Math.hypot(Math.abs(first.translation.x)+firstBounds.x,Math.abs(first.translation.y)+firstBounds.y);
 const angular=2*radius*Math.sin(second.yawUncertaintyRad/2);
 const transform=Object.freeze({
  schemaVersion:first.schemaVersion,fromFrame:first.fromFrame,toFrame:second.toFrame,
  unit:'m',handedness:'right',axisConvention:'x-forward-y-left',
  translation:Object.freeze({x:second.translation.x+rotated.x,y:second.translation.y+rotated.y}),
  yawRad:first.yawRad+second.yawRad,
  // Independent angular bounds add; cap at pi because larger uncertainty
  // cannot be represented usefully by this planar transform contract.
  yawUncertaintyRad:Math.min(Math.PI,first.yawUncertaintyRad+second.yawUncertaintyRad)
 });
 const bounds=Object.freeze({
  x:secondBounds.x+Math.abs(c)*firstBounds.x+Math.abs(s)*firstBounds.y+angular,
  y:secondBounds.y+Math.abs(s)*firstBounds.x+Math.abs(c)*firstBounds.y+angular
 });
 return Object.freeze({transform,translationBounds:bounds,method:'composed axis-aligned worst-case interval bound'});
}
module.exports=Object.freeze({composeTransforms});
