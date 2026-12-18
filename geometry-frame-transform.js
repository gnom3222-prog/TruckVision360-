'use strict';

// Planar rigid transform contract for vehicle/trailer-local geometry.
// Coordinates use metres, right-handed frames, +X forward and +Y left.
// This is geometry plumbing only; it does not certify measurements or safety.

function validateTransform(transform) {
 const errors=[];
 if(!transform||typeof transform!=='object'||Array.isArray(transform)) return {valid:false,errors:['transform must be an object']};
 if(transform.schemaVersion!=='truckvision-planar-frame-transform-v1') errors.push('unsupported schemaVersion');
 if(typeof transform.fromFrame!=='string'||!transform.fromFrame.trim()) errors.push('fromFrame is required');
 if(typeof transform.toFrame!=='string'||!transform.toFrame.trim()) errors.push('toFrame is required');
 if(transform.fromFrame===transform.toFrame) errors.push('fromFrame and toFrame must differ');
 if(transform.unit!=='m') errors.push('unit must be m');
 if(transform.handedness!=='right') errors.push('handedness must be right');
 if(transform.axisConvention!=='x-forward-y-left') errors.push('axisConvention must be x-forward-y-left');
 const t=transform.translation;
 if(!t||!Number.isFinite(t.x)||!Number.isFinite(t.y)) errors.push('translation x/y must be finite metres');
 if(!Number.isFinite(transform.yawRad)) errors.push('yawRad must be finite radians');
 if(!Number.isFinite(transform.yawUncertaintyRad)||transform.yawUncertaintyRad<0||transform.yawUncertaintyRad>Math.PI) errors.push('yawUncertaintyRad must be finite radians in [0, pi]');
 return {valid:errors.length===0,errors};
}

function transformPoint(point, transform) {
 const checked=validateTransform(transform);
 if(!checked.valid) throw new TypeError(checked.errors.join('; '));
 if(!point||!Number.isFinite(point.x)||!Number.isFinite(point.y)) throw new TypeError('point x/y must be finite');
 const c=Math.cos(transform.yawRad),s=Math.sin(transform.yawRad);
 return Object.freeze({
  x:transform.translation.x+c*point.x-s*point.y,
  y:transform.translation.y+s*point.x+c*point.y
 });
}

// Returns the nominal inverse rigid transform. The same angular uncertainty
// is retained; callers must separately propagate translation uncertainty using
// the inverse rotation before calling transformPointBounds.
function invertTransform(transform) {
 const checked=validateTransform(transform);
 if(!checked.valid) throw new TypeError(checked.errors.join('; '));
 const c=Math.cos(transform.yawRad),s=Math.sin(transform.yawRad);
 return Object.freeze({
  schemaVersion:transform.schemaVersion,
  fromFrame:transform.toFrame,
  toFrame:transform.fromFrame,
  unit:transform.unit,
  handedness:transform.handedness,
  axisConvention:transform.axisConvention,
  translation:Object.freeze({
   x:-c*transform.translation.x-s*transform.translation.y,
   y:s*transform.translation.x-c*transform.translation.y
  }),
  yawRad:-transform.yawRad,
  yawUncertaintyRad:transform.yawUncertaintyRad
 });
}

// Propagates an axis-aligned absolute error bound through rotation.
// Translation uncertainty is deliberately not assumed to be zero: caller must
// provide a non-negative bound for each translation component.
// Converts translation uncertainty into the inverse frame. The inverse
// translation is -R^-1 t, so its interval must be rotated as well. Yaw
// uncertainty also moves the inverse origin; include that displacement bound.
function invertTransformBounds(transform, translationBounds) {
 const checked=validateTransform(transform);
 if(!checked.valid) throw new TypeError(checked.errors.join('; '));
 if(!translationBounds||!Number.isFinite(translationBounds.x)||!Number.isFinite(translationBounds.y)||translationBounds.x<0||translationBounds.y<0) throw new TypeError('translation bounds x/y must be finite and non-negative');
 const c=Math.abs(Math.cos(transform.yawRad)),s=Math.abs(Math.sin(transform.yawRad));
 const angularBound=2*Math.hypot(Math.abs(transform.translation.x)+translationBounds.x,Math.abs(transform.translation.y)+translationBounds.y)*Math.sin(transform.yawUncertaintyRad/2);
 return Object.freeze({
  transform:invertTransform(transform),
  translationBounds:Object.freeze({
   x:c*translationBounds.x+s*translationBounds.y+angularBound,
   y:s*translationBounds.x+c*translationBounds.y+angularBound
  }),
  method:'inverse-frame axis-aligned worst-case interval propagation'
 });
}

function transformPointBounds(point, bounds, transform, translationBounds) {
 const checked=validateTransform(transform);
 if(!checked.valid) throw new TypeError(checked.errors.join('; '));
 if(!point||!Number.isFinite(point.x)||!Number.isFinite(point.y)) throw new TypeError('point x/y must be finite');
 if(!bounds||!Number.isFinite(bounds.x)||!Number.isFinite(bounds.y)||bounds.x<0||bounds.y<0) throw new TypeError('point bounds x/y must be finite and non-negative');
 if(!translationBounds||!Number.isFinite(translationBounds.x)||!Number.isFinite(translationBounds.y)||translationBounds.x<0||translationBounds.y<0) throw new TypeError('translation bounds x/y must be finite and non-negative');
 const c=Math.abs(Math.cos(transform.yawRad)),s=Math.abs(Math.sin(transform.yawRad));
 const radius=Math.hypot(Math.abs(point.x)+bounds.x,Math.abs(point.y)+bounds.y);
 const angularBound=2*radius*Math.sin(transform.yawUncertaintyRad/2);
 return Object.freeze({
  point:transformPoint(point,transform),
  bounds:Object.freeze({
   x:c*bounds.x+s*bounds.y+translationBounds.x+angularBound,
   y:s*bounds.x+c*bounds.y+translationBounds.y+angularBound
  }),
  method:'axis-aligned worst-case interval propagation'
 });
}

module.exports=Object.freeze({validateTransform,transformPoint,invertTransform,invertTransformBounds,transformPointBounds});
