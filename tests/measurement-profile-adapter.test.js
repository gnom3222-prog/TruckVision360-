'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const profileApi=require('../measurement-clearance-profile.js');
const bridge=require('../measurement-profile-adapter.js');

function validProfile(){
 return {
  schemaVersion:profileApi.VERSION,profileId:'volvo-fh-4x2-triaxle-survey-01',
  vehicle:{tractor:'Volvo FH',tractorAxles:2,driveAxles:1,trailerAxles:3,trailerId:'trailer-survey-01'},
  units:'m',coordinateFrame:'vehicle-longitudinal-centreline-v1',
  physicsEntryPoint:'obstacleClearanceGeometryStatus',
  envelopes:{body:true,mirrors:true,wheels:true,verticalMotion:false},
  wheelRepresentations:{tractorRear:'group-width',trailerAxles:['group-width','group-width','group-width']}
 };
}

test('invalid descriptor blocks measurement adaptation before physics mapping',()=>{
 const profile=validProfile();
 profile.vehicle.trailerAxles=2;
 const result=bridge.adaptProfileMeasurementRecords(profile,[]);
 assert.equal(result.status,'blocked');
 assert.equal(result.descriptor.valid,false);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.plannerEligible,false);
});

test('valid descriptor permits diagnostics but never unlocks physics or planner',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),[]);
 assert.equal(result.descriptor.valid,true);
 assert.equal(result.profileCompatibility.valid,true);
 assert.equal(result.profileCompatibility.coordinateFrameCompatibility.valid,true);
 assert.equal(result.profileCompatibility.coordinateFrameCompatibility.expectedCoordinateFrame,'vehicle-longitudinal-centreline-v1');
 assert.deepEqual(result.profileCompatibility.coordinateFrameCompatibility.mismatches,[]);
 assert.equal(result.measurementAdaptation.status,'blocked');
 assert.equal(result.measurementAdaptation.provenanceVerified,false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('tire-centres profile selects independent provenance fields but remains planner-blocked',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles[1]='tire-centres';
 const result=bridge.adaptProfileMeasurementRecords(profile,[]);
 const required=bridge.requiredProvenanceParameters(profile);
 assert.equal(result.descriptor.valid,true);
 assert.equal(result.profileCompatibility.valid,true);
 assert.ok(required.includes('trailerAxle2TireCenterSpacing'));
 assert.ok(required.includes('tireWidth'));
 assert.ok(!required.includes('trailerAxle2TireGroupWidth'));
 assert.equal(result.measurementAdaptation.status,'blocked');
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('profile bridge preserves adapter diagnostics for incomplete records',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),[]);
 assert.ok(result.measurementAdaptation.blockers.length>0);
 assert.ok(result.measurementAdaptation.physicsDiagnostics.length>0, 'empty measurements must produce at least one physical-geometry diagnostic');
 assert.match(result.reason,/планировщик остаётся заблокированным/);
});

test('mixed trailer wheel representations require per-axle fields independently',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles=['group-width','tire-centres','tire-centres'];
 const required=bridge.requiredProvenanceParameters(profile);
 assert.ok(required.includes('trailerAxle1TireGroupWidth'));
 assert.ok(!required.includes('trailerAxle2TireGroupWidth'));
 assert.ok(!required.includes('trailerAxle3TireGroupWidth'));
 assert.ok(required.includes('trailerAxle2TireCenterSpacing'));
 assert.ok(required.includes('trailerAxle3TireCenterSpacing'));
 assert.equal(required.filter(key=>key==='tireWidth').length,1);
});

test('mixed profile maps only selected tire-centres measurements with their uncertainty',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles=['group-width','tire-centres','tire-centres'];
 const required=bridge.requiredProvenanceParameters(profile);
 const records=required.map(parameter=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
  return {
   parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.01,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://'+parameter,
   coordinateFrame:'vehicle-longitudinal-centreline-v1',
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  };
 });
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 const mapped=result.measurementAdaptation.mappedCandidate;
 assert.equal(mapped.trailerAxle2TireCenterSpacing,0.755);
 assert.equal(mapped.trailerAxle2TireCenterSpacingUncertainty,0.01);
 assert.equal(mapped.trailerAxle3TireCenterSpacing,0.755);
 assert.equal(mapped.trailerAxle3TireCenterSpacingUncertainty,0.01);
 assert.equal(mapped.tireWidth,0.45);
 assert.equal(mapped.tireWidthUncertainty,0.01);
 assert.equal(Object.hasOwn(mapped,'trailerAxle2TireGroupWidth'),false);
 assert.equal(Object.hasOwn(mapped,'trailerAxle3TireGroupWidth'),false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('unknown trailer wheel representation is rejected by descriptor before provenance adaptation',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles=['group-width','tyre-centres','group-width'];
 const result=bridge.adaptProfileMeasurementRecords(profile,[]);
 // The descriptor schema is the first gate and rejects unknown enum values.
 // Compatibility diagnostics are intentionally not run for invalid descriptors.
 assert.equal(result.descriptor.valid,false);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});


test('profile bridge rejects malformed records before coordinate-frame adaptation',()=>{
 const profile=validProfile();
 const result=bridge.adaptProfileMeasurementRecords(profile,[null,42]);
 const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
 assert.equal(result.status,'blocked');
 assert.equal(compatibility.valid,false);
 assert.equal(compatibility.mismatches.length,2);
 assert.deepEqual(compatibility.mismatches.map(item=>item.index),[0,1]);
 assert.ok(compatibility.mismatches.every(item=>item.actualCoordinateFrame===null));
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('profile bridge blocks records whose coordinate frame differs from the selected profile',()=>{
 const profile=validProfile();
 const records=[{
  parameter:'wheelbase',value:6,unit:'m',uncertainty:0.01,
  method:'independent dimensional survey',source:'survey record',
  evidenceRef:'evidence://wheelbase',
  coordinateFrame:'trailer-longitudinal-centreline-v1',
  measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
  measuredBy:'operator-a',reviewedBy:'reviewer-b',
  reviewedAt:'2026-12-01T11:00:00Z'
 }];
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 assert.equal(result.status,'blocked');
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.profileCompatibility.coordinateFrameCompatibility.valid,false);
 assert.equal(result.profileCompatibility.coordinateFrameCompatibility.mismatches.length,1);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
 assert.match(result.reason,/система координат/i);
});


test('profile bridge rejects non-array measurement records before adaptation',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),{parameter:'wheelbase'});
 const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
 assert.equal(result.status,'blocked');
 assert.equal(compatibility.valid,false);
 assert.equal(result.profileCompatibility.valid,false);
 assert.match(compatibility.reason,/массив/i);
 assert.equal(compatibility.expectedCoordinateFrame,'vehicle-longitudinal-centreline-v1');
 assert.deepEqual(compatibility.mismatches,[]);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
 assert.match(result.reason,/массив/i);
});

test('profile bridge rejects array-shaped measurement records before adaptation',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),[[]]);
 const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
 assert.equal(result.status,'blocked');
 assert.equal(compatibility.valid,false);
 assert.equal(compatibility.mismatches.length,1);
 assert.equal(compatibility.mismatches[0].index,0);
 assert.equal(compatibility.mismatches[0].actualCoordinateFrame,null);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});


test('profile bridge rejects blank coordinate-frame metadata before adaptation',()=>{
 const profile=validProfile();
 const records=[{
  parameter:'wheelbase',value:6,unit:'m',uncertainty:0.01,
  method:'independent dimensional survey',source:'survey record',
  evidenceRef:'evidence://wheelbase',
  coordinateFrame:'   ',
  measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
  measuredBy:'operator-a',reviewedBy:'reviewer-b',
  reviewedAt:'2026-12-01T11:00:00Z'
 }];
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
 assert.equal(result.status,'blocked');
 assert.equal(compatibility.valid,false);
 assert.equal(compatibility.mismatches.length,1);
 assert.equal(compatibility.mismatches[0].actualCoordinateFrame,null);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});


test('profile bridge rejects non-string coordinate-frame metadata before adaptation',()=>{
 for(const coordinateFrame of [null,42,{},['vehicle-longitudinal-centreline-v1']]){
  const records=[{
   parameter:'wheelbase',value:6,unit:'m',uncertainty:0.01,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://wheelbase',
   coordinateFrame,
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  }];
  const result=bridge.adaptProfileMeasurementRecords(validProfile(),records);
  const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
  assert.equal(result.status,'blocked');
  assert.equal(compatibility.valid,false);
  assert.equal(compatibility.mismatches.length,1);
  assert.equal(compatibility.mismatches[0].actualCoordinateFrame,null);
  assert.equal(result.measurementAdaptation,null);
  assert.equal(result.physicsParameters,null);
  assert.equal(result.provenanceVerified,false);
  assert.equal(result.safetyApproval,false);
  assert.equal(result.plannerEligible,false);
 }
});


test('profile bridge rejects sparse measurement record arrays before adaptation',()=>{
 const records=new Array(1);
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),records);
 const compatibility=result.profileCompatibility.coordinateFrameCompatibility;
 assert.equal(result.status,'blocked');
 assert.equal(compatibility.valid,false);
 assert.equal(compatibility.mismatches.length,1);
 assert.equal(compatibility.mismatches[0].index,0);
 assert.equal(compatibility.mismatches[0].actualCoordinateFrame,null);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});
