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
 assert.equal(result.measurementAdaptation.status,'blocked');
 assert.equal(result.measurementAdaptation.provenanceVerified,false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('tire-centres profile is explicitly blocked before provenance adaptation',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles[1]='tire-centres';
 const result=bridge.adaptProfileMeasurementRecords(profile,[]);
 assert.equal(result.descriptor.valid,true);
 assert.equal(result.profileCompatibility.valid,false);
 assert.deepEqual(result.profileCompatibility.unsupportedWheelRepresentations,['trailerAxle2:tire-centres']);
 assert.match(result.profileCompatibility.reason,/межцентровое расстояние/);
 assert.equal(result.measurementAdaptation,null);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.plannerEligible,false);
 assert.match(result.reason,/Адаптация измерений не запускалась/);
});

test('profile bridge preserves adapter diagnostics for incomplete records',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),[]);
 assert.ok(result.measurementAdaptation.blockers.length>0);
 assert.ok(result.measurementAdaptation.physicsDiagnostics.length>0, 'empty measurements must produce at least one physical-geometry diagnostic');
 assert.match(result.reason,/планировщик остаётся заблокированным/);
});
