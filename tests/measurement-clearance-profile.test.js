'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const profileApi=require('../measurement-clearance-profile.js');

function validProfile(){
 return {
  schemaVersion:profileApi.VERSION,profileId:'volvo-fh-4x2-triaxle-survey-01',
  vehicle:{tractor:'Volvo FH',tractorAxles:2,driveAxles:1,trailerAxles:3,trailerId:'trailer-survey-01'},
  units:'m',coordinateFrame:'vehicle-longitudinal-centreline-v1',
  physicsEntryPoint:'obstacleClearanceGeometryStatus',
  envelopes:{body:true,mirrors:true,wheels:true,verticalMotion:false},
  wheelRepresentations:{tractorRear:'group-width',trailerAxles:['group-width','tire-centres','group-width']}
 };
}

test('validates explicit Volvo FH 4x2 and three-axle profile metadata without unlocking physics',()=>{
 const result=profileApi.validateClearanceProfile(validProfile());
 assert.equal(result.valid,true);
 assert.equal(result.status,'descriptor-valid-measurements-not-validated');
 assert.equal(result.measurementsValidated,false);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('unknown profile versions and physics entry points fail closed',()=>{
 const profile=validProfile();
 profile.schemaVersion='truckvision-clearance-profile-v99';
 profile.physicsEntryPoint='someOtherFunction';
 const result=profileApi.validateClearanceProfile(profile);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(x=>x.includes('версия')));
 assert.ok(result.errors.some(x=>x.includes('точка входа')));
 assert.equal(result.plannerEligible,false);
});

test('each trailer axle requires its own supported wheel representation',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.trailerAxles=['group-width','guess','group-width'];
 const result=profileApi.validateClearanceProfile(profile);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(x=>x.includes('оси 2')));
});

test('unknown feature flags and hidden implicit fields are rejected',()=>{
 const profile=validProfile();
 profile.envelopes.experimental=true;
 profile.unreviewed=true;
 const result=profileApi.validateClearanceProfile(profile);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(x=>x.includes('experimental')));
 assert.ok(result.errors.some(x=>x.includes('unreviewed')));
});

test('unknown nested vehicle fields are rejected rather than silently ignored',()=>{
 const profile=validProfile();
 profile.vehicle.trailerAxleTrackAssumed=true;
 const result=profileApi.validateClearanceProfile(profile);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(x=>x.includes('vehicle: trailerAxleTrackAssumed')));
 assert.equal(result.plannerEligible,false);
});

test('mirrors and vertical motion cannot be enabled without the body envelope',()=>{
 const profile=validProfile();
 profile.envelopes.body=false;
 profile.envelopes.verticalMotion=true;
 const result=profileApi.validateClearanceProfile(profile);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(x=>x.includes('зеркал')));
 assert.ok(result.errors.some(x=>x.includes('Вертикальную')));
});

test('malformed input is rejected without throwing',()=>{
 const result=profileApi.validateClearanceProfile(null);
 assert.equal(result.valid,false);
 assert.equal(result.plannerEligible,false);
});
