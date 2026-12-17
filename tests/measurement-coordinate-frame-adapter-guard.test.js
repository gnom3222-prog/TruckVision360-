'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const profileApi=require('../measurement-clearance-profile.js');
const bridge=require('../measurement-profile-adapter.js');
const provenance=require('../measurement-provenance.js');

test('coordinate-frame mismatch stops before physics adaptation and preserves diagnostics',()=>{
 const profile={
  schemaVersion:profileApi.VERSION,
  profileId:'volvo-fh-4x2-triaxle-coordinate-guard',
  vehicle:{tractor:'Volvo FH',tractorAxles:2,driveAxles:1,trailerAxles:3,trailerId:'survey-trailer'},
  units:'m',
  coordinateFrame:'vehicle-longitudinal-centreline-v1',
  physicsEntryPoint:'obstacleClearanceGeometryStatus',
  envelopes:{body:true,mirrors:true,wheels:true,verticalMotion:false},
  wheelRepresentations:{tractorRear:'group-width',trailerAxles:['group-width','group-width','group-width']}
 };
 const records=bridge.requiredProvenanceParameters(profile).map(parameter=>{
  const limits=provenance.PARAMETER_LIMITS[parameter];
  return {
   parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.01,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://'+parameter,
   coordinateFrame:'trailer-local-frame-v1',
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  };
 });
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 assert.equal(result.status,'blocked');
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.equal(result.coordinateFrameCompatibility.mismatches.length,records.length);
 assert.equal(result.geometryProvenanceAssessment.eligibleForIndependentReview,true);
 assert.equal(result.measurementAdaptation,null,'adapter must not create mappedCandidate across incompatible frames');
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('missing or duplicate coordinate records stop before physics adaptation',()=>{
 const profile={
  schemaVersion:profileApi.VERSION,
  profileId:'volvo-fh-4x2-triaxle-invalid-coordinate-record-guard',
  vehicle:{tractor:'Volvo FH',tractorAxles:2,driveAxles:1,trailerAxles:3,trailerId:'survey-trailer'},
  units:'m',
  coordinateFrame:'vehicle-longitudinal-centreline-v1',
  physicsEntryPoint:'obstacleClearanceGeometryStatus',
  envelopes:{body:true,mirrors:true,wheels:true,verticalMotion:false},
  wheelRepresentations:{tractorRear:'group-width',trailerAxles:['group-width','group-width','group-width']}
 };
 const validRecords=bridge.requiredProvenanceParameters(profile).map(parameter=>{
  const limits=provenance.PARAMETER_LIMITS[parameter];
  return {
   parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.01,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://'+parameter,
   coordinateFrame:profile.coordinateFrame,
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  };
 });
 const missingFrame=validRecords.map(record=>({...record}));
 delete missingFrame[0].coordinateFrame;
 const duplicate=validRecords.map(record=>({...record}));
 duplicate.push({...duplicate[0]});
 for(const records of [missingFrame,duplicate]) {
  const result=bridge.adaptProfileMeasurementRecords(profile,records);
  assert.equal(result.status,'blocked');
  assert.equal(result.coordinateFrameCompatibility.valid,false);
  assert.equal(result.measurementAdaptation,null);
  assert.equal(result.physicsParameters,null);
  assert.equal(result.provenanceVerified,false);
  assert.equal(result.safetyApproval,false);
  assert.equal(result.plannerEligible,false);
 }
});

test('malformed and sparse coordinate records stop before physics adaptation',()=>{
 const profile={
  schemaVersion:profileApi.VERSION,
  profileId:'volvo-fh-4x2-triaxle-malformed-coordinate-record-guard',
  vehicle:{tractor:'Volvo FH',tractorAxles:2,driveAxles:1,trailerAxles:3,trailerId:'survey-trailer'},
  units:'m',
  coordinateFrame:'vehicle-longitudinal-centreline-v1',
  physicsEntryPoint:'obstacleClearanceGeometryStatus',
  envelopes:{body:true,mirrors:true,wheels:true,verticalMotion:false},
  wheelRepresentations:{tractorRear:'group-width',trailerAxles:['group-width','group-width','group-width']}
 };
 const validRecords=bridge.requiredProvenanceParameters(profile).map(parameter=>{
  const limits=provenance.PARAMETER_LIMITS[parameter];
  return {
   parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.01,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://'+parameter,
   coordinateFrame:profile.coordinateFrame,
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  };
 });
 const malformed=validRecords.map(record=>({...record}));
 malformed[0]=null;
 const sparse=validRecords.map(record=>({...record}));
 delete sparse[0];
 for(const records of [malformed,sparse]) {
  const result=bridge.adaptProfileMeasurementRecords(profile,records);
  assert.equal(result.status,'blocked');
  assert.equal(result.coordinateFrameCompatibility.valid,false);
  assert.ok(result.coordinateFrameCompatibility.invalidRecords.length>0);
  assert.equal(result.measurementAdaptation,null);
  assert.equal(result.physicsParameters,null);
  assert.equal(result.provenanceVerified,false);
  assert.equal(result.safetyApproval,false);
  assert.equal(result.plannerEligible,false);
 }
});
