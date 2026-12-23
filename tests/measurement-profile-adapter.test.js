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
 assert.equal(result.measurementAdaptation,null,'missing required coordinate records must stop adaptation before mapping');
 assert.equal(result.coordinateFrameCompatibility.valid,false);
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
 assert.equal(result.measurementAdaptation,null,'missing selected wheel records must stop adaptation before mapping');
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('profile bridge preserves adapter diagnostics for incomplete records',()=>{
 const result=bridge.adaptProfileMeasurementRecords(validProfile(),[]);
 assert.equal(result.measurementAdaptation,null,'incomplete coordinate records must stop adaptation before mapping');
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.equal(result.coordinateFrameCompatibility.missing.length,bridge.requiredProvenanceParameters(validProfile()).length);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.plannerEligible,false);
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
 const records=required.map((parameter,index)=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
  return {
   parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.005+index*0.001,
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
 assert.equal(mapped.trailerAxle2TireCenterSpacingUncertainty,0.005+required.indexOf('trailerAxle2TireCenterSpacing')*0.001);
 assert.equal(mapped.trailerAxle3TireCenterSpacing,0.755);
 assert.equal(mapped.trailerAxle3TireCenterSpacingUncertainty,0.005+required.indexOf('trailerAxle3TireCenterSpacing')*0.001);
 assert.equal(mapped.tireWidth,0.45);
 assert.equal(mapped.tireWidthUncertainty,0.005+required.indexOf('tireWidth')*0.001);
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


test('bridge exposes structural provenance assessment without certifying or unlocking the planner',()=>{
 const provenance=require('../measurement-provenance.js');
 const profile=validProfile();
 const records=bridge.requiredProvenanceParameters(profile).map(parameter=>{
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
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 assert.equal(result.geometryProvenanceAssessment.eligibleForIndependentReview,true);
 assert.equal(result.geometryProvenanceAssessment.verified,false);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
 assert.equal(result.physicsParameters,null);

 const withUnknown=[...records,{...records[0],parameter:'unlistedDimension'}];
 const rejected=bridge.adaptProfileMeasurementRecords(profile,withUnknown);
 assert.equal(rejected.geometryProvenanceAssessment.eligibleForIndependentReview,false);
 assert.equal(rejected.geometryProvenanceAssessment.recordErrors.length,1);
 assert.equal(rejected.plannerEligible,false);
 assert.equal(rejected.physicsParameters,null);
});

test('profile bridge rejects records expressed in a different coordinate frame',()=>{
 const profile=validProfile();
 const required=bridge.requiredProvenanceParameters(profile);
 const records=required.map(parameter=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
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
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.equal(result.coordinateFrameCompatibility.expectedCoordinateFrame,profile.coordinateFrame);
 assert.equal(result.coordinateFrameCompatibility.mismatches.length,required.length);
 assert.equal(result.measurementAdaptation,null,'coordinate-frame mismatch must stop adaptation before mapping');
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});

test('profile bridge accepts matching coordinate-frame labels without certifying measurements',()=>{
 const profile=validProfile();
 const required=bridge.requiredProvenanceParameters(profile);
 const records=required.map(parameter=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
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
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 assert.equal(result.coordinateFrameCompatibility.valid,true);
 assert.equal(result.coordinateFrameCompatibility.mismatches.length,0);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});


test('profile bridge supports tractor rear group-width and tire-centres representations',()=>{
 const groupProfile=validProfile();
 groupProfile.wheelRepresentations.tractorRear='group-width';
 const groupRequired=bridge.requiredProvenanceParameters(groupProfile);
 assert.ok(groupRequired.includes('tractorRearTireGroupWidth'));
 assert.ok(!groupRequired.includes('tractorRearTireCenterSpacing'));
 const centresProfile=validProfile();
 centresProfile.wheelRepresentations.tractorRear='tire-centres';
 const centresRequired=bridge.requiredProvenanceParameters(centresProfile);
 assert.ok(!centresRequired.includes('tractorRearTireGroupWidth'));
 assert.ok(centresRequired.includes('tractorRearTireCenterSpacing'));
 assert.ok(centresRequired.includes('tireWidth'));
 const result=bridge.adaptProfileMeasurementRecords(centresProfile,[]);
 assert.equal(result.profileCompatibility.valid,true);
 assert.equal(result.measurementAdaptation,null,'missing selected tractor rear records must stop adaptation before mapping');
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.plannerEligible,false);
});

test('mixed tractor and tridem wheel representations preserve independent provenance mapping',()=>{
 const profile=validProfile();
 profile.wheelRepresentations.tractorRear='tire-centres';
 profile.wheelRepresentations.trailerAxles=['group-width','tire-centres','group-width'];
 const required=bridge.requiredProvenanceParameters(profile);
 assert.ok(required.includes('tractorRearTireCenterSpacing'));
 assert.ok(required.includes('trailerAxle2TireCenterSpacing'));
 assert.ok(required.includes('tireWidth'));
 assert.ok(!required.includes('tractorRearTireGroupWidth'));
 assert.ok(!required.includes('trailerAxle2TireGroupWidth'));
 assert.ok(required.includes('trailerAxle1TireGroupWidth'));
 assert.ok(required.includes('trailerAxle3TireGroupWidth'));
});


test('mixed tractor and tridem profile maps only selected wheel fields with independent uncertainty',()=>{
 const provenance=require('../measurement-provenance.js');
 const profile=validProfile();
 profile.wheelRepresentations.tractorRear='tire-centres';
 profile.wheelRepresentations.trailerAxles=['group-width','tire-centres','group-width'];
 const required=bridge.requiredProvenanceParameters(profile);
 const records=required.map((parameter,index)=>{
  const limits=provenance.PARAMETER_LIMITS[parameter];
  const value=(limits.min+limits.max)/2;
  return {
   parameter,value,unit:'m',uncertainty:0.005+index*0.001,
   method:'independent dimensional survey',source:'survey record',
   evidenceRef:'evidence://mixed-wheel-profile/'+parameter,
   coordinateFrame:profile.coordinateFrame,
   measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
   measuredBy:'operator-a',reviewedBy:'reviewer-b',
   reviewedAt:'2026-12-01T11:00:00Z'
  };
 });
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 const mapped=result.measurementAdaptation.mappedCandidate;
 assert.equal(mapped.tractorRearTireCenterSpacing,0.755);
 assert.equal(mapped.tractorRearTireCenterSpacingUncertainty,0.005+required.indexOf('tractorRearTireCenterSpacing')*0.001);
 assert.equal(mapped.trailerAxle1TireGroupWidth,0.755);
 assert.equal(mapped.trailerAxle1TireGroupWidthUncertainty,0.005+required.indexOf('trailerAxle1TireGroupWidth')*0.001);
 assert.equal(mapped.trailerAxle2TireCenterSpacing,0.755);
 assert.equal(mapped.trailerAxle2TireCenterSpacingUncertainty,0.005+required.indexOf('trailerAxle2TireCenterSpacing')*0.001);
 assert.equal(mapped.trailerAxle3TireGroupWidth,0.755);
 assert.equal(mapped.trailerAxle3TireGroupWidthUncertainty,0.005+required.indexOf('trailerAxle3TireGroupWidth')*0.001);
 assert.equal(mapped.tireWidth,0.45);
 assert.equal(mapped.tireWidthUncertainty,0.005+required.indexOf('tireWidth')*0.001);
 assert.equal(Object.hasOwn(mapped,'tractorRearTireGroupWidth'),false);
 assert.equal(Object.hasOwn(mapped,'trailerAxle2TireGroupWidth'),false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});


test('coordinate-frame diagnostics fail closed when required records or frame labels are missing',()=>{
 const profile=validProfile();
 const required=bridge.requiredProvenanceParameters(profile);
 const empty=bridge.evaluateProfileCoordinateFrameCompatibility(profile,[],required);
 assert.equal(empty.valid,false);
 assert.equal(empty.missing.length,required.length);
 assert.equal(empty.mismatches.length,0);

 const records=required.map(parameter=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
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
 records[0]={...records[0],coordinateFrame:''};
 const incomplete=bridge.evaluateProfileCoordinateFrameCompatibility(profile,records,required);
 assert.equal(incomplete.valid,false);
 assert.equal(incomplete.missing.length,1);
 assert.equal(incomplete.missing[0].reason,'coordinate-frame-not-declared');
});


test('coordinate-frame diagnostics reject duplicate records for a required parameter',()=>{
 const profile=validProfile();
 const required=bridge.requiredProvenanceParameters(profile);
 const records=required.map(parameter=>{
  const limits=require('../measurement-provenance.js').PARAMETER_LIMITS[parameter];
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
 records.push({...records[0],evidenceRef:'evidence://duplicate/'+records[0].parameter});
 const result=bridge.evaluateProfileCoordinateFrameCompatibility(profile,records,required);
 assert.equal(result.valid,false);
 assert.equal(result.missing.length,1);
 assert.equal(result.missing[0].parameter,records[0].parameter);
 assert.equal(result.missing[0].reason,'ambiguous-duplicate-record');
});


test('profile bridge blocks duplicate required measurements across provenance and frame gates',()=>{
 const provenance=require('../measurement-provenance.js');
 const profile=validProfile();
 const records=bridge.requiredProvenanceParameters(profile).map(parameter=>{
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
 records.push({...records[0],evidenceRef:'evidence://duplicate/'+records[0].parameter});
 const result=bridge.adaptProfileMeasurementRecords(profile,records);
 assert.equal(result.geometryProvenanceAssessment.verified,false);
 assert.ok(result.geometryProvenanceAssessment.duplicate.includes(records[0].parameter));
 assert.equal(result.coordinateFrameCompatibility.valid,false);
 assert.ok(result.coordinateFrameCompatibility.missing.some(item=>item.parameter===records[0].parameter&&item.reason==='ambiguous-duplicate-record'));
 assert.equal(result.measurementAdaptation,null,'duplicate required records must stop adaptation before mapping');
 assert.equal(result.physicsParameters,null);
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.plannerEligible,false);
});
