'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const provenance=require('../measurement-provenance.js');
const adapter=require('../measurement-physics-adapter.js');

function record(parameter) {
 const limits=provenance.PARAMETER_LIMITS[parameter];
 return {
  parameter,value:(limits.min+limits.max)/2,unit:'m',uncertainty:0.01,
  method:'independent dimensional survey',source:'survey record',
  evidenceRef:'evidence://'+parameter,
  coordinateFrame:'vehicle-longitudinal-centreline-v1',
  measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
  measuredBy:'operator-a',reviewedBy:'reviewer-b',
  reviewedAt:'2026-12-01T11:00:00Z'
 };
}

test('adapter maps only explicitly equivalent fields and preserves uncertainty',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record);
 const result=adapter.adaptMeasurementRecords(records);
 assert.equal(result.mappedCandidate.wheelbase,8);
 assert.equal(result.mappedCandidate.wheelbaseUncertainty,0.01);
 assert.equal(result.mappedCandidate.kingpinAxles,15.25);
 assert.equal(result.mappedCandidate.kingpinAxlesUncertainty,0.01);
 assert.equal(result.mappedCandidate.trailerAxle3TrackUncertainty,0.01);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.status,'blocked');
});

test('structurally complete registry cannot unlock clearance with uncovered physics inputs',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record);
 const result=adapter.adaptMeasurementRecords(records);
 assert.equal(result.structurallyEligible,true);
 assert.ok(result.blockers.includes('trailerKingpinToFront'));
 assert.equal(result.blockers.includes('tractorFrontTrack'),false);
 assert.ok(result.blockers.includes('tireLength'));
 assert.equal(result.blockers.includes('tractorRearTireCenterSpacing'),false); // inactive alternative is not a blocker for the selected group-width profile
 // Trailer axle center spacings are now explicitly mapped registry inputs.
 // They are not blanket blockers; an active tire-centres profile requires them.
 assert.equal(adapter.REGISTRY_TO_PHYSICS.trailerAxle3TireCenterSpacing,'trailerAxle3TireCenterSpacing');
 assert.ok(!result.blockers.includes('trailerAxle3TireCenterSpacing'));
 assert.ok(result.blockers.includes('suspensionTravel'));
 assert.ok(result.blockers.includes('cabMountVerticalTravel'));
 assert.ok(result.blockers.includes('mirrorVerticalDeflection'));
 assert.ok(result.blockers.includes('mirrorHorizontalDeflection'));
 assert.equal(result.provenanceVerified,false);
 assert.equal(result.safetyApproval,false);
});

test('missing or invalid records never produce a physics parameter object',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.slice(0,-1).map(record);
 const result=adapter.adaptMeasurementRecords(records);
 assert.equal(result.structurallyEligible,false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.status,'blocked');
});

test('adapter reports live clearance requirements from vehicle-physics.js',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record);
 const result=adapter.adaptMeasurementRecords(records);
 assert.ok(result.physicsDiagnostics.length>0);
 assert.ok(result.physicsDiagnostics.some(item=>item.message.includes('cabOffset')));
 assert.ok(result.physicsDiagnostics.some(item=>item.message.includes('зеркал')));
 assert.equal(result.physicsParameters,null);
});

test('kingpin axle-group distance maps only to its identically named physics input',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record);
 const result=adapter.adaptMeasurementRecords(records);
 assert.equal(Object.hasOwn(result.mappedCandidate,'trailerKingpinToFront'),false);
 assert.equal(result.mappedCandidate.kingpinAxles,15.25);
 assert.equal(result.mappingErrors.some(message=>message.includes('kingpinAxles')),false);
});

test('footprint uncertainty remains an explicit blocker under the physics schema name',()=>{
 assert.ok(adapter.UNSUPPORTED_CLEARANCE_INPUTS.includes('footprintUncertainty'));
 assert.equal(adapter.UNSUPPORTED_CLEARANCE_INPUTS.includes('vehicleFootprintUncertainty'),false);
 const result=adapter.adaptMeasurementRecords(provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record));
 assert.ok(result.blockers.includes('footprintUncertainty'));
 assert.equal(result.physicsParameters,null);
});

test('maps independently measured tractor tracks and body envelope with uncertainty',()=>{
 const keys=['tractorSteeringTrack','tractorFrontTrack','tractorRearTrack','tractorFrontOverhang','tractorRearOverhang','tractorBodyWidth'];
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(record);
 const result=adapter.adaptMeasurementRecords(records);
 for(const key of keys){
  assert.equal(result.mappedCandidate[key],(provenance.PARAMETER_LIMITS[key].min+provenance.PARAMETER_LIMITS[key].max)/2);
  assert.equal(result.mappedCandidate[key+'Uncertainty'],0.01);
 }
 assert.equal(result.blockers.includes('tractorSteeringTrack'),false);
 assert.equal(result.blockers.includes('tractorFrontTrack'),false);
 assert.equal(result.blockers.includes('tractorRearTrack'),false);
 assert.equal(result.blockers.includes('tractorFrontOverhang'),false);
 assert.equal(result.blockers.includes('tractorRearOverhang'),false);
 assert.equal(result.blockers.includes('tractorBodyWidth'),false);
 assert.equal(result.physicsParameters,null);
 assert.equal(result.safetyApproval,false);
});


test('maps selected tractor rear dual-wheel representation and preserves uncertainty',()=>{
 const groupKey='tractorRearTireGroupWidth';
 const group=adapter.adaptMeasurementRecords([record(groupKey)],{requiredParameters:[groupKey]});
 assert.equal(group.mappedCandidate.tractorRearTireGroupWidth,0.755);
 assert.equal(group.mappedCandidate.tractorRearTireGroupWidthUncertainty,0.01);
 const spacingKey='tractorRearTireCenterSpacing';
 const spacing=adapter.adaptMeasurementRecords([record(spacingKey),record('tireWidth')],{requiredParameters:[spacingKey,'tireWidth']});
 assert.equal(spacing.mappedCandidate.tractorRearTireCenterSpacing,0.755);
 assert.equal(spacing.mappedCandidate.tractorRearTireCenterSpacingUncertainty,0.01);
 assert.equal(spacing.mappedCandidate.tireWidth,0.45);
 assert.equal(spacing.mappedCandidate.tireWidthUncertainty,0.01);
 assert.equal(spacing.blockers.includes('tractorRearTireCenterSpacing'),false);
 assert.equal(spacing.physicsParameters,null);
 assert.equal(spacing.provenanceVerified,false);
 assert.equal(spacing.safetyApproval,false);
});
