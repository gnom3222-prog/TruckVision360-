'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const provenance=require('../measurement-provenance.js');

function record(parameter,overrides={}){
 const limits=provenance.PARAMETER_LIMITS[parameter];
 const defaultValue=limits?(limits.min+limits.max)/2:3.8;
 return {
  parameter,value:defaultValue,unit:'m',uncertainty:0.01,method:'steel tape',
  source:'workshop measurement',evidenceRef:'evidence://measurement/1',
  coordinateFrame:'vehicle-longitudinal-centreline-v1',
  measuredAt:'2026-12-01T10:00:00Z',status:'verified-input',
  measuredBy:'operator-a',reviewedBy:'reviewer-b',
  reviewedAt:'2026-12-01T11:00:00Z',...overrides
 };
}

test('accepts a traceable independently reviewed length record',()=>{
 const result=provenance.validateMeasurementRecord(record('wheelbase'));
 assert.deepEqual(result,{valid:true,errors:[]});
});

test('rejects critical geometry values outside declared engineering bounds',()=>{
 const invalid=[
  ['wheelbase',0.5],['trailerWidth',5.5],['trailerAxleSpacing12',0],
  ['trailerAxle2Track',4.8],['trailerAxle3TireGroupWidth',0]
 ];
 for(const [parameter,value] of invalid){
  const result=provenance.validateMeasurementRecord(record(parameter,{value}));
  assert.equal(result.valid,false,parameter);
  assert.ok(result.errors.some(error=>error.startsWith('value:')),parameter);
 }
});

test('requires a strictly positive bounded mirror projection for clearance',()=>{
 const zero=provenance.validateMeasurementRecord(record('mirrorOutboard',{value:0,uncertainty:0.01}));
 const touchesZero=provenance.validateMeasurementRecord(record('mirrorOutboard',{value:0.01,uncertainty:0.01}));
 const positive=provenance.validateMeasurementRecord(record('mirrorOutboard',{value:0.02,uncertainty:0.01}));
 assert.equal(zero.valid,false);
 assert.ok(zero.errors.some(error=>error.startsWith('value:')));
 assert.equal(touchesZero.valid,false);
 assert.ok(touchesZero.errors.some(error=>error.startsWith('uncertainty:')));
 assert.equal(positive.valid,true);
});

test('rejects zero, negative and non-finite uncertainty',()=>{
 for(const uncertainty of [0,-0.01,NaN,Infinity]){
  assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{uncertainty})).valid,false);
 }
});

test('rejects operator-only or camera-estimated records as verified input',()=>{
 for(const status of ['operator-bounded-not-verified','camera-estimated-not-verified','measured-awaiting-review']){
  assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{status})).valid,false);
 }
});

test('requires a distinct independent reviewer and review timestamp',()=>{
 assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{reviewedBy:'operator-a'})).valid,false);
 assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{reviewedAt:'2026-11-30T09:00:00Z'})).valid,false);
});

test('requires explicit units, method, source, evidence and coordinate frame',()=>{
 const result=provenance.validateMeasurementRecord(record('wheelbase',{
  unit:'cm',method:'',source:'',evidenceRef:'',coordinateFrame:''
 }));
 assert.equal(result.valid,false);
 assert.ok(result.errors.length>=5);
});

test('full geometry provenance stays false when any critical parameter is missing',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.slice(0,-1).map(name=>record(name));
 const result=provenance.evaluateVehicleGeometryProvenance(records);
 assert.equal(result.verified,false);
 assert.deepEqual(result.missing,['mirrorLength']);
});

test('full geometry provenance rejects duplicates and invalid critical records',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(name=>record(name));
 records.push(record('wheelbase'));
 records.find(item=>item.parameter==='trailerAxle2Track').uncertainty=0;
 const result=provenance.evaluateVehicleGeometryProvenance(records);
 assert.equal(result.verified,false);
 assert.deepEqual(result.duplicate,['wheelbase']);
 assert.equal(result.invalid[0].parameter,'trailerAxle2Track');
});

test('complete metadata set is structurally eligible but never self-certifies provenance',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(name=>record(name,{evidenceRef:'evidence://measurement/'+name}));
 const result=provenance.evaluateVehicleGeometryProvenance(records);
 assert.equal(result.eligibleForIndependentReview,true);
 assert.equal(result.verified,false);
 assert.equal(result.safetyApproval,false);
 assert.equal(result.acceptedCount,provenance.REQUIRED_GEOMETRY_PARAMETERS.length);
 assert.match(result.reason,/подлинность доказательств/);
});

test('rejects malformed or impossible ISO timestamps',()=>{
 for(const measuredAt of ['2026-02-30T10:00:00Z','2026-13-01T10:00:00Z','2026-12-01T25:00:00Z','2026-12-01T10:00:00','2026-12-01']){
  assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{measuredAt})).valid,false,measuredAt);
 }
});

test('rejects empty, blank and duplicate required parameter schemas',()=>{
 const records=[record('wheelbase')];
 for(const required of [[],['wheelbase','wheelbase'],['wheelbase','  ']]){
  const result=provenance.evaluateVehicleGeometryProvenance(records,required);
  assert.equal(result.verified,false);
  assert.match(result.reason,/уникальных имён/);
 }
});

test('rejects unknown geometry parameters without declared engineering bounds',()=>{
 const unknown=record('unlistedDimension');
 const result=provenance.validateMeasurementRecord(unknown);
 assert.equal(result.valid,false);
 assert.ok(result.errors.some(error=>error.startsWith('parameter: неизвестный')));
 const schema=provenance.evaluateVehicleGeometryProvenance([unknown],['unlistedDimension']);
 assert.equal(schema.verified,false);
 assert.match(schema.reason,/уникальных имён/);
});

test('registry required dimensions stay aligned with vehicle physics parameter bounds',()=>{
 const physics=require('../vehicle-physics.js');
 for(const parameter of provenance.REQUIRED_GEOMETRY_PARAMETERS){
  const registryBounds=provenance.PARAMETER_LIMITS[parameter];
  const physicsBounds=physics.VEHICLE_PARAMETER_LIMITS[parameter];
  assert.ok(physicsBounds,parameter+' must exist in the vehicle physics schema');
  assert.ok(registryBounds.min>=physicsBounds.min,parameter+' registry minimum must stay inside physics bounds');
  assert.ok(registryBounds.max<=physicsBounds.max,parameter+' registry maximum must stay inside physics bounds');
 }
 assert.notEqual('kingpinAxles','trailerKingpinToFront');
 assert.equal(provenance.REQUIRED_GEOMETRY_PARAMETERS.includes('trailerKingpinToFront'),false);
});

test('validates independent dual-tire centre spacing and single-tire width records against physics bounds',()=>{
 const physics=require('../vehicle-physics.js');
 for(const parameter of ['trailerAxle1TireCenterSpacing','trailerAxle2TireCenterSpacing','trailerAxle3TireCenterSpacing','tireWidth']){
  const registryBounds=provenance.PARAMETER_LIMITS[parameter];
  const physicsBounds=physics.VEHICLE_PARAMETER_LIMITS[parameter];
  assert.ok(physicsBounds,parameter+' must exist in the vehicle physics schema');
  assert.ok(registryBounds.min>=physicsBounds.min,parameter+' registry minimum must stay inside physics bounds');
  assert.ok(registryBounds.max<=physicsBounds.max,parameter+' registry maximum must stay inside physics bounds');
  assert.equal(provenance.validateMeasurementRecord(record(parameter)).valid,true,parameter);
 }
});

test('rejects uncertainty intervals that cross declared parameter limits',()=>{
 const limits=provenance.PARAMETER_LIMITS.wheelbase;
 const below=provenance.validateMeasurementRecord(record('wheelbase',{value:limits.min+0.01,uncertainty:0.02}));
 const above=provenance.validateMeasurementRecord(record('wheelbase',{value:limits.max-0.01,uncertainty:0.02}));
 const contained=provenance.validateMeasurementRecord(record('wheelbase',{value:limits.min+0.02,uncertainty:0.02}));
 assert.equal(below.valid,false);
 assert.equal(above.valid,false);
 assert.ok(below.errors.some(error=>error.startsWith('uncertainty:')));
 assert.ok(above.errors.some(error=>error.startsWith('uncertainty:')));
 assert.equal(contained.valid,true);
});

test('blocks a complete geometry set when required records use mixed coordinate frames',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(name=>record(name,{evidenceRef:'evidence://measurement/'+name}));
 records.find(item=>item.parameter==='trailerWidth').coordinateFrame='trailer-local-frame-v1';
 const result=provenance.evaluateVehicleGeometryProvenance(records);
 assert.equal(result.eligibleForIndependentReview,false);
 assert.equal(result.verified,false);
 assert.deepEqual(result.frameMismatches,[{
  parameter:'trailerWidth',
  coordinateFrame:'trailer-local-frame-v1',
  expectedCoordinateFrame:'vehicle-longitudinal-centreline-v1'
 }]);
 assert.match(result.reason,/разных системах координат/);
});

test('accepts a complete geometry set only when required records share one coordinate frame',()=>{
 const records=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(name=>record(name,{evidenceRef:'evidence://measurement/'+name}));
 const result=provenance.evaluateVehicleGeometryProvenance(records);
 assert.equal(result.frameMismatches.length,0);
 assert.equal(result.eligibleForIndependentReview,true);
 assert.equal(result.verified,false);
});

test('rejects timezone offsets beyond the ISO 8601 maximum',()=>{
 for(const measuredAt of ['2026-12-01T10:00:00+14:01','2026-12-01T10:00:00+15:00','2026-12-01T10:00:00-14:30']){
  assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{measuredAt})).valid,false,measuredAt);
 }
});
test('derives independent provenance requirements for mixed trailer axle wheel representations',()=>{
 const group=provenance.requiredGeometryParametersForProfile({trailerAxles:['group-width','group-width','group-width']});
 assert.equal(group.valid,true);
 for(const key of ['trailerAxle1TireGroupWidth','trailerAxle2TireGroupWidth','trailerAxle3TireGroupWidth'])assert.ok(group.requiredParameters.includes(key));
 assert.equal(group.requiredParameters.includes('tireWidth'),false);
 const mixed=provenance.requiredGeometryParametersForProfile({trailerAxles:['group-width','tire-centres','tire-centres']});
 assert.equal(mixed.valid,true);
 assert.ok(mixed.requiredParameters.includes('trailerAxle1TireGroupWidth'));
 assert.ok(!mixed.requiredParameters.includes('trailerAxle2TireGroupWidth'));
 assert.ok(!mixed.requiredParameters.includes('trailerAxle3TireGroupWidth'));
 assert.ok(mixed.requiredParameters.includes('trailerAxle2TireCenterSpacing'));
 assert.ok(mixed.requiredParameters.includes('trailerAxle3TireCenterSpacing'));
 assert.equal(mixed.requiredParameters.filter(key=>key==='tireWidth').length,1);
});
test('rejects invalid per-axle wheel representation schemas without partial requirements',()=>{
 for(const profile of [null,{}, {trailerAxles:['group-width','unknown','tire-centres']},{trailerAxles:['group-width','tire-centres']}]) {
  const result=provenance.requiredGeometryParametersForProfile(profile);
  assert.equal(result.valid,false);
  assert.deepEqual(result.requiredParameters,[]);
 }
});

test('accepts the maximum ISO 8601 timezone offset',()=>{
 assert.equal(provenance.validateMeasurementRecord(record('wheelbase',{measuredAt:'2026-12-01T10:00:00+14:00'})).valid,true);
});


test('rejects malformed, sparse and unknown extra records in an otherwise complete geometry set',()=>{
 const complete=provenance.REQUIRED_GEOMETRY_PARAMETERS.map(name=>record(name,{evidenceRef:'evidence://measurement/'+name}));
 const unknown=provenance.evaluateVehicleGeometryProvenance([...complete,record('unlistedDimension')]);
 assert.equal(unknown.eligibleForIndependentReview,false);
 assert.equal(unknown.recordErrors.length,1);
 assert.equal(unknown.recordErrors[0].index,complete.length);
 assert.ok(unknown.recordErrors[0].errors.some(error=>error.startsWith('parameter: неизвестный')));

 const malformed=provenance.evaluateVehicleGeometryProvenance([...complete,{value:1,unit:'m'}]);
 assert.equal(malformed.eligibleForIndependentReview,false);
 assert.equal(malformed.recordErrors.length,1);
 assert.equal(malformed.recordErrors[0].index,complete.length);
 assert.ok(malformed.recordErrors[0].errors.some(error=>error.startsWith('parameter:')));

 const sparse=complete.slice();
 sparse.push();
 sparse.length+=1;
 const sparseResult=provenance.evaluateVehicleGeometryProvenance(sparse);
 assert.equal(sparseResult.eligibleForIndependentReview,false);
 assert.equal(sparseResult.recordErrors.length,1);
 assert.equal(sparseResult.recordErrors[0].index,complete.length);
});


test('derives tractor rear dual-wheel provenance from the selected representation',()=>{
 const group=provenance.requiredGeometryParametersForProfile({tractorRear:'group-width',trailerAxles:['group-width','group-width','group-width']});
 assert.equal(group.valid,true);
 assert.ok(group.requiredParameters.includes('tractorRearTireGroupWidth'));
 assert.ok(!group.requiredParameters.includes('tractorRearTireCenterSpacing'));
 const centres=provenance.requiredGeometryParametersForProfile({tractorRear:'tire-centres',trailerAxles:['group-width','group-width','group-width']});
 assert.equal(centres.valid,true);
 assert.ok(!centres.requiredParameters.includes('tractorRearTireGroupWidth'));
 assert.ok(centres.requiredParameters.includes('tractorRearTireCenterSpacing'));
 assert.ok(centres.requiredParameters.includes('tireWidth'));
});

test('rejects unknown tractor rear wheel representation without partial requirements',()=>{
 const result=provenance.requiredGeometryParametersForProfile({tractorRear:'unknown',trailerAxles:['group-width','group-width','group-width']});
 assert.equal(result.valid,false);
 assert.deepEqual(result.requiredParameters,[]);
});

test('validates tractor rear dual-wheel measurements against physical parameter bounds',()=>{
 const physics=require('../vehicle-physics.js');
 for(const parameter of ['tractorRearTireGroupWidth','tractorRearTireCenterSpacing']){
  const registryBounds=provenance.PARAMETER_LIMITS[parameter];
  const physicsBounds=physics.VEHICLE_PARAMETER_LIMITS[parameter];
  assert.ok(physicsBounds,parameter+' must exist in the vehicle physics schema');
  assert.ok(registryBounds.min>=physicsBounds.min,parameter+' registry minimum must stay inside physics bounds');
  assert.ok(registryBounds.max<=physicsBounds.max,parameter+' registry maximum must stay inside physics bounds');
  assert.equal(provenance.validateMeasurementRecord(record(parameter)).valid,true,parameter);
 }
});
