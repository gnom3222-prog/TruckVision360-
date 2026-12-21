'use strict';

// Explicitly maps only registry fields with matching physics semantics.
// This module is a fail-closed audit bridge, not a calibration authority.
const provenance=require('./measurement-provenance.js');
const physics=require('./vehicle-physics.js');

const REGISTRY_TO_PHYSICS=Object.freeze({
 tractorSteeringTrack:'tractorSteeringTrack',
 tractorFrontTrack:'tractorFrontTrack',
 tractorRearTrack:'tractorRearTrack',
 tractorRearTireGroupWidth:'tractorRearTireGroupWidth',
 tractorRearTireCenterSpacing:'tractorRearTireCenterSpacing',
 tractorFrontOverhang:'tractorFrontOverhang',
 tractorRearOverhang:'tractorRearOverhang',
 tractorBodyWidth:'tractorBodyWidth',
 wheelbase:'wheelbase',
 hitchOffset:'hitchOffset',
 kingpinAxles:'kingpinAxles',
 trailerLength:'trailerLength',
 trailerWidth:'trailerWidth',
 trailerAxleSpacing12:'trailerAxleSpacing12',
 trailerAxleSpacing23:'trailerAxleSpacing23',
 trailerAxle1Track:'trailerAxle1Track',
 trailerAxle2Track:'trailerAxle2Track',
 trailerAxle3Track:'trailerAxle3Track',
 trailerAxle1TireGroupWidth:'trailerAxle1TireGroupWidth',
 trailerAxle2TireGroupWidth:'trailerAxle2TireGroupWidth',
 trailerAxle3TireGroupWidth:'trailerAxle3TireGroupWidth',
 trailerAxle1TireCenterSpacing:'trailerAxle1TireCenterSpacing',
 trailerAxle2TireCenterSpacing:'trailerAxle2TireCenterSpacing',
 trailerAxle3TireCenterSpacing:'trailerAxle3TireCenterSpacing',
 tireWidth:'tireWidth',
 cabFront:'cabFront',
 cabRear:'cabRear',
 cabWidth:'cabWidth',
 mirrorOutboard:'mirrorOutboard',
 mirrorLongitudinal:'mirrorLongitudinal',
 mirrorLength:'mirrorLength'
});

// The baseline registry defines 25 required geometry keys. A tire-centres
// profile swaps selected axle group-width keys for centre-spacing keys and
// requires tireWidth. Keep this blocker list aligned with the active physics
// clearance contract; never fill uncovered inputs from visual defaults.
const UNSUPPORTED_CLEARANCE_INPUTS=Object.freeze([
 'trailerKingpinToFront',
 'tireLength','cabOffset',
 
 'footprintUncertainty','cabMountHorizontalMotion',
 // Additional physics inputs documented by vehicle-physics.js. Some are
 // mode-dependent; they remain explicit gaps until the adapter selects and
 // validates the exact active clearance profile.
  'suspensionTravel','cabMountVerticalTravel',
 'mirrorVerticalDeflection','mirrorHorizontalDeflection'
]);

function adaptMeasurementRecords(records, options={}) {
 const required=options.requiredParameters||provenance.REQUIRED_GEOMETRY_PARAMETERS;
 const evaluated=provenance.evaluateVehicleGeometryProvenance(records,required);
 const mapped={},mappingErrors=[];
 const byName=new Map();
 if(Array.isArray(records)) for(const record of records) {
  if(record&&typeof record.parameter==='string') {
   const list=byName.get(record.parameter)||[];
   list.push(record); byName.set(record.parameter,list);
  }
 }
 for(const [registryKey,physicsKey] of Object.entries(REGISTRY_TO_PHYSICS)) {
  const matches=byName.get(registryKey)||[];
  if(matches.length!==1) continue;
  const record=matches[0];
  const checked=provenance.validateMeasurementRecord(record);
  if(!checked.valid) continue;
  mapped[physicsKey]=record.value;
  mapped[physicsKey+'Uncertainty']=record.uncertainty;
 }
 if(required.some(key=>!Object.prototype.hasOwnProperty.call(REGISTRY_TO_PHYSICS,key))) {
  mappingErrors.push('В выбранном наборе есть параметры без утверждённого соответствия физической модели.');
 }
 const blockers=[...UNSUPPORTED_CLEARANCE_INPUTS];
 const physicsDiagnostics=[];
 const candidate=Object.freeze(mapped);
 try {
  const geometry=physics.vehicleGeometryCalibrationStatus(candidate);
  const wheels=physics.wheelClearanceGeometryStatus(candidate,[]);
  const clearance=physics.obstacleClearanceGeometryStatus(candidate,[]);
  for(const item of (geometry.missingBounds||[])) {
   physicsDiagnostics.push({source:'vehicleGeometryCalibrationStatus',parameter:item.parameter,message:item.label});
  }
  for(const message of [...(wheels.errors||[]),...(clearance.errors||[])]) {
   physicsDiagnostics.push({source:'clearanceGeometryStatus',parameter:null,message});
  }
 } catch(error) {
  physicsDiagnostics.push({
   source:'vehicle-physics.js',
   parameter:null,
   message:error&&error.message?error.message:'Не удалось получить диагностику физической модели.'
  });
 }
 const structurallyEligible=evaluated.eligibleForIndependentReview===true;
 return Object.freeze({
  schemaVersion:'truckvision-measurement-physics-map-v1',
  status:'blocked',
  structurallyEligible,
  physicsParameters:null,
  mappedCandidate:Object.freeze(mapped),
  blockers:Object.freeze(blockers),
  physicsDiagnostics:Object.freeze(physicsDiagnostics.map(item=>Object.freeze(item))),
  mappingErrors:Object.freeze(mappingErrors),
  provenanceVerified:false,
  safetyApproval:false,
  reason:'Адаптер намеренно не передаёт параметры в clearance planner: реестр не покрывает все активные входы физики и не удостоверяет измерения.'
 });
}

module.exports=Object.freeze({
 REGISTRY_TO_PHYSICS,
 UNSUPPORTED_CLEARANCE_INPUTS,
 adaptMeasurementRecords
});
