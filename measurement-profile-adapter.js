'use strict';

// Orchestrates descriptor validation before provenance/physics adaptation.
// A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');

function adaptProfileMeasurementRecords(profile, records, options={}) {
 const descriptor=profileApi.validateClearanceProfile(profile);
 if(!descriptor.valid) return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  measurementAdaptation:null,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason:'Профиль конфигурации не прошёл проверку; адаптация измерений не запускалась.'
 });
 const adaptation=adapterApi.adaptMeasurementRecords(records,options);
 return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  measurementAdaptation:adaptation,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason:'Описание профиля проверено, но происхождение измерений и полнота активной геометрии не подтверждены; планировщик остаётся заблокированным.'
 });
}

module.exports=Object.freeze({adaptProfileMeasurementRecords});
