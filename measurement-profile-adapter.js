'use strict';

// Orchestrates descriptor validation before provenance/physics adaptation.
// A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');

function inspectProfileCompatibility(profile) {
 const unsupportedWheelRepresentations=[];
 if(profile&&profile.wheelRepresentations&&typeof profile.wheelRepresentations==='object') {
  if(profile.wheelRepresentations.tractorRear==='tire-centres') {
   unsupportedWheelRepresentations.push('tractorRear:tire-centres');
  }
  if(Array.isArray(profile.wheelRepresentations.trailerAxles)) {
   profile.wheelRepresentations.trailerAxles.forEach((value,index)=>{
    if(value==='tire-centres') unsupportedWheelRepresentations.push('trailerAxle'+(index+1)+':tire-centres');
   });
  }
 }
 return Object.freeze({
  valid:unsupportedWheelRepresentations.length===0,
  unsupportedWheelRepresentations:Object.freeze(unsupportedWheelRepresentations),
  reason:unsupportedWheelRepresentations.length
   ?'Выбранное представление tire-centres пока не имеет полного набора provenance-параметров (межцентровое расстояние и измеренная ширина шины) в текущем реестре.'
   :'Представления колёсных групп совместимы с текущими типами записей реестра.'
 });
}

function adaptProfileMeasurementRecords(profile, records, options={}) {
 const descriptor=profileApi.validateClearanceProfile(profile);
 if(!descriptor.valid) return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  profileCompatibility:Object.freeze({valid:false,unsupportedWheelRepresentations:Object.freeze([]),reason:'Сначала исправьте профиль конфигурации.'}),
  measurementAdaptation:null,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason:'Профиль конфигурации не прошёл проверку; адаптация измерений не запускалась.'
 });
 const profileCompatibility=inspectProfileCompatibility(profile);
 const adaptation=adapterApi.adaptMeasurementRecords(records,options);
 return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  profileCompatibility,
  measurementAdaptation:adaptation,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason:!profileCompatibility.valid
   ?profileCompatibility.reason+' Планировщик остаётся заблокированным.'
   :'Описание профиля проверено, но происхождение измерений и полнота активной геометрии не подтверждены; планировщик остаётся заблокированным.'
 });
}

module.exports=Object.freeze({adaptProfileMeasurementRecords,inspectProfileCompatibility});
