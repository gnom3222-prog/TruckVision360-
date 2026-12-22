'use strict';

// Orchestrates descriptor validation before provenance/physics adaptation.
// A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');
const provenanceApi=require('./measurement-provenance.js');

function requiredProvenanceParameters(profile) {
 const result=provenanceApi.requiredGeometryParametersForProfile({
  tractorRear:profile&&profile.wheelRepresentations&&profile.wheelRepresentations.tractorRear,
  trailerAxles:profile&&profile.wheelRepresentations&&profile.wheelRepresentations.trailerAxles
 });
 return result.valid?[...result.requiredParameters]:[];
}

function inspectProfileCompatibility(profile) {
 const unsupportedWheelRepresentations=[];
 if(profile&&profile.wheelRepresentations&&typeof profile.wheelRepresentations==='object') {
  if(!Array.isArray(profile.wheelRepresentations.trailerAxles)||profile.wheelRepresentations.trailerAxles.length!==3) {
   unsupportedWheelRepresentations.push('trailerAxles:expected-three-representations');
  } else {
   profile.wheelRepresentations.trailerAxles.forEach((representation,index)=>{
    if(representation!=='group-width'&&representation!=='tire-centres') {
     unsupportedWheelRepresentations.push('trailerAxle'+(index+1)+':unsupported-representation');
    }
   });
  } }
 return Object.freeze({
  valid:unsupportedWheelRepresentations.length===0,
  unsupportedWheelRepresentations:Object.freeze(unsupportedWheelRepresentations),
  reason:unsupportedWheelRepresentations.length
   ?'Выбранное представление колёс несовместимо с текущей схемой профиля.'
   :'Представления колёсных групп совместимы с текущими типами записей реестра.'
 });
}

function blockedResult(descriptor,profileCompatibility,measurementAdaptation,reason,geometryProvenanceAssessment=null,coordinateFrameCompatibility=null) {
 return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  profileCompatibility,
  measurementAdaptation,
  geometryProvenanceAssessment,
  coordinateFrameCompatibility,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason
 });
}

function evaluateProfileCoordinateFrameCompatibility(profile,records,requiredParameters) {
 const expected=profile.coordinateFrame.trim();
 const mismatches=[];
 const missing=[];
 for(const parameter of requiredParameters) {
  const matches=Array.isArray(records)
   ?records.filter(record=>record&&typeof record==='object'&&!Array.isArray(record)&&record.parameter===parameter)
   :[];
  if(matches.length!==1) {
   missing.push({parameter,reason:matches.length===0?'missing-or-invalid-record':'ambiguous-duplicate-record'});
   continue;
  }
  const frame=matches[0].coordinateFrame;
  if(typeof frame!=='string'||frame.trim().length===0) {
   missing.push({parameter,reason:'coordinate-frame-not-declared'});
   continue;
  }
  const actual=frame.trim();
  if(actual!==expected) mismatches.push({parameter,actualCoordinateFrame:actual,expectedCoordinateFrame:expected});
 }
 return Object.freeze({
  valid:mismatches.length===0&&missing.length===0,
  expectedCoordinateFrame:expected,
  mismatches:Object.freeze(mismatches.map(item=>Object.freeze(item))),
  missing:Object.freeze(missing.map(item=>Object.freeze(item))),
  reason:mismatches.length||missing.length
   ?'Для части критических измерений система координат отсутствует, неоднозначна или не совпадает с профилем.'
   :'Для всех обязательных измерений однозначно указаны совпадающие метки систем координат.'
 });
}

function adaptProfileMeasurementRecords(profile, records, options={}) {
 const descriptor=profileApi.validateClearanceProfile(profile);
 if(!descriptor.valid) return blockedResult(
  descriptor,
  Object.freeze({valid:false,unsupportedWheelRepresentations:Object.freeze([]),reason:'Сначала исправьте профиль конфигурации.'}),
  null,
  'Профиль конфигурации не прошёл проверку; адаптация измерений не запускалась.'
 );
 const profileCompatibility=inspectProfileCompatibility(profile);
 // Do not run provenance or physics adaptation against a profile whose selected
 // measurement semantics are not represented by the registry schema.
 if(!profileCompatibility.valid) return blockedResult(
  descriptor,
  profileCompatibility,
  null,
  profileCompatibility.reason+' Адаптация измерений не запускалась; планировщик остаётся заблокированным.'
 );
 const requiredParameters=requiredProvenanceParameters(profile);
 if(requiredParameters.length===0) return blockedResult(
  descriptor,
  profileCompatibility,
  null,
  'Реестр не смог сформировать полный набор обязательных измерений для трёх осей; планировщик остаётся заблокированным.'
 );
 const geometryProvenanceAssessment=provenanceApi.evaluateVehicleGeometryProvenance(records,requiredParameters);
 const coordinateFrameCompatibility=evaluateProfileCoordinateFrameCompatibility(profile,records,requiredParameters);
 // A matching frame label is only a structural prerequisite, not a coordinate
 // transform. Never adapt measurements when any required frame is missing,
 // duplicated, or mismatched.
 if(!coordinateFrameCompatibility.valid) return blockedResult(
  descriptor,
  profileCompatibility,
  null,
  coordinateFrameCompatibility.reason+' Адаптация измерений не запускалась; планировщик остаётся заблокированным.',
  geometryProvenanceAssessment,
  coordinateFrameCompatibility
 );
 const adaptation=adapterApi.adaptMeasurementRecords(records,{...options,requiredParameters});
 return blockedResult(
  descriptor,
  profileCompatibility,
  adaptation,
  'Структурная оценка реестра: '+geometryProvenanceAssessment.reason+' Происхождение измерений и безопасность не сертифицированы; планировщик остаётся заблокированным.',
  geometryProvenanceAssessment,
  coordinateFrameCompatibility
 );
}

module.exports=Object.freeze({adaptProfileMeasurementRecords,inspectProfileCompatibility,requiredProvenanceParameters,evaluateProfileCoordinateFrameCompatibility});
