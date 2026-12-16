'use strict';

// Orchestrates descriptor validation before provenance/physics adaptation.
// A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');
const provenanceApi=require('./measurement-provenance.js');

function requiredProvenanceParameters(profile) {
 const required=[...require('./measurement-provenance.js').REQUIRED_GEOMETRY_PARAMETERS];
 const representations=profile&&profile.wheelRepresentations&&profile.wheelRepresentations.trailerAxles;
 if(!Array.isArray(representations)||representations.length!==3) return required;
 let needsTireWidth=false;
 representations.forEach((representation,index)=>{
  if(representation!=='tire-centres') return;
  const groupKey='trailerAxle'+(index+1)+'TireGroupWidth';
  const spacingKey='trailerAxle'+(index+1)+'TireCenterSpacing';
  const groupIndex=required.indexOf(groupKey);
  if(groupIndex>=0) required.splice(groupIndex,1);
  if(!required.includes(spacingKey)) required.push(spacingKey);
  needsTireWidth=true;
 });
 if(needsTireWidth&&!required.includes('tireWidth')) required.push('tireWidth');
 return required;
}

function inspectProfileCompatibility(profile) {
 const unsupportedWheelRepresentations=[];
 if(profile&&profile.wheelRepresentations&&typeof profile.wheelRepresentations==='object') {
  if(profile.wheelRepresentations.tractorRear==='tire-centres') {
   unsupportedWheelRepresentations.push('tractorRear:tire-centres');
  }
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
 if(Array.isArray(records)) {
  for(const parameter of requiredParameters) {
   const matches=records.filter(record=>record&&typeof record==='object'&&!Array.isArray(record)&&record.parameter===parameter);
   if(matches.length!==1||typeof matches[0].coordinateFrame!=='string'||matches[0].coordinateFrame.trim().length===0) continue;
   const actual=matches[0].coordinateFrame.trim();
   if(actual!==expected) mismatches.push({parameter,actualCoordinateFrame:actual,expectedCoordinateFrame:expected});
  }
 }
 return Object.freeze({
  valid:mismatches.length===0,
  expectedCoordinateFrame:expected,
  mismatches:Object.freeze(mismatches.map(item=>Object.freeze(item))),
  reason:mismatches.length
   ?'Критические измерения не совпадают с системой координат выбранного профиля.'
   :'Метки систем координат присутствующих однозначных записей совпадают с профилем.'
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
 const geometryProvenanceAssessment=provenanceApi.evaluateVehicleGeometryProvenance(records,requiredParameters);
 const coordinateFrameCompatibility=evaluateProfileCoordinateFrameCompatibility(profile,records,requiredParameters);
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
