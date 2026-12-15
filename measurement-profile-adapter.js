'use strict';

// Orchestrates descriptor validation before provenance/physics adaptation.
// A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');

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

function inspectProfileCoordinateFrames(profile, records) {
 const expected=profile&&typeof profile.coordinateFrame==='string'?profile.coordinateFrame.trim():'';
 const mismatches=[];
 if(!expected) return Object.freeze({valid:false,expectedCoordinateFrame:null,mismatches:Object.freeze([]),reason:'В профиле не задана система координат.'});
 if(!Array.isArray(records)) return Object.freeze({valid:false,expectedCoordinateFrame:expected,mismatches:Object.freeze([]),reason:'Записи измерений должны быть массивом.'});
 for(let index=0;index<records.length;index++) {
  const record=records[index];
  if(!record||typeof record!=='object'||Array.isArray(record)) {
   mismatches.push(Object.freeze({
    index,parameter:null,actualCoordinateFrame:null,expectedCoordinateFrame:expected,
    reason:'Некорректная запись измерения не содержит проверяемую систему координат.'
   }));
   continue;
  }
  const actual=typeof record.coordinateFrame==='string'?record.coordinateFrame.trim():'';
  if(actual!==expected) mismatches.push(Object.freeze({
   index,parameter:typeof record.parameter==='string'?record.parameter:null,
   actualCoordinateFrame:actual||null,expectedCoordinateFrame:expected
  }));
 }
 return Object.freeze({
  valid:mismatches.length===0,expectedCoordinateFrame:expected,
  mismatches:Object.freeze(mismatches),
  reason:mismatches.length?'Система координат одной или нескольких записей не совпадает с системой координат профиля.':'Системы координат записей совпадают с профилем.'
 });
}

function blockedResult(descriptor,profileCompatibility,measurementAdaptation,reason) {
 return Object.freeze({
  schemaVersion:'truckvision-profile-measurement-bridge-v1',
  status:'blocked',
  descriptor,
  profileCompatibility,
  measurementAdaptation,
  physicsParameters:null,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  reason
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
 const coordinateFrameCompatibility=inspectProfileCoordinateFrames(profile,records);
 const compatibleProfile=Object.freeze({
  ...profileCompatibility,
  valid:profileCompatibility.valid&&coordinateFrameCompatibility.valid,
  coordinateFrameCompatibility
 });
 if(!coordinateFrameCompatibility.valid) return blockedResult(
  descriptor,
  compatibleProfile,
  null,
  coordinateFrameCompatibility.reason+' Адаптация измерений не запускалась; планировщик остаётся заблокированным.'
 );
 const requiredParameters=requiredProvenanceParameters(profile);
 const adaptation=adapterApi.adaptMeasurementRecords(records,{...options,requiredParameters});
 return blockedResult(
  descriptor,
  compatibleProfile,
  adaptation,
  'Описание профиля проверено, но происхождение измерений и полнота активной геометрии не подтверждены; планировщик остаётся заблокированным.'
 );
}

module.exports=Object.freeze({adaptProfileMeasurementRecords,inspectProfileCompatibility,requiredProvenanceParameters});
