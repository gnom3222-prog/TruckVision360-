'use strict';

 // Orchestrates descriptor validation before provenance/physics adaptation.
 // A valid profile is metadata only: this bridge never unlocks the planner.
const profileApi=require('./measurement-clearance-profile.js');
const adapterApi=require('./measurement-physics-adapter.js');
const provenanceApi=require('./measurement-provenance.js');

function requiredProvenanceParameters(profile) {
 const result=provenanceApi.requiredGeometryParametersForProfile({
  trailerAxles:profile&&profile.wheelRepresentations&&profile.wheelRepresentations.trailerAxles
 });
 return result.valid?[...result.requiredParameters]:[];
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
 const expected=profile&&typeof profile.coordinateFrame==='string'?profile.coordinateFrame.trim():'';
 const mismatches=[];
 const missing=[];
 const duplicates=[];
 const invalidRecords=[];
 if(!expected) return Object.freeze({
  valid:false,expectedCoordinateFrame:null,mismatches:Object.freeze([]),
  missing:Object.freeze([...requiredParameters]),duplicates:Object.freeze([]),
  invalidRecords:Object.freeze([]),
  reason:'В профиле не задана система координат.'
 });
 if(!Array.isArray(records)) return Object.freeze({
  valid:false,expectedCoordinateFrame:expected,mismatches:Object.freeze([]),
  missing:Object.freeze([...requiredParameters]),duplicates:Object.freeze([]),
  invalidRecords:Object.freeze([]),
  reason:'Записи измерений должны быть массивом.'
 });
 const validRecords=[];
 for(let index=0;index<records.length;index++) {
  if(!Object.prototype.hasOwnProperty.call(records,index)) {
   invalidRecords.push(Object.freeze({index,parameter:null,reason:'Пустой элемент массива измерений.'}));
   continue;
  }
  const record=records[index];
  if(!record||typeof record!=='object'||Array.isArray(record)) {
   invalidRecords.push(Object.freeze({index,parameter:null,reason:'Некорректная запись измерения.'}));
   continue;
  }
  if(typeof record.parameter!=='string'||record.parameter.trim().length===0||
     typeof record.coordinateFrame!=='string'||record.coordinateFrame.trim().length===0) {
   invalidRecords.push(Object.freeze({
    index,parameter:typeof record.parameter==='string'?record.parameter:null,
    reason:'Запись должна содержать имя параметра и непустую систему координат.'
   }));
   continue;
  }
  validRecords.push({index,record,parameter:record.parameter.trim(),frame:record.coordinateFrame.trim()});
 }
 for(const parameter of requiredParameters) {
  const matches=validRecords.filter(item=>item.parameter===parameter);
  if(matches.length===0) missing.push(parameter);
  else if(matches.length>1) duplicates.push(parameter);
 }
 for(const item of validRecords) {
  if(item.frame!==expected) mismatches.push(Object.freeze({
   index:item.index,parameter:item.parameter,
   actualCoordinateFrame:item.frame,expectedCoordinateFrame:expected
  }));
 }
 const valid=missing.length===0&&duplicates.length===0&&invalidRecords.length===0&&mismatches.length===0;
 return Object.freeze({
  valid,expectedCoordinateFrame:expected,
  mismatches:Object.freeze(mismatches),
  missing:Object.freeze(missing),
  duplicates:Object.freeze(duplicates),
  invalidRecords:Object.freeze(invalidRecords),
  reason:valid
   ?'Системы координат всех корректных записей совпадают с профилем; структурные пропуски не обнаружены.'
   :'Обнаружены отсутствующие, повторные или некорректные записи либо несовпадение систем координат.'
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
 // Any invalid frame assessment (missing/duplicate/malformed records or a label
 // mismatch) must stop before physics mapping. A frame label is not a transform.
 if(!coordinateFrameCompatibility.valid) return blockedResult(
  descriptor,
  profileCompatibility,
  null,
  'Проверка записей и систем координат не пройдена. Преобразование не выполнялось; адаптация физических параметров остановлена, планировщик остаётся заблокированным.',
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
