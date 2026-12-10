(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionMeasurementProvenance=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';

 // These are geometry inputs required before a complete articulated-vehicle
 // calibration can be considered traceable. Values are lengths in metres.
 const REQUIRED_GEOMETRY_PARAMETERS=Object.freeze([
  'wheelbase','hitchOffset','kingpinAxles','trailerLength','trailerWidth',
  'trailerAxleSpacing12','trailerAxleSpacing23',
  'trailerAxle1Track','trailerAxle2Track','trailerAxle3Track',
  'trailerAxle1TireGroupWidth','trailerAxle2TireGroupWidth','trailerAxle3TireGroupWidth',
  'cabFront','cabRear','cabWidth','mirrorOutboard','mirrorLongitudinal','mirrorLength'
 ]);
 const text=value=>typeof value==='string'&&value.trim().length>0;
 const isoDate=value=>text(value)&&/^\\d{4}-\\d{2}-\\d{2}T/.test(value)&&Number.isFinite(Date.parse(value));

 function validateMeasurementRecord(record){
  const errors=[];
  if(!record||typeof record!=='object'||Array.isArray(record))return {valid:false,errors:['Запись измерения должна быть объектом.']};
  if(!text(record.parameter))errors.push('parameter: укажите имя геометрического параметра.');
  if(!Number.isFinite(record.value))errors.push('value: значение должно быть конечным числом.');
  if(record.unit!=='m')errors.push('unit: для геометрии автопоезда требуется единица m.');
  if(!Number.isFinite(record.uncertainty)||record.uncertainty<=0)errors.push('uncertainty: задайте конечную положительную погрешность в метрах.');
  if(!text(record.method))errors.push('method: укажите метод измерения.');
  if(!text(record.source))errors.push('source: укажите источник измерения.');
  if(!text(record.evidenceRef))errors.push('evidenceRef: требуется ссылка или идентификатор подтверждающего материала.');
  if(!text(record.coordinateFrame))errors.push('coordinateFrame: укажите систему координат.');
  if(!isoDate(record.measuredAt))errors.push('measuredAt: требуется корректная дата ISO 8601.');
  if(record.status!=='verified-input')errors.push('status: для подтверждённой записи требуется verified-input.');
  if(!text(record.measuredBy))errors.push('measuredBy: укажите исполнителя измерения.');
  if(!text(record.reviewedBy))errors.push('reviewedBy: укажите независимого проверяющего.');
  if(text(record.measuredBy)&&text(record.reviewedBy)&&record.measuredBy.trim()===record.reviewedBy.trim()){
   errors.push('reviewedBy: проверяющий должен отличаться от исполнителя измерения.');
  }
  if(!isoDate(record.reviewedAt))errors.push('reviewedAt: требуется корректная дата независимой проверки.');
  if(isoDate(record.measuredAt)&&isoDate(record.reviewedAt)&&Date.parse(record.reviewedAt)<Date.parse(record.measuredAt)){
   errors.push('reviewedAt: проверка не может предшествовать измерению.');
  }
  return {valid:errors.length===0,errors};
 }

 function evaluateVehicleGeometryProvenance(records,requiredParameters=REQUIRED_GEOMETRY_PARAMETERS){
  if(!Array.isArray(records)||!Array.isArray(requiredParameters)||requiredParameters.length===0){
   return {verified:false,missing:[...requiredParameters||[]],invalid:[],duplicate:[],reason:'Нужны список записей и непустой перечень критических параметров.'};
  }
  const byParameter=new Map(),duplicate=[];
  for(const record of records){
   if(!record||!text(record.parameter))continue;
   const list=byParameter.get(record.parameter)||[];
   list.push(record);byParameter.set(record.parameter,list);
  }
  const missing=[],invalid=[];
  for(const parameter of requiredParameters){
   const matches=byParameter.get(parameter)||[];
   if(matches.length===0){missing.push(parameter);continue;}
   if(matches.length!==1){duplicate.push(parameter);continue;}
   const result=validateMeasurementRecord(matches[0]);
   if(!result.valid)invalid.push({parameter,errors:result.errors});
  }
  const verified=missing.length===0&&invalid.length===0&&duplicate.length===0;
  return {
   verified,requiredCount:requiredParameters.length,acceptedCount:requiredParameters.length-missing.length-invalid.length-duplicate.length,
   missing,invalid,duplicate,
   reason:verified?'Все критические записи имеют независимое подтверждение происхождения.':
    'Калибровка не подтверждена: отсутствуют, дублируются или не прошли проверку критические измерения.'
  };
 }

 return Object.freeze({REQUIRED_GEOMETRY_PARAMETERS,validateMeasurementRecord,evaluateVehicleGeometryProvenance});
});
