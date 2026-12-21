(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionMeasurementProvenance=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';
 const REQUIRED_GEOMETRY_PARAMETERS=Object.freeze([
  'tractorSteeringTrack','tractorFrontTrack','tractorRearTrack','tractorRearTireGroupWidth',
  'tractorFrontOverhang','tractorRearOverhang','tractorBodyWidth',
  'wheelbase','hitchOffset','kingpinAxles','trailerLength','trailerWidth',
  'trailerAxleSpacing12','trailerAxleSpacing23',
  'trailerAxle1Track','trailerAxle2Track','trailerAxle3Track',
  'trailerAxle1TireGroupWidth','trailerAxle2TireGroupWidth','trailerAxle3TireGroupWidth',
  'cabFront','cabRear','cabWidth','mirrorOutboard','mirrorLongitudinal','mirrorLength'
 ]);
 const text=value=>typeof value==='string'&&value.trim().length>0;
 const PARAMETER_LIMITS=Object.freeze({
  tractorSteeringTrack:{min:1,max:3.5},tractorFrontTrack:{min:1,max:3.5},tractorRearTrack:{min:1,max:3.5},
  tractorRearTireGroupWidth:{min:0.01,max:1.5},tractorRearTireCenterSpacing:{min:0.01,max:1.5},
  tractorFrontOverhang:{min:1,max:10},tractorRearOverhang:{min:0.2,max:5},tractorBodyWidth:{min:1.8,max:3.2},
  wheelbase:{min:1,max:15},hitchOffset:{min:0,max:5},kingpinAxles:{min:0.5,max:30},
  trailerLength:{min:4,max:30},trailerWidth:{min:1.5,max:5},
  trailerAxleSpacing12:{min:0.3,max:5},trailerAxleSpacing23:{min:0.3,max:5},
  trailerAxle1Track:{min:1,max:4.5},trailerAxle2Track:{min:1,max:4.5},trailerAxle3Track:{min:1,max:4.5},
  trailerAxle1TireGroupWidth:{min:0.01,max:1.5},trailerAxle2TireGroupWidth:{min:0.01,max:1.5},trailerAxle3TireGroupWidth:{min:0.01,max:1.5},
  trailerAxle1TireCenterSpacing:{min:0.01,max:1.5},trailerAxle2TireCenterSpacing:{min:0.01,max:1.5},trailerAxle3TireCenterSpacing:{min:0.01,max:1.5},
  tireWidth:{min:0.1,max:0.8},
  cabFront:{min:0.5,max:3.5},cabRear:{min:0.3,max:2.5},cabWidth:{min:1.8,max:2.55},
  mirrorOutboard:{min:0,max:1,minExclusive:true},mirrorLongitudinal:{min:-2,max:8},mirrorLength:{min:0.2,max:2}
 });
 const isoDate=value=>{
  if(!text(value))return false;
  const match=/^([0-9]{4})-([0-9]{2})-([0-9]{2})T([0-9]{2}):([0-9]{2}):([0-9]{2})(?:[.][0-9]+)?(Z|[+-][0-9]{2}:[0-9]{2})$/.exec(value);
  if(!match)return false;
  const [,yearText,monthText,dayText,hourText,minuteText,secondText,zone]=match;
  const year=Number(yearText),month=Number(monthText),day=Number(dayText);
  const hour=Number(hourText),minute=Number(minuteText),second=Number(secondText);
  const leap=year%4===0&&(year%100!==0||year%400===0);
  const monthDays=[31,leap?29:28,31,30,31,30,31,31,30,31,30,31];
  if(month<1||month>12||day<1||day>monthDays[month-1]||hour>23||minute>59||second>59)return false;
  if(zone!=='Z'){const offsetHour=Number(zone.slice(1,3)),offsetMinute=Number(zone.slice(4,6));if(offsetHour>14||offsetMinute>59||(offsetHour===14&&offsetMinute!==0))return false;}
  return Number.isFinite(Date.parse(value));
 };
 function validateMeasurementRecord(record){
  const errors=[];
  if(!record||typeof record!=='object'||Array.isArray(record))return {valid:false,errors:['Запись измерения должна быть объектом.']};
  if(!text(record.parameter))errors.push('parameter: укажите имя геометрического параметра.');
  const limits=PARAMETER_LIMITS[record.parameter];
  if(text(record.parameter)&&!limits)errors.push('parameter: неизвестный геометрический параметр; допустимые параметры должны иметь объявленные границы.');
  if(!Number.isFinite(record.value))errors.push('value: значение должно быть конечным числом.');
  if(limits&&Number.isFinite(record.value)&&(record.value<limits.min||(limits.minExclusive&&record.value===limits.min)||record.value>limits.max)){
   errors.push('value: '+record.parameter+' вне допустимого программного диапазона '+(limits.minExclusive?'('+limits.min+'; ':'['+limits.min+'; ')+limits.max+'] м.');
  }
  if(limits&&Number.isFinite(record.value)&&Number.isFinite(record.uncertainty)&&record.uncertainty>0){
   const lower=record.value-record.uncertainty,upper=record.value+record.uncertainty;
   if(lower<limits.min||(limits.minExclusive&&lower<=limits.min)||upper>limits.max){
    errors.push('uncertainty: интервал '+record.parameter+' ['+lower+'; '+upper+'] м выходит за допустимый программный диапазон '+(limits.minExclusive?'('+limits.min+'; ':'['+limits.min+'; ')+limits.max+'] м.');
   }
  }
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
  if(text(record.measuredBy)&&text(record.reviewedBy)&&record.measuredBy.trim()===record.reviewedBy.trim())errors.push('reviewedBy: проверяющий должен отличаться от исполнителя измерения.');
  if(!isoDate(record.reviewedAt))errors.push('reviewedAt: требуется корректная дата независимой проверки.');
  if(isoDate(record.measuredAt)&&isoDate(record.reviewedAt)&&Date.parse(record.reviewedAt)<Date.parse(record.measuredAt))errors.push('reviewedAt: проверка не может предшествовать измерению.');
  return {valid:errors.length===0,errors};
 }
 function evaluateVehicleGeometryProvenance(records,requiredParameters=REQUIRED_GEOMETRY_PARAMETERS){
  if(!Array.isArray(records)||!Array.isArray(requiredParameters)||requiredParameters.length===0||requiredParameters.some(parameter=>!text(parameter)||!Object.prototype.hasOwnProperty.call(PARAMETER_LIMITS,parameter))||new Set(requiredParameters).size!==requiredParameters.length){
   return {verified:false,missing:[],invalid:[],duplicate:[],frameMismatches:[],reason:'Нужны список записей и непустой перечень уникальных имён критических параметров.'};
  }
  const byParameter=new Map(),duplicate=[],recordErrors=[];
  for(let index=0;index<records.length;index++){
   const record=records[index];
   if(!record||typeof record!=='object'||Array.isArray(record)){
    recordErrors.push({index,parameter:null,errors:['Запись измерения должна быть объектом.']});
    continue;
   }
   if(!text(record.parameter)||!Object.prototype.hasOwnProperty.call(PARAMETER_LIMITS,record.parameter)){
    const validation=validateMeasurementRecord(record);
    recordErrors.push({index,parameter:text(record.parameter)?record.parameter:null,errors:validation.errors});
   }
   if(!text(record.parameter))continue;
   const list=byParameter.get(record.parameter)||[];
   list.push(record);byParameter.set(record.parameter,list);
  }
  const missing=[],invalid=[],acceptedFrames=new Map();
  for(const parameter of requiredParameters){
   const matches=byParameter.get(parameter)||[];
   if(matches.length===0){missing.push(parameter);continue;}
   if(matches.length!==1){duplicate.push(parameter);continue;}
   const result=validateMeasurementRecord(matches[0]);
   if(!result.valid)invalid.push({parameter,errors:result.errors});
   else acceptedFrames.set(parameter,matches[0].coordinateFrame.trim());
  }
  const distinctFrames=new Set(acceptedFrames.values());
  const frameMismatches=distinctFrames.size>1
   ?[...acceptedFrames].filter(([,frame])=>frame!==[...distinctFrames][0]).map(([parameter,coordinateFrame])=>({parameter,coordinateFrame,expectedCoordinateFrame:[...distinctFrames][0]}))
   :[];
  const eligibleForIndependentReview=missing.length===0&&invalid.length===0&&duplicate.length===0&&recordErrors.length===0&&frameMismatches.length===0;
  // Client-side metadata cannot authenticate evidence, reviewer identity, or instrument calibration.
  // Therefore this module may establish structural eligibility only; it must never certify provenance.
  return {verified:false,safetyApproval:false,eligibleForIndependentReview,
   requiredCount:requiredParameters.length,
   acceptedCount:requiredParameters.length-missing.length-invalid.length-duplicate.length,
   missing,invalid,duplicate,recordErrors,frameMismatches,
   reason:recordErrors.length
    ?'Проверка не пройдена: набор содержит разреженные, некорректные или неизвестные записи измерений.'
    :(frameMismatches.length
    ?'Проверка не пройдена: критические измерения заданы в разных системах координат.'
    :(eligibleForIndependentReview
      ?'Структурная проверка пройдена; подлинность доказательств и независимая инженерная проверка не подтверждены этим модулем.'
      :'Проверка не пройдена: отсутствуют, дублируются или некорректны критические измерения.'))};
 }
 function requiredGeometryParametersForProfile(profile){
  const representations=profile&&profile.trailerAxles;
  const tractorRear=profile&&profile.tractorRear;
  if(tractorRear!==undefined&&tractorRear!=='group-width'&&tractorRear!=='tire-centres'){
   return {valid:false,requiredParameters:[],reason:'Для задней колёсной группы тягача требуется поддерживаемое представление.'};
  }
  if(!Array.isArray(representations)||representations.length!==3||
     representations.some(value=>value!=='group-width'&&value!=='tire-centres')){
   return {valid:false,requiredParameters:[],reason:'Для трёх осей требуется ровно три поддерживаемых представления колёс.'};
  }
  const required=[...REQUIRED_GEOMETRY_PARAMETERS];
  let needsTireWidth=false;
  if(tractorRear==='tire-centres'){
   const groupIndex=required.indexOf('tractorRearTireGroupWidth');
   if(groupIndex>=0)required.splice(groupIndex,1);
   required.push('tractorRearTireCenterSpacing');
   needsTireWidth=true;
  }
  representations.forEach((representation,index)=>{
   if(representation!=='tire-centres')return;
   const groupKey='trailerAxle'+(index+1)+'TireGroupWidth';
   const spacingKey='trailerAxle'+(index+1)+'TireCenterSpacing';
   const groupIndex=required.indexOf(groupKey);
   if(groupIndex>=0)required.splice(groupIndex,1);
   if(!required.includes(spacingKey))required.push(spacingKey);
   needsTireWidth=true;
  });
  if(needsTireWidth&&!required.includes('tireWidth'))required.push('tireWidth');
  return {valid:true,requiredParameters:Object.freeze(required),reason:'Требования сформированы по независимому представлению каждой оси.'};
 }
 return Object.freeze({REQUIRED_GEOMETRY_PARAMETERS,requiredGeometryParametersForProfile,PARAMETER_LIMITS,validateMeasurementRecord,evaluateVehicleGeometryProvenance});
});
