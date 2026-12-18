'use strict';

// Validates profile metadata only. It never validates measurements or unlocks physics.
const VERSION='truckvision-clearance-profile-v1';
const ENTRY_POINTS=Object.freeze(['obstacleClearanceGeometryStatus']);
const ENVELOPE_KEYS=Object.freeze(['body','mirrors','wheels','verticalMotion']);
const VEHICLE_KEYS=Object.freeze(['tractor','tractorAxles','driveAxles','trailerAxles','trailerId']);
const WHEEL_REPRESENTATIONS=Object.freeze(['group-width','tire-centres']);

function isRecord(value){
 return value!==null&&typeof value==='object'&&!Array.isArray(value);
}
function nonEmpty(value){
 return typeof value==='string'&&value.trim().length>0;
}
function validateClearanceProfile(profile){
 const errors=[];
 if(!isRecord(profile)) return Object.freeze({
  valid:false,errors:Object.freeze(['Профиль должен быть объектом.']),
  descriptorValid:false,measurementsValidated:false,plannerEligible:false
 });
 if(profile.schemaVersion!==VERSION) errors.push('Неизвестная версия профиля.');
 if(!nonEmpty(profile.profileId)) errors.push('profileId обязателен.');
 if(!isRecord(profile.vehicle)) errors.push('vehicle должен содержать идентификатор конфигурации.');
 else {
  for(const key of Object.keys(profile.vehicle)) {
   if(!VEHICLE_KEYS.includes(key)) errors.push('Неизвестное поле vehicle: '+key+'.');
  }
  if(profile.vehicle.tractor!=='Volvo FH') errors.push('Поддерживается только явно указанная конфигурация Volvo FH.');
  if(profile.vehicle.tractorAxles!==2||profile.vehicle.driveAxles!==1) errors.push('Конфигурация тягача должна быть 4×2.');
  if(profile.vehicle.trailerAxles!==3) errors.push('Для этого профиля требуется трёхосный полуприцеп.');
  if(!nonEmpty(profile.vehicle.trailerId)) errors.push('Необходим идентификатор конкретного полуприцепа.');
 }
 if(profile.units!=='m') errors.push('Единицы профиля должны быть SI: метры.');
 if(!nonEmpty(profile.coordinateFrame)) errors.push('Необходимо явно указать систему координат.');
 if(!ENTRY_POINTS.includes(profile.physicsEntryPoint)) errors.push('Неизвестная или неподдерживаемая точка входа физики.');
 if(!isRecord(profile.envelopes)) errors.push('envelopes должен быть объектом.');
 else {
  for(const key of Object.keys(profile.envelopes)){
   if(!ENVELOPE_KEYS.includes(key)) errors.push('Неизвестное семейство габаритов: '+key+'.');
   else if(typeof profile.envelopes[key]!=='boolean') errors.push('Флаг '+key+' должен быть boolean.');
  }
  for(const key of ENVELOPE_KEYS) if(typeof profile.envelopes[key]!=='boolean') errors.push('Необходимо явно задать флаг '+key+'.');
  if(profile.envelopes.mirrors&&!profile.envelopes.body) errors.push('Габарит зеркал нельзя включить без базового габарита кузова.');
  if(profile.envelopes.verticalMotion&&!profile.envelopes.body) errors.push('Вертикальную динамику нельзя включить без базового габарита кузова.');
 }
 if(!isRecord(profile.wheelRepresentations)) errors.push('Необходимо явно описать представления колёсных групп.');
 else {
  if(!WHEEL_REPRESENTATIONS.includes(profile.wheelRepresentations.tractorRear)) errors.push('Неизвестное представление задней колёсной группы тягача.');
  if(!Array.isArray(profile.wheelRepresentations.trailerAxles)||profile.wheelRepresentations.trailerAxles.length!==3) errors.push('Необходимо отдельно задать представление для каждой из трёх осей полуприцепа.');
  else profile.wheelRepresentations.trailerAxles.forEach((value,index)=>{
   if(!WHEEL_REPRESENTATIONS.includes(value)) errors.push('Неизвестное представление колёсной группы оси '+(index+1)+'.');
  });
  for(const key of Object.keys(profile.wheelRepresentations)){
   if(key!=='tractorRear'&&key!=='trailerAxles') errors.push('Неизвестный параметр wheelRepresentations: '+key+'.');
  }
 }
 for(const key of Object.keys(profile)){
  if(!['schemaVersion','profileId','vehicle','units','coordinateFrame','physicsEntryPoint','envelopes','wheelRepresentations'].includes(key)){
   errors.push('Неизвестное поле профиля: '+key+'.');
  }
 }
 const valid=errors.length===0;
 return Object.freeze({
  valid,errors:Object.freeze(errors),
  descriptorValid:valid,
  measurementsValidated:false,
  provenanceVerified:false,
  safetyApproval:false,
  plannerEligible:false,
  status:valid?'descriptor-valid-measurements-not-validated':'blocked'
 });
}

module.exports=Object.freeze({VERSION,ENTRY_POINTS,ENVELOPE_KEYS,VEHICLE_KEYS,WHEEL_REPRESENTATIONS,validateClearanceProfile});
