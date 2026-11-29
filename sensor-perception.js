(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionPerception=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';
 const MAX_OBJECTS=300,MAX_AGE_MS=1500,MAX_FUTURE_MS=250,MAX_RANGE_M=60;
 const MAX_COVERAGE_SECTORS=32,MIN_COVERAGE_RANGE_M=50,MAX_NEAR_FIELD_RANGE_M=0.5;
 const finite=n=>typeof n==='number'&&Number.isFinite(n);
 function validateCoverage(coverage,frameTimestamp){
  const errors=[];
  if(!coverage||typeof coverage!=='object'||Array.isArray(coverage)){
   return ['coverage должен явно описывать заявленное покрытие датчиков.'];
  }
  if(coverage.coordinateFrame!=='vehicle-local')errors.push('coverage.coordinateFrame должен быть vehicle-local.');
  if(coverage.rangeReferencePoint!=='tractor-rear-axle')errors.push('coverage.rangeReferencePoint должен быть tractor-rear-axle: дальности секторов должны быть преобразованы fusion-блоком к общей опорной точке.');
  if(coverage.complete!==true)errors.push('coverage.complete должен явно подтверждать полное заявленное покрытие.');
  if(!Array.isArray(coverage.blindZones))errors.push('coverage.blindZones должен быть массивом.');
  else if(coverage.blindZones.length)errors.push('coverage содержит необследованные или закрытые зоны.');
  if(!Array.isArray(coverage.sectors)||coverage.sectors.length<1||coverage.sectors.length>MAX_COVERAGE_SECTORS){
   errors.push('coverage.sectors должен содержать от 1 до 32 секторов.');
   return errors;
  }
  const intervals=[];
  coverage.sectors.forEach((sector,index)=>{
   const p='coverage.sectors['+index+']';
   if(!sector||typeof sector!=='object'||Array.isArray(sector)){
    errors.push(p+': ожидается объект.');return;
   }
   const {startDeg,endDeg,minRangeM,maxRangeM,timestamp,source,sensorIds,health,occluded}=sector;
   const angular=finite(startDeg)&&finite(endDeg)&&startDeg>=0&&endDeg<=360&&endDeg>startDeg;
   if(!angular)errors.push(p+': требуется неперекрывающийся по кругу интервал 0≤startDeg<endDeg≤360.');
   const range=finite(minRangeM)&&finite(maxRangeM)&&minRangeM>=0&&maxRangeM>minRangeM&&maxRangeM<=MAX_RANGE_M;
   if(!range)errors.push(p+': диапазон обнаружения должен быть конечным и находиться в пределах 0–60 м.');
   else{
    if(minRangeM>MAX_NEAR_FIELD_RANGE_M)errors.push(p+': ближняя необнаруживаемая зона превышает 0,5 м.');
    if(maxRangeM<MIN_COVERAGE_RANGE_M)errors.push(p+': дальность сектора меньше требуемых 50 м.');
   }
   if(!['lidar','camera','fused'].includes(source))errors.push(p+'.source должен быть lidar, camera или fused.');
   if(!Array.isArray(sensorIds)||sensorIds.length<1||sensorIds.length>16||
      sensorIds.some(id=>typeof id!=='string'||!id.trim()||id.length>128)){
    errors.push(p+'.sensorIds должен содержать идентификаторы задействованных датчиков.');
   }
   if(!finite(timestamp)||!finite(frameTimestamp)||Math.abs(timestamp-frameTimestamp)>MAX_FUTURE_MS){
    errors.push(p+'.timestamp должен быть синхронизирован с временной меткой кадра в пределах 250 мс.');
   }
   if(health!=='healthy')errors.push(p+'.health должен быть healthy.');
   if(occluded!==false)errors.push(p+'.occluded должен быть false; закрытый сектор не считается покрытым.');
   if(angular)intervals.push([startDeg,endDeg]);
  });
  intervals.sort((a,b)=>a[0]-b[0]);
  let coveredUntil=0;
  for(const [start,end] of intervals){
   if(start>coveredUntil+1e-3){
    errors.push('coverage.sectors оставляет угловой пробел: '+coveredUntil.toFixed(3)+'–'+start.toFixed(3)+'°.');
    break;
   }
   coveredUntil=Math.max(coveredUntil,end);
  }
  if(coveredUntil<360-1e-3)errors.push('coverage.sectors не покрывает полный круг 360°.');
  return errors;
 }
 function coverageSummary(coverage){
  if(!coverage||!Array.isArray(coverage.sectors)||!coverage.sectors.length)return null;
  const sources=[...new Set(coverage.sectors.map(s=>s.source).filter(Boolean))];
  const sensorIds=[...new Set(coverage.sectors.flatMap(s=>Array.isArray(s.sensorIds)?s.sensorIds:[]))];
  return {
   azimuthCoverageDeg:360,
   rangeReferencePoint:coverage.rangeReferencePoint||null,
   sectorCount:coverage.sectors.length,
   minimumDetectionRangeM:Math.max(...coverage.sectors.map(s=>s.minRangeM)),
   declaredMaximumRangeM:Math.min(...coverage.sectors.map(s=>s.maxRangeM)),
   sectors:coverage.sectors.map(s=>({startDeg:s.startDeg,endDeg:s.endDeg,minRangeM:s.minRangeM,maxRangeM:s.maxRangeM})),
   sources,sensorIds
  };
 }
 function validateFrame(frame,now=Date.now()){
  const errors=[];
  if(!frame||typeof frame!=='object'||Array.isArray(frame))return ['Кадр датчиков должен быть объектом.'];
  if(typeof frame.frameId!=='string'||!frame.frameId.trim()||frame.frameId.length>128)errors.push('frameId должен быть непустой строкой до 128 символов.');
  if(!finite(frame.timestamp))errors.push('timestamp должен быть временем Unix в миллисекундах.');
  else if(frame.timestamp>now+MAX_FUTURE_MS)errors.push('Временная метка находится в будущем.');
  else if(now-frame.timestamp>MAX_AGE_MS)errors.push('Кадр устарел: допустимо не более 1500 мс.');
  if(frame.coordinateFrame!=='vehicle-local')errors.push('Поддерживается только coordinateFrame="vehicle-local".');
  errors.push(...validateCoverage(frame.coverage,frame.timestamp));
  const vp=frame.vehiclePose;
  if(!vp||![vp.x,vp.y,vp.heading].every(finite)){
   errors.push('vehiclePose должен содержать синхронизированные x, y и heading в системе карты (метры, радианы).');
  }else{
   if(vp.referencePoint!=='tractor-rear-axle'){
    errors.push('vehiclePose.referencePoint должен быть tractor-rear-axle: это опорная точка кинематической модели тягача.');
   }
   if(!finite(vp.positionUncertaintyM)||vp.positionUncertaintyM<0.001||vp.positionUncertaintyM>2){
    errors.push('vehiclePose.positionUncertaintyM должен задавать положительную радиальную границу 0,001–2 м.');
   }
   if(!finite(vp.headingUncertaintyDeg)||vp.headingUncertaintyDeg<0.001||vp.headingUncertaintyDeg>15){
    errors.push('vehiclePose.headingUncertaintyDeg должен задавать положительную границу 0,001–15°.');
   }
  }
  const tp=frame.trailerPose;
  if(!tp||!finite(tp.heading)){
   errors.push('trailerPose.heading обязателен: без курса полуприцепа начальное состояние сочленённого автопоезда неполно.');
  }else if(!finite(tp.headingUncertaintyDeg)||tp.headingUncertaintyDeg<0.001||tp.headingUncertaintyDeg>15){
   errors.push('trailerPose.headingUncertaintyDeg должен задавать положительную границу 0,001–15°.');
  }
  if(!Array.isArray(frame.objects))errors.push('objects должен быть массивом.');
  else{
   if(frame.objects.length>MAX_OBJECTS)errors.push('В одном кадре допускается не более 300 объектов.');
   const ids=new Set();
   frame.objects.forEach((o,i)=>{
    const p='objects['+i+']';
    if(!o||typeof o!=='object'||Array.isArray(o)){errors.push(p+': ожидается объект.');return;}
    if(typeof o.id!=='string'||!o.id.trim()||o.id.length>128)errors.push(p+'.id некорректен.');
    else if(ids.has(o.id))errors.push(p+'.id повторяется.'); else ids.add(o.id);
    if(typeof o.type!=='string'||!o.type.trim()||o.type.length>64)errors.push(p+'.type некорректен.');
    const pose=o.pose,dim=o.dimensions;
    if(!pose||![pose.x,pose.y,pose.heading].every(finite))errors.push(p+'.pose должен содержать конечные x, y и heading (радианы).');
    else if(Math.hypot(pose.x,pose.y)>MAX_RANGE_M)errors.push(p+' находится дальше 60 м от тягача.');
    if(!dim||![dim.length,dim.width].every(finite)||dim.length<0.05||dim.width<0.05||dim.length>30||dim.width>15)errors.push(p+'.dimensions содержит недопустимые length/width.');
    if(o.verticalRange!==undefined){
     const range=o.verticalRange;
     if(!range||typeof range!=='object'||Array.isArray(range)||
        !finite(range.zMin)||!finite(range.zMax)||range.zMin< -2||range.zMax>30||range.zMax<=range.zMin){
      errors.push(p+'.verticalRange должен содержать измеренные zMin/zMax в диапазоне −2…30 м.');
     }
     if(!range||range.reference!=='map-ground')errors.push(p+'.verticalRange.reference должен явно указывать map-ground.');
     const uncertainty=range&&range.uncertainty!==undefined?range.uncertainty:0;
     if(!finite(uncertainty)||uncertainty<0||uncertainty>2){
      errors.push(p+'.verticalRange.uncertainty должен находиться в диапазоне 0–2 м.');
     }
    }
    if(!finite(o.confidence)||o.confidence<0||o.confidence>1)errors.push(p+'.confidence должен быть в диапазоне 0–1.');
    if(!['lidar','camera','fused'].includes(o.source))errors.push(p+'.source должен быть lidar, camera или fused.');
   });
  }
  return errors;
 }
 function toObstacles(frame){
  const errors=validateFrame(frame);
  if(errors.length)throw new Error(errors.join(' '));
  const vehiclePose=frame.vehiclePose;
  if(!vehiclePose||![vehiclePose.x,vehiclePose.y,vehiclePose.heading].every(finite))throw new Error('Синхронизированная поза тягача в кадре недоступна.');
  const c=Math.cos(vehiclePose.heading),s=Math.sin(vehiclePose.heading);
  return frame.objects.map(o=>{
   const x=vehiclePose.x+o.pose.x*c-o.pose.y*s;
   const y=vehiclePose.y+o.pose.x*s+o.pose.y*c;
   const heading=o.pose.heading+vehiclePose.heading;
   const ux=Math.cos(heading),uy=Math.sin(heading),nx=-uy,ny=ux;
   const hl=o.dimensions.length/2,hw=o.dimensions.width/2;
   const polygon=[
    {x:x-hl*ux-hw*nx,y:y-hl*uy-hw*ny},
    {x:x+hl*ux-hw*nx,y:y+hl*uy-hw*ny},
    {x:x+hl*ux+hw*nx,y:y+hl*uy+hw*ny},
    {x:x-hl*ux+hw*nx,y:y-hl*uy+hw*ny}
   ];
   // verticalRange is already expressed relative to the map's local ground plane;
   // this adapter preserves it but does not infer or transform height from the 2D pose.
   const vertical=o.verticalRange;
   return {kind:'perception-obstacle',id:o.id,name:o.type+' · '+o.id,source:o.source,confidence:o.confidence,
    detectedAt:frame.timestamp,polygon,
    ...(vertical?{zMin:vertical.zMin,zMax:vertical.zMax,zUncertainty:vertical.uncertainty??0}: {})};
  });
 }
 return Object.freeze({validateFrame,validateCoverage,coverageSummary,toObstacles,MAX_AGE_MS,MAX_OBJECTS,MAX_RANGE_M});
});
