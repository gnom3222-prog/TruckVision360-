(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionPerception=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';
 const MAX_OBJECTS=300,MAX_AGE_MS=1500,MAX_FUTURE_MS=250,MAX_RANGE_M=60;
 const MAX_COVERAGE_SECTORS=32,MAX_SENSOR_MODELS=16,MIN_COVERAGE_RANGE_M=50,MAX_NEAR_FIELD_RANGE_M=0.5;
 const finite=n=>typeof n==='number'&&Number.isFinite(n);
 function validateSensorModels(coverage,frameTimestamp,referencedSensorIds){
  const errors=[];
  const models=coverage&&coverage.sensorModels;
  if(!Array.isArray(models)||models.length<1||models.length>MAX_SENSOR_MODELS){
   return ['coverage.sensorModels должен содержать от 1 до 16 моделей физических датчиков.'];
  }
  const ids=new Set();
  const modelById=new Map();
  models.forEach((model,index)=>{
   const p='coverage.sensorModels['+index+']';
   if(!model||typeof model!=='object'||Array.isArray(model)){
    errors.push(p+': ожидается объект.');return;
   }
   const {id,source,timestamp,health,extrinsics,fieldOfView,calibration}=model;
   if(typeof id!=='string'||!id.trim()||id.length>128){
    errors.push(p+'.id должен быть непустой строкой до 128 символов.');
   }else if(ids.has(id)){
    errors.push(p+'.id повторяется.');
   }else{
    ids.add(id);modelById.set(id,model);
   }
   if(!['lidar','camera'].includes(source))errors.push(p+'.source должен быть lidar или camera; fused не является физическим датчиком.');
   if(!finite(timestamp)||!finite(frameTimestamp)||Math.abs(timestamp-frameTimestamp)>MAX_FUTURE_MS){
    errors.push(p+'.timestamp должен быть синхронизирован с кадром в пределах 250 мс.');
   }
   if(health!=='healthy')errors.push(p+'.health должен быть healthy.');
   if(!extrinsics||typeof extrinsics!=='object'||Array.isArray(extrinsics)){
    errors.push(p+'.extrinsics обязателен.');return;
   }
   if(extrinsics.referencePoint!=='tractor-rear-axle'){
    errors.push(p+'.extrinsics.referencePoint должен быть tractor-rear-axle.');
   }
   const position=extrinsics.position,orientation=extrinsics.orientation;
   if(!position||![position.x,position.y,position.z].every(finite)||
      position.x< -20||position.x>20||position.y< -10||position.y>10||position.z< -2||position.z>8){
    errors.push(p+'.extrinsics.position должен задавать x −20…20 м, y −10…10 м и z −2…8 м относительно задней оси тягача.');
   }
   if(!orientation||![orientation.yawDeg,orientation.pitchDeg,orientation.rollDeg].every(finite)||
      orientation.yawDeg< -180||orientation.yawDeg>180||
      orientation.pitchDeg< -90||orientation.pitchDeg>90||
      orientation.rollDeg< -180||orientation.rollDeg>180){
    errors.push(p+'.extrinsics.orientation должен задавать yaw ±180°, pitch ±90° и roll ±180°.');
   }
   if(!finite(extrinsics.positionUncertaintyM)||extrinsics.positionUncertaintyM<0.001||extrinsics.positionUncertaintyM>2){
    errors.push(p+'.extrinsics.positionUncertaintyM должен находиться в диапазоне 0,001–2 м.');
   }
   if(!finite(extrinsics.orientationUncertaintyDeg)||extrinsics.orientationUncertaintyDeg<0.001||extrinsics.orientationUncertaintyDeg>15){
    errors.push(p+'.extrinsics.orientationUncertaintyDeg должен находиться в диапазоне 0,001–15°.');
   }
   const minimumVerticalFov=source==='lidar'?0:1;
   if(!fieldOfView||typeof fieldOfView!=='object'||Array.isArray(fieldOfView)||
      !finite(fieldOfView.horizontalDeg)||fieldOfView.horizontalDeg<1||fieldOfView.horizontalDeg>360||
      !finite(fieldOfView.verticalDeg)||fieldOfView.verticalDeg<minimumVerticalFov||fieldOfView.verticalDeg>180){
    errors.push(p+'.fieldOfView должен задавать горизонтальный угол 1–360° и вертикальный '+minimumVerticalFov+'–180° для источника '+String(source)+'.');
   }
   if(!calibration||typeof calibration!=='object'||Array.isArray(calibration)||
      calibration.status!=='declared'||
      typeof calibration.id!=='string'||!calibration.id.trim()||calibration.id.length>128||
      typeof calibration.method!=='string'||!calibration.method.trim()||calibration.method.length>80){
    errors.push(p+'.calibration должен содержать status="declared", id и method; это декларация, а не независимая проверка калибровки.');
   }
  });
  for(const id of referencedSensorIds){
   if(!modelById.has(id))errors.push('coverage.sectors ссылается на неизвестный физический датчик: '+id+'.');
  }
  for(const id of ids){
   if(!referencedSensorIds.has(id))errors.push('coverage.sensorModels содержит неиспользуемый датчик: '+id+'.');
  }
  if(Array.isArray(coverage&&coverage.sectors)){
   coverage.sectors.forEach((sector,index)=>{
    if(!sector||!Array.isArray(sector.sensorIds))return;
    const modelsForSector=sector.sensorIds.map(id=>modelById.get(id)).filter(Boolean);
    if(['lidar','camera'].includes(sector.source)&&modelsForSector.some(model=>model.source!==sector.source)){
     errors.push('coverage.sectors['+index+']: source не совпадает с типом одного из указанных датчиков.');
    }
   });
  }
  return errors;
 }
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
  const referencedSensorIds=new Set();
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
   }else{
    const localIds=new Set();
    sensorIds.forEach(id=>{
     if(localIds.has(id))errors.push(p+'.sensorIds содержит повторный идентификатор '+id+'.');
     localIds.add(id);referencedSensorIds.add(id);
    });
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
  errors.push(...validateSensorModels(coverage,frameTimestamp,referencedSensorIds));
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
   sensorModels:coverage.sensorModels.map(model=>({
    id:model.id,source:model.source,health:model.health,
    extrinsics:{
     referencePoint:model.extrinsics.referencePoint,
     position:{x:model.extrinsics.position.x,y:model.extrinsics.position.y,z:model.extrinsics.position.z},
     orientation:{yawDeg:model.extrinsics.orientation.yawDeg,pitchDeg:model.extrinsics.orientation.pitchDeg,rollDeg:model.extrinsics.orientation.rollDeg},
     positionUncertaintyM:model.extrinsics.positionUncertaintyM,
     orientationUncertaintyDeg:model.extrinsics.orientationUncertaintyDeg
    },
    fieldOfView:{horizontalDeg:model.fieldOfView.horizontalDeg,verticalDeg:model.fieldOfView.verticalDeg},
    calibration:{id:model.calibration.id,method:model.calibration.method,status:model.calibration.status}
   })).sort((a,b)=>a.id.localeCompare(b.id)),
   sensorExtrinsicsDeclared:true,sensorExtrinsicsVerified:false,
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
    if(o.sensorIds!==undefined){
     if(!Array.isArray(o.sensorIds)||o.sensorIds.length<1||o.sensorIds.length>MAX_SENSOR_MODELS||
        o.sensorIds.some(id=>typeof id!=='string'||!id.trim()||id.length>128)||
        new Set(o.sensorIds).size!==o.sensorIds.length){
      errors.push(p+'.sensorIds должен содержать уникальные идентификаторы физических датчиков.');
     }else{
      const models=new Map((frame.coverage.sensorModels||[]).map(model=>[model.id,model]));
      for(const id of o.sensorIds){
       const model=models.get(id);
       if(!model)errors.push(p+'.sensorIds содержит неизвестный датчик '+id+'.');
       else if(o.source!=='fused'&&model.source!==o.source)errors.push(p+'.sensorIds не соответствует source объекта.');
      }
     }
    }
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
 return Object.freeze({validateFrame,validateCoverage,validateSensorModels,coverageSummary,toObstacles,MAX_AGE_MS,MAX_OBJECTS,MAX_RANGE_M,MAX_SENSOR_MODELS});
});
