(function(root,factory){
 'use strict';
 const api=factory();
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionPerception=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(){
 'use strict';
 const MAX_OBJECTS=300,MAX_AGE_MS=1500,MAX_FUTURE_MS=250,MAX_RANGE_M=60;
 const MAX_COVERAGE_SECTORS=32,MAX_SENSOR_MODELS=16,MAX_RAY_EVIDENCE=8192,MAX_RAY_SCANS=256,MAX_SCAN_HISTORY=64,MAX_RAY_RETURNS_PER_PULSE=8,MIN_COVERAGE_RANGE_M=50,MAX_NEAR_FIELD_RANGE_M=0.5;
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
 function validateRayEvidence(coverage,frameTimestamp){
  const rays=coverage&&coverage.rayEvidence;
  if(rays===undefined)return [];
  if(!Array.isArray(rays)||rays.length>MAX_RAY_EVIDENCE){
   return ['coverage.rayEvidence должен быть массивом не более чем из '+MAX_RAY_EVIDENCE+' лучей.'];
  }
  const errors=[];
  const models=new Map((Array.isArray(coverage.sensorModels)?coverage.sensorModels:[]).map(model=>[model&&model.id,model]));
  const ids=new Set();
  const pulseGroups=new Map();
  const scanModelValidationIds=new Set();
  const scanKeys=new Set();
  const scanSequenceKeys=new Map();
  const scanOrdinalByScanKey=new Map();
  const scanIdByOrdinalKey=new Map();
  rays.forEach((ray,index)=>{
   const p='coverage.rayEvidence['+index+']';
   if(!ray||typeof ray!=='object'||Array.isArray(ray)){
    errors.push(p+': ожидается объект.');return;
   }
   if(typeof ray.id!=='string'||!ray.id.trim()||ray.id.length>128){
    errors.push(p+'.id должен быть непустой строкой до 128 символов.');
   }else if(ids.has(ray.id)){
    errors.push(p+'.id повторяется.');
   }else ids.add(ray.id);
   if(typeof ray.sensorId!=='string'||!ray.sensorId.trim()||ray.sensorId.length>128){
    errors.push(p+'.sensorId должен указывать физический LiDAR.');
   }
   if(typeof ray.pulseId!=='string'||!ray.pulseId.trim()||ray.pulseId.length>128){
    errors.push(p+'.pulseId должен быть непустым идентификатором импульса до 128 символов.');
   }else{
    const group=pulseGroups.get(ray.pulseId)||[];group.push(ray);pulseGroups.set(ray.pulseId,group);
   }
   if(!Number.isInteger(ray.returnIndex)||ray.returnIndex<0||ray.returnIndex>=MAX_RAY_RETURNS_PER_PULSE){
    errors.push(p+'.returnIndex должен быть целым индексом 0–7.');
   }
   if(!Number.isInteger(ray.returnCount)||ray.returnCount<1||ray.returnCount>MAX_RAY_RETURNS_PER_PULSE){
    errors.push(p+'.returnCount должен задавать количество возвратов 1–8.');
   }else if(Number.isInteger(ray.returnIndex)&&ray.returnIndex>=ray.returnCount){
    errors.push(p+'.returnIndex должен быть меньше returnCount.');
   }
   const sensor=models.get(ray.sensorId);
   const hasScanId=ray.scanId!==undefined;
   const hasScanPlaneId=ray.scanPlaneId!==undefined;
   if(hasScanId!==hasScanPlaneId){
    errors.push(p+': scanId и scanPlaneId должны задаваться вместе.');
   }
   if(hasScanId&&
      (typeof ray.scanId!=='string'||!ray.scanId.trim()||ray.scanId.length>128||
       typeof ray.scanPlaneId!=='string'||!ray.scanPlaneId.trim()||ray.scanPlaneId.length>128)){
    errors.push(p+'.scanId/scanPlaneId должны быть непустыми строками до 128 символов.');
   }
   if(sensor&&sensor.source==='lidar'){
    const scanModel=sensor.scanModel;
    if(scanModel!==undefined){
     if(!scanModelValidationIds.has(sensor.id)){
      scanModelValidationIds.add(sensor.id);
      if(!scanModel||typeof scanModel!=='object'||Array.isArray(scanModel)||
         typeof scanModel.id!=='string'||!scanModel.id.trim()||scanModel.id.length>128||
         scanModel.mode!=='horizontal-sweep'||
         scanModel.coverageReference!=='declared-horizontal-fov'||
         !finite(scanModel.maxAngularGapDeg)||scanModel.maxAngularGapDeg<0.01||scanModel.maxAngularGapDeg>45||
         !Number.isInteger(scanModel.minimumAngularSamples)||scanModel.minimumAngularSamples<2||scanModel.minimumAngularSamples>MAX_RAY_EVIDENCE||
         !finite(scanModel.angularDedupToleranceDeg)||scanModel.angularDedupToleranceDeg<0.001||scanModel.angularDedupToleranceDeg>5||
         !['increasing','decreasing'].includes(scanModel.rotationDirection)||
         !finite(scanModel.maxScanDurationMs)||scanModel.maxScanDurationMs<1||scanModel.maxScanDurationMs>MAX_AGE_MS||
         !finite(scanModel.maxInterPulseGapMs)||scanModel.maxInterPulseGapMs<1||scanModel.maxInterPulseGapMs>MAX_FUTURE_MS||
         !finite(scanModel.maxInterScanGapMs)||scanModel.maxInterScanGapMs<1||scanModel.maxInterScanGapMs>MAX_AGE_MS||
         !finite(scanModel.maxScanAgeMs)||scanModel.maxScanAgeMs<1||scanModel.maxScanAgeMs>MAX_FUTURE_MS||
         !finite(scanModel.minAngularVelocityDegPerSec)||scanModel.minAngularVelocityDegPerSec<0.01||
         !finite(scanModel.maxAngularVelocityDegPerSec)||scanModel.maxAngularVelocityDegPerSec<=scanModel.minAngularVelocityDegPerSec||scanModel.maxAngularVelocityDegPerSec>100000||
         scanModel.status!=='declared'||!['manufacturer-spec','measured'].includes(scanModel.source)){
       errors.push(p+'.sensorId.scanModel должен объявлять горизонтальную модель, допустимые угловые промежутки, направление вращения, временные пределы скана/импульса/межсканового промежутка/возраста и диапазон угловой скорости, источник и status=declared.');
      }
     }
     if(!hasScanId||!hasScanPlaneId){
      errors.push(p+': датчик с scanModel требует scanId и scanPlaneId для каждого луча.');
     }
     if(!Number.isSafeInteger(ray.scanSequenceIndex)||ray.scanSequenceIndex<0||ray.scanSequenceIndex>1000000000){
      errors.push(p+'.scanSequenceIndex должен быть целым индексом последовательности 0–1000000000 для датчика с scanModel.');
     }
     if(!Number.isSafeInteger(ray.scanOrdinal)||ray.scanOrdinal<0||ray.scanOrdinal>1000000000){
      errors.push(p+'.scanOrdinal должен быть целым возрастающим номером скана 0–1000000000 для датчика с scanModel.');
     }
    }else if(hasScanId||hasScanPlaneId||ray.scanOrdinal!==undefined){
     errors.push(p+': scanId/scanPlaneId заданы без объявленной sensor.scanModel.');
    }
   }
   if(hasScanId&&typeof ray.scanId==='string'&&ray.scanId.trim()&&
      hasScanPlaneId&&typeof ray.scanPlaneId==='string'&&ray.scanPlaneId.trim()&&
      typeof ray.sensorId==='string'){
    scanKeys.add(JSON.stringify([ray.sensorId,ray.scanId,ray.scanPlaneId]));
    if(Number.isSafeInteger(ray.scanOrdinal)&&ray.scanOrdinal>=0){
     const scanKey=JSON.stringify([ray.sensorId,ray.scanPlaneId,ray.scanId]);
     const ordinalKey=JSON.stringify([ray.sensorId,ray.scanPlaneId,ray.scanOrdinal]);
     if(scanOrdinalByScanKey.has(scanKey)&&scanOrdinalByScanKey.get(scanKey)!==ray.scanOrdinal){
      errors.push(p+'.scanOrdinal должен совпадать у всех импульсов одного скана и плоскости.');
     }else scanOrdinalByScanKey.set(scanKey,ray.scanOrdinal);
     if(scanIdByOrdinalKey.has(ordinalKey)&&scanIdByOrdinalKey.get(ordinalKey)!==ray.scanId){
      errors.push(p+'.scanOrdinal не может одновременно обозначать разные scanId в одной плоскости датчика.');
     }else scanIdByOrdinalKey.set(ordinalKey,ray.scanId);
    }
    if(Number.isSafeInteger(ray.scanSequenceIndex)&&ray.scanSequenceIndex>=0){
     const sequenceKey=JSON.stringify([ray.sensorId,ray.scanId,ray.scanPlaneId,ray.scanSequenceIndex]);
     const previousPulse=scanSequenceKeys.get(sequenceKey);
     if(scanSequenceKeys.has(sequenceKey)&&previousPulse!==ray.pulseId){
      errors.push(p+'.scanSequenceIndex повторяется для разных импульсов в одном скане и плоскости.');
     }else scanSequenceKeys.set(sequenceKey,ray.pulseId);
    }
   }
   if(!sensor){
    errors.push(p+'.sensorId ссылается на неизвестный физический датчик.');
   }else if(sensor.source!=='lidar'){
    errors.push(p+'.sensorId должен ссылаться на LiDAR, а не на камеру.');
   }else{
    const beam=sensor.beamModel;
    if(!beam||typeof beam!=='object'||Array.isArray(beam)||
       typeof beam.id!=='string'||!beam.id.trim()||beam.id.length>128||
       beam.shape!=='elliptical-cone'||beam.divergenceConvention!=='full-angle'||
       !finite(beam.horizontalFullAngleDeg)||beam.horizontalFullAngleDeg<0.001||beam.horizontalFullAngleDeg>10||
       !finite(beam.verticalFullAngleDeg)||beam.verticalFullAngleDeg<0||beam.verticalFullAngleDeg>10||
       beam.status!=='declared'||!['manufacturer-spec','measured'].includes(beam.source)){
     errors.push(p+'.sensorId должен иметь объявленную beamModel с elliptical-cone, full-angle divergence, горизонтальным/вертикальным углами и источником manufacturer-spec или measured.');
    }
   }
   if(!finite(ray.timestamp)||!finite(frameTimestamp)||Math.abs(ray.timestamp-frameTimestamp)>MAX_FUTURE_MS){
    errors.push(p+'.timestamp должен быть синхронизирован с кадром в пределах 250 мс.');
   }
   if(!finite(ray.azimuthDeg)||ray.azimuthDeg< -180||ray.azimuthDeg>180||
      !finite(ray.elevationDeg)||ray.elevationDeg< -90||ray.elevationDeg>90){
    errors.push(p+'.azimuthDeg/elevationDeg должны задавать конечные углы в диапазонах ±180°/±90° в системе датчика.');
   }
   if(!finite(ray.rangeM)||ray.rangeM<0.05||ray.rangeM>MAX_RANGE_M){
    errors.push(p+'.rangeM должен находиться в диапазоне 0,05–60 м.');
   }
   if(!finite(ray.rangeUncertaintyM)||ray.rangeUncertaintyM<0.001||ray.rangeUncertaintyM>2){
    errors.push(p+'.rangeUncertaintyM должен задавать положительную границу 0,001–2 м.');
   }
   if(!finite(ray.angularUncertaintyDeg)||ray.angularUncertaintyDeg<0.001||ray.angularUncertaintyDeg>15){
    errors.push(p+'.angularUncertaintyDeg должен задавать положительную границу 0,001–15°.');
   }
   if(ray.measurementStatus!=='valid'){
    errors.push(p+'.measurementStatus должен явно подтверждать valid measurement.');
   }
   if(!['hit','no-return'].includes(ray.returnType)){
    errors.push(p+'.returnType должен быть hit или no-return.');
   }
   if(ray.returnType==='no-return'&&ray.noReturnReason!=='valid-no-return'){
    errors.push(p+'.noReturnReason должен явно подтверждать valid-no-return.');
   }
   if(ray.returnType==='hit'&&ray.noReturnReason!==undefined){
    errors.push(p+'.noReturnReason допустим только для no-return.');
   }
   if(sensor&&sensor.source==='lidar'&&finite(ray.azimuthDeg)&&finite(ray.elevationDeg)&&
      finite(ray.angularUncertaintyDeg)&&sensor.fieldOfView){
    const beam=sensor.beamModel||{};
    const extrinsicAngle=finite(sensor.extrinsics&&sensor.extrinsics.orientationUncertaintyDeg)?sensor.extrinsics.orientationUncertaintyDeg:0;
    const horizontalMargin=ray.angularUncertaintyDeg+extrinsicAngle+
     (finite(beam.horizontalFullAngleDeg)?beam.horizontalFullAngleDeg/2:0);
    const verticalScanPlaneMargin=ray.angularUncertaintyDeg+extrinsicAngle;
    const verticalVolumeMargin=verticalScanPlaneMargin+
     (finite(beam.verticalFullAngleDeg)?beam.verticalFullAngleDeg/2:0);
    const horizontalFov=sensor.fieldOfView.horizontalDeg;
    const halfHorizontal=horizontalFov/2;
    if(horizontalFov<360&&Math.abs(ray.azimuthDeg)+horizontalMargin>halfHorizontal+1e-6){
     errors.push(p+': угловая граница луча с учётом погрешности монтажа и половины расходимости выходит за заявленный горизонтальный FOV LiDAR.');
    }
    const verticalFov=sensor.fieldOfView.verticalDeg;
    const verticalWithin=verticalFov===0?
     Math.abs(ray.elevationDeg)<=verticalScanPlaneMargin+1e-6:
     (verticalFov===180||Math.abs(ray.elevationDeg)+verticalVolumeMargin<=verticalFov/2+1e-6);
    if(!verticalWithin){
     errors.push(p+': угловая граница луча с учётом погрешности монтажа и расходимости выходит за заявленный вертикальный FOV LiDAR.');
    }
   }
   if(sensor&&sensor.source==='lidar'&&sensor.extrinsics&&sensor.extrinsics.orientation&&
      finite(ray.azimuthDeg)&&finite(ray.elevationDeg)){
    const orientation=sensor.extrinsics.orientation;
    const rotation=rotationMatrix(
     orientation.yawDeg*Math.PI/180,
     orientation.pitchDeg*Math.PI/180,
     orientation.rollDeg*Math.PI/180
    );
    const azimuth=ray.azimuthDeg*Math.PI/180,elevation=ray.elevationDeg*Math.PI/180;
    const direction=multiplyMatrixVector(rotation,[
     Math.cos(elevation)*Math.cos(azimuth),
     Math.cos(elevation)*Math.sin(azimuth),
     Math.sin(elevation)
    ]);
    const horizontalMagnitude=Math.hypot(direction[0],direction[1]);
    if(horizontalMagnitude<1e-6){
     errors.push(p+': вертикальный луч не имеет определённого горизонтального направления для секторной карты.');
    }else{
     const sensorPosition=sensor.extrinsics.position;
     const endpointX=sensorPosition.x+ray.rangeM*direction[0];
     const endpointY=sensorPosition.y+ray.rangeM*direction[1];
     const endpointRadius=Math.hypot(endpointX,endpointY);
     const beam=sensor.beamModel||{};
     const beamHalfAngleDeg=finite(beam.horizontalFullAngleDeg)?beam.horizontalFullAngleDeg/2:0;
     const combinedHorizontalHalfAngleDeg=ray.angularUncertaintyDeg+sensor.extrinsics.orientationUncertaintyDeg+beamHalfAngleDeg;
     const combinedHorizontalHalfAngleRad=Math.min(89,combinedHorizontalHalfAngleDeg)*Math.PI/180;
     const upperRange=ray.rangeM+ray.rangeUncertaintyM;
     const endpointUncertainty=sensor.extrinsics.positionUncertaintyM+ray.rangeUncertaintyM+
      2*upperRange*Math.sin(combinedHorizontalHalfAngleRad/2);
     const radialLower=Math.max(0,endpointRadius-endpointUncertainty);
     const radialUpper=endpointRadius+endpointUncertainty;
     const angularMarginDeg=endpointRadius<=endpointUncertainty?180:
      Math.asin(Math.min(1,endpointUncertainty/endpointRadius))*180/Math.PI;
     const bearing=(Math.atan2(endpointY,endpointX)*180/Math.PI+360)%360;
     const sectorIntersects=(sector)=>{
      if(angularMarginDeg>=180)return true;
      const start=bearing-angularMarginDeg,end=bearing+angularMarginDeg;
      const intervals=start<0?[[0,end],[start+360,360]]:
       end>=360?[[start,360],[0,end-360]]:[[start,end]];
      return intervals.some(([a,b])=>b>=sector.startDeg-1e-6&&a<sector.endDeg-1e-6);
     };
     const possibleSectors=(Array.isArray(coverage.sectors)?coverage.sectors:[]).filter(sector=>
      sector&&finite(sector.startDeg)&&finite(sector.endDeg)&&sectorIntersects(sector)
     );
     if(!possibleSectors.length){
      errors.push(p+': неопределённый конец луча не попадает ни в один сектор относительно задней оси тягача.');
     }else{
      if(possibleSectors.some(sector=>!Array.isArray(sector.sensorIds)||!sector.sensorIds.includes(ray.sensorId))){
       errors.push(p+': хотя бы один сектор в пределах неопределённости конца луча не связан с этим LiDAR.');
      }
      if(possibleSectors.some(sector=>radialLower<sector.minRangeM-1e-6||radialUpper>sector.maxRangeM+1e-6)){
       errors.push(p+': интервал дальности от задней оси с учётом положения датчика и неопределённости выходит за заявленный диапазон сектора.');
      }
     }
    }
   }
  });
  for(const [pulseId,group] of pulseGroups){
   const first=group[0];
   if(!Number.isInteger(first.returnCount)||first.returnCount<1||first.returnCount>MAX_RAY_RETURNS_PER_PULSE)continue;
   if(group.length!==first.returnCount){
    errors.push('Импульс '+pulseId+': число записей не совпадает с returnCount.');
   }
   const indices=new Set();
   for(const ray of group){
    if(ray.sensorId!==first.sensorId||ray.returnCount!==first.returnCount||
       ray.scanId!==first.scanId||ray.scanPlaneId!==first.scanPlaneId||
       ray.scanSequenceIndex!==first.scanSequenceIndex||ray.scanOrdinal!==first.scanOrdinal||
       !finite(ray.timestamp)||Math.abs(ray.timestamp-first.timestamp)>1e-3||
       !finite(ray.azimuthDeg)||Math.abs(ray.azimuthDeg-first.azimuthDeg)>1e-6||
       !finite(ray.elevationDeg)||Math.abs(ray.elevationDeg-first.elevationDeg)>1e-6||
       !finite(ray.angularUncertaintyDeg)||Math.abs(ray.angularUncertaintyDeg-first.angularUncertaintyDeg)>1e-6){
     errors.push('Импульс '+pulseId+': возвраты должны иметь один датчик, время, направление, угловую неопределённость и returnCount.');
     break;
    }
    if(Number.isInteger(ray.returnIndex)){
     if(indices.has(ray.returnIndex))errors.push('Импульс '+pulseId+': returnIndex повторяется.');
     indices.add(ray.returnIndex);
    }
   }
   if(group.some(ray=>ray.returnType==='no-return')){
    if(group.length!==1||first.returnCount!==1||first.returnIndex!==0){
     errors.push('Импульс '+pulseId+': no-return не может смешиваться с hit или несколькими возвратами.');
    }
   }else if(group.every(ray=>ray.returnType==='hit')){
    if(indices.size!==first.returnCount||Array.from({length:first.returnCount},(_,index)=>indices.has(index)).some(present=>!present)){
     errors.push('Импульс '+pulseId+': индексы многократных возвратов должны быть непрерывными от 0 до returnCount−1.');
    }
    const ordered=group.slice().sort((a,b)=>a.returnIndex-b.returnIndex);
    for(let index=1;index<ordered.length;index++){
     if(ordered[index].rangeM<ordered[index-1].rangeM-1e-6){
      errors.push('Импульс '+pulseId+': дальность возвратов должна быть неубывающей по returnIndex.');break;
     }
    }
   }
  }
  if(scanKeys.size>MAX_RAY_SCANS){
   errors.push('coverage.rayEvidence содержит больше '+MAX_RAY_SCANS+' отдельных сканов/плоскостей.');
  }
  return errors;
 }
 function validateScanHistory(coverage,frameTimestamp){
  const history=coverage&&coverage.scanHistory;
  if(history===undefined)return [];
  const errors=[];
  if(!history||typeof history!=='object'||Array.isArray(history)){
   return ['coverage.scanHistory должен быть объектом с complete и previousScans.'];
  }
  if(typeof history.complete!=='boolean')errors.push('coverage.scanHistory.complete должен явно быть boolean.');
  if(!Array.isArray(history.previousScans)||history.previousScans.length>MAX_SCAN_HISTORY){
   errors.push('coverage.scanHistory.previousScans должен содержать не более '+MAX_SCAN_HISTORY+' предыдущих сканов.');
   return errors;
  }
  const models=new Map((Array.isArray(coverage.sensorModels)?coverage.sensorModels:[]).map(model=>[model&&model.id,model]));
  const ids=new Set(),ordinals=new Set();
  const currentRays=(Array.isArray(coverage.rayEvidence)?coverage.rayEvidence:[])
   .filter(ray=>ray&&typeof ray.sensorId==='string'&&typeof ray.scanId==='string'&&typeof ray.scanPlaneId==='string');
  const currentIds=new Set(currentRays.map(ray=>JSON.stringify([ray.sensorId,ray.scanPlaneId,ray.scanId])));
  const currentOrdinals=new Map(currentRays
   .filter(ray=>Number.isSafeInteger(ray.scanOrdinal))
   .map(ray=>[JSON.stringify([ray.sensorId,ray.scanPlaneId,ray.scanOrdinal]),ray.scanId]));
  history.previousScans.forEach((scan,index)=>{
   const p='coverage.scanHistory.previousScans['+index+']';
   if(!scan||typeof scan!=='object'||Array.isArray(scan)){
    errors.push(p+': ожидается объект.');return;
   }
   const {sensorId,scanPlaneId,scanId,scanOrdinal,firstTimestamp,lastTimestamp,pulseCount,firstSequenceIndex,lastSequenceIndex}=scan;
   if(typeof sensorId!=='string'||!sensorId.trim()||sensorId.length>128||
      typeof scanPlaneId!=='string'||!scanPlaneId.trim()||scanPlaneId.length>128||
      typeof scanId!=='string'||!scanId.trim()||scanId.length>128){
    errors.push(p+': sensorId, scanPlaneId и scanId должны быть непустыми строками до 128 символов.');
   }
   const model=models.get(sensorId);
   if(!model||model.source!=='lidar'||!model.scanModel)errors.push(p+'.sensorId должен ссылаться на LiDAR с объявленной scanModel.');
   if(!Number.isSafeInteger(scanOrdinal)||scanOrdinal<0||scanOrdinal>1000000000){
    errors.push(p+'.scanOrdinal должен быть целым числом 0–1000000000.');
   }
   if(!finite(firstTimestamp)||!finite(lastTimestamp)||firstTimestamp>lastTimestamp){
    errors.push(p+'.firstTimestamp/lastTimestamp должны быть конечными и образовывать непустой интервал времени.');
   }else if(finite(frameTimestamp)&&(
      lastTimestamp>frameTimestamp+MAX_FUTURE_MS||
      frameTimestamp-lastTimestamp>MAX_AGE_MS+MAX_FUTURE_MS
   )){
    errors.push(p+'.lastTimestamp выходит за допустимое временное окно истории кадра.');
   }
   if(!Number.isInteger(pulseCount)||pulseCount<1||pulseCount>MAX_RAY_EVIDENCE){
    errors.push(p+'.pulseCount должен быть целым числом 1–'+MAX_RAY_EVIDENCE+'.');
   }
   if(!Number.isSafeInteger(firstSequenceIndex)||firstSequenceIndex<0||
      !Number.isSafeInteger(lastSequenceIndex)||lastSequenceIndex<firstSequenceIndex){
    errors.push(p+'.firstSequenceIndex/lastSequenceIndex должны быть упорядоченными целыми индексами.');
   }
   if(typeof sensorId==='string'&&typeof scanPlaneId==='string'&&typeof scanId==='string'){
    const idKey=JSON.stringify([sensorId,scanPlaneId,scanId]);
    const ordinalKey=JSON.stringify([sensorId,scanPlaneId,scanOrdinal]);
    if(ids.has(idKey))errors.push(p+': предыдущий scanId повторяется.');
    ids.add(idKey);
    if(currentIds.has(idKey))errors.push(p+': scanHistory не может повторять scanId текущего кадра.');
    if(Number.isSafeInteger(scanOrdinal)){
     if(ordinals.has(ordinalKey))errors.push(p+': scanOrdinal повторяется в одной плоскости датчика.');
     ordinals.add(ordinalKey);
     if(currentOrdinals.has(ordinalKey)&&currentOrdinals.get(ordinalKey)!==scanId){
      errors.push(p+': scanOrdinal не может одновременно обозначать другой scanId текущего кадра.');
     }
    }
   }
  });
  return errors;
 }
 function validateScanSynchronization(coverage){
  const config=coverage&&coverage.scanSynchronization;
  if(config===undefined)return [];
  const errors=[];
  if(!config||typeof config!=='object'||Array.isArray(config)){
   return ['coverage.scanSynchronization должен быть объектом с общей временной базой и обязательными плоскостями.'];
  }
  if(config.status!=='declared')errors.push('coverage.scanSynchronization.status должен быть declared.');
  if(typeof config.clockDomainId!=='string'||!config.clockDomainId.trim()||config.clockDomainId.length>128){
   errors.push('coverage.scanSynchronization.clockDomainId должен явно задавать общий домен часов до 128 символов.');
  }
  if(config.timestampBasis!=='unix-epoch-ms'){
   errors.push('coverage.scanSynchronization.timestampBasis должен быть unix-epoch-ms; сравнение независимых часов без преобразования запрещено.');
  }
  if(!finite(config.frameTimestampUncertaintyMs)||config.frameTimestampUncertaintyMs<0.001||config.frameTimestampUncertaintyMs>250){
   errors.push('coverage.scanSynchronization.frameTimestampUncertaintyMs должен задавать положительную неопределённость 0,001–250 мс.');
  }
  if(!finite(config.maxInterSensorSkewMs)||config.maxInterSensorSkewMs<1||config.maxInterSensorSkewMs>250){
   errors.push('coverage.scanSynchronization.maxInterSensorSkewMs должен находиться в диапазоне 1–250 мс.');
  }
  if(!finite(config.maxInterPlaneSkewMs)||config.maxInterPlaneSkewMs<1||config.maxInterPlaneSkewMs>250){
   errors.push('coverage.scanSynchronization.maxInterPlaneSkewMs должен находиться в диапазоне 1–250 мс.');
  }
  if(!Array.isArray(config.requiredPlanes)||config.requiredPlanes.length<2||config.requiredPlanes.length>64){
   errors.push('coverage.scanSynchronization.requiredPlanes должен содержать от 2 до 64 обязательных пар sensorId/scanPlaneId.');
   return errors;
  }
  const models=new Map((Array.isArray(coverage.sensorModels)?coverage.sensorModels:[]).map(model=>[model&&model.id,model]));
  const seen=new Set();
  config.requiredPlanes.forEach((plane,index)=>{
   const p='coverage.scanSynchronization.requiredPlanes['+index+']';
   if(!plane||typeof plane!=='object'||Array.isArray(plane)||
      typeof plane.sensorId!=='string'||!plane.sensorId.trim()||plane.sensorId.length>128||
      typeof plane.scanPlaneId!=='string'||!plane.scanPlaneId.trim()||plane.scanPlaneId.length>128){
    errors.push(p+' должен содержать непустые sensorId и scanPlaneId до 128 символов.');
    return;
   }
   const key=JSON.stringify([plane.sensorId,plane.scanPlaneId]);
   if(seen.has(key))errors.push(p+': обязательная плоскость повторяется.');
   seen.add(key);
   const sensor=models.get(plane.sensorId);
   if(!sensor||sensor.source!=='lidar'||!sensor.scanModel){
    errors.push(p+'.sensorId должен ссылаться на LiDAR с объявленной scanModel.');
   }else if(!finite(sensor.timestampUncertaintyMs)||sensor.timestampUncertaintyMs<0.001||sensor.timestampUncertaintyMs>250){
    errors.push(p+'.sensorId должен объявлять timestampUncertaintyMs в диапазоне 0,001–250 мс.');
   }
  });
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
   if(start<coveredUntil-1e-3){
    errors.push('coverage.sectors содержит перекрывающиеся угловые интервалы около '+start.toFixed(3)+'°.');
    break;
   }
   coveredUntil=Math.max(coveredUntil,end);
  }
  if(coveredUntil<360-1e-3)errors.push('coverage.sectors не покрывает полный круг 360°.');
  errors.push(...validateSensorModels(coverage,frameTimestamp,referencedSensorIds));
  errors.push(...validateRayEvidence(coverage,frameTimestamp));
  errors.push(...validateScanHistory(coverage,frameTimestamp));
  errors.push(...validateScanSynchronization(coverage));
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
    beamModel:model.beamModel?{...model.beamModel}:null,
    scanModel:model.scanModel?{...model.scanModel}:null,
    timestampUncertaintyMs:finite(model.timestampUncertaintyMs)?model.timestampUncertaintyMs:null,
    calibration:{id:model.calibration.id,method:model.calibration.method,status:model.calibration.status}
   })).sort((a,b)=>a.id.localeCompare(b.id)),
   sensorExtrinsicsDeclared:true,sensorExtrinsicsVerified:false,
   scanSynchronization:coverage.scanSynchronization?{
    ...coverage.scanSynchronization,
    requiredPlanes:coverage.scanSynchronization.requiredPlanes.map(plane=>({...plane}))
   }:null,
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
  const verticalPoseFields=vp?[
   vp.verticalDatum,vp.referenceHeightM,vp.referenceHeightUncertaintyM,
   vp.pitchDeg,vp.rollDeg,vp.attitudeUncertaintyDeg
  ]:[];
  if(vp&&verticalPoseFields.some(value=>value!==undefined)){
   if(vp.verticalDatum!=='map-ground'){
    errors.push('vehiclePose.verticalDatum должен быть map-ground для проверки вертикального FOV.');
   }
   if(!finite(vp.referenceHeightM)||vp.referenceHeightM< -2||vp.referenceHeightM>10){
    errors.push('vehiclePose.referenceHeightM должен задавать высоту центра задней оси над map-ground в диапазоне −2…10 м.');
   }
   if(!finite(vp.referenceHeightUncertaintyM)||vp.referenceHeightUncertaintyM<0.001||vp.referenceHeightUncertaintyM>2){
    errors.push('vehiclePose.referenceHeightUncertaintyM должен задавать положительную границу 0,001–2 м.');
   }
   if(!finite(vp.pitchDeg)||vp.pitchDeg< -45||vp.pitchDeg>45||
      !finite(vp.rollDeg)||vp.rollDeg< -45||vp.rollDeg>45){
    errors.push('vehiclePose.pitchDeg и rollDeg должны находиться в диапазоне −45…45°.');
   }
   if(!finite(vp.attitudeUncertaintyDeg)||vp.attitudeUncertaintyDeg<0.001||vp.attitudeUncertaintyDeg>15){
    errors.push('vehiclePose.attitudeUncertaintyDeg должен задавать положительную границу 0,001–15°.');
   }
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
     if(!finite(range&&range.uncertainty)||range.uncertainty<0||range.uncertainty>2){
      errors.push(p+'.verticalRange.uncertainty должен явно задавать границу 0–2 м.');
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
 function normalizeDegrees(value){return ((value+540)%360)-180;}
 function objectPolygon2D(object){
  const pose=object.pose,dim=object.dimensions;
  const c=Math.cos(pose.heading),s=Math.sin(pose.heading),hl=dim.length/2,hw=dim.width/2;
  return [
   {x:pose.x-hl*c+hw*s,y:pose.y-hl*s-hw*c},
   {x:pose.x+hl*c+hw*s,y:pose.y+hl*s-hw*c},
   {x:pose.x+hl*c-hw*s,y:pose.y+hl*s+hw*c},
   {x:pose.x-hl*c-hw*s,y:pose.y-hl*s+hw*c}
  ];
 }
 function segmentPolygonIntersectionParameters(start,end,polygon){
  const values=[];
  for(let i=0;i<polygon.length;i++){
   const a=polygon[i],b=polygon[(i+1)%polygon.length];
   const rx=end.x-start.x,ry=end.y-start.y,sx=b.x-a.x,sy=b.y-a.y;
   const denominator=rx*sy-ry*sx;
   if(Math.abs(denominator)<1e-12)continue;
   const qx=a.x-start.x,qy=a.y-start.y;
   const t=(qx*sy-qy*sx)/denominator,u=(qx*ry-qy*rx)/denominator;
   if(t>1e-4&&t<1-1e-4&&u>=0&&u<=1)values.push(t);
  }
  return [...new Set(values)].sort((a,b)=>a-b);
 }
 function rotationMatrix(yaw,pitch,roll){
  const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch),cr=Math.cos(roll),sr=Math.sin(roll);
  return [
   [cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
   [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],
   [-sp,cp*sr,cp*cr]
  ];
 }
 function multiplyMatrices(a,b){
  return a.map(row=>b[0].map((_,j)=>row.reduce((sum,value,k)=>sum+value*b[k][j],0)));
 }
 function multiplyMatrixVector(matrix,vector){
  return matrix.map(row=>row.reduce((sum,value,index)=>sum+value*vector[index],0));
 }
 function transposeMultiplyMatrixVector(matrix,vector){
  return matrix[0].map((_,column)=>matrix.reduce((sum,row,index)=>sum+row[column]*vector[index],0));
 }
 function verticalPoseAvailable(vehiclePose){
  return !!vehiclePose&&vehiclePose.verticalDatum==='map-ground'&&
   [vehiclePose.x,vehiclePose.y,vehiclePose.heading,vehiclePose.referenceHeightM,
    vehiclePose.referenceHeightUncertaintyM,vehiclePose.pitchDeg,vehiclePose.rollDeg,
    vehiclePose.attitudeUncertaintyDeg].every(finite);
 }
 function vehicleLocalPointToMap(vehiclePose,x,y,mapGroundZ){
  const rotation=rotationMatrix(vehiclePose.heading,vehiclePose.pitchDeg*Math.PI/180,vehiclePose.rollDeg*Math.PI/180);
  const verticalCoefficient=rotation[2][2];
  if(Math.abs(verticalCoefficient)<1e-6)return null;
  const localZ=(mapGroundZ-vehiclePose.referenceHeightM-rotation[2][0]*x-rotation[2][1]*y)/verticalCoefficient;
  const offset=multiplyMatrixVector(rotation,[x,y,localZ]);
  return {x:vehiclePose.x+offset[0],y:vehiclePose.y+offset[1],z:vehiclePose.referenceHeightM+offset[2]};
 }
 function sensorPositionInMap(sensor,vehiclePose){
  const position=sensor.extrinsics.position;
  const rotation=rotationMatrix(vehiclePose.heading,vehiclePose.pitchDeg*Math.PI/180,vehiclePose.rollDeg*Math.PI/180);
  const offset=multiplyMatrixVector(rotation,[position.x,position.y,position.z]);
  return {x:vehiclePose.x+offset[0],y:vehiclePose.y+offset[1],z:vehiclePose.referenceHeightM+offset[2]};
 }
 function assessVerticalFov(sensor,object,vehiclePose){
  if(!verticalPoseAvailable(vehiclePose)||!object.verticalRange) return {
   status:'not-assessed',possible:false,centerWithin:false
  };
  const position=sensor.extrinsics.position,orientation=sensor.extrinsics.orientation;
  const vehicleRotation=rotationMatrix(vehiclePose.heading,
   vehiclePose.pitchDeg*Math.PI/180,vehiclePose.rollDeg*Math.PI/180);
  const sensorRotation=rotationMatrix(orientation.yawDeg*Math.PI/180,
   orientation.pitchDeg*Math.PI/180,orientation.rollDeg*Math.PI/180);
  const combinedRotation=multiplyMatrices(vehicleRotation,sensorRotation);
  const sensorWorld=sensorPositionInMap(sensor,vehiclePose);
  const range=object.verticalRange;
  const centerZ=(range.zMin+range.zMax)/2;
  const centerTarget=vehicleLocalPointToMap(vehiclePose,object.pose.x,object.pose.y,centerZ);
  if(!centerTarget)return {
   status:'not-assessed',possible:false,centerWithin:false
  };
  // verticalRange is map-ground referenced: top and bottom share one world XY center.
  const targets=[range.zMin,range.zMax].map(z=>({x:centerTarget.x,y:centerTarget.y,z}));
  const vectors=targets.map(target=>[
   target.x-sensorWorld.x,target.y-sensorWorld.y,target.z-sensorWorld.z
  ]);
  const angles=vectors.map(vector=>{
   const local=transposeMultiplyMatrixVector(combinedRotation,vector);
   return Math.atan2(local[2],Math.hypot(local[0],local[1]))*180/Math.PI;
  });
  const centerVector=transposeMultiplyMatrixVector(combinedRotation,[
   centerTarget.x-sensorWorld.x,centerTarget.y-sensorWorld.y,centerTarget.z-sensorWorld.z
  ]);
  const centerAngle=Math.atan2(centerVector[2],Math.hypot(centerVector[0],centerVector[1]))*180/Math.PI;
  const distance=Math.hypot(centerTarget.x-sensorWorld.x,centerTarget.y-sensorWorld.y);
  if(!Number.isFinite(distance)||distance<1e-6)return {
   status:'not-assessed',possible:false,centerWithin:false
  };
  const objectRadius=Math.hypot(object.dimensions.length/2,object.dimensions.width/2);
  const objectAngularRadius=distance<=objectRadius?90:Math.asin(Math.min(1,objectRadius/distance))*180/Math.PI;
  const angularRange=[Math.min(...angles)-objectAngularRadius,Math.max(...angles)+objectAngularRadius];
  const attitudeUncertaintyRad=vehiclePose.attitudeUncertaintyDeg*Math.PI/180;
  const sensorLeverArm=Math.hypot(position.x,position.y,position.z);
  const attitudePositionUncertainty=2*sensorLeverArm*Math.sin(attitudeUncertaintyRad/2);
  const combinedPositionUncertainty=sensor.extrinsics.positionUncertaintyM+
   vehiclePose.referenceHeightUncertaintyM+range.uncertainty+attitudePositionUncertainty;
  const positionMargin=distance<=combinedPositionUncertainty?90:
   Math.asin(Math.min(1,combinedPositionUncertainty/distance))*180/Math.PI;
  const angularMargin=sensor.extrinsics.orientationUncertaintyDeg+
   vehiclePose.attitudeUncertaintyDeg+positionMargin;
  const halfFov=sensor.fieldOfView.verticalDeg/2;
  const possible=angularRange[1]>=-halfFov-angularMargin&&angularRange[0]<=halfFov+angularMargin;
  const centerWithin=Math.abs(centerAngle)+angularMargin<=halfFov;
  return {
   status:possible?'possible-vertical-fov-overlap':'outside-declared-vertical-fov',
   possible,centerWithin,verticalAngleRangeDeg:angularRange,centerAngleDeg:centerAngle,
   angularMarginDeg:angularMargin,halfVerticalFovDeg:halfFov,
   scanPlaneOnly:sensor.fieldOfView.verticalDeg===0
  };
 }
 function normalizeScanAzimuthDeg(angle){
  return ((angle+180)%360+360)%360-180;
 }
 function signedScanAngularDeltaDeg(from,to){
  return normalizeScanAzimuthDeg(to-from);
 }
 function assessCrossScanContinuity(coverage,scans){
  const history=coverage&&coverage.scanHistory;
  const base={
   pairCount:0,issueCount:0,missingScanCount:0,maxInterScanGapMsObserved:null,
   pairs:[],historyCompleteDeclared:history?.complete===true,scanContinuityVerified:false,
   note:'Сравнение scanOrdinal и временных интервалов проверяет только переданные сводки; оно не подтверждает непрерывность аппаратного сканирования или синхронизацию часов.'
  };
  if(!history)return {...base,status:'not-assessed-history-unavailable',assessed:false};
  if(history.complete!==true)return {...base,status:'not-assessed-history-incomplete',assessed:false};
  const groups=new Map();
  const add=(record,current)=>{
   const key=JSON.stringify([record.sensorId,record.scanPlaneId]);
   if(!groups.has(key))groups.set(key,[]);
   groups.get(key).push({...record,current});
  };
  (history.previousScans||[]).forEach(scan=>add(scan,false));
  scans.forEach(scan=>add({
   sensorId:scan.sensorId,scanPlaneId:scan.scanPlaneId,scanId:scan.scanId,
   scanOrdinal:scan.scanOrdinal,firstTimestamp:scan.firstTimestamp,lastTimestamp:scan.lastTimestamp,
   pulseCount:scan.pulseCount,firstSequenceIndex:scan.firstSequenceIndex,lastSequenceIndex:scan.lastSequenceIndex
  },true));
  const pairs=[];
  let issueCount=0,missingScanCount=0,maxGap=null,unpairedGroupCount=0,missingCurrentScanGroupCount=0;
  for(const records of groups.values()){
   records.sort((a,b)=>a.scanOrdinal-b.scanOrdinal);
   if(!records.some(record=>record.current)){
    // Historical transitions cannot establish freshness for a sensor plane
    // that did not contribute a scan to the current frame.
    missingCurrentScanGroupCount++;
    issueCount++;
    unpairedGroupCount++;
    continue;
   }
   if(records.length<2){unpairedGroupCount++;continue;}
   const sensor=Array.isArray(coverage.sensorModels)?
    coverage.sensorModels.find(model=>model&&model.id===records[0].sensorId):null;
   const maxAllowed=sensor?.scanModel?.maxInterScanGapMs;
   for(let index=1;index<records.length;index++){
    const previous=records[index-1],current=records[index];
    const ordinalDelta=current.scanOrdinal-previous.scanOrdinal;
    const gapMs=current.firstTimestamp-previous.lastTimestamp;
    const warnings=[];
    if(ordinalDelta<=0)warnings.push('scan-ordinal-not-increasing');
    else if(ordinalDelta>1){warnings.push('scan-ordinal-gap');missingScanCount+=ordinalDelta-1;}
    if(gapMs<=0)warnings.push('scan-time-overlap-or-order-mismatch');
    else{
     maxGap=maxGap===null?gapMs:Math.max(maxGap,gapMs);
     if(finite(maxAllowed)&&gapMs>maxAllowed)warnings.push('inter-scan-gap-exceeded');
    }
    if(previous.scanId===current.scanId)warnings.push('duplicate-scan-id');
    if(warnings.length)issueCount++;
    pairs.push({
     sensorId:current.sensorId,scanPlaneId:current.scanPlaneId,
     previousScanId:previous.scanId,currentScanId:current.scanId,
     previousScanOrdinal:previous.scanOrdinal,currentScanOrdinal:current.scanOrdinal,
     ordinalDelta,gapMs,maxAllowedGapMs:finite(maxAllowed)?maxAllowed:null,
     previousIsCurrentFrame:previous.current,currentIsCurrentFrame:current.current,warnings
    });
   }
  }
  const pairCount=pairs.length;
  const status=issueCount?'inter-scan-discontinuity':pairCount?'within-declared-inter-scan-limits':'not-assessed-no-predecessor';
  return {...base,status,assessed:pairCount>0,pairCount,issueCount,missingScanCount,maxInterScanGapMsObserved:maxGap,pairs,unpairedGroupCount,missingCurrentScanGroupCount};
 }
 function assessScanSynchronization(coverage,scans,frameTimestamp){
  const config=coverage&&coverage.scanSynchronization;
  const base={
   configured:!!config,assessed:false,status:'not-assessed-configuration-unavailable',
   clockDomainId:config&&typeof config.clockDomainId==='string'?config.clockDomainId:null,
   timestampBasis:config&&config.timestampBasis||null,
   requiredPlaneCount:Array.isArray(config&&config.requiredPlanes)?config.requiredPlanes.length:0,
   presentRequiredPlaneCount:0,missingRequiredPlaneCount:0,staleRequiredScanCount:0,
   interSensorSkewIssueCount:0,interPlaneSkewIssueCount:0,
   maxInterSensorSkewMsObserved:null,maxInterPlaneSkewMsObserved:null,
   maxInterSensorSkewUpperBoundMsObserved:null,maxInterPlaneSkewUpperBoundMsObserved:null,
   maxRequiredScanAgeMsObserved:null,planes:[],pairs:[],
   scanSynchronizationVerified:false,
   note:'Сравнение метаданных текущих сканов использует объявленный общий домен времени; оно не подтверждает аппаратную синхронизацию часов или физическую одновременность измерений.'
  };
  if(!config||!Array.isArray(config.requiredPlanes))return base;
  const models=new Map((Array.isArray(coverage.sensorModels)?coverage.sensorModels:[]).map(model=>[model&&model.id,model]));
  const entries=[];
  for(const required of config.requiredPlanes){
   const matches=scans.filter(scan=>scan.sensorId===required.sensorId&&scan.scanPlaneId===required.scanPlaneId);
   if(!matches.length){
    base.missingRequiredPlaneCount++;
    base.planes.push({sensorId:required.sensorId,scanPlaneId:required.scanPlaneId,status:'missing-current-scan',currentScanCount:0,scanAgeMs:null});
    continue;
   }
   const ordered=matches.slice().sort((a,b)=>a.scanOrdinal-b.scanOrdinal||a.lastTimestamp-b.lastTimestamp);
   const scan=ordered[ordered.length-1];
   const sensor=models.get(required.sensorId);
   const midpoint=(scan.firstTimestamp+scan.lastTimestamp)/2;
   const age=finite(frameTimestamp)?frameTimestamp-scan.lastTimestamp:null;
   const sensorTimeUncertainty=sensor.timestampUncertaintyMs;
   const totalAgeUncertainty=sensorTimeUncertainty+config.frameTimestampUncertaintyMs;
   const ageLowerBound=age===null?null:age-totalAgeUncertainty;
   const ageUpperBound=age===null?null:age+totalAgeUncertainty;
   const stale=ageUpperBound!==null&&finite(sensor&&sensor.scanModel&&sensor.scanModel.maxScanAgeMs)&&
    ageUpperBound>sensor.scanModel.maxScanAgeMs;
   const future=ageLowerBound!==null&&ageLowerBound< -1;
   if(stale)base.staleRequiredScanCount++;
   if(ageUpperBound!==null)base.maxRequiredScanAgeMsObserved=base.maxRequiredScanAgeMsObserved===null?
    ageUpperBound:Math.max(base.maxRequiredScanAgeMsObserved,ageUpperBound);
   const planeStatus=stale?'stale':future?'future-timestamp':'present';
   const entry={
    sensorId:required.sensorId,scanPlaneId:required.scanPlaneId,
    scanId:scan.scanId,scanOrdinal:scan.scanOrdinal,
    firstTimestamp:scan.firstTimestamp,lastTimestamp:scan.lastTimestamp,
    midpointTimestamp:midpoint,scanAgeMs:age,
    timestampUncertaintyMs:sensorTimeUncertainty,
    ageLowerBoundMs:ageLowerBound,ageUpperBoundMs:ageUpperBound,
    status:planeStatus,currentScanCount:matches.length,temporalStatus:scan.temporalStatus
   };
   base.planes.push(entry);
   base.presentRequiredPlaneCount++;
   if(!stale&&!future)entries.push(entry);
  }
  for(let left=0;left<entries.length;left++){
   for(let right=left+1;right<entries.length;right++){
    const a=entries[left],b=entries[right];
    const sameSensor=a.sensorId===b.sensorId;
    const skew=Math.abs(a.midpointTimestamp-b.midpointTimestamp);
    const timestampUncertaintyBound=a.timestampUncertaintyMs+b.timestampUncertaintyMs;
    const skewUpperBound=skew+timestampUncertaintyBound;
    const allowed=sameSensor?config.maxInterPlaneSkewMs:config.maxInterSensorSkewMs;
    const warning=skewUpperBound>allowed?'skew-exceeded':null;
    if(sameSensor){
     base.maxInterPlaneSkewMsObserved=base.maxInterPlaneSkewMsObserved===null?
      skew:Math.max(base.maxInterPlaneSkewMsObserved,skew);
     base.maxInterPlaneSkewUpperBoundMsObserved=base.maxInterPlaneSkewUpperBoundMsObserved===null?
      skewUpperBound:Math.max(base.maxInterPlaneSkewUpperBoundMsObserved,skewUpperBound);
     if(warning)base.interPlaneSkewIssueCount++;
    }else{
     base.maxInterSensorSkewMsObserved=base.maxInterSensorSkewMsObserved===null?
      skew:Math.max(base.maxInterSensorSkewMsObserved,skew);
     base.maxInterSensorSkewUpperBoundMsObserved=base.maxInterSensorSkewUpperBoundMsObserved===null?
      skewUpperBound:Math.max(base.maxInterSensorSkewUpperBoundMsObserved,skewUpperBound);
     if(warning)base.interSensorSkewIssueCount++;
    }
    base.pairs.push({
     first:{sensorId:a.sensorId,scanPlaneId:a.scanPlaneId,scanId:a.scanId},
     second:{sensorId:b.sensorId,scanPlaneId:b.scanPlaneId,scanId:b.scanId},
     comparison:sameSensor?'same-sensor-planes':'different-sensors',
     midpointSkewMs:skew,timestampUncertaintyBoundMs:timestampUncertaintyBound,
     skewUpperBoundMs:skewUpperBound,maxAllowedSkewMs:allowed,warnings:warning?[warning]:[]
    });
   }
  }
  const futureRequiredCount=base.planes.filter(plane=>plane.status==='future-timestamp').length;
  base.assessed=true;
  base.status=base.missingRequiredPlaneCount?'missing-required-scan-plane':
   base.staleRequiredScanCount||futureRequiredCount?'required-scan-stale-or-future':
   base.interSensorSkewIssueCount?'inter-sensor-skew-exceeded':
   base.interPlaneSkewIssueCount?'inter-plane-skew-exceeded':
   'within-declared-synchronization-limits';
  base.note='Проверяются только обязательные текущие scan-plane сводки в заявленном общем домене unix-epoch-ms. Декларация clockDomainId не доказывает аппаратную синхронизацию.';
  return base;
 }
 function assessLidarScanSampling(coverage,rays,frameTimestamp){
  const emptySynchronization=assessScanSynchronization(coverage,[],frameTimestamp);
  const emptyDeclaredScanSensorCount=new Set((Array.isArray(coverage&&coverage.sensorModels)?coverage.sensorModels:[])
   .filter(model=>model&&model.source==='lidar'&&model.scanModel).map(model=>model.id)).size;
  const emptyHistoryPlaneCount=new Set((coverage&&coverage.scanHistory&&Array.isArray(coverage.scanHistory.previousScans)?
   coverage.scanHistory.previousScans:[]).filter(scan=>scan&&scan.sensorId&&scan.scanPlaneId)
   .map(scan=>JSON.stringify([scan.sensorId,scan.scanPlaneId]))).size;
  const emptyRouteBlockReasons=emptySynchronization.configured&&
   emptySynchronization.status!=='within-declared-synchronization-limits'?
   ['scan-synchronization-'+emptySynchronization.status]:
   !emptySynchronization.configured&&(emptyDeclaredScanSensorCount>1||emptyHistoryPlaneCount>1)?
    ['lidar-multi-sensor-synchronization-not-declared']:[];

  const notAssessed={
   status:'not-assessed',scanCount:0,scans:[],angularSamplingAssessed:false,
   temporalContinuityAssessed:false,temporalIssueScanCount:0,temporalStatus:'not-assessed',
   crossScanContinuity:{status:'not-assessed',assessed:false,pairCount:0,issueCount:0,missingScanCount:0,pairs:[],scanContinuityVerified:false},
   scanSynchronization:emptySynchronization,
   routeBlocking:emptyRouteBlockReasons.length>0,routeBlockReasons:emptyRouteBlockReasons,
   angularCoverageVerified:false,scanContinuityVerified:false,
   freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,
   note:'Скан не оценён: отсутствуют явные scanId/scanPlaneId, индекс последовательности или объявленная временная модель.'
  };
  if(!Array.isArray(rays)||!rays.length)return notAssessed;
  const models=new Map((Array.isArray(coverage&&coverage.sensorModels)?coverage.sensorModels:[]).map(model=>[model&&model.id,model]));
  const scansByKey=new Map();
  rays.forEach(ray=>{
   if(!ray||typeof ray!=='object'||typeof ray.scanId!=='string'||typeof ray.scanPlaneId!=='string')return;
   const key=JSON.stringify([ray.sensorId,ray.scanId,ray.scanPlaneId]);
   if(!scansByKey.has(key))scansByKey.set(key,{sensorId:ray.sensorId,scanId:ray.scanId,scanPlaneId:ray.scanPlaneId,scanOrdinal:ray.scanOrdinal,pulses:new Map()});
   const scan=scansByKey.get(key);
   if(!scan.pulses.has(ray.pulseId))scan.pulses.set(ray.pulseId,ray);
  });
  if(!scansByKey.size)return notAssessed;
  const scans=[];
  for(const scan of scansByKey.values()){
   const sensor=models.get(scan.sensorId),model=sensor&&sensor.scanModel;
   if(!sensor||!model)continue;
   const fov=sensor.fieldOfView.horizontalDeg;
   const fullCircle=fov>=359.999;
   const tolerance=model.angularDedupToleranceDeg;
   const pulses=[...scan.pulses.values()].sort((a,b)=>a.scanSequenceIndex-b.scanSequenceIndex);
   const angles=pulses.map(ray=>normalizeScanAzimuthDeg(ray.azimuthDeg)).sort((a,b)=>a-b);
   const uniqueAngles=[];
   let duplicateAnglePulseCount=0;
   for(const angle of angles){
    if(!uniqueAngles.length||angle-uniqueAngles[uniqueAngles.length-1]>tolerance){
     uniqueAngles.push(angle);
    }else{
     duplicateAnglePulseCount++;
    }
   }
   if(fullCircle&&uniqueAngles.length>1&&uniqueAngles[0]+360-uniqueAngles[uniqueAngles.length-1]<=tolerance){
    uniqueAngles.shift();
    duplicateAnglePulseCount++;
   }
   const gaps=[];
   if(fullCircle){
    if(uniqueAngles.length===1){
     gaps.push({fromAzimuthDeg:uniqueAngles[0],toAzimuthDeg:uniqueAngles[0],gapDeg:360,wraps:true,boundary:'full-circle'});
    }else{
     for(let index=0;index<uniqueAngles.length;index++){
      const from=uniqueAngles[index];
      const rawTo=uniqueAngles[(index+1)%uniqueAngles.length];
      const wraps=index===uniqueAngles.length-1;
      const to=wraps?rawTo+360:rawTo;
      gaps.push({fromAzimuthDeg:from,toAzimuthDeg:rawTo,gapDeg:to-from,wraps,boundary:null});
     }
    }
   }else{
    const halfFov=fov/2;
    if(uniqueAngles.length){
     gaps.push({fromAzimuthDeg:-halfFov,toAzimuthDeg:uniqueAngles[0],gapDeg:Math.max(0,uniqueAngles[0]+halfFov),wraps:false,boundary:'start'});
     for(let index=0;index<uniqueAngles.length-1;index++){
      gaps.push({fromAzimuthDeg:uniqueAngles[index],toAzimuthDeg:uniqueAngles[index+1],gapDeg:uniqueAngles[index+1]-uniqueAngles[index],wraps:false,boundary:null});
     }
     gaps.push({fromAzimuthDeg:uniqueAngles[uniqueAngles.length-1],toAzimuthDeg:halfFov,gapDeg:Math.max(0,halfFov-uniqueAngles[uniqueAngles.length-1]),wraps:false,boundary:'end'});
    }
   }
   gaps.sort((a,b)=>b.gapDeg-a.gapDeg);
   const largestGap=gaps[0]||{fromAzimuthDeg:null,toAzimuthDeg:null,gapDeg:fov,wraps:false,boundary:'no-samples'};
   const pulseCount=pulses.length;
   const uniqueAngularSampleCount=uniqueAngles.length;
   const insufficient=uniqueAngularSampleCount<model.minimumAngularSamples;
   const excessive=largestGap.gapDeg>model.maxAngularGapDeg+1e-9;
   const samplingStatus=insufficient?'insufficient-angular-samples':
    excessive?'angular-gap-exceeds-declared-limit':'within-declared-angular-spacing';

   let sequenceGapCount=0,missingSequenceSampleCount=0;
   let nonMonotonicTimestampCount=0,rotationDirectionMismatchCount=0;
   let angularVelocityOutOfRangeCount=0,interPulseGapCount=0;
   let maxInterPulseGapMsObserved=0;
   let observedAngularVelocityMinDegPerSec=Infinity;
   let observedAngularVelocityMaxDegPerSec=0;
   for(let index=1;index<pulses.length;index++){
    const previous=pulses[index-1],current=pulses[index];
    const sequenceGap=current.scanSequenceIndex-previous.scanSequenceIndex;
    if(sequenceGap>1){
     sequenceGapCount++;
     missingSequenceSampleCount+=sequenceGap-1;
    }
    const dt=current.timestamp-previous.timestamp;
    if(dt<=0){
     nonMonotonicTimestampCount++;
     continue;
    }
    maxInterPulseGapMsObserved=Math.max(maxInterPulseGapMsObserved,dt);
    if(dt>model.maxInterPulseGapMs)interPulseGapCount++;
    const delta=signedScanAngularDeltaDeg(previous.azimuthDeg,current.azimuthDeg);
    if(Math.abs(delta)<=tolerance)continue;
    const directionMismatch=model.rotationDirection==='increasing'?delta<0:delta>0;
    if(directionMismatch)rotationDirectionMismatchCount++;
    const velocity=Math.abs(delta)/(dt/1000);
    observedAngularVelocityMinDegPerSec=Math.min(observedAngularVelocityMinDegPerSec,velocity);
    observedAngularVelocityMaxDegPerSec=Math.max(observedAngularVelocityMaxDegPerSec,velocity);
    if(velocity<model.minAngularVelocityDegPerSec||velocity>model.maxAngularVelocityDegPerSec){
     angularVelocityOutOfRangeCount++;
    }
   }
   const timestamps=pulses.map(ray=>ray.timestamp);
   const firstTimestamp=timestamps.length?Math.min(...timestamps):null;
   const lastTimestamp=timestamps.length?Math.max(...timestamps):null;
   const scanDurationMs=firstTimestamp===null?null:lastTimestamp-firstTimestamp;
   const scanAgeMs=finite(frameTimestamp)&&lastTimestamp!==null?Math.max(0,frameTimestamp-lastTimestamp):null;
   const futureTimestampCount=finite(frameTimestamp)?pulses.filter(ray=>ray.timestamp>frameTimestamp+1).length:0;
   const temporalWarnings=[];
   if(nonMonotonicTimestampCount)temporalWarnings.push('timestamps-not-in-sequence-order');
   if(rotationDirectionMismatchCount)temporalWarnings.push('rotation-direction-mismatch');
   if(angularVelocityOutOfRangeCount)temporalWarnings.push('angular-velocity-out-of-range');
   if(scanDurationMs!==null&&scanDurationMs>model.maxScanDurationMs)temporalWarnings.push('scan-duration-exceeded');
   if(interPulseGapCount)temporalWarnings.push('inter-pulse-gap-exceeded');
   if(scanAgeMs!==null&&scanAgeMs>model.maxScanAgeMs)temporalWarnings.push('stale-scan');
   if(sequenceGapCount)temporalWarnings.push('sequence-index-gaps');
   if(futureTimestampCount)temporalWarnings.push('future-scan-timestamps');
   const temporalStatus=temporalWarnings.length?temporalWarnings[0]:'within-declared-temporal-limits';
   scans.push({
    sensorId:scan.sensorId,scanId:scan.scanId,scanPlaneId:scan.scanPlaneId,scanOrdinal:scan.scanOrdinal,
    firstSequenceIndex:pulses.length?pulses[0].scanSequenceIndex:null,
    lastSequenceIndex:pulses.length?pulses[pulses.length-1].scanSequenceIndex:null,
    status:samplingStatus,pulseCount,uniqueAngularSampleCount,duplicateAnglePulseCount,
    expectedHorizontalFovDeg:fov,fullCircle,
    declaredMaxAngularGapDeg:model.maxAngularGapDeg,
    minimumAngularSamples:model.minimumAngularSamples,
    maxAngularGapDegObserved:largestGap.gapDeg,
    largestGap:{...largestGap},
    firstTimestamp,lastTimestamp,scanDurationMs,scanAgeMs,
    rotationDirection:model.rotationDirection,
    maxScanDurationMs:model.maxScanDurationMs,
    maxInterPulseGapMs:model.maxInterPulseGapMs,
    maxScanAgeMs:model.maxScanAgeMs,
    minAngularVelocityDegPerSec:model.minAngularVelocityDegPerSec,
    maxAngularVelocityDegPerSec:model.maxAngularVelocityDegPerSec,
    maxInterPulseGapMsObserved,
    sequenceGapCount,missingSequenceSampleCount,
    nonMonotonicTimestampCount,rotationDirectionMismatchCount,
    angularVelocityOutOfRangeCount,interPulseGapCount,futureTimestampCount,
    observedAngularVelocityMinDegPerSec:observedAngularVelocityMinDegPerSec===Infinity?null:observedAngularVelocityMinDegPerSec,
    observedAngularVelocityMaxDegPerSec:observedAngularVelocityMaxDegPerSec,
    temporalStatus,temporalWarnings,
    angularSamplingAssessed:true,temporalContinuityAssessed:true,
    angularCoverageVerified:false,scanContinuityVerified:false,
    note:'Проверяются заявленные sequence/timestamp, направление и диапазон угловой скорости. Это не доказывает непрерывность аппаратного вращения, полноту вертикальных слоёв, физическую видимость или свободную площадь.'
   });
  }
  if(!scans.length)return notAssessed;
  const crossScanContinuity=assessCrossScanContinuity(coverage,scans);
  const scanSynchronization=assessScanSynchronization(coverage,scans,frameTimestamp);
  const insufficientSampleScanCount=scans.filter(scan=>scan.status==='insufficient-angular-samples').length;
  const excessiveGapScanCount=scans.filter(scan=>scan.status==='angular-gap-exceeds-declared-limit').length;
  const temporalIssueScanCount=scans.filter(scan=>scan.temporalStatus!=='within-declared-temporal-limits').length;
  const routeBlockReasons=[];
  const declaredScanSensorCount=new Set((Array.isArray(coverage&&coverage.sensorModels)?coverage.sensorModels:[])
   .filter(model=>model&&model.source==='lidar'&&model.scanModel).map(model=>model.id)).size;
  const observedPlaneCount=new Set(scans.map(scan=>JSON.stringify([scan.sensorId,scan.scanPlaneId]))).size;
  const historyPlaneCount=new Set((coverage&&coverage.scanHistory&&Array.isArray(coverage.scanHistory.previousScans)?
   coverage.scanHistory.previousScans:[]).filter(scan=>scan&&scan.sensorId&&scan.scanPlaneId)
   .map(scan=>JSON.stringify([scan.sensorId,scan.scanPlaneId]))).size;
  if(scanSynchronization.configured&&scanSynchronization.status!=='within-declared-synchronization-limits'){
   routeBlockReasons.push('scan-synchronization-'+scanSynchronization.status);
  }else if(!scanSynchronization.configured&&(declaredScanSensorCount>1||observedPlaneCount>1||historyPlaneCount>1)){
   routeBlockReasons.push('lidar-multi-sensor-synchronization-not-declared');
  }
  if(temporalIssueScanCount)routeBlockReasons.push('lidar-temporal-inconsistency-or-stale-scan');
  if(insufficientSampleScanCount||excessiveGapScanCount)routeBlockReasons.push('lidar-angular-sampling-incomplete');
  if(crossScanContinuity.issueCount)routeBlockReasons.push('lidar-cross-scan-discontinuity');
  return {
   status:insufficientSampleScanCount||excessiveGapScanCount?'sampling-gaps-or-insufficient-data':'within-declared-angular-spacing',
   temporalStatus:temporalIssueScanCount?'temporal-inconsistency-or-stale-data':'within-declared-temporal-limits',
   scanCount:scans.length,scans,insufficientSampleScanCount,excessiveGapScanCount,temporalIssueScanCount,
   crossScanContinuity,crossScanIssueCount:crossScanContinuity.issueCount||0,
   scanSynchronization,routeBlocking:routeBlockReasons.length>0,routeBlockReasons,
   maximumObservedAngularGapDeg:Math.max(...scans.map(scan=>scan.maxAngularGapDegObserved)),
   angularSamplingAssessed:true,temporalContinuityAssessed:true,
   angularCoverageVerified:false,scanContinuityVerified:false,
   freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,
   note:'Проверены угловая выборка, временная последовательность, межскановая история и объявленная синхронизация обязательных датчиков/плоскостей. Это не подтверждает аппаратную синхронизацию, физическую видимость или свободную площадь.'
  };
 }
  function assessLidarRayEvidence(frame){
  const coverage=frame&&frame.coverage;
  const rays=coverage&&coverage.rayEvidence;
  if(!Array.isArray(rays)||!rays.length)return {
   status:'not-assessed',rayCount:0,hitRayCount:0,noReturnRayCount:0,sensorIds:[],rays:[],
   scanSampling:assessLidarScanSampling(coverage,rays,frame&&frame.timestamp),
   centerlineOnlyEvidence:true,freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,
   note:'Измеренные лучи LiDAR не переданы; свободная площадь и свободный маршрут не подтверждены.'
  };
  const errors=validateCoverage(coverage,frame.timestamp);
  if(errors.length)return {
   status:'invalid',rayCount:rays.length,hitRayCount:0,noReturnRayCount:0,sensorIds:[],rays:[],
   errors,scanSampling:{status:'not-assessed',scanCount:0,scans:[],angularSamplingAssessed:false,angularCoverageVerified:false,scanContinuityVerified:false,freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,note:'Скан не анализируется из-за ошибок валидации лучевых данных.'},
   centerlineOnlyEvidence:true,freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,
   note:'Лучевые данные не используются из-за ошибок валидации.'
  };
  const models=new Map(coverage.sensorModels.map(model=>[model.id,model]));
  const summaries=rays.map(ray=>{
   const sensor=models.get(ray.sensorId);
   const orientation=sensor.extrinsics.orientation,position=sensor.extrinsics.position;
   const rotation=rotationMatrix(
    orientation.yawDeg*Math.PI/180,
    orientation.pitchDeg*Math.PI/180,
    orientation.rollDeg*Math.PI/180
   );
   const azimuth=ray.azimuthDeg*Math.PI/180,elevation=ray.elevationDeg*Math.PI/180;
   const rawDirection=multiplyMatrixVector(rotation,[
    Math.cos(elevation)*Math.cos(azimuth),
    Math.cos(elevation)*Math.sin(azimuth),
    Math.sin(elevation)
   ]);
   const magnitude=Math.hypot(rawDirection[0],rawDirection[1],rawDirection[2]);
   const direction={x:rawDirection[0]/magnitude,y:rawDirection[1]/magnitude,z:rawDirection[2]/magnitude};
   const lowerRange=Math.max(0,ray.rangeM-ray.rangeUncertaintyM);
   const upperRange=ray.rangeM+ray.rangeUncertaintyM;
   const origin={x:position.x,y:position.y,z:position.z};
   const lowerEndpoint={
    x:origin.x+direction.x*lowerRange,
    y:origin.y+direction.y*lowerRange,
    z:origin.z+direction.z*lowerRange
   };
   const hitPoint=ray.returnType==='hit'?{
    x:origin.x+direction.x*ray.rangeM,
    y:origin.y+direction.y*ray.rangeM,
    z:origin.z+direction.z*ray.rangeM
   }:null;
   const endpointX=origin.x+direction.x*ray.rangeM;
   const endpointY=origin.y+direction.y*ray.rangeM;
   const rearAxleRange=Math.hypot(endpointX,endpointY);
   const beam=sensor.beamModel;
   const beamHorizontalHalfAngleDeg=beam.horizontalFullAngleDeg/2;
   const beamVerticalHalfAngleDeg=beam.verticalFullAngleDeg/2;
   const combinedHorizontalHalfAngleDeg=ray.angularUncertaintyDeg+sensor.extrinsics.orientationUncertaintyDeg+beamHorizontalHalfAngleDeg;
   const combinedVerticalHalfAngleDeg=ray.angularUncertaintyDeg+sensor.extrinsics.orientationUncertaintyDeg+beamVerticalHalfAngleDeg;
   const combinedHorizontalHalfAngleRad=Math.min(89,combinedHorizontalHalfAngleDeg)*Math.PI/180;
   const combinedVerticalHalfAngleRad=Math.min(89,combinedVerticalHalfAngleDeg)*Math.PI/180;
   const beamHorizontalHalfAngleRad=beamHorizontalHalfAngleDeg*Math.PI/180;
   const beamVerticalHalfAngleRad=beamVerticalHalfAngleDeg*Math.PI/180;
   const endpointUncertainty=sensor.extrinsics.positionUncertaintyM+ray.rangeUncertaintyM+
    2*upperRange*Math.sin(combinedHorizontalHalfAngleRad/2);
   const rearAxleRangeIntervalM=[
    Math.max(0,rearAxleRange-endpointUncertainty),rearAxleRange+endpointUncertainty
   ];
   const angularMarginDeg=rearAxleRange<=endpointUncertainty?180:
    Math.asin(Math.min(1,endpointUncertainty/rearAxleRange))*180/Math.PI;
   return {
    id:ray.id,pulseId:ray.pulseId,returnIndex:ray.returnIndex,returnCount:ray.returnCount,
    sensorId:ray.sensorId,returnType:ray.returnType,
    timestamp:ray.timestamp,azimuthDeg:ray.azimuthDeg,elevationDeg:ray.elevationDeg,
    vehicleBearingDeg:(Math.atan2(endpointY,endpointX)*180/Math.PI+360)%360,
    sectorAngularMarginDeg:angularMarginDeg,
    directionVehicle:direction,rangeIntervalM:[lowerRange,upperRange],
    rearAxleRangeIntervalM,
    originVehicleLocal:origin,
    reportedNoReturnCenterlineEnd:ray.returnType==='no-return'?lowerEndpoint:null,
    hitPointVehicleLocal:hitPoint,
    angularHalfWidthAtLowerRangeM:lowerRange*Math.tan(combinedHorizontalHalfAngleRad),
    beamFootprint:{
     modelId:beam.id,shape:beam.shape,source:beam.source,status:'declared-not-verified',
     divergenceConvention:beam.divergenceConvention,
     horizontalFullAngleDeg:beam.horizontalFullAngleDeg,verticalFullAngleDeg:beam.verticalFullAngleDeg,
     horizontalRadiusAtNearRangeM:lowerRange*Math.tan(beamHorizontalHalfAngleRad),
     horizontalRadiusAtFarRangeM:upperRange*Math.tan(beamHorizontalHalfAngleRad),
     verticalRadiusAtNearRangeM:lowerRange*Math.tan(beamVerticalHalfAngleRad),
     verticalRadiusAtFarRangeM:upperRange*Math.tan(beamVerticalHalfAngleRad),
     conservativeHorizontalEnvelopeHalfWidthAtFarRangeM:sensor.extrinsics.positionUncertaintyM+upperRange*Math.tan(combinedHorizontalHalfAngleRad),
     conservativeVerticalEnvelopeHalfWidthAtFarRangeM:sensor.extrinsics.positionUncertaintyM+upperRange*Math.tan(combinedVerticalHalfAngleRad)
    },
    centerlineOnly:true,beamEnvelopeModeled:true,scanPlaneOnly:sensor.fieldOfView.verticalDeg===0
   };
  });
  const pulseGroups=new Map();
  summaries.forEach(ray=>{
   const group=pulseGroups.get(ray.pulseId)||[];group.push(ray);pulseGroups.set(ray.pulseId,group);
  });
  return {
   status:'reported-rays-present',rayCount:summaries.length,pulseCount:pulseGroups.size,
   multiReturnPulseCount:[...pulseGroups.values()].filter(group=>group.length>1).length,
   hitRayCount:summaries.filter(ray=>ray.returnType==='hit').length,
   noReturnRayCount:summaries.filter(ray=>ray.returnType==='no-return').length,
   sensorIds:[...new Set(summaries.map(ray=>ray.sensorId))].sort(),
   rays:summaries,scanSampling:assessLidarScanSampling(coverage,rays,frame&&frame.timestamp),
   centerlineOnlyEvidence:true,beamFootprintAssessed:true,beamEnvelopeVerified:false,
   freeSpaceAreaVerified:false,routeFreeSpaceVerified:false,
   note:'Для каждого импульса показана объявленная геометрическая оболочка пучка и возвраты; no-return не доказывает свободную площадь из-за неопределённой вероятности обнаружения, отражательной способности, пропусков и непроверенной калибровки.'
  };
 }
 function assessObjectVisibility(frame){
  const models=frame&&frame.coverage&&Array.isArray(frame.coverage.sensorModels)?frame.coverage.sensorModels:[];
  const objects=frame&&Array.isArray(frame.objects)?frame.objects:[];
  const vehiclePose=frame&&frame.vehiclePose;
  const lidarRayEvidence=assessLidarRayEvidence(frame);
  if(!models.length||!objects.length)return {
   status:'not-assessed',assessedObjectCount:0,objects:[],
   verticalFovAssessed:false,physicalVisibilityVerified:false,lidarRayEvidence,
   occlusionAssessment:'2d-plan-view-only; 3d-height-datum-unavailable',
   note:'Нет объектов или объявленных физических датчиков для геометрической проверки FOV.'
  };
  const polygons=new Map(objects.filter(o=>o&&o.id&&o.pose&&o.dimensions).map(o=>[o.id,objectPolygon2D(o)]));
  const results=objects.map(object=>{
   if(!object||!object.pose||!object.dimensions)return {
    id:object&&object.id||null,status:'not-assessed',verticalStatus:'not-assessed',
    candidateSensorIds:[],sensorsWithPossibleHorizontalFov:[],potentialPlanarOccluders:[],
    potential3dCenterRayOccluders:[],unknownHeightPlanarOccluders:[]
   };
   const candidates=Array.isArray(object.sensorIds)?
    models.filter(model=>object.sensorIds.includes(model.id)):
    models.filter(model=>object.source==='fused'||model.source===object.source);
   const sensorsWithPossibleHorizontalFov=[],centerWithinHorizontalFov=[],potentialPlanarOccluders=[];
   const potential3dCenterRayOccluders=[],unknownHeightPlanarOccluders=[];
   const verticalResults=[];
   const sensorResults=[];
   for(const sensor of candidates){
    const position=sensor.extrinsics.position,orientation=sensor.extrinsics.orientation;
    const dx=object.pose.x-position.x,dy=object.pose.y-position.y;
    const distance=Math.hypot(dx,dy);
    if(!Number.isFinite(distance)||distance<1e-6)continue;
    const bearing=normalizeDegrees(Math.atan2(dy,dx)*180/Math.PI-orientation.yawDeg);
    const objectRadius=Math.hypot(object.dimensions.length/2,object.dimensions.width/2);
    const objectAngularRadius=distance<=objectRadius?90:Math.asin(Math.min(1,objectRadius/distance))*180/Math.PI;
    const positionMargin=distance<=sensor.extrinsics.positionUncertaintyM?90:
     Math.asin(Math.min(1,sensor.extrinsics.positionUncertaintyM/distance))*180/Math.PI;
    const margin=sensor.extrinsics.orientationUncertaintyDeg+positionMargin;
    const halfFov=sensor.fieldOfView.horizontalDeg/2;
    const possible=Math.abs(bearing)<=halfFov+objectAngularRadius+margin;
    const centerInside=Math.abs(bearing)+margin<=halfFov;
    const sensorPoint={x:position.x,y:position.y};
    const targetPoint={x:object.pose.x,y:object.pose.y};
    const blockers=[];
    const centerRayOccluders=[];
    const unknownHeightBlockers=[];
    const has3dDatum=verticalPoseAvailable(vehiclePose)&&!!object.verticalRange;
    const sensorWorld=has3dDatum?sensorPositionInMap(sensor,vehiclePose):null;
    const targetCenterZ=has3dDatum?(object.verticalRange.zMin+object.verticalRange.zMax)/2:null;
    const targetWorld=has3dDatum?vehicleLocalPointToMap(vehiclePose,object.pose.x,object.pose.y,targetCenterZ):null;
    if(possible){
     for(const other of objects){
      if(!other||other.id===object.id)continue;
      const polygon=polygons.get(other.id);
      if(!polygon)continue;
      const planarParameters=segmentPolygonIntersectionParameters(sensorPoint,targetPoint,polygon);
      if(planarParameters.length)blockers.push(other.id);
      if(has3dDatum&&sensorWorld&&targetWorld&&other.verticalRange){
       const blockerCenterZ=(other.verticalRange.zMin+other.verticalRange.zMax)/2;
       const mapPolygon=polygon.map(point=>vehicleLocalPointToMap(vehiclePose,point.x,point.y,blockerCenterZ));
       if(mapPolygon.every(Boolean)){
        const parameters=segmentPolygonIntersectionParameters(sensorWorld,targetWorld,mapPolygon);
        if(parameters.length){
         const t=parameters[0];
         const rayZ=sensorWorld.z+(targetWorld.z-sensorWorld.z)*t;
         const targetRange=object.verticalRange;
         const angularUncertainty=(sensor.extrinsics.orientationUncertaintyDeg+
          vehiclePose.attitudeUncertaintyDeg)*Math.PI/180;
         const rayDistance=Math.hypot(targetWorld.x-sensorWorld.x,targetWorld.y-sensorWorld.y);
         const attitudePositionUncertainty=2*Math.hypot(
          sensor.extrinsics.position.x,sensor.extrinsics.position.y,sensor.extrinsics.position.z
         )*Math.sin(vehiclePose.attitudeUncertaintyDeg*Math.PI/360);
         const rayUncertainty=sensor.extrinsics.positionUncertaintyM+
          vehiclePose.referenceHeightUncertaintyM+attitudePositionUncertainty+
          targetRange.uncertainty*t+angularUncertainty*rayDistance*t;
         const uncertainty=other.verticalRange.uncertainty+rayUncertainty;
         if(rayZ>=other.verticalRange.zMin-uncertainty&&rayZ<=other.verticalRange.zMax+uncertainty){
          centerRayOccluders.push(other.id);
         }
        }
       }else if(planarParameters.length){
        unknownHeightBlockers.push(other.id);
       }
      }else if(planarParameters.length){
       unknownHeightBlockers.push(other.id);
      }
     }
     sensorsWithPossibleHorizontalFov.push(sensor.id);
     if(centerInside)centerWithinHorizontalFov.push(sensor.id);
     if(blockers.length)potentialPlanarOccluders.push(...blockers);
     if(centerRayOccluders.length)potential3dCenterRayOccluders.push(...centerRayOccluders);
     if(unknownHeightBlockers.length)unknownHeightPlanarOccluders.push(...unknownHeightBlockers);
    }
    const vertical=assessVerticalFov(sensor,object,vehiclePose);
    if(vertical.status!=='not-assessed')verticalResults.push({sensorId:sensor.id,...vertical});
    sensorResults.push({
     sensorId:sensor.id,bearingDeg:bearing,angularMarginDeg:margin,
     objectAngularRadiusDeg:objectAngularRadius,
     possibleHorizontalFovOverlap:possible,centerWithinHorizontalFov:centerInside,
     verticalFov:vertical,potentialPlanarOccluders:blockers,
     potential3dCenterRayOccluders:centerRayOccluders,
     unknownHeightPlanarOccluders:unknownHeightBlockers
    });
   }
   const uniqueOccluders=[...new Set(potentialPlanarOccluders)];
   const unique3dOccluders=[...new Set(potential3dCenterRayOccluders)];
   const uniqueUnknownHeight=[...new Set(unknownHeightPlanarOccluders)];
   const status=!candidates.length?'not-assessed':
    !sensorsWithPossibleHorizontalFov.length?'outside-declared-horizontal-fov':
    sensorsWithPossibleHorizontalFov.every(id=>sensorResults.find(r=>r.sensorId===id)?.potentialPlanarOccluders.length>0)?
     'potentially-occluded-in-plan-view':'possible-horizontal-fov-overlap';
   const verticalPossible=verticalResults.some(result=>result.possible);
   const verticalStatus=!verticalResults.length?'not-assessed':
    verticalPossible?'possible-vertical-fov-overlap':'outside-declared-vertical-fov';
   return {
    id:object.id,status,verticalStatus,candidateSensorIds:candidates.map(sensor=>sensor.id),
    sensorsWithPossibleHorizontalFov,centerWithinHorizontalFov,
    potentialPlanarOccluders:uniqueOccluders,
    potential3dCenterRayOccluders:unique3dOccluders,
    unknownHeightPlanarOccluders:uniqueUnknownHeight,
    sensorResults
   };
  });
  const assessed=results.filter(result=>result.status!=='not-assessed');
  const outside=results.filter(result=>result.status==='outside-declared-horizontal-fov').length;
  const possibleOcclusion=results.filter(result=>result.status==='potentially-occluded-in-plan-view').length;
  const verticalAssessed=results.filter(result=>result.verticalStatus!=='not-assessed');
  const outsideVertical=results.filter(result=>result.verticalStatus==='outside-declared-vertical-fov').length;
  const possible3dOcclusion=results.filter(result=>result.potential3dCenterRayOccluders.length>0).length;
  return {
   status:assessed.length===0?'not-assessed':outside||possibleOcclusion?'mixed-or-inconsistent':'horizontal-fov-consistent',
   assessedObjectCount:assessed.length,
   possibleHorizontalFovCount:results.filter(result=>result.sensorsWithPossibleHorizontalFov?.length>0).length,
   outsideDeclaredHorizontalFovCount:outside,
   possiblePlanarOcclusionCount:possibleOcclusion,
   verticalFovAssessed:verticalAssessed.length>0,
   verticalFovAssessedObjectCount:verticalAssessed.length,
   possibleVerticalFovCount:results.filter(result=>result.verticalStatus==='possible-vertical-fov-overlap').length,
   outsideDeclaredVerticalFovCount:outsideVertical,
   possible3dCenterRayOcclusionCount:possible3dOcclusion,
   lidarRayEvidence,
   physicalVisibilityVerified:false,
   occlusionAssessment:'3d-center-ray-screening-only-when-height-datum-and-intervals-are-present; otherwise-2d-plan-view-only',
   objects:results,
   note:'Вертикальный FOV оценивается только при наличии высоты задней оси относительно map-ground, pitch/roll автопоезда и измеренных высотных интервалов объектов. 3D-перекрытие проверяется только для центрального луча к центру цели и известных высотных интервалов препятствий; это не полная проверка видимости или свободного пространства.'
  };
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
    ...(vertical?{zMin:vertical.zMin,zMax:vertical.zMax,zUncertainty:vertical.uncertainty}: {})};
  });
 }
 return Object.freeze({validateFrame,validateCoverage,validateSensorModels,validateRayEvidence,validateScanHistory,coverageSummary,assessLidarRayEvidence,assessLidarScanSampling,assessObjectVisibility,toObstacles,MAX_AGE_MS,MAX_OBJECTS,MAX_RANGE_M,MAX_SENSOR_MODELS,MAX_RAY_EVIDENCE,MAX_RAY_SCANS,MAX_SCAN_HISTORY});
});
