(function(root,factory){
 'use strict';
 const physics=root&&root.TruckVisionPhysics?root.TruckVisionPhysics:
  (typeof require==='function'?require('./vehicle-physics.js'):null);
 const api=factory(physics);
 if(typeof module==='object'&&module.exports)module.exports=api;
 if(root)root.TruckVisionPlanner=api;
})(typeof globalThis!=='undefined'?globalThis:this,function(rootPhysics){
 'use strict';
 const norm=a=>Math.atan2(Math.sin(a),Math.cos(a));
 const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
 const PLANNER_NOMINAL_SPEED_MPS=0.7;
 function goalErrors(q,goal){
  return {
   position:Math.hypot(goal.x-q.x,goal.y-q.y),
   headingError:Number.isFinite(goal.heading)?Math.abs(norm(q.psi-goal.heading)):null,
   articulation:Math.abs(norm(q.psi-q.psiT))
  };
 }
 function goalReached(q,goal,options={}){
  const errors=goalErrors(q,goal);
  const positionTolerance=options.positionTolerance??0.9;
  const headingTolerance=options.headingTolerance??12*Math.PI/180;
  const maxTerminalArticulation=options.maxTerminalArticulation??12*Math.PI/180;
  return errors.position<=positionTolerance&&
   (errors.headingError===null||errors.headingError<=headingTolerance)&&
   errors.articulation<=maxTerminalArticulation;
 }
 function polygons(q,p){
  if(!rootPhysics||typeof rootPhysics.vehiclePolygons!=='function')throw new Error('Shared vehicle geometry is unavailable.');
  return rootPhysics.vehiclePolygons(q,p);
 }
 function resolveTrailerAxleOffsets(params){
  if(!rootPhysics||typeof rootPhysics.trailerAxleOffsets!=='function'){
   throw new Error('Shared trailer axle geometry is unavailable; refusing to assume default axle spacing.');
  }
  const offsets=rootPhysics.trailerAxleOffsets(params);
  if(!Array.isArray(offsets)||offsets.length!==3||!offsets.every(Number.isFinite)||
   offsets[0]<=0||offsets[1]!==0||offsets[2]>=0){
   throw new Error('Shared trailer axle geometry returned invalid offsets; refusing to assume axle positions.');
  }
  return offsets;
 }
 function polygonSignedArea(poly){
  let area=0;
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length];
   area+=a.x*b.y-b.x*a.y;
  }
  return area/2;
 }
 function isConvexPolygon(poly){
  if(!Array.isArray(poly)||poly.length<3||poly.length>32)return false;
  let sign=0;
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length],c=poly[(i+2)%poly.length];
   if(!a||!b||!c||![a.x,a.y,b.x,b.y,c.x,c.y].every(Number.isFinite))return false;
   const abx=b.x-a.x,aby=b.y-a.y,bcx=c.x-b.x,bcy=c.y-b.y;
   if(Math.hypot(abx,aby)<1e-9)return false;
   const cross=abx*bcy-aby*bcx;
   if(Math.abs(cross)<1e-10)return false;
   const current=Math.sign(cross);
   if(sign&&current!==sign)return false;
   sign=current;
  }
  const area=polygonSignedArea(poly);
  if(Math.abs(area)<=1e-8)return false;
  const orientation=Math.sign(area);
  // Every non-adjacent vertex must lie strictly on the same side of each
  // edge. This rejects self-intersecting star polygons as well as concave ones.
  for(let i=0;i<poly.length;i++){
   const a=poly[i],b=poly[(i+1)%poly.length];
   const dx=b.x-a.x,dy=b.y-a.y;
   for(let j=0;j<poly.length;j++){
    if(j===i||j===(i+1)%poly.length)continue;
    const point=poly[j];
    const side=(dx*(point.y-a.y)-dy*(point.x-a.x))*orientation;
    if(side<=1e-10)return false;
   }
  }
  return true;
 }
 function obstaclePoly(o){
  if(Array.isArray(o.polygon))return o.polygon.map(point=>({x:point.x,y:point.y}));
  return[
   {x:o.x-o.w/2,y:o.y-o.h/2},{x:o.x+o.w/2,y:o.y-o.h/2},
   {x:o.x+o.w/2,y:o.y+o.h/2},{x:o.x-o.w/2,y:o.y+o.h/2}
  ];
 }
 function inflateConvexPolygon(poly,distance){
  if(!isConvexPolygon(poly))throw new Error('Для расширения требуется конечный выпуклый многоугольник без вырожденных рёбер.');
  if(!Number.isFinite(distance)||distance<0)throw new Error('Расстояние расширения должно быть конечным неотрицательным числом.');
  let points=poly.map(point=>({x:point.x,y:point.y}));
  if(polygonSignedArea(points)<0)points.reverse();
  if(distance===0)return points;
  const edges=points.map((a,index)=>{
   const b=points[(index+1)%points.length];
   const dx=b.x-a.x,dy=b.y-a.y,length=Math.hypot(dx,dy);
   return {
    a:{x:a.x+dy/length*distance,y:a.y-dx/length*distance},
    b:{x:b.x+dy/length*distance,y:b.y-dx/length*distance},
    direction:{x:dx,y:dy}
   };
  });
  return points.map((_,index)=>{
   const previous=edges[(index+edges.length-1)%edges.length];
   const current=edges[index];
   const rx=previous.direction.x,ry=previous.direction.y;
   const sx=current.direction.x,sy=current.direction.y;
   const denominator=rx*sy-ry*sx;
   if(Math.abs(denominator)<1e-10)throw new Error('Невозможно устойчиво расширить почти вырожденный многоугольник.');
   const qx=current.a.x-previous.a.x,qy=current.a.y-previous.a.y;
   const t=(qx*sy-qy*sx)/denominator;
   return {x:previous.a.x+t*rx,y:previous.a.y+t*ry};
  });
 }
 function inflateObstaclePoseUncertainty(poly,anchor,uncertainty={}) {
  if(!isConvexPolygon(poly))throw new Error('Для оценки неопределённости положения требуется конечный выпуклый многоугольник.');
  if(!anchor||![anchor.x,anchor.y].every(Number.isFinite)||Math.abs(anchor.x)>10000||Math.abs(anchor.y)>10000){
   throw new Error('Опорная точка препятствия должна иметь конечные координаты.');
  }
  const positionX=uncertainty.positionX;
  const positionY=uncertainty.positionY;
  const headingDeg=uncertainty.headingDeg;
  if(![positionX,positionY,headingDeg].every(Number.isFinite)||
     positionX<0.001||positionX>2||positionY<0.001||positionY>2||
     headingDeg<0.001||headingDeg>45){
   throw new Error('Допуски положения препятствия должны быть положительными: 0,001–2 м по X/Y и 0,001–45° по курсу.');
  }
  const maxRadius=Math.max(...poly.map(point=>Math.hypot(point.x-anchor.x,point.y-anchor.y)));
  const positionInflation=Math.hypot(positionX,positionY);
  const headingInflation=2*maxRadius*Math.sin(headingDeg*Math.PI/360);
  const totalInflation=positionInflation+headingInflation;
  return {
   polygon:inflateConvexPolygon(poly,totalInflation),
   positionInflation,headingInflation,totalInflation,maxRadius,
   positionUncertaintyX:positionX,positionUncertaintyY:positionY,
   headingUncertaintyDeg:headingDeg
  };
 }

 function createGateObstacles(gate){
  return createGateObstaclesInternal(gate,false);
}

// Internal nominal-only reference geometry may use zero bounds because it is
// never accepted as the conservative obstacle set for a real route.
function createGateObstaclesInternal(gate,allowNominalZeroUncertainty=false){
  if(!gate||typeof gate!=='object')throw new Error('Параметры ворот отсутствуют.');
  const {centerX,centerY,clearWidth,postWidth,depth,heading}=gate;
  const widthUncertainty=gate.widthUncertainty;
  const postWidthUncertainty=gate.postWidthUncertainty===undefined&&allowNominalZeroUncertainty?0:gate.postWidthUncertainty;
  const depthUncertainty=gate.depthUncertainty===undefined&&allowNominalZeroUncertainty?0:gate.depthUncertainty;
  const positionUncertainty=gate.positionUncertainty;
  const headingUncertaintyDeg=gate.headingUncertaintyDeg;
  const minimumUncertainty=allowNominalZeroUncertainty?0:0.001;
  if(![centerX,centerY,clearWidth,postWidth,depth,heading,
       widthUncertainty,postWidthUncertainty,depthUncertainty,positionUncertainty,headingUncertaintyDeg].every(Number.isFinite)||
     Math.abs(centerX)>10000||Math.abs(centerY)>10000||
     clearWidth<=0||clearWidth>50||postWidth<=0||postWidth>5||
     depth<=0||depth>10||
     widthUncertainty<minimumUncertainty||widthUncertainty>2||widthUncertainty>=clearWidth||
     postWidthUncertainty<minimumUncertainty||postWidthUncertainty>1||postWidth+postWidthUncertainty>6||
     depthUncertainty<minimumUncertainty||depthUncertainty>2||depth+depthUncertainty>12||
     positionUncertainty<minimumUncertainty||positionUncertainty>2||
     headingUncertaintyDeg<minimumUncertainty||headingUncertaintyDeg>45){
   throw new Error('Ворота требуют явных положительных границ неопределённости: ширина проёма и положение 0,001–2 м, толщина косяка 0,001–1 м, глубина косяка 0,001–2 м, направление 0,001–45°; ноль и отсутствие отклоняются.');
  }
  const lintel=gate.lintel===undefined||gate.lintel===null?null:gate.lintel;
  let lintelObstacle=null;
  if(lintel!==null){
   if(!lintel||typeof lintel!=='object'||Array.isArray(lintel)){
    throw new Error('Параметры верхней перемычки должны быть отдельным измеренным объектом.');
   }
   const {
    clearHeight,clearHeightUncertainty,floorDatumUncertainty,
    thickness,thicknessUncertainty,span,spanUncertainty,
    depth:lintelDepth,depthUncertainty
   }=lintel;
   if(![
    clearHeight,clearHeightUncertainty,floorDatumUncertainty,
    thickness,thicknessUncertainty,span,spanUncertainty,lintelDepth,depthUncertainty
   ].every(Number.isFinite)||
      clearHeight<=0.5||clearHeight>15||
      clearHeightUncertainty<0.001||clearHeightUncertainty>2||
      floorDatumUncertainty<0.001||floorDatumUncertainty>1||
      thickness<=0.02||thickness>2||
      thicknessUncertainty<0.001||thicknessUncertainty>1||
      span<=0||span>30||spanUncertainty<0.001||spanUncertainty>2||
      lintelDepth<=0.05||lintelDepth>10||depthUncertainty<0.001||depthUncertainty>2){
    throw new Error('Для верхней перемычки нужны измеренные размеры и явные положительные допуски высоты, datum, толщины, пролёта и глубины (не менее 0,001 м).');
   }
   const verticalUncertainty=clearHeightUncertainty+floorDatumUncertainty+thicknessUncertainty;
   const beamBottom=clearHeight;
   const beamTop=clearHeight+thickness;
   const beamWidth=span+spanUncertainty;
   const beamDepth=lintelDepth+depthUncertainty;
   if(verticalUncertainty>2||beamBottom-verticalUncertainty<=0.05||
      beamTop+verticalUncertainty>30||beamDepth>10||
      lintelDepth-depthUncertainty<=0.05||
      span-spanUncertainty<clearWidth-widthUncertainty){
    throw new Error('Интервальная оболочка верхней перемычки выходит за допустимые вертикальные или горизонтальные границы.');
   }
   const ux=Math.cos(heading),uy=Math.sin(heading);
   const nx=-uy,ny=ux;
   const point=(along,across)=>({
    x:centerX+along*ux+across*nx,
    y:centerY+along*uy+across*ny
   });
   const nominalPolygon=[
    point(-beamWidth/2,-beamDepth/2),
    point(beamWidth/2,-beamDepth/2),
    point(beamWidth/2,beamDepth/2),
    point(-beamWidth/2,beamDepth/2)
   ];
   const radius=Math.max(...nominalPolygon.map(point=>Math.hypot(point.x-centerX,point.y-centerY)));
   const headingInflation=2*radius*Math.sin(headingUncertaintyDeg*Math.PI/360);
   const positionInflation=Math.SQRT2*positionUncertainty;
   const totalInflation=positionInflation+headingInflation;
   const polygon=inflateConvexPolygon(nominalPolygon,totalInflation);
   lintelObstacle={
    name:'Верхняя перемычка ворот',
    kind:'gate-lintel',
    polygon,
    zMin:beamBottom,
    zMax:beamTop,
    zUncertainty:verticalUncertainty,
    gateUncertainty:{
     clearHeight,
     clearHeightUncertainty,
     floorDatumUncertainty,
     thickness,
     thicknessUncertainty,
     span,
     spanUncertainty,
     depth:lintelDepth,
     depthUncertainty,
     widthUncertainty,
     positionUncertainty,
     headingUncertaintyDeg,
     positionInflation,
     headingInflation,
     totalInflation
    }
   };
  }
  // widthUncertainty is an absolute bound on the full clear width. Moving
  // both jambs inward by half this amount models the narrowest opening.
  const conservativeClearWidth=clearWidth-widthUncertainty;
  const conservativePostWidth=postWidth+postWidthUncertainty;
  // The obstacle must cover the union of every admissible jamb position, not
  // only the narrowest opening. A wider opening moves each jamb outward by
  // widthUncertainty/2 relative to nominal; comparing both width extremes
  // therefore adds the full width bound to each jamb's outer envelope while
  // preserving the worst-case inner face at the narrowed opening boundary.
  const conservativeJambEnvelopeWidth=conservativePostWidth+widthUncertainty;
  const conservativeDepth=depth+depthUncertainty;
  const ux=Math.cos(heading),uy=Math.sin(heading);
  const nx=-uy,ny=ux;
  const halfOffset=conservativeClearWidth/2+conservativeJambEnvelopeWidth/2;
  const headingDelta=headingUncertaintyDeg*Math.PI/180;
  const positionInflation=Math.SQRT2*positionUncertainty;
  const makePost=(side,name)=>{
   const cx=centerX+side*halfOffset*ux;
   const cy=centerY+side*halfOffset*uy;
   const point=(along,across)=>({
    x:cx+along*ux+across*nx,
    y:cy+along*uy+across*ny
   });
   const nominalPolygon=[
    point(-conservativeJambEnvelopeWidth/2,-conservativeDepth/2),
    point(conservativeJambEnvelopeWidth/2,-conservativeDepth/2),
    point(conservativeJambEnvelopeWidth/2,conservativeDepth/2),
    point(-conservativeJambEnvelopeWidth/2,conservativeDepth/2)
   ];
   // A heading error rotates every jamb vertex around the manually supplied
   // gate center. 2*R*sin(delta/2) bounds that displacement for |delta|.
   const radius=Math.max(...nominalPolygon.map(p=>Math.hypot(p.x-centerX,p.y-centerY)));
   const headingInflation=2*radius*Math.sin(headingDelta/2);
   const uncertaintyInflation=positionInflation+headingInflation;
   const polygon=inflateConvexPolygon(nominalPolygon,uncertaintyInflation);
   return {
    name,kind:'gate-jamb',polygon,
    gateUncertainty:{
     nominalClearWidth:clearWidth,
     conservativeClearWidth,
     widthUncertainty,
     nominalPostWidth:postWidth,
     postWidthUncertainty,
     conservativePostWidth,
     widthUncertaintyOuterEnvelopeExtension:widthUncertainty,
     conservativeJambEnvelopeWidth,
     nominalDepth:depth,
     depthUncertainty,
     conservativeDepth,
     positionUncertaintyPerAxis:positionUncertainty,
     headingUncertaintyDeg,
     positionInflation,
     headingInflation,
     totalInflation:uncertaintyInflation
    }
   };
  };
  const obstacles=[
   makePost(-1,'Левый косяк ворот'),
   makePost(1,'Правый косяк ворот')
  ];
  if(lintelObstacle)obstacles.push(lintelObstacle);
  return obstacles;
 }
 function intersects(a,b){
  for(const poly of [a,b])for(let i=0;i<poly.length;i++){
   const n=poly[(i+1)%poly.length],c=poly[i],dx=n.x-c.x,dy=n.y-c.y,l=Math.hypot(dx,dy)||1;
   const ax=-dy/l,ay=dx/l,pa=a.map(v=>v.x*ax+v.y*ay),pb=b.map(v=>v.x*ax+v.y*ay);
   if(Math.max(...pa)<Math.min(...pb)||Math.max(...pb)<Math.min(...pa))return false;
  }
  return true;
 }
 function segDist(p,a,b){
  const dx=b.x-a.x,dy=b.y-a.y,l=dx*dx+dy*dy,t=l?clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/l,0,1):0;
  return Math.hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);
 }
 function polyDist(a,b){
  if(intersects(a,b))return 0;
  let d=Infinity;
  for(const p of a)for(let i=0;i<b.length;i++)d=Math.min(d,segDist(p,b[i],b[(i+1)%b.length]));
  for(const p of b)for(let i=0;i<a.length;i++)d=Math.min(d,segDist(p,a[i],a[(i+1)%a.length]));
  return d;
 }
 function hasCalibratedRoadSurface(params){
  const surface=params&&params.roadSurface;
  if(!surface||!rootPhysics||typeof rootPhysics.validateRoadSurface!=='function')return false;
  try{
   const errors=rootPhysics.validateRoadSurface(surface);
   return Array.isArray(errors)&&errors.length===0;
  }catch(_){return false;}
 }
 function adjustVerticalRangeToRoadSurface(range,polygon,params){
  if(!range||!hasCalibratedRoadSurface(params))return null;
  if(rootPhysics&&typeof rootPhysics.verticalRangeOnRoadSurface==='function'){
   return rootPhysics.verticalRangeOnRoadSurface(range,polygon,params.roadSurface);
  }
  return null;
 }
 function roadSurfaceGradientBound(params){
  const surface=params&&params.roadSurface;
  if(!surface)return 0;
  return Math.hypot(surface.gradeX,surface.gradeY)+
   Math.hypot(surface.gradeXUncertainty,surface.gradeYUncertainty);
 }
 function roadSurfaceSpatialRateScale(params){
  return Math.hypot(1,roadSurfaceGradientBound(params));
 }
 function distanceWithVertical(poly,obstacle,vehicleRange){
  const horizontalDistance=polyDist(poly,obstacle.poly);
  const roadSurfaceStatus=obstacle.roadSurfaceStatus||
   (vehicleRange&&vehicleRange.roadSurfaceStatus)||null;
  const suspensionStatus=vehicleRange&&vehicleRange.suspensionStatus||null;
  const suspensionDisplacement=vehicleRange&&vehicleRange.suspensionDisplacement||null;
  if(!obstacle.hasVerticalDefinition)return {distance:horizontalDistance,horizontalDistance,verticalGap:null,verticalStatus:'2d-obstacle',roadSurfaceStatus,suspensionStatus,suspensionDisplacement};
  if(!obstacle.verticalRange)return {distance:horizontalDistance,horizontalDistance,verticalGap:null,verticalStatus:'road-surface-unverified',roadSurfaceStatus:roadSurfaceStatus||'road-surface-unverified-horizontal-only',suspensionStatus,suspensionDisplacement};
  if(!vehicleRange)return {distance:horizontalDistance,horizontalDistance,verticalGap:null,verticalStatus:'vehicle-height-unverified',roadSurfaceStatus,suspensionStatus,suspensionDisplacement};
  const verticalGap=Math.max(0,obstacle.verticalRange.min-vehicleRange.max,vehicleRange.min-obstacle.verticalRange.max);
  return {distance:Math.hypot(horizontalDistance,verticalGap),horizontalDistance,verticalGap,
   verticalStatus:verticalGap>1e-9?'vertical-separated':'vertical-overlap',roadSurfaceStatus,suspensionStatus,suspensionDisplacement};
 }
 function shouldReplaceClearanceSummary(currentDistance,currentStatus,candidateDistance,candidateStatus){
  if(candidateDistance<currentDistance)return true;
  return Math.abs(candidateDistance-currentDistance)<=1e-12&&
   candidateStatus==='vertical-overlap'&&currentStatus!=='vertical-overlap';
 }
 function polygonBounds(poly){
  let minX=Infinity,minY=Infinity,maxX=-Infinity,maxY=-Infinity;
  for(const p of poly){minX=Math.min(minX,p.x);minY=Math.min(minY,p.y);maxX=Math.max(maxX,p.x);maxY=Math.max(maxY,p.y);}
  return {minX,minY,maxX,maxY};
 }
 function aabbDistance(a,b){
  const dx=Math.max(0,a.minX-b.maxX,b.minX-a.maxX);
  const dy=Math.max(0,a.minY-b.maxY,b.minY-a.maxY);
  return Math.hypot(dx,dy);
 }
 function validateObstacles(obstacles){
  const errors=[];
  if(!Array.isArray(obstacles))return ['Список препятствий должен быть массивом.'];
  obstacles.forEach((o,index)=>{
   if(!o||typeof o!=='object'){
    errors.push('Препятствие '+(index+1)+' имеет неверный формат.');
    return;
   }
   if(Array.isArray(o.polygon)){
    if(!isConvexPolygon(o.polygon)){
     errors.push('Препятствие '+(index+1)+' должно быть конечным невырожденным выпуклым многоугольником.');
    }
   }else if(!Number.isFinite(o.x)||!Number.isFinite(o.y)||
      !Number.isFinite(o.w)||!Number.isFinite(o.h)||o.w<=0||o.h<=0){
    errors.push('Препятствие '+(index+1)+' должно иметь конечные координаты и положительные ширину/высоту либо выпуклый polygon.');
   }
   if(o.nominalPolygon!==undefined&&!isConvexPolygon(o.nominalPolygon)){
    errors.push('Номинальный контур препятствия '+(index+1)+' должен быть конечным невырожденным выпуклым многоугольником.');
   }
   const hasZMin=o.zMin!==undefined,hasZMax=o.zMax!==undefined;
   if(hasZMin!==hasZMax){errors.push('Препятствие '+(index+1)+': вертикальный интервал должен содержать одновременно zMin и zMax.');}
   else if(hasZMin&&(!Number.isFinite(o.zMin)||!Number.isFinite(o.zMax)||o.zMin< -2||o.zMax>30||o.zMax<=o.zMin)){
    errors.push('Препятствие '+(index+1)+': zMin/zMax должны задавать конечный интервал от −2 до 30 м.');
   }
   const hasZUncertainty=o.zUncertainty!==undefined;
   if(hasZMin&&(!Number.isFinite(o.zUncertainty)||o.zUncertainty<0.001||o.zUncertainty>2)){
    errors.push('Препятствие '+(index+1)+': для вертикального интервала требуется явно заданная положительная zUncertainty от 0,001 до 2 м; отсутствие или ноль не считаются точным измерением.');
   }else if(hasZUncertainty&&(!Number.isFinite(o.zUncertainty)||o.zUncertainty<0||o.zUncertainty>2)){
    errors.push('Препятствие '+(index+1)+': zUncertainty должна находиться в диапазоне 0–2 м.');
   }
   if(!hasZMin&&hasZUncertainty&&Number.isFinite(o.zUncertainty)&&o.zUncertainty>0)errors.push('Препятствие '+(index+1)+': zUncertainty можно задавать только вместе с zMin/zMax.');
  });
  return errors;
 }
 function validateSafetyGradeEligibility(params){
  if(!rootPhysics||typeof rootPhysics.trailerDynamicsModelStatus!=='function'){
   return {eligible:false,reason:'trailer-dynamics-status-unavailable',model:'unknown'};
  }
  const status=rootPhysics.trailerDynamicsModelStatus(params);
  return {
   eligible:status.safetyGradeEligible===true,
   reason:status.safetyGradeEligible===true?null:'trailer-dynamics-not-safety-validated',
   model:status.model||'unknown',
   configuration:status.configuration||'unknown',
   limitations:Array.isArray(status.limitations)?status.limitations.slice():[]
  };
 }
 function validatePlanOptions(options){
  const errors=[];
  if(!options||typeof options!=='object')return ['Параметры планировщика отсутствуют.'];
  const {start,goal,params,obstacles,integrate}=options;
  if(!start||![start.x,start.y,start.psi,start.psiT].every(Number.isFinite)){
   errors.push('Начальное состояние должно содержать конечные x, y, psi и psiT.');
  }
  if(!goal||!Number.isFinite(goal.x)||!Number.isFinite(goal.y)||
     (goal.heading!==undefined&&goal.heading!==null&&!Number.isFinite(goal.heading))){
   errors.push('Цель должна содержать конечные координаты и корректный курс, если он задан.');
  }
  if(typeof integrate!=='function')errors.push('Функция интегрирования движения отсутствует.');
  const geometryErrors=rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
   rootPhysics.validateVehicleParams(params):['Модуль проверки геометрии недоступен.'];
  errors.push(...geometryErrors);
  if(options.requireSafetyGrade!==undefined&&typeof options.requireSafetyGrade!=='boolean'){
   errors.push('requireSafetyGrade должен быть логическим значением.');
  }
  if(options.requireSafetyGrade===true){
   const eligibility=validateSafetyGradeEligibility(params);
   if(!eligibility.eligible){
    errors.push('Рекомендация заблокирована: физическая модель полуприцепа не прошла проверку уровня безопасности ('+eligibility.reason+', model='+eligibility.model+').');
   }
  }
  errors.push(...validateObstacles(obstacles));
  if(options.maxExpansions!==undefined&&(!Number.isInteger(options.maxExpansions)||options.maxExpansions<1||options.maxExpansions>500000)){
   errors.push('Лимит расширений должен быть целым числом от 1 до 500000.');
  }
  if(options.firstActionConstraint!==undefined){
   const constraint=options.firstActionConstraint;
   if(!constraint||![-1,1].includes(constraint.initialGear)||!['left','right'].includes(constraint.firstTurn)){
    errors.push('Ограничение первого действия должно задавать initialGear -1/1 и firstTurn left/right.');
   }
  }
  if(options.maxSteer!==undefined&&(!Number.isFinite(options.maxSteer)||options.maxSteer<=0||options.maxSteer>=Math.PI/2)){
   errors.push('Максимальный угол поворота должен быть больше нуля и меньше 90°.');
  }
  if(options.minClearance!==undefined&&(!Number.isFinite(options.minClearance)||options.minClearance<0||options.minClearance>10)){
   errors.push('Требуемый зазор должен быть числом от 0 до 10 м.');
  }
  const positionTolerance=options.positionTolerance??0.9;
  const headingTolerance=options.headingTolerance??12*Math.PI/180;
  const maxTerminalArticulation=options.maxTerminalArticulation??12*Math.PI/180;
  if(!Number.isFinite(positionTolerance)||positionTolerance<=0||positionTolerance>10){
   errors.push('Допуск положения должен быть больше нуля и не превышать 10 м.');
  }
  if(!Number.isFinite(headingTolerance)||headingTolerance<0||headingTolerance>Math.PI){
   errors.push('Допуск курса должен находиться в диапазоне 0–180°.');
  }
  if(!Number.isFinite(maxTerminalArticulation)||maxTerminalArticulation<0||maxTerminalArticulation>Math.PI){
   errors.push('Допуск угла сочленения должен находиться в диапазоне 0–180°.');
  }
  if(options.bounds!==undefined){
   const b=options.bounds;
   if(!b||![b.minX,b.maxX,b.minY,b.maxY].every(Number.isFinite)||
      b.minX>=b.maxX||b.minY>=b.maxY){
    errors.push('Границы поиска должны иметь конечные минимумы меньше максимумов.');
   }
  }
  return errors;
 }
 function createClearanceChecker(obstacles,p){
  const geometryErrors=rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
   rootPhysics.validateVehicleParams(p):['Модуль проверки геометрии недоступен.'];
  if(geometryErrors.length)throw new Error('Некорректная геометрия автопоезда: '+geometryErrors.join(' '));
  if(!rootPhysics||typeof rootPhysics.vehicleCollisionParts!=='function'){
   throw new Error('Модуль отдельных collision-компонентов автопоезда недоступен.');
  }
  const obstacleErrors=validateObstacles(obstacles);
  if(obstacleErrors.length)throw new Error('Некорректные препятствия: '+obstacleErrors.join(' '));
  const prepared=obstacles.map(o=>{
   const poly=obstaclePoly(o),zUncertainty=o.zUncertainty;
   const baseVerticalRange=Number.isFinite(o.zMin)&&Number.isFinite(o.zMax)?
    {min:o.zMin-zUncertainty,max:o.zMax+zUncertainty}:null;
   const hasVerticalDefinition=!!baseVerticalRange;
   const verticalRange=adjustVerticalRangeToRoadSurface(baseVerticalRange,poly,p);
   return {poly,bounds:polygonBounds(poly),name:o.name||'препятствие',verticalRange,hasVerticalDefinition,
    roadSurfaceStatus:hasVerticalDefinition?
     (verticalRange&&verticalRange.roadSurfaceStatus||'road-surface-unverified-horizontal-only'):null};
  });
  const includeInternalComponentsForVertical=prepared.some(obstacle=>obstacle.hasVerticalDefinition&&!!obstacle.verticalRange);
  return function(q,steerOverride){
   // Undefined override delegates to the state; unknown static steering is
   // represented by the physics module's circumscribed front-tire envelope.
   const groups=rootPhysics.vehicleCollisionParts(q,p,steerOverride,includeInternalComponentsForVertical);
   const perPart=groups.map(group=>({
    distance:Infinity,obstacle:null,vehiclePart:group.vehiclePart,bodyIndex:group.bodyIndex,component:null,
    horizontalDistance:Infinity,verticalGap:null,verticalStatus:null,roadSurfaceStatus:null,suspensionStatus:null,suspensionDisplacement:null,verticalUnverifiedObstacleCount:0,verticalEvaluatedObstacleCount:0
   }));
   const perMirror=groups.flatMap(group=>group.components
    .filter(component=>component.sideKey==='left'||component.sideKey==='right')
    .map(component=>({
     name:component.name,sideKey:component.sideKey,vehiclePart:group.vehiclePart,bodyIndex:group.bodyIndex,
     obstacle:null,horizontalDistance:Infinity,verticalGap:null,verticalStatus:null,
     distance:Infinity,distanceObstacle:null,distanceHorizontalDistance:Infinity,
     distanceVerticalGap:null,distanceVerticalStatus:null,distanceRoadSurfaceStatus:null,
     roadSurfaceStatus:null,horizontalMotionStatus:component.horizontalMotionStatus||'not-assessed',
     horizontalMotionModel:component.horizontalMotionModel||'nominal-static-polygon-only',
     verticalUnverifiedObstacleCount:0,verticalEvaluatedObstacleCount:0,
     componentRef:component
    }))
   );
   const mirrorByComponent=new Map(perMirror.map(item=>[item.componentRef,item]));
   for(const obstacle of prepared){
    for(let i=0;i<groups.length;i++){
     for(const component of groups[i].components){
      const bounds=polygonBounds(component.polygon);
      const aabbLowerBound=aabbDistance(bounds,obstacle.bounds);
      const mirror=mirrorByComponent.get(component);
      const canCompareVertical=!!component.verticalRange&&!!obstacle.verticalRange;
      const improvesPart=aabbLowerBound<perPart[i].distance||
       (canCompareVertical&&Math.abs(aabbLowerBound-perPart[i].distance)<=1e-12&&perPart[i].verticalStatus!=='vertical-overlap');
      const improvesMirror=!!mirror&&(
       aabbLowerBound<mirror.horizontalDistance||aabbLowerBound<mirror.distance||
       (canCompareVertical&&Math.abs(aabbLowerBound-mirror.horizontalDistance)<=1e-12&&mirror.verticalStatus!=='vertical-overlap')||
       (canCompareVertical&&Math.abs(aabbLowerBound-mirror.distance)<=1e-12&&mirror.distanceVerticalStatus!=='vertical-overlap')
      );
      if(!improvesPart&&!improvesMirror)continue;
      const componentVerticalRange=adjustVerticalRangeToRoadSurface(component.verticalRange,component.polygon,p);
      const measure=distanceWithVertical(component.polygon,obstacle,componentVerticalRange);
      if(obstacle.hasVerticalDefinition){
       if(improvesPart){
        if(obstacle.verticalRange&&componentVerticalRange)perPart[i].verticalEvaluatedObstacleCount++;
        else perPart[i].verticalUnverifiedObstacleCount++;
       }
       if(improvesMirror){
        if(obstacle.verticalRange&&componentVerticalRange)mirror.verticalEvaluatedObstacleCount++;
        else mirror.verticalUnverifiedObstacleCount++;
       }
      }
      if(improvesMirror&&shouldReplaceClearanceSummary(
       mirror.horizontalDistance,mirror.verticalStatus,measure.horizontalDistance,measure.verticalStatus
      )){
       Object.assign(mirror,{
        horizontalDistance:measure.horizontalDistance,
        verticalGap:measure.verticalGap,verticalStatus:measure.verticalStatus,
        roadSurfaceStatus:measure.roadSurfaceStatus,obstacle:obstacle.name
       });
      }
      if(improvesMirror&&shouldReplaceClearanceSummary(
       mirror.distance,mirror.distanceVerticalStatus,measure.distance,measure.verticalStatus
      )){
       Object.assign(mirror,{
        distance:measure.distance,distanceObstacle:obstacle.name,
        distanceHorizontalDistance:measure.horizontalDistance,
        distanceVerticalGap:measure.verticalGap,
        distanceVerticalStatus:measure.verticalStatus,
        distanceRoadSurfaceStatus:measure.roadSurfaceStatus
       });
      }
      if(improvesPart&&shouldReplaceClearanceSummary(
       perPart[i].distance,perPart[i].verticalStatus,measure.distance,measure.verticalStatus
      )){
       perPart[i]={distance:measure.distance,horizontalDistance:measure.horizontalDistance,verticalGap:measure.verticalGap,verticalStatus:measure.verticalStatus,
        roadSurfaceStatus:measure.roadSurfaceStatus,suspensionStatus:measure.suspensionStatus,suspensionDisplacement:measure.suspensionDisplacement,
        obstacle:obstacle.name,vehiclePart:groups[i].vehiclePart,bodyIndex:groups[i].bodyIndex,component:component.name,
        verticalUnverifiedObstacleCount:perPart[i].verticalUnverifiedObstacleCount,verticalEvaluatedObstacleCount:perPart[i].verticalEvaluatedObstacleCount};
      }
     }
    }
   }
   let nearest=perPart[0];
   for(let i=1;i<perPart.length;i++){
    if(shouldReplaceClearanceSummary(nearest.distance,nearest.verticalStatus,perPart[i].distance,perPart[i].verticalStatus)){
     nearest=perPart[i];
    }
   }
   return {distance:nearest.distance,hit:nearest.obstacle,obstacle:nearest.obstacle,
    steeringOrientationStatus:groups[0]?.steeringOrientationStatus||'unavailable',
    vehiclePart:nearest.vehiclePart,bodyIndex:nearest.bodyIndex,component:nearest.component,verticalStatus:nearest.verticalStatus,verticalGap:nearest.verticalGap,
    suspensionStatus:nearest.suspensionStatus,suspensionDisplacement:nearest.suspensionDisplacement,
    roadSurfaceStatus:nearest.roadSurfaceStatus||(
     prepared.some(obstacle=>obstacle.hasVerticalDefinition)?
      (prepared.some(obstacle=>obstacle.hasVerticalDefinition&&obstacle.verticalRange)?
       'configured-planar-surface-with-bounds':'road-surface-unverified-horizontal-only'):
      'not-used'),
    verticalUnverifiedCount:perPart.reduce((sum,item)=>sum+item.verticalUnverifiedObstacleCount,0),
    verticalEvaluatedCount:perPart.reduce((sum,item)=>sum+item.verticalEvaluatedObstacleCount,0),
    perPart,perMirror:perMirror.map(({componentRef,...item})=>item)};
  };
 }
 function horizontalCabMirrorRadiusFromRearAxle(p){
  if(!p||typeof p!=='object'||Array.isArray(p))return NaN;
  if(!rootPhysics||typeof rootPhysics.vehiclePolygons!=='function'||
     typeof rootPhysics.horizontalMotionEnvelope!=='function'||
     typeof rootPhysics.mirrorPolygons!=='function')return NaN;
  // Radial distance is invariant to global x/y and tractor heading, so one
  // canonical pose is sufficient for a per-parameter precomputation.
  const pose={x:0,y:0,psi:0,psiT:0};
  const cabOffset=p.cabOffset??2.1;
  const bodyPolygons=rootPhysics.vehiclePolygons(pose,p);
  if(!Array.isArray(bodyPolygons)||!Array.isArray(bodyPolygons[1]))return NaN;
  const cabEnvelope=rootPhysics.horizontalMotionEnvelope(
   bodyPolygons[1],{x:cabOffset,y:0},0,p.cabMountHorizontalMotion,'cabMountHorizontalMotion'
  );
  const mirrorComponents=rootPhysics.mirrorPolygons(pose,p);
  const polygons=[cabEnvelope.polygon,...mirrorComponents.map(component=>component.polygon)];
  let maximum=0,found=false;
  for(const polygon of polygons){
   if(!Array.isArray(polygon))continue;
   for(const point of polygon){
    const radius=Math.hypot(point.x,point.y);
    if(Number.isFinite(radius)){maximum=Math.max(maximum,radius);found=true;}
   }
  }
  return found?maximum:NaN;
 }
 function sweptDisplacementRatesPerMeterWithCabRadius(steer,p,q=null,maxDistance=0.05,precomputedCabMirrorRadius=null){
  if(!p||typeof p!=='object')throw new Error('Vehicle geometry is missing for swept-clearance checking.');
  if(!Number.isFinite(steer)||Math.abs(steer)>=Math.PI/2)throw new Error('Steering angle is outside the valid range.');
  const geometryErrors=rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
   rootPhysics.validateVehicleParams(p):['Vehicle geometry validation is unavailable.'];
  if(geometryErrors.length)throw new Error('Vehicle geometry is incomplete or invalid for swept-clearance checking: '+geometryErrors.join(' '));
  const wheelbase=Number(p.wheelbase),hitchOffset=Number(p.hitchOffset);
  const kingpinAxles=Number(p.kingpinAxles),trailerLength=Number(p.trailerLength),trailerWidth=Number(p.trailerWidth);
  if(!Number.isFinite(maxDistance)||maxDistance<=0)throw new Error('Swept-check distance must be positive.');
  const tractorYawPerMeter=Math.abs(Math.tan(steer)/wheelbase);
  const footprintUncertainty=Number.isFinite(p.footprintUncertainty)?p.footprintUncertainty:0;
  const tractorFrontTrack=p.tractorFrontTrack??2.05;
  const tractorRearTrack=p.tractorRearTrack??2.05;
  const tireLength=p.tireLength??0.72;
  const tireWidth=p.tireWidth??0.44;
  const rearPairSpacing=Number.isFinite(p.tractorRearTireCenterSpacing)?p.tractorRearTireCenterSpacing:0;
  const tractorRearGroupWidth=rearPairSpacing>0?rearPairSpacing+tireWidth:
   (Number.isFinite(p.tractorRearTireGroupWidth)&&p.tractorRearTireGroupWidth>0?
    p.tractorRearTireGroupWidth:tireWidth);
  const trailerGroupWidth=Number.isFinite(p.trailerTireGroupWidth)&&p.trailerTireGroupWidth>0?
   p.trailerTireGroupWidth:tireWidth;
  const tractorWheelCornerRadius=Math.hypot(
   tireLength/2+footprintUncertainty,
   Math.max(tireWidth,tractorRearGroupWidth)/2+footprintUncertainty
  );
  const tractorFrontOverhang=p.tractorFrontOverhang??5.0;
  const tractorRearOverhang=p.tractorRearOverhang??1.2;
  const tractorBodyWidth=p.tractorBodyWidth??2.55;
  const tractorHalfWidth=tractorBodyWidth/2+footprintUncertainty;
  // Bound both front and rear body corners about the rear-axle reference;
  // tire corners and configured hardware are included separately below.
  let tractorRadius=Math.max(
   Math.hypot(tractorFrontOverhang+footprintUncertainty,tractorHalfWidth),
   Math.hypot(tractorRearOverhang+footprintUncertainty,tractorHalfWidth),
   Math.hypot(wheelbase,tractorFrontTrack/2)+tractorWheelCornerRadius,
   Math.hypot(0,tractorRearTrack/2)+tractorWheelCornerRadius
  );
  const auxiliaryEnvelopes=Array.isArray(p.auxiliaryEnvelopes)?p.auxiliaryEnvelopes:[];
  const hardwareTrailerAxleOffsets=resolveTrailerAxleOffsets(p);
  const axleSpacingInfo=typeof rootPhysics.trailerAxleSpacingUncertaintyInfo==='function'?
   rootPhysics.trailerAxleSpacingUncertaintyInfo(p):null;
  const axlePositionUncertaintyBounds=axleSpacingInfo?
   [axleSpacingInfo.bounds[0],0,axleSpacingInfo.bounds[1]]:[null,0,null];
  const auxiliaryTrailerSweepPoints=[];
  for(const entry of auxiliaryEnvelopes){
   const margin=(entry.uncertaintyMargin??0)+footprintUncertainty;
   const halfLength=entry.length/2+margin;
   const halfWidth=entry.width/2+margin;
   const heading=(entry.headingOffsetDeg??0)*Math.PI/180;
   const c=Math.cos(heading),s=Math.sin(heading);
   const trailerAnchor=entry.anchor.startsWith('trailer-axle-');
   const anchorAxleIndex=trailerAnchor?Number(entry.anchor.slice(-1))-1:-1;
   const baseLongitudinal=entry.anchor==='tractor-front-axle'?wheelbase:
    (entry.anchor==='tractor-rear-axle'?0:
     hardwareTrailerAxleOffsets[anchorAxleIndex]);
   const anchorUncertainty=trailerAnchor?axlePositionUncertaintyBounds[anchorAxleIndex]:0;
   const anchorLongitudinals=Number.isFinite(anchorUncertainty)?
    [baseLongitudinal-anchorUncertainty,baseLongitudinal+anchorUncertainty]:
    [baseLongitudinal];
   for(const longitudinalSign of [-1,1]){
    for(const lateralSign of [-1,1]){
     const localLongitudinal=(entry.longitudinalOffset??0)+
      c*longitudinalSign*halfLength-s*lateralSign*halfWidth;
     const localLateral=(entry.lateralOffset??0)+
      s*longitudinalSign*halfLength+c*lateralSign*halfWidth;
     if(entry.anchor.startsWith('tractor-')){
      tractorRadius=Math.max(tractorRadius,Math.hypot(baseLongitudinal+localLongitudinal,localLateral));
     }else{
      for(const anchorLongitudinal of anchorLongitudinals){
       auxiliaryTrailerSweepPoints.push({
        longitudinal:anchorLongitudinal+localLongitudinal,
        lateral:localLateral
       });
      }
     }
    }
   }
  }
  const cabOffset=p.cabOffset??2.1;
  const cabFront=p.cabFront??1.35;
  const cabWidth=p.cabWidth??2.25;
  let cabRadiusFromRearAxle=cabOffset+Math.hypot(
   cabFront+footprintUncertainty,(cabWidth+2*footprintUncertainty)/2
  );
  const mirrorOutboard=p.mirrorOutboard??0;
  if(mirrorOutboard>0){
   const mirrorLongitudinal=p.mirrorLongitudinal??3.0;
   const mirrorHalfLength=(p.mirrorLength??0.8)/2+footprintUncertainty;
   const mirrorOuterLateral=cabWidth/2+mirrorOutboard+footprintUncertainty;
   const mirrorRadius=Math.max(
    Math.hypot(mirrorLongitudinal-mirrorHalfLength,mirrorOuterLateral),
    Math.hypot(mirrorLongitudinal+mirrorHalfLength,mirrorOuterLateral)
   );
   cabRadiusFromRearAxle=Math.max(cabRadiusFromRearAxle,mirrorRadius);
  }
  const trailerKingpinToFront=p.trailerKingpinToFront??1.5;
  const trailerFrontFromAxle=kingpinAxles+trailerKingpinToFront+footprintUncertainty;
  const trailerRearFromAxle=kingpinAxles-(trailerLength-trailerKingpinToFront+footprintUncertainty);
  const trailerAxleOffsets=hardwareTrailerAxleOffsets;
  const trailerWheelHalfLength=tireLength/2+footprintUncertainty;
  const trailerWheelLongitudinals=trailerAxleOffsets.flatMap((offset,index)=>{
   const bound=axlePositionUncertaintyBounds[index];
   const possibleCenters=Number.isFinite(bound)?[offset-bound,offset+bound]:[offset];
   return possibleCenters.flatMap(center=>[
    center-trailerWheelHalfLength,center+trailerWheelHalfLength
   ]);
  });
  if(q&&(!Number.isFinite(q.psi)||!Number.isFinite(q.psiT))){
   throw new Error('Articulation state is invalid for swept-clearance checking.');
  }
  const boundedCabMirrorRadius=Number.isFinite(precomputedCabMirrorRadius)&&precomputedCabMirrorRadius>0?
   precomputedCabMirrorRadius:horizontalCabMirrorRadiusFromRearAxle(p);
  if(Number.isFinite(boundedCabMirrorRadius)){
   cabRadiusFromRearAxle=Math.max(cabRadiusFromRearAxle,boundedCabMirrorRadius);
  }
  const hitchYawCoupling=hitchOffset*tractorYawPerMeter;
  // Every axle may have its own measured track and tire-group width. The swept
  // envelope uses the largest combined outer width and all actual axle offsets.
  const trailerAxleTracks=typeof rootPhysics.trailerAxleTracks==='function'?
   rootPhysics.trailerAxleTracks(p):[p.trailerTrack??(trailerWidth+0.24),p.trailerTrack??(trailerWidth+0.24),p.trailerTrack??(trailerWidth+0.24)];
  const trailerAxleGroupWidths=typeof rootPhysics.trailerAxleTireGroupWidths==='function'?
   rootPhysics.trailerAxleTireGroupWidths(p):[trailerGroupWidth,trailerGroupWidth,trailerGroupWidth];
  const maxTrailerOuterWidth=Math.max(...trailerAxleTracks.map((track,index)=>track+trailerAxleGroupWidths[index]));
  const trailerWidthWithUncertainty=Math.max(
   trailerWidth+2*footprintUncertainty,
   maxTrailerOuterWidth+2*footprintUncertainty
  );
  const trailerLongitudinalOffsets=[trailerFrontFromAxle,trailerRearFromAxle,...trailerWheelLongitudinals];
  const trailerSweepPoints=[];
  for(const longitudinal of trailerLongitudinalOffsets){
   for(const lateral of [-trailerWidthWithUncertainty/2,trailerWidthWithUncertainty/2]){
    trailerSweepPoints.push({longitudinal,lateral});
   }
  }
  trailerSweepPoints.push(...auxiliaryTrailerSweepPoints);
  let trailerPointRate=0;
  for(const coupling of [-hitchYawCoupling,hitchYawCoupling]){
   for(const point of trailerSweepPoints){
    const longitudinal=point.longitudinal,lateral=point.lateral;
    const m11=1+coupling*lateral/kingpinAxles;
    const m12=coupling-lateral/kingpinAxles;
    const m21=-coupling*longitudinal/kingpinAxles;
    const m22=longitudinal/kingpinAxles;
    const column1=m11*m11+m21*m21;
    const column2=m12*m12+m22*m22;
    const cross=m11*m12+m21*m22;
    const largestEigenvalue=0.5*(column1+column2+Math.hypot(column1-column2,2*cross));
    trailerPointRate=Math.max(trailerPointRate,Math.sqrt(Math.max(0,largestEigenvalue)));
   }
  }
  const roadSurfaceGradient=roadSurfaceGradientBound(p);
  const roadSurfaceRateScale=Math.hypot(1,roadSurfaceGradient);
  return {
   tractor:(1+tractorRadius*tractorYawPerMeter)*roadSurfaceRateScale,
   cab:(1+cabRadiusFromRearAxle*tractorYawPerMeter)*roadSurfaceRateScale,
   trailer:trailerPointRate*roadSurfaceRateScale,
   roadSurfaceGradientBound:roadSurfaceGradient,
   roadSurfaceRateScale,
   axleSpacingUncertaintyStatus:axleSpacingInfo?
    (axleSpacingInfo.bounds.every(Number.isFinite)?'complete':'incomplete'):'unavailable',
   axlePositionUncertaintyBounds
  };
 }
 function sweptDisplacementRatesPerMeter(steer,p,q=null,maxDistance=0.05){
  return sweptDisplacementRatesPerMeterWithCabRadius(
   steer,p,q,maxDistance,horizontalCabMirrorRadiusFromRearAxle(p)
  );
 }
 function sweptDisplacementPerMeterWithCabRadius(steer,p,q,maxDistance,precomputedCabMirrorRadius){
  const rates=sweptDisplacementRatesPerMeterWithCabRadius(
   steer,p,q,maxDistance,precomputedCabMirrorRadius
  );
  return Math.max(rates.tractor,rates.cab,rates.trailer);
 }
 function sweptDisplacementPerMeter(steer,p,q=null,maxDistance=0.05){
  return sweptDisplacementPerMeterWithCabRadius(
   steer,p,q,maxDistance,horizontalCabMirrorRadiusFromRearAxle(p)
  );
 }
 function clearance(q,obstacles,p,steerOverride){return createClearanceChecker(obstacles,p)(q,steerOverride);}
 function analyzeTrajectoryClearance(states,obstacles,p){
  if(!Array.isArray(states)||states.length===0)throw new Error('Route states are required for per-part clearance analysis.');
  const check=createClearanceChecker(obstacles,p);
  const cabMirrorEnvelopeRadius=horizontalCabMirrorRadiusFromRearAxle(p);
  const partNames=['тягач','кабина','полуприцеп'];
  const parts=partNames.map((vehiclePart,bodyIndex)=>({
   vehiclePart,bodyIndex,minimumSampledClearance:Infinity,minimumSampledDetail:null,
   minimumClearanceLowerBound:Infinity,limitingDetail:null
  }));
  const mirrorConfigured=Number.isFinite(p?.mirrorOutboard)&&p.mirrorOutboard>0;
  const mirrorClearances=[
   {name:'левое зеркало',sideKey:'left'},
   {name:'правое зеркало',sideKey:'right'}
  ].map(item=>({
   ...item,componentSeen:false,
   minimumSampledClearance:Infinity,minimumSampledClearanceDetail:null,
   minimumClearanceLowerBound:Infinity,limitingClearanceDetail:null,
   minimumSampledHorizontalClearance:Infinity,minimumSampledDetail:null,
   minimumHorizontalClearanceLowerBound:Infinity,limitingDetail:null,
   horizontalMotionStatus:'not-assessed',horizontalMotionModel:'nominal-static-polygon-only'
  }));
  let previousState=null,previousCheck=null,distanceAlongRoute=0;
  let verticalUnverifiedChecks=0,verticalEvaluatedChecks=0;
  const snapshot=q=>({
   x:q.x,y:q.y,psi:q.psi,psiT:q.psiT,
   gear:q.gearKnown===false||(q.gear!==1&&q.gear!==-1)?null:q.gear,
   steer:q.steerKnown===false||!Number.isFinite(q.steer)||Math.abs(q.steer)>=Math.PI/2?null:q.steer,
   gearKnown:q.gearKnown!==false&&(q.gear===1||q.gear===-1),
   steerKnown:q.steerKnown!==false&&Number.isFinite(q.steer)&&Math.abs(q.steer)<Math.PI/2
  });
  for(let index=0;index<states.length;index++){
   const state=states[index];
   if(!state||![state.x,state.y,state.psi,state.psiT].every(Number.isFinite)){
    throw new Error('Route state '+index+' is invalid for per-part clearance analysis.');
   }
   const gear=state.gear;
   const steer=state.steer;
   const gearKnown=state.gearKnown!==false&&(gear===1||gear===-1);
   const steerKnown=state.steerKnown!==false&&Number.isFinite(steer)&&Math.abs(steer)<Math.PI/2;
   if(index>0&&!gearKnown){
    throw new Error('Route state '+index+' has an invalid or missing gear (or gearKnown:false) for moving per-part clearance analysis.');
   }
   if(index>0&&!steerKnown){
    throw new Error('Route state '+index+' has an invalid steering angle or unconfirmed steering (steerKnown:false) for moving per-part clearance analysis.');
   }
   if(index===0&&state.steerKnown===true&&!Number.isFinite(steer)){
    throw new Error('Initial route state declares steering known but has no finite angle for per-part clearance analysis.');
   }
   if(index===0&&state.steerKnown!==false&&Number.isFinite(steer)&&Math.abs(steer)>=Math.PI/2){
    throw new Error('Initial route state has an invalid steering angle for per-part clearance analysis.');
   }
   const currentCheck=check(state);
   verticalUnverifiedChecks+=currentCheck.verticalUnverifiedCount||0;
   verticalEvaluatedChecks+=currentCheck.verticalEvaluatedCount||0;
   for(let partIndex=0;partIndex<parts.length;partIndex++){
    const sample=currentCheck.perPart[partIndex];
    if(sample.distance<parts[partIndex].minimumSampledClearance){
     parts[partIndex].minimumSampledClearance=sample.distance;
     parts[partIndex].minimumSampledDetail=Number.isFinite(sample.distance)?
      {...sample,state:snapshot(state),distanceAlongRoute}:null;
    }
    if(sample.distance<parts[partIndex].minimumClearanceLowerBound){
     parts[partIndex].minimumClearanceLowerBound=sample.distance;
     parts[partIndex].limitingDetail=Number.isFinite(sample.distance)?
      {kind:'sampled-pose',lowerBound:sample.distance,state:snapshot(state),distanceAlongRoute,
       obstacle:sample.obstacle,vehiclePart:sample.vehiclePart}:null;
    }
   }
   const mirrorSamples=new Map((currentCheck.perMirror||[]).map(item=>[item.sideKey,item]));
   for(const mirror of mirrorClearances){
    const sample=mirrorSamples.get(mirror.sideKey);
    if(!sample)continue;
    mirror.componentSeen=true;
    mirror.horizontalMotionStatus=sample.horizontalMotionStatus||'not-assessed';
    mirror.horizontalMotionModel=sample.horizontalMotionModel||'nominal-static-polygon-only';
    if(sample.distance<mirror.minimumSampledClearance){
     mirror.minimumSampledClearance=sample.distance;
     mirror.minimumSampledClearanceDetail=Number.isFinite(sample.distance)?{
      obstacle:sample.distanceObstacle||sample.obstacle,distance:sample.distance,
      horizontalDistance:sample.distanceHorizontalDistance,
      verticalStatus:sample.distanceVerticalStatus||sample.verticalStatus,
      verticalGap:sample.distanceVerticalGap??sample.verticalGap,
      roadSurfaceStatus:sample.distanceRoadSurfaceStatus||sample.roadSurfaceStatus,
      state:snapshot(state),distanceAlongRoute
     }:null;
    }
    if(sample.distance<mirror.minimumClearanceLowerBound){
     mirror.minimumClearanceLowerBound=sample.distance;
     mirror.limitingClearanceDetail=Number.isFinite(sample.distance)?{
      kind:'sampled-pose',lowerBound:sample.distance,
      obstacle:sample.distanceObstacle||sample.obstacle,
      horizontalDistance:sample.distanceHorizontalDistance,
      verticalStatus:sample.distanceVerticalStatus||sample.verticalStatus,
      verticalGap:sample.distanceVerticalGap??sample.verticalGap,
      roadSurfaceStatus:sample.distanceRoadSurfaceStatus||sample.roadSurfaceStatus,
      state:snapshot(state),distanceAlongRoute
     }:null;
    }
    if(sample.horizontalDistance<mirror.minimumSampledHorizontalClearance){
     mirror.minimumSampledHorizontalClearance=sample.horizontalDistance;
     mirror.minimumSampledDetail=Number.isFinite(sample.horizontalDistance)?{
      obstacle:sample.obstacle,horizontalDistance:sample.horizontalDistance,
      verticalStatus:sample.verticalStatus,verticalGap:sample.verticalGap,
      state:snapshot(state),distanceAlongRoute
     }:null;
    }
    if(sample.horizontalDistance<mirror.minimumHorizontalClearanceLowerBound){
     mirror.minimumHorizontalClearanceLowerBound=sample.horizontalDistance;
     mirror.limitingDetail=Number.isFinite(sample.horizontalDistance)?{
      kind:'sampled-pose',lowerBound:sample.horizontalDistance,obstacle:sample.obstacle,
      verticalStatus:sample.verticalStatus,verticalGap:sample.verticalGap,
      state:snapshot(state),distanceAlongRoute
     }:null;
    }
   }
   if(index>0){
    const stepDistance=state.stepDistance;
    if(!Number.isFinite(stepDistance)||stepDistance<=0){
     throw new Error('Route state '+index+' is missing its positive integration stepDistance; continuous per-part bound cannot be established.');
    }
    const chordDistance=Math.hypot(state.x-previousState.x,state.y-previousState.y);
    if(chordDistance>stepDistance+1e-6){
     throw new Error('Route state '+index+' moves farther than its integration stepDistance; per-part swept bound is invalid.');
    }
    const rates=sweptDisplacementRatesPerMeterWithCabRadius(
     state.steer,p,previousState,stepDistance,cabMirrorEnvelopeRadius
    );
    const rateByPart=[rates.tractor,rates.cab,rates.trailer];
    for(let partIndex=0;partIndex<parts.length;partIndex++){
     const reference=previousCheck.perPart[partIndex];
     if(!Number.isFinite(reference.distance))continue;
     const lowerBound=reference.distance-rateByPart[partIndex]*stepDistance;
     if(lowerBound<parts[partIndex].minimumClearanceLowerBound){
      parts[partIndex].minimumClearanceLowerBound=lowerBound;
      parts[partIndex].limitingDetail={
       kind:'segment-lower-bound',lowerBound,vehiclePart:partNames[partIndex],bodyIndex:partIndex,
       obstacleAtReference:reference.obstacle,componentAtReference:reference.component,
       referenceDistance:reference.distance,
       displacementRate:rateByPart[partIndex],stepDistance,distanceAlongRoute,
       from:snapshot(previousState),to:snapshot(state),
       gear:state.gear,steer:state.steer
      };
     }
    }
    const previousMirrors=new Map((previousCheck.perMirror||[]).map(item=>[item.sideKey,item]));
    for(const mirror of mirrorClearances){
     const reference=previousMirrors.get(mirror.sideKey);
     if(!reference)continue;
     // The cab rate includes the largest configured mirror radius and the
     // planar-road gradient scale. It bounds combined 3D distance only for the
     // static vertical intervals supplied to this model; bracket dynamics remain
     // outside the bound unless represented by a conservative configured interval.
     if(Number.isFinite(reference.distance)){
      const lowerBound=reference.distance-rates.cab*stepDistance;
      if(lowerBound<mirror.minimumClearanceLowerBound){
       mirror.minimumClearanceLowerBound=lowerBound;
       mirror.limitingClearanceDetail={
        kind:'segment-3d-distance-lower-bound',lowerBound,component:mirror.name,
        distanceObstacleAtReference:reference.distanceObstacle||reference.obstacle,
        referenceDistance:reference.distance,
        referenceHorizontalDistance:reference.distanceHorizontalDistance,
        verticalStatus:reference.distanceVerticalStatus||reference.verticalStatus,
        verticalGap:reference.distanceVerticalGap??reference.verticalGap,
        roadSurfaceStatus:reference.distanceRoadSurfaceStatus||reference.roadSurfaceStatus,
        displacementRate:rates.cab,stepDistance,distanceAlongRoute,
        horizontalMotionStatus:reference.horizontalMotionStatus||'not-assessed',
        horizontalMotionModel:reference.horizontalMotionModel||'nominal-static-polygon-only',
        from:snapshot(previousState),to:snapshot(state),
        gear:state.gear,steer:state.steer
       };
      }
     }
     if(!Number.isFinite(reference.horizontalDistance))continue;
     // Preserve the independent horizontal bound for side-to-side diagnosis.
     const horizontalLowerBound=reference.horizontalDistance-rates.cab*stepDistance;
     if(horizontalLowerBound<mirror.minimumHorizontalClearanceLowerBound){
      mirror.minimumHorizontalClearanceLowerBound=horizontalLowerBound;
      mirror.limitingDetail={
       kind:'segment-lower-bound',lowerBound:horizontalLowerBound,component:mirror.name,
       obstacleAtReference:reference.obstacle,referenceDistance:reference.horizontalDistance,
       displacementRate:rates.cab,stepDistance,distanceAlongRoute,
       horizontalMotionStatus:reference.horizontalMotionStatus||'not-assessed',
       horizontalMotionModel:reference.horizontalMotionModel||'nominal-static-polygon-only',
       from:snapshot(previousState),to:snapshot(state),
       gear:state.gear,steer:state.steer
      };
     }
    }
    distanceAlongRoute+=stepDistance;
   }
   previousState=state;
   previousCheck=currentCheck;
  }
  const limitingPart=parts.reduce((best,item)=>
   item.minimumClearanceLowerBound<best.minimumClearanceLowerBound?item:best,parts[0]);
  const mirrorClearanceStatus=!mirrorConfigured?'not-configured':
   obstacles.length===0?'no-obstacles':
   mirrorClearances.some(item=>!item.componentSeen)?'incomplete':'computed';
  const reportedMirrorClearances=mirrorClearances.map(item=>({
   ...item,status:!mirrorConfigured?'not-configured':
    obstacles.length===0?'no-obstacles':
    item.componentSeen?'computed':'incomplete'
  }));
  return {
   statesAnalyzed:states.length,segmentsAnalyzed:Math.max(0,states.length-1),distanceAlongRoute,
   initialSteeringOrientationStatus:states[0].steerKnown===false||!Number.isFinite(states[0].steer)?
    'unknown-circumscribed-envelope':'confirmed-state-steering',
   parts,minimumClearanceLowerBound:limitingPart.minimumClearanceLowerBound,verticalUnverifiedChecks,verticalEvaluatedChecks,
   limitingPart:limitingPart.vehiclePart,limitingDetail:limitingPart.limitingDetail,
   mirrorClearances:reportedMirrorClearances,mirrorClearanceStatus,
   mirrorClearanceScope:'per-side horizontal and combined 3D distances at sampled poses; the combined-distance lower bound is extended over each segment with the cab-and-mirror displacement bound and planar-road gradient scale. Vertical separation is usable only when both obstacle and mirror ranges share the calibrated road datum; bracket dynamics are not modelled.',
   mirrorClearanceMethod:'sampled per-side 3D/horizontal distances plus segment Hausdorff lower bound for combined distance',
   method:'per-part Hausdorff displacement bound from each segment start pose',
   note:'Для каждого зеркала отдельно сохраняются горизонтальная дистанция и комбинированная 3D-дистанция. Между узлами маршрута комбинированная нижняя граница уменьшается на верхнюю границу перемещения кабины и зеркал с учётом заданного уклона плоской дороги. Вертикальное разделение учитывается только при наличии согласованных интервалов препятствия и зеркала относительно откалиброванного datum. Подвижность кронштейна, вибрация и динамическое изменение зеркала не моделируются, если не покрыты заданным консервативным интервалом.'
  };
 }
 // A wheel's circumscribed tire envelope is orientation-independent. This lets
 // the swept bound remain valid even when steering changes between sampled poses.
 function wheelEnvelopePolygon(center,radius,segments=16){
  if(!center||![center.x,center.y,radius].every(Number.isFinite)||radius<=0){
   throw new Error('Wheel envelope requires a finite center and positive radius.');
  }
  const vertexRadius=radius/Math.cos(Math.PI/segments);
  return Array.from({length:segments},(_,index)=>{
   const angle=2*Math.PI*index/segments;
   return {x:center.x+vertexRadius*Math.cos(angle),y:center.y+vertexRadius*Math.sin(angle)};
  });
 }
 function matrixSpectralNorm2x2(a,b,c,d){
  const column1=a*a+c*c,column2=b*b+d*d,cross=a*b+c*d;
  const largestEigenvalue=0.5*(column1+column2+Math.hypot(column1-column2,2*cross));
  return Math.sqrt(Math.max(0,largestEigenvalue));
 }
 function wheelCenterDisplacementRatePerMeter(wheel,p,previousState,currentState,segmentSteer){
  const previousSteer=previousState.steerKnown===false||!Number.isFinite(previousState.steer)?
   segmentSteer:previousState.steer;
  const currentSteer=currentState.steerKnown===false||!Number.isFinite(currentState.steer)?
   segmentSteer:currentState.steer;
  if(!Number.isFinite(previousSteer)||!Number.isFinite(currentSteer)){
   throw new Error('Steering must be explicitly known for the moving segment to bound wheel-center displacement.');
  }
  const maxAbsSteer=Math.max(Math.abs(previousSteer),Math.abs(currentSteer));
  const curvature=Math.abs(Math.tan(maxAbsSteer)/p.wheelbase);
  const sideSign=wheel.side==='left'?1:-1;
  const pairLateralOffset=Number.isFinite(wheel.pairLateralOffset)?wheel.pairLateralOffset:0;
  if(wheel.vehiclePart==='тягач'){
   const longitudinal=wheel.axleIndex===1?p.wheelbase:0;
   const track=wheel.axleIndex===1?(p.tractorFrontTrack??2.05):(p.tractorRearTrack??2.05);
   const lateral=Math.abs(sideSign*track/2+pairLateralOffset);
   return Math.hypot(1+lateral*curvature,longitudinal*curvature);
  }
  if(wheel.vehiclePart==='полуприцеп'){
   const offsets=resolveTrailerAxleOffsets(p);
   const nominalLongitudinal=offsets[wheel.axleIndex-1];
   if(!Number.isFinite(nominalLongitudinal))throw new Error('Trailer wheel axle index is invalid for swept-clearance analysis.');
   const axleBound=wheel.axleSpacingUncertaintyBound;
   const longitudinalCandidates=Number.isFinite(axleBound)?
    [nominalLongitudinal-axleBound,nominalLongitudinal+axleBound]:[nominalLongitudinal];
   const tracks=typeof rootPhysics.trailerAxleTracks==='function'?
    rootPhysics.trailerAxleTracks(p):[p.trailerTrack??(p.trailerWidth+0.24),p.trailerTrack??(p.trailerWidth+0.24),p.trailerTrack??(p.trailerWidth+0.24)];
   const track=tracks[wheel.axleIndex-1];
   if(!Number.isFinite(track)||track<=0)throw new Error('Trailer wheel track is invalid for swept-clearance analysis.');
   const lateral=sideSign*track/2+pairLateralOffset;
   const couplingMagnitude=p.hitchOffset*curvature;
   let maximum=0;
   for(const longitudinal of longitudinalCandidates){
    for(const sign of [-1,1]){
     const coupling=sign*couplingMagnitude;
     const a=1+coupling*lateral/p.kingpinAxles;
     const b=coupling-lateral/p.kingpinAxles;
     const c=-coupling*longitudinal/p.kingpinAxles;
     const d=longitudinal/p.kingpinAxles;
     maximum=Math.max(maximum,matrixSpectralNorm2x2(a,b,c,d));
    }
   }
   return maximum;
  }
  throw new Error('Unknown vehicle part in wheel swept-clearance analysis.');
 }
 function analyzeWheelTrajectoryClearance(states,obstacles,p,options={}){
  if(!Array.isArray(states)||states.length===0){
   throw new Error('Route states are required for per-wheel clearance analysis.');
  }
  const geometryErrors=rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
   rootPhysics.validateVehicleParams(p):['Vehicle geometry validation is unavailable.'];
  if(geometryErrors.length)throw new Error('Invalid vehicle geometry for per-wheel clearance analysis: '+geometryErrors.join(' '));
  if(!rootPhysics||typeof rootPhysics.wheelFootprints!=='function'){
   throw new Error('Shared wheel geometry is unavailable for per-wheel clearance analysis.');
  }
  const obstacleErrors=validateObstacles(obstacles);
  if(obstacleErrors.length)throw new Error('Invalid obstacles for per-wheel clearance analysis: '+obstacleErrors.join(' '));
  const prepared=obstacles.map(obstacle=>{
   const poly=obstaclePoly(obstacle),zUncertainty=obstacle.zUncertainty;
   const baseVerticalRange=Number.isFinite(obstacle.zMin)&&Number.isFinite(obstacle.zMax)?
    {min:obstacle.zMin-zUncertainty,max:obstacle.zMax+zUncertainty}:null;
   const hasVerticalDefinition=!!baseVerticalRange;
   const verticalRange=adjustVerticalRangeToRoadSurface(baseVerticalRange,poly,p);
   return {poly,name:obstacle.name||'препятствие',verticalRange,hasVerticalDefinition,
    roadSurfaceStatus:hasVerticalDefinition?
     (verticalRange&&verticalRange.roadSurfaceStatus||'road-surface-unverified-horizontal-only'):null};
  });
  const wheelTrackCalibration=typeof rootPhysics.wheelClearanceGeometryStatus==='function'?
   rootPhysics.wheelClearanceGeometryStatus(p,states):
   {status:'diagnostic-unavailable',errors:['Проверка измеренных колей недоступна.'],measurementProvenanceVerified:false};
  if(prepared.length&&options.requireMeasuredTrackBounds===true&&wheelTrackCalibration.errors.length){
   throw new Error('Измеренная геометрия колёс для проверки препятствий не подтверждена: '+wheelTrackCalibration.errors.join(' '));
  }
  const uncertainty=Number.isFinite(p.footprintUncertainty)?p.footprintUncertainty:0;
  const axleSpacingInfo=typeof rootPhysics.trailerAxleSpacingUncertaintyInfo==='function'?
   rootPhysics.trailerAxleSpacingUncertaintyInfo(p):null;
  const axleSpacingUncertaintyStatus=axleSpacingInfo?
   (axleSpacingInfo.bounds.every(Number.isFinite)?'complete':'incomplete'):'unavailable';
  const axleSpacingUncertaintyByAxle=axleSpacingInfo?[
   {axleIndex:1,bound:axleSpacingInfo.bounds[0],source:axleSpacingInfo.sources[0]},
   {axleIndex:2,bound:0,source:'equivalent-center'},
   {axleIndex:3,bound:axleSpacingInfo.bounds[1],source:axleSpacingInfo.sources[1]}
  ]:[];
  const axleSpacingFallbacks=axleSpacingInfo?[
   {axleIndex:1,spacing:'1–2',parameter:'trailerAxleSpacing12',source:axleSpacingInfo.sources[0]},
   {axleIndex:3,spacing:'2–3',parameter:'trailerAxleSpacing23',source:axleSpacingInfo.sources[1]}
  ].filter(item=>item.source==='common-fallback'):[];
  const axleSpacingGeometryStatus=!axleSpacingInfo?'unavailable':
   axleSpacingFallbacks.length?'common-spacing-fallback-assumption':'individual-spacing-inputs';
  const tireLength=p.tireLength??0.72,tireWidth=p.tireWidth??0.44;
  const records=new Map();
  let previousState=null,previousChecks=null,distanceAlongRoute=0;
  let expectedFootprintCount=null;
  let verticalUnverifiedChecks=0,verticalEvaluatedChecks=0;
  let segmentsWithIntermediateKinematicSamples=0,segmentsWithoutIntermediateKinematicSamples=0;
  let segmentsSkippedForNoObstacles=0,intermediateSamplesAnalyzed=0;
  let segmentsAtAdaptiveSamplingCap=0,maxAdaptiveIntervalsUsed=0;
  let segmentsWithGearChangeAtStart=0,segmentsWithInitialGearSelection=0;
  let segmentsWithSteeringChangeAtStart=0,segmentsWithInitialSteeringSelection=0;
  let controlStartPosesAnalyzed=0,controlStartWheelChecks=0;
  let maximumWheelCenterDisplacementBound=0;
  const targetMaxWheelCenterDisplacementPerInterval=0.05;
  const minAdaptiveIntervals=4,maxAdaptiveIntervals=64;
  const baselineIntermediateSampleFractions=[0.25,0.5,0.75];
  const endpointTolerance={position:1e-5,heading:1e-6};
  const segmentDiagnostics=[];
  let initialSteeringOrientationUnknown=false;
  const stateGearKnown=state=>state.gearKnown!==false&&(state.gear===1||state.gear===-1);
  const stateSteerKnown=state=>state.steerKnown!==false&&Number.isFinite(state.steer)&&Math.abs(state.steer)<Math.PI/2;
  const snapshot=state=>({
   x:state.x,y:state.y,psi:state.psi,psiT:state.psiT,
   gear:stateGearKnown(state)?state.gear:null,
   steer:stateSteerKnown(state)?state.steer:null,
   gearKnown:stateGearKnown(state),steerKnown:stateSteerKnown(state)
  });
  for(let index=0;index<states.length;index++){
   const state=states[index];
   if(!state||![state.x,state.y,state.psi,state.psiT].every(Number.isFinite)){
    throw new Error('Route state '+index+' is invalid for per-wheel clearance analysis.');
   }
   if(state.gearKnown!==false&&state.gear!==undefined&&state.gear!==1&&state.gear!==-1){
    throw new Error('Route state '+index+' has an invalid gear for per-wheel clearance analysis.');
   }
   if(state.steerKnown!==false&&state.steer!==undefined&&
      (!Number.isFinite(state.steer)||Math.abs(state.steer)>=Math.PI/2)){
    throw new Error('Route state '+index+' has an invalid steering angle for per-wheel clearance analysis.');
   }
   const gearKnown=stateGearKnown(state);
   const steerKnown=stateSteerKnown(state);
   if(!steerKnown&&index>0){
    throw new Error('Route state '+index+' has unknown steering; per-wheel footprint orientation cannot be assessed.');
   }
   if(index===0&&!steerKnown)initialSteeringOrientationUnknown=true;
   if(index>0&&!gearKnown){
    throw new Error('Route state '+index+' has unknown gear; per-wheel trajectory direction cannot be assessed.');
   }
   const gear=gearKnown?state.gear:null;
   // At an unknown initial steering pose, use a neutral geometry only to obtain wheel centers.
   // Its oriented tire polygons are excluded; the orientation-independent circumscribed envelope is used instead.
   const steer=steerKnown?state.steer:0;
   let segmentStartDistance=distanceAlongRoute,stepDistance=null;
   if(index>0){
    stepDistance=state.stepDistance;
    if(!Number.isFinite(stepDistance)||stepDistance<=0){
     throw new Error('Route state '+index+' is missing its positive integration stepDistance; per-wheel swept bound cannot be established.');
    }
    const chordDistance=Math.hypot(state.x-previousState.x,state.y-previousState.y);
    if(chordDistance>stepDistance+1e-6){
     throw new Error('Route state '+index+' moves farther than its integration stepDistance; per-wheel swept bound is invalid.');
    }
    segmentStartDistance=distanceAlongRoute;
    distanceAlongRoute+=stepDistance;
   }
   const footprints=rootPhysics.wheelFootprints(state,p,steer);
   if(footprints.length<10)throw new Error('Per-wheel geometry must contain at least ten baseline axle-side footprints.');
   if(expectedFootprintCount===null)expectedFootprintCount=footprints.length;
   else if(footprints.length!==expectedFootprintCount){
    throw new Error('Per-wheel geometry count changed between route states.');
   }
   const currentChecks=footprints.map(wheel=>{
    const footprintWidth=Number.isFinite(wheel.footprintWidth)?wheel.footprintWidth:tireWidth;
    const longitudinalPositionUncertainty=Number.isFinite(wheel.longitudinalPositionUncertaintyBound)?
     wheel.longitudinalPositionUncertaintyBound:0;
    const tireRadius=Math.hypot(
     tireLength/2+uncertainty+longitudinalPositionUncertainty,
     footprintWidth/2+uncertainty
    );
    const envelope=wheelEnvelopePolygon(wheel.center,tireRadius);
    const wheelVerticalRange=adjustVerticalRangeToRoadSurface(wheel.verticalRange,steerKnown?wheel.polygon:envelope,p);
    const envelopeVerticalRange=adjustVerticalRangeToRoadSurface(wheel.verticalRange,envelope,p);
    let envelopeDistance=Infinity,envelopeObstacle=null,envelopeVerticalStatus=null,envelopeVerticalGap=null,envelopeRoadSurfaceStatus=null;
    let polygonDistance=Infinity,polygonObstacle=null,polygonVerticalStatus=null,polygonVerticalGap=null,polygonRoadSurfaceStatus=null;
    for(const obstacle of prepared){
     const envelopeMeasure=distanceWithVertical(envelope,obstacle,envelopeVerticalRange);
     if(obstacle.hasVerticalDefinition){if(obstacle.verticalRange&&envelopeVerticalRange)verticalEvaluatedChecks++;else verticalUnverifiedChecks++;}
     if(envelopeMeasure.distance<envelopeDistance){
      envelopeDistance=envelopeMeasure.distance;envelopeObstacle=obstacle.name;
      envelopeVerticalStatus=envelopeMeasure.verticalStatus;envelopeVerticalGap=envelopeMeasure.verticalGap;
      envelopeRoadSurfaceStatus=envelopeMeasure.roadSurfaceStatus;
     }
     if(steerKnown){
      const polygonMeasure=distanceWithVertical(wheel.polygon,obstacle,wheelVerticalRange);
      if(polygonMeasure.distance<polygonDistance){
       polygonDistance=polygonMeasure.distance;polygonObstacle=obstacle.name;
       polygonVerticalStatus=polygonMeasure.verticalStatus;polygonVerticalGap=polygonMeasure.verticalGap;
       polygonRoadSurfaceStatus=polygonMeasure.roadSurfaceStatus;
      }
     }
    }
    let record=records.get(wheel.name);
    if(!record){
     record={
      name:wheel.name,vehiclePart:wheel.vehiclePart,axleIndex:wheel.axleIndex,side:wheel.side,
      footprintWidth,footprintModel:wheel.footprintModel||'legacy-single-tire-fallback',
      axleSpacingUncertaintyBound:wheel.axleSpacingUncertaintyBound??null,
      axleSpacingUncertaintyStatus:wheel.axleSpacingUncertaintyStatus||'not-applicable',
      minimumSampledPolygonClearance:Infinity,minimumSampledPolygonDetail:null,
      minimumSampledEnvelopeClearance:Infinity,minimumSampledEnvelopeDetail:null,
      minimumIntermediatePolygonClearance:Infinity,minimumIntermediatePolygonDetail:null,
      minimumIntermediateEnvelopeClearance:Infinity,minimumIntermediateEnvelopeDetail:null,
      polygonOrientationUnverifiedSamples:0,
      minimumClearanceLowerBound:Infinity,limitingDetail:null
     };
     records.set(wheel.name,record);
    }
    if(!steerKnown)record.polygonOrientationUnverifiedSamples++;
    if(polygonDistance<record.minimumSampledPolygonClearance){
     record.minimumSampledPolygonClearance=polygonDistance;
     record.minimumSampledPolygonDetail=Number.isFinite(polygonDistance)?{
      obstacle:polygonObstacle,state:snapshot(state),distanceAlongRoute,verticalStatus:polygonVerticalStatus,verticalGap:polygonVerticalGap,roadSurfaceStatus:polygonRoadSurfaceStatus
     }:null;
    }
    if(envelopeDistance<record.minimumSampledEnvelopeClearance){
     record.minimumSampledEnvelopeClearance=envelopeDistance;
     record.minimumSampledEnvelopeDetail=Number.isFinite(envelopeDistance)?{
      obstacle:envelopeObstacle,state:snapshot(state),distanceAlongRoute,verticalStatus:envelopeVerticalStatus,verticalGap:envelopeVerticalGap,roadSurfaceStatus:envelopeRoadSurfaceStatus
     }:null;
    }
    if(envelopeDistance<record.minimumClearanceLowerBound){
     record.minimumClearanceLowerBound=envelopeDistance;
     record.limitingDetail=Number.isFinite(envelopeDistance)?{
      kind:'sampled-circumscribed-envelope',lowerBound:envelopeDistance,
      obstacle:envelopeObstacle,state:snapshot(state),distanceAlongRoute,verticalStatus:envelopeVerticalStatus
     }:null;
    }
    return {wheel,envelopeDistance,envelopeObstacle,envelopeVerticalStatus,envelopeVerticalGap,envelopeRoadSurfaceStatus,polygonDistance,polygonObstacle,polygonVerticalStatus,polygonVerticalGap,polygonRoadSurfaceStatus,tireRadius};
   });
   if(index>0){
    const previousGearKnown=stateGearKnown(previousState);
    const previousSteerKnown=stateSteerKnown(previousState);
    const previousGear=previousGearKnown?previousState.gear:null;
    const previousSteer=previousSteerKnown?previousState.steer:null;
    const initialGearSelectionAtSegmentStart=!previousGearKnown;
    const gearChangedAtSegmentStart=previousGearKnown&&previousGear!==gear;
    const initialSteeringSelectionAtSegmentStart=!previousSteerKnown;
    const steeringChangedAtSegmentStart=previousSteerKnown&&
     Math.abs(norm(steer-previousSteer))>1e-9;
    if(initialGearSelectionAtSegmentStart)segmentsWithInitialGearSelection++;
    if(gearChangedAtSegmentStart)segmentsWithGearChangeAtStart++;
    if(initialSteeringSelectionAtSegmentStart)segmentsWithInitialSteeringSelection++;
    if(steeringChangedAtSegmentStart)segmentsWithSteeringChangeAtStart++;
    let intermediateSampleStatus='rk4-unavailable',endpointResidual=null;
    let intervalCount=0,sampleFractions=[],maxWheelRate=0;
    let maxCenterDisplacementPerInterval=0,adaptiveCapReached=false;
    const previousByName=new Map(previousChecks.map(item=>[item.wheel.name,item]));
    const ratesByWheel=new Map();
    const applyFullSegmentFallbackBound=reason=>{
     for(const current of currentChecks){
      const previous=previousByName.get(current.wheel.name);
      if(!previous)throw new Error('Wheel identity changed between adjacent route states.');
      if(!Number.isFinite(previous.envelopeDistance))continue;
      const rate=wheelCenterDisplacementRatePerMeter(current.wheel,p,previousState,state,segmentSteer)*roadSurfaceSpatialRateScale(p);
      const lowerBound=previous.envelopeDistance-rate*stepDistance;
      const record=records.get(current.wheel.name);
      if(lowerBound<record.minimumClearanceLowerBound){
       record.minimumClearanceLowerBound=lowerBound;
       record.limitingDetail={
        kind:'segment-circumscribed-envelope-lower-bound',lowerBound,
        obstacleAtReference:previous.envelopeObstacle,referenceDistance:previous.envelopeDistance,
        displacementRate:rate,stepDistance,distanceAlongRoute:segmentStartDistance,
        from:snapshot(previousState),to:snapshot(state),gear,steer,
        fallbackReason:reason
       };
      }
     }
    };
    const segmentGear=gear,segmentSteer=steer;
    let controlStartPoseChecked=false;
    if(prepared.length>0&&
       (initialSteeringSelectionAtSegmentStart||steeringChangedAtSegmentStart)){
     // Steering is selected at the stationary start boundary of this spatial
     // segment. Check the new tire headings before integrating any distance.
     const controlStartFootprints=rootPhysics.wheelFootprints(previousState,p,segmentSteer);
     if(controlStartFootprints.length!==expectedFootprintCount){
      throw new Error('Control-start wheel geometry count does not match the route footprint set.');
     }
     for(const wheel of controlStartFootprints){
      const wheelVerticalRange=adjustVerticalRangeToRoadSurface(wheel.verticalRange,wheel.polygon,p);
      let polygonDistance=Infinity,polygonObstacle=null,polygonVerticalStatus=null,polygonVerticalGap=null,polygonRoadSurfaceStatus=null;
      for(const obstacle of prepared){
       const measure=distanceWithVertical(wheel.polygon,obstacle,wheelVerticalRange);
       if(obstacle.hasVerticalDefinition){if(obstacle.verticalRange&&wheelVerticalRange)verticalEvaluatedChecks++;else verticalUnverifiedChecks++;}
       if(measure.distance<polygonDistance){
        polygonDistance=measure.distance;polygonObstacle=obstacle.name;
        polygonVerticalStatus=measure.verticalStatus;polygonVerticalGap=measure.verticalGap;
        polygonRoadSurfaceStatus=measure.roadSurfaceStatus;
       }
      }
      const record=records.get(wheel.name);
      if(!record)throw new Error('Wheel identity changed during control-start pose checking.');
      if(polygonDistance<record.minimumIntermediatePolygonClearance){
       record.minimumIntermediatePolygonClearance=polygonDistance;
       record.minimumIntermediatePolygonDetail=Number.isFinite(polygonDistance)?{
        obstacle:polygonObstacle,verticalStatus:polygonVerticalStatus,verticalGap:polygonVerticalGap,roadSurfaceStatus:polygonRoadSurfaceStatus,
        state:snapshot({...previousState,gear:segmentGear,steer:segmentSteer,gearKnown:true,steerKnown:true}),
        distanceAlongRoute:segmentStartDistance,sampleFraction:0,controlStartPose:true
       }:null;
      }
     }
     controlStartPoseChecked=true;
     controlStartPosesAnalyzed++;
     controlStartWheelChecks+=controlStartFootprints.length;
    }
    if(prepared.length===0){
     intermediateSampleStatus='skipped-no-obstacles';
     segmentsSkippedForNoObstacles++;
    }else if(typeof rootPhysics.rk4==='function'){
     // A gear change is an instantaneous control boundary in this spatial model:
     // the following segment uses its destination gear from the shared start pose.
     // Stop time, clutch engagement and drivetrain transients are not modelled.
     // Intermediate samples are accepted only when the reconstructed endpoint
     // matches the actual route node within the documented numerical tolerance.
     const segmentDt=stepDistance/0.7;
     const reconstructedEnd=rootPhysics.rk4(
      previousState,segmentGear*0.7,segmentSteer,segmentDt,p
     );
     endpointResidual={
      position:Math.hypot(reconstructedEnd.x-state.x,reconstructedEnd.y-state.y),
      tractorHeading:Math.abs(norm(reconstructedEnd.psi-state.psi)),
      trailerHeading:Math.abs(norm(reconstructedEnd.psiT-state.psiT))
     };
     const endpointMatches=
      endpointResidual.position<=endpointTolerance.position&&
      endpointResidual.tractorHeading<=endpointTolerance.heading&&
      endpointResidual.trailerHeading<=endpointTolerance.heading;
     if(endpointMatches){
      for(const current of currentChecks){
       const previous=previousByName.get(current.wheel.name);
       if(!previous)throw new Error('Wheel identity changed between adjacent route states.');
       const rate=wheelCenterDisplacementRatePerMeter(current.wheel,p,previousState,state,segmentSteer)*roadSurfaceSpatialRateScale(p);
       if(!Number.isFinite(rate)||rate<0)throw new Error('Wheel displacement-rate bound is invalid.');
       ratesByWheel.set(current.wheel.name,rate);
       maxWheelRate=Math.max(maxWheelRate,rate);
      }
      const requiredIntervals=Math.max(
       minAdaptiveIntervals,
       Math.ceil(maxWheelRate*stepDistance/targetMaxWheelCenterDisplacementPerInterval)
      );
      intervalCount=Math.min(maxAdaptiveIntervals,requiredIntervals);
      adaptiveCapReached=requiredIntervals>maxAdaptiveIntervals;
      if(adaptiveCapReached)segmentsAtAdaptiveSamplingCap++;
      maxAdaptiveIntervalsUsed=Math.max(maxAdaptiveIntervalsUsed,intervalCount);
      maxCenterDisplacementPerInterval=maxWheelRate*stepDistance/intervalCount;
      maximumWheelCenterDisplacementBound=Math.max(
       maximumWheelCenterDisplacementBound,maxCenterDisplacementPerInterval
      );
      sampleFractions=Array.from({length:intervalCount-1},(_,sampleIndex)=>
       (sampleIndex+1)/intervalCount
      );
      const samplesByWheel=new Map();
      for(const current of currentChecks){
       const previous=previousByName.get(current.wheel.name);
       samplesByWheel.set(current.wheel.name,[{
        fraction:0,envelopeDistance:previous.envelopeDistance,
        envelopeObstacle:previous.envelopeObstacle,verticalStatus:previous.envelopeVerticalStatus
       }]);
      }
      for(const fraction of sampleFractions){
       const intermediateState=rootPhysics.rk4(
        previousState,segmentGear*0.7,segmentSteer,segmentDt*fraction,p
       );
       const intermediateDistance=segmentStartDistance+stepDistance*fraction;
       const intermediateFootprints=rootPhysics.wheelFootprints(
        intermediateState,p,segmentSteer
       );
       if(intermediateFootprints.length!==expectedFootprintCount){
        throw new Error('Intermediate wheel geometry count does not match the route footprint set.');
       }
       for(const wheel of intermediateFootprints){
        const footprintWidth=Number.isFinite(wheel.footprintWidth)?wheel.footprintWidth:tireWidth;
        const longitudinalPositionUncertainty=Number.isFinite(wheel.longitudinalPositionUncertaintyBound)?
         wheel.longitudinalPositionUncertaintyBound:0;
        const tireRadius=Math.hypot(
         tireLength/2+uncertainty+longitudinalPositionUncertainty,
         footprintWidth/2+uncertainty
        );
        const envelope=wheelEnvelopePolygon(wheel.center,tireRadius);
        const wheelVerticalRange=adjustVerticalRangeToRoadSurface(wheel.verticalRange,wheel.polygon,p);
        const envelopeVerticalRange=adjustVerticalRangeToRoadSurface(wheel.verticalRange,envelope,p);
        let envelopeDistance=Infinity,envelopeObstacle=null,envelopeVerticalStatus=null,envelopeVerticalGap=null,envelopeRoadSurfaceStatus=null;
        let polygonDistance=Infinity,polygonObstacle=null,polygonVerticalStatus=null,polygonVerticalGap=null,polygonRoadSurfaceStatus=null;
        for(const obstacle of prepared){
         const envelopeMeasure=distanceWithVertical(envelope,obstacle,envelopeVerticalRange);
         if(obstacle.hasVerticalDefinition){if(obstacle.verticalRange&&envelopeVerticalRange)verticalEvaluatedChecks++;else verticalUnverifiedChecks++;}
         if(envelopeMeasure.distance<envelopeDistance){
          envelopeDistance=envelopeMeasure.distance;envelopeObstacle=obstacle.name;
          envelopeVerticalStatus=envelopeMeasure.verticalStatus;envelopeVerticalGap=envelopeMeasure.verticalGap;
          envelopeRoadSurfaceStatus=envelopeMeasure.roadSurfaceStatus;
         }
         const polygonMeasure=distanceWithVertical(wheel.polygon,obstacle,wheelVerticalRange);
         if(polygonMeasure.distance<polygonDistance){
          polygonDistance=polygonMeasure.distance;polygonObstacle=obstacle.name;
          polygonVerticalStatus=polygonMeasure.verticalStatus;polygonVerticalGap=polygonMeasure.verticalGap;
          polygonRoadSurfaceStatus=polygonMeasure.roadSurfaceStatus;
         }
        }
        const record=records.get(wheel.name);
        if(!record)throw new Error('Wheel identity changed during intermediate swept sampling.');
        if(polygonDistance<record.minimumIntermediatePolygonClearance){
         record.minimumIntermediatePolygonClearance=polygonDistance;
         record.minimumIntermediatePolygonDetail=Number.isFinite(polygonDistance)?{
          obstacle:polygonObstacle,verticalStatus:polygonVerticalStatus,verticalGap:polygonVerticalGap,roadSurfaceStatus:polygonRoadSurfaceStatus,
          state:snapshot({...intermediateState,gear:segmentGear,steer:segmentSteer}),
          distanceAlongRoute:intermediateDistance,sampleFraction:fraction
         }:null;
        }
        if(envelopeDistance<record.minimumIntermediateEnvelopeClearance){
         record.minimumIntermediateEnvelopeClearance=envelopeDistance;
         record.minimumIntermediateEnvelopeDetail=Number.isFinite(envelopeDistance)?{
          obstacle:envelopeObstacle,verticalStatus:envelopeVerticalStatus,verticalGap:envelopeVerticalGap,roadSurfaceStatus:envelopeRoadSurfaceStatus,
          state:snapshot({...intermediateState,gear:segmentGear,steer:segmentSteer}),
          distanceAlongRoute:intermediateDistance,sampleFraction:fraction
         }:null;
        }
        const wheelSamples=samplesByWheel.get(wheel.name);
        if(!wheelSamples)throw new Error('Wheel identity changed during adaptive swept sampling.');
        wheelSamples.push({fraction,envelopeDistance,envelopeObstacle,verticalStatus:envelopeVerticalStatus,roadSurfaceStatus:envelopeRoadSurfaceStatus});
       }
       intermediateSamplesAnalyzed++;
      }
      for(const current of currentChecks){
       const wheelName=current.wheel.name;
       const samples=samplesByWheel.get(wheelName);
       samples.push({
        fraction:1,envelopeDistance:current.envelopeDistance,
        envelopeObstacle:current.envelopeObstacle,verticalStatus:current.envelopeVerticalStatus
       });
       const rate=ratesByWheel.get(wheelName);
       const halfIntervalDisplacementBound=rate*stepDistance/(2*intervalCount);
       const record=records.get(wheelName);
       for(let sampleIndex=0;sampleIndex<samples.length-1;sampleIndex++){
        const a=samples[sampleIndex],b=samples[sampleIndex+1];
        const reference=a.envelopeDistance<=b.envelopeDistance?a:b;
        const lowerBound=Math.min(a.envelopeDistance,b.envelopeDistance)-halfIntervalDisplacementBound;
        if(lowerBound<record.minimumClearanceLowerBound){
         record.minimumClearanceLowerBound=lowerBound;
         record.limitingDetail={
          kind:'adaptive-segment-circumscribed-envelope-lower-bound',lowerBound,
          obstacleAtReference:reference.envelopeObstacle,referenceDistance:reference.envelopeDistance,verticalStatus:reference.verticalStatus,roadSurfaceStatus:reference.roadSurfaceStatus,
          displacementRate:rate,stepDistance,intervalCount,
          intervalFractionStart:a.fraction,intervalFractionEnd:b.fraction,
          maximumCenterDisplacementBound:rate*stepDistance/intervalCount,
          halfIntervalDisplacementBound,
          distanceAlongRoute:segmentStartDistance+stepDistance*a.fraction,
          from:snapshot(previousState),to:snapshot(state),gear,steer
         };
        }
       }
      }
      intermediateSampleStatus='rk4-adaptive-intermediate-samples';
      segmentsWithIntermediateKinematicSamples++;
     }else{
      intermediateSampleStatus='kinematic-endpoint-mismatch';
      segmentsWithoutIntermediateKinematicSamples++;
      applyFullSegmentFallbackBound('kinematic-endpoint-mismatch');
     }
    }else{
     intermediateSampleStatus='rk4-unavailable';
     segmentsWithoutIntermediateKinematicSamples++;
     applyFullSegmentFallbackBound('rk4-unavailable');
    }
    const gearTransitionKind=initialGearSelectionAtSegmentStart?
     'initial-gear-selection':gearChangedAtSegmentStart?'gear-change':'none';
    const gearTransition=gearTransitionKind==='none'?null:{
     kind:gearTransitionKind,
     from:previousGearKnown?previousGear:null,
     to:gear,
     at:'segment-start',
     dwellTimeModelled:false,
     durationSeconds:null,
     durationKnown:false,
     timeStatus:'unknown',
     requiresStopBeforeChange:gearTransitionKind==='gear-change',
     requiresOperatorConfirmation:true,
     confirmationMode:gearTransitionKind==='gear-change'?'explicit-playback-confirmation':'route-start',
     spatialSegmentUsesGear:segmentGear
    };
    segmentDiagnostics.push({
     fromSample:index-1,toSample:index,stepDistance,distanceAlongRoute:segmentStartDistance,
     status:intermediateSampleStatus,endpointResidual,
     intervalCount,sampleCount:sampleFractions.length,
     sampleFractions,adaptiveCapReached,
     gearChangedAtSegmentStart,initialGearSelectionAtSegmentStart,
     steeringChangedAtSegmentStart,initialSteeringSelectionAtSegmentStart,
     gearTransition,controlStartPoseChecked,
     motionModel:'constant-control-spatial-segment; gear-change dwell not modelled',
     maxWheelCenterDisplacementPerInterval:maxCenterDisplacementPerInterval,
     maxWheelCenterRatePerMeter:maxWheelRate
    });
   }
   previousState=state;
   previousChecks=currentChecks;
  }
  const temporalEvents=segmentDiagnostics.flatMap(segment=>{
   const transition=segment.gearTransition;
   if(!transition)return [];
   return [{
    type:transition.kind,
    from:transition.from,to:transition.to,
    segmentIndex:segment.toSample,
    distanceAlongRoute:segment.distanceAlongRoute,
    requiresStopBeforeChange:transition.requiresStopBeforeChange,
    requiresOperatorConfirmation:transition.requiresOperatorConfirmation,
    confirmationMode:transition.confirmationMode,
    durationSeconds:null,durationKnown:false,timeStatus:'unknown'
   }];
  });
  const wheels=[...records.values()];
  const limitingWheel=wheels.reduce((best,wheel)=>
   Number.isFinite(wheel.minimumClearanceLowerBound)&&
   (!best||wheel.minimumClearanceLowerBound<best.minimumClearanceLowerBound)?wheel:best,null);
  const clearanceMinimum=(items,key)=>{
   const values=items.map(item=>item&&item[key]).filter(value=>
    (Number.isFinite(value)||value===Infinity)
   );
   return values.length?Math.min(...values):null;
  };
  const trailerAxleClearances=[1,2,3].map(axleIndex=>{
   const axleWheels=wheels.filter(wheel=>
    wheel.vehiclePart==='полуприцеп'&&wheel.axleIndex===axleIndex
   );
   const leftWheels=axleWheels.filter(wheel=>wheel.side==='left');
   const rightWheels=axleWheels.filter(wheel=>wheel.side==='right');
   const axleLimitingWheel=axleWheels.reduce((best,wheel)=>
    Number.isFinite(wheel.minimumClearanceLowerBound)&&
    (!best||wheel.minimumClearanceLowerBound<best.minimumClearanceLowerBound)?wheel:best,null);
   const spacing=axleSpacingUncertaintyByAxle.find(item=>item.axleIndex===axleIndex)||null;
   const spacingStatus=spacing?.source==='equivalent-center'?'reference-axis':
    Number.isFinite(spacing?.bound)?'bounded':'missing';
   const boundsValid=axleWheels.length>0&&axleWheels.every(wheel=>
    (Number.isFinite(wheel.minimumClearanceLowerBound)||wheel.minimumClearanceLowerBound===Infinity)
   );
   const status=prepared.length===0?'no-obstacles':
    axleWheels.length===0?'missing-wheel-geometry':
    !boundsValid?'incomplete':
    spacingStatus==='missing'?'conditional-on-nominal-axle-position':'computed';
   const detail=axleLimitingWheel?.limitingDetail||null;
   return {
    axleIndex,status,
    wheelCount:axleWheels.length,
    leftWheelCount:leftWheels.length,
    rightWheelCount:rightWheels.length,
    minimumClearanceLowerBound:clearanceMinimum(axleWheels,'minimumClearanceLowerBound'),
    leftMinimumClearanceLowerBound:leftWheels.length?
     clearanceMinimum(leftWheels,'minimumClearanceLowerBound'):null,
    rightMinimumClearanceLowerBound:rightWheels.length?
     clearanceMinimum(rightWheels,'minimumClearanceLowerBound'):null,
    minimumSampledEnvelopeClearance:clearanceMinimum(axleWheels,'minimumSampledEnvelopeClearance'),
    minimumIntermediateEnvelopeClearance:clearanceMinimum(axleWheels,'minimumIntermediateEnvelopeClearance'),
    limitingWheelName:axleLimitingWheel?.name||null,
    limitingObstacle:detail?.obstacleAtReference||detail?.obstacle||null,
    limitingDistanceAlongRoute:Number.isFinite(detail?.distanceAlongRoute)?detail.distanceAlongRoute:null,
    axleSpacingUncertaintyBound:spacing?.bound??null,
    axleSpacingUncertaintySource:spacing?.source||'missing',
    axleSpacingUncertaintyStatus:spacingStatus
   };
  });
  const trailerAxleClearanceStatus=prepared.length===0?'no-obstacles':
   trailerAxleClearances.some(axle=>['missing-wheel-geometry','incomplete'].includes(axle.status))?'incomplete':
   trailerAxleClearances.some(axle=>axle.status==='conditional-on-nominal-axle-position')?'conditional':'computed';
  return {
   statesAnalyzed:states.length,segmentsAnalyzed:Math.max(0,states.length-1),
   distanceAlongRoute,wheels,limitingWheel,
   trailerAxleClearances,trailerAxleClearanceStatus,
   trailerAxleClearanceScope:'minimum of the calculated tire-footprint lower bounds for each rigid trailer axle row; this is an aggregation of wheel envelopes, not independent axle steering, suspension or tire-force dynamics',
   verticalUnverifiedChecks,verticalEvaluatedChecks,
   initialSteeringOrientationUnknown,
   axleSpacingUncertaintyStatus,
   axleSpacingUncertaintyByAxle,
   axleSpacingGeometryStatus,
   axleSpacingFallbacks,
   wheelTrackCalibration,
   minimumClearanceLowerBoundCompleteForAxleSpacing:axleSpacingUncertaintyStatus==='complete',
   minimumClearanceLowerBoundScope:(axleSpacingUncertaintyStatus==='complete'?
    (axleSpacingGeometryStatus==='common-spacing-fallback-assumption'?
     'includes entered uncertainty bounds around a common trailerAxleSpacing fallback assumption; individual 1–2 and/or 2–3 spacing inputs are missing; other vehicle, pose, obstacle and model uncertainties remain separate':
     'includes entered adjacent axle-spacing bounds from separate 1–2 and 2–3 inputs; other vehicle, pose, obstacle and model uncertainties remain separate'):
    'conditional on nominal outer-axle positions; missing adjacent axle-spacing bounds are not included')+
    (initialSteeringOrientationUnknown?'; initial tire orientation was unknown and its stationary footprint used an orientation-independent circumscribed envelope':'') ,
   roadSurfaceStatus:prepared.some(obstacle=>obstacle.hasVerticalDefinition)?
    (prepared.some(obstacle=>obstacle.hasVerticalDefinition&&obstacle.verticalRange)?
     'configured-planar-surface-with-bounds':'road-surface-unverified-horizontal-only'):'not-used',
   minimumClearanceLowerBound:limitingWheel?limitingWheel.minimumClearanceLowerBound:Infinity,
   segmentsWithIntermediateKinematicSamples,segmentsWithoutIntermediateKinematicSamples,
   segmentsSkippedForNoObstacles,intermediateSamplesAnalyzed,
   segmentsWithGearChangeAtStart,segmentsWithInitialGearSelection,
   segmentsWithSteeringChangeAtStart,segmentsWithInitialSteeringSelection,
   controlStartPosesAnalyzed,controlStartWheelChecks,
   temporalEvents,totalDurationSeconds:null,timeModelComplete:false,
   timeModelStatus:'incomplete-spatial-only; motion timing and gear-shift duration are not measured',
   intermediateSampleFractions:baselineIntermediateSampleFractions,
   segmentsAtAdaptiveSamplingCap,maxAdaptiveIntervalsUsed,maximumWheelCenterDisplacementBound,
   targetMaxWheelCenterDisplacementPerInterval,minAdaptiveIntervals,maxAdaptiveIntervals,
   segmentDiagnostics,
   intermediateSamplingMethod:'adaptive-rk4-samples-with-per-interval-circumscribed-envelope-lower-bound',
   envelope:'circumscribed-16-gon-around-rectangular-tire-footprint',
   method:'per-wheel center displacement rate bound refined by adaptive RK4 samples and half-interval envelope-distance bounds',
   note:'Нижняя оценка использует модельную верхнюю границу скорости центра колеса на каждом интервале и минимум расстояний в его концах. При заданных допусках шагов осей интервалы продольного положения крайних осей включены в шинные оболочки и границы скорости; если допуски отсутствуют, оценка условна для номинальных положений осей. Она применима только при согласованной RK4-реконструкции сегмента и корректных параметрах модели; при достижении лимита число интервалов ограничивается 64, что отражается в диагностике. События смены передачи представлены отдельно с неизвестной длительностью; это не временная модель и не сертифицированная непрерывная проверка реального автопоезда.'
  };
 }

 function push(heap,n){
  let i=heap.length;heap.push(n);
  while(i){const p=(i-1)>>1;if(heap[p].f<=n.f)break;heap[i]=heap[p];i=p;heap[i]=n;}
 }
 function pop(heap){
  const top=heap[0],last=heap.pop();
  if(heap.length){let i=0;heap[0]=last;for(;;){let l=i*2+1,r=l+1,m=i;if(l<heap.length&&heap[l].f<heap[m].f)m=l;if(r<heap.length&&heap[r].f<heap[m].f)m=r;if(m===i)break;[heap[i],heap[m]]=[heap[m],heap[i]];i=m;}}
  return top;
 }
 function plan(options={}){
  const inputErrors=validatePlanOptions(options);
  if(inputErrors.length)return {ok:false,reason:'invalid-input',errors:inputErrors,expanded:0};
  const {start,goal,params,obstacles}=options;
  const maxExpansions=options.maxExpansions||24000;
  const bounds=options.bounds||{minX:-20,maxX:42,minY:-20,maxY:20};
  const step=0.20,angleStep=Math.PI/60,primitive=0.6,ds=0.05;
  const maxSteer=options.maxSteer||Math.PI/7;
  const minClearance=Number.isFinite(options.minClearance)?Math.max(0,options.minClearance):0.30;
  const positionTolerance=options.positionTolerance??0.9;
  const headingTolerance=options.headingTolerance??12*Math.PI/180;
  const maxTerminalArticulation=options.maxTerminalArticulation??12*Math.PI/180;
  const goalOptions={positionTolerance,headingTolerance,maxTerminalArticulation};
  const checkClearance=createClearanceChecker(obstacles,params);
  const cabMirrorEnvelopeRadius=horizontalCabMirrorRadiusFromRearAxle(params);
  const key=q=>[
   Math.round(q.x/step),Math.round(q.y/step),
   Math.round(norm(q.psi)/angleStep),Math.round(norm(q.psiT)/angleStep)
  ].join(':');
  const h=q=>{
   const e=goalErrors(q,goal);
   return e.position+0.45*(e.headingError??0)+0.35*e.articulation;
  };
  // Unknown initial steering is checked with the orientation-independent
  // front-tire envelope; candidate controls are checked explicitly below.
  const startCheck=checkClearance(start);
  const startClearance=startCheck.distance;
  const snapshot=(q,gear=1,steer=0)=>({
   x:q.x,y:q.y,psi:q.psi,psiT:q.psiT,gear,steer,gearKnown:true,steerKnown:true
  });
  const startSnapshot={
   x:start.x,y:start.y,psi:start.psi,psiT:start.psiT,
   gear:start.gearKnown!==false&&(start.gear===1||start.gear===-1)?start.gear:null,
   steer:start.steerKnown!==false&&Number.isFinite(start.steer)&&Math.abs(start.steer)<Math.PI/2?start.steer:null,
   gearKnown:start.gearKnown!==false&&(start.gear===1||start.gear===-1),
   steerKnown:start.steerKnown!==false&&Number.isFinite(start.steer)&&Math.abs(start.steer)<Math.PI/2
  };
  const startDetail=Number.isFinite(startClearance)?
   {...startCheck,state:startSnapshot}:null;
  const initialSweptDetail=Number.isFinite(startClearance)?{
   kind:'initial-pose',
   lowerBound:startClearance,
   state:startSnapshot,
   referenceVehiclePart:startCheck.vehiclePart,
   referenceObstacle:startCheck.obstacle
  }:null;
  if(startClearance===0)return {
   ok:false,reason:'start-collision',expanded:0,startClearance,
   minimumClearanceDetail:startDetail
  };
  if(Number.isFinite(startClearance)&&startClearance<minClearance-1e-9){
   return {
    ok:false,reason:'start-clearance-insufficient',expanded:0,startClearance,
    requiredClearance:minClearance,minimumClearanceDetail:startDetail
   };
  }
  const requiredClearance=minClearance;
  const initial={
   q:{...start},g:0,f:h(start),parent:null,
   gear:startSnapshot.gear,steer:startSnapshot.steer,
   samples:[],firstTurnChosen:false,
   clearance:startClearance,clearanceDetail:startDetail,
   sweptLowerBound:startClearance,sweptLowerBoundDetail:initialSweptDetail
  };
  const open=[];push(open,initial);
  const best=new Map([[key(start),0]]);
  let expanded=0,finish=null,closest=initial;
  const quality=q=>{
   const e=goalErrors(q,goal);
   return e.position+0.5*(e.headingError??0)+0.5*Math.max(0,e.articulation-maxTerminalArticulation);
  };
  let closestQuality=quality(start);
  const steering=[-maxSteer,-0.24,-0.12,0,0.12,0.24,maxSteer];
  const controls=[];
  for(const gear of [-1,1])for(const steer of steering)controls.push([gear,steer]);
  while(open.length&&expanded<maxExpansions){
   const cur=pop(open),ck=key(cur.q);
   if(cur.g>(best.get(ck)??Infinity)+1e-8)continue;
   expanded++;
   const errors=goalErrors(cur.q,goal);
   const dist=errors.position;
   const currentQuality=quality(cur.q);
   if(currentQuality<closestQuality){closest=cur;closestQuality=currentQuality;}
   if(options.onProgress&&(expanded===1||expanded%250===0)){
    try{options.onProgress({expanded,maxExpansions,goalDistance:dist,headingError:errors.headingError,articulationAngle:errors.articulation,closest:{x:closest.q.x,y:closest.q.y}});}catch(_){}
   }
   if(goalReached(cur.q,goal,goalOptions)&&(!options.firstActionConstraint||cur.firstTurnChosen)){finish=cur;break;}
   let activeControls=controls;
   const firstActionConstraint=options.firstActionConstraint;
   if(firstActionConstraint&&!cur.firstTurnChosen){
    activeControls=controls.filter(([gear,steer])=>{
     if(!cur.parent){
      if(gear!==firstActionConstraint.initialGear)return false;
      return firstActionConstraint.firstTurn==='left'?steer>=0.08:steer<=-0.08;
     }
     if(Math.abs(steer)<0.08)return true;
     return firstActionConstraint.firstTurn==='left'?steer>0:steer<0;
    }).sort((a,b)=>Math.abs(a[1])-Math.abs(b[1]));
   }
   for(const [gear,steer] of activeControls){
    let q={...cur.q},valid=true,minD=Infinity,minClearanceDetail=null,samples=[];
    let currentClearance=cur.clearance,currentClearanceDetail=cur.clearanceDetail;
    let sweptLowerBound=cur.sweptLowerBound,sweptLowerBoundDetail=cur.sweptLowerBoundDetail,travelled=0;
    // Steering can rotate the front tire envelopes before the tractor translates.
    // Check that control-start pose explicitly instead of reusing the previous node's clearance.
    const controlStartCheck=checkClearance(q,steer);
    if(controlStartCheck.distance<requiredClearance-1e-9)continue;
    currentClearance=controlStartCheck.distance;
    currentClearanceDetail=Number.isFinite(controlStartCheck.distance)?
     {...controlStartCheck,state:snapshot(q,gear,steer)}:null;
    if(controlStartCheck.distance<minD){
     minD=controlStartCheck.distance;
     minClearanceDetail=currentClearanceDetail;
    }
    if(controlStartCheck.distance<sweptLowerBound-1e-12){
     sweptLowerBound=controlStartCheck.distance;
     sweptLowerBoundDetail={
      kind:'control-start-pose',lowerBound:controlStartCheck.distance,
      state:snapshot(q,gear,steer),
      referenceVehiclePart:controlStartCheck.vehiclePart||null,
      referenceObstacle:controlStartCheck.obstacle||null
     };
    }
    while(travelled<primitive-1e-9){
     const remaining=primitive-travelled;
     let travel=Math.min(ds,remaining),displacementRate=0;
     if(Number.isFinite(currentClearance)){
      const margin=currentClearance-requiredClearance;
      if(margin<=1e-9){valid=false;break;}
      displacementRate=sweptDisplacementPerMeterWithCabRadius(steer,params,q,travel,cabMirrorEnvelopeRadius);
      travel=Math.min(travel,0.8*margin/displacementRate);
     }
     if(travel<5e-3){valid=false;break;}
     const segmentStart={...q};
     const next=options.integrate(q,gear*PLANNER_NOMINAL_SPEED_MPS,steer,travel/PLANNER_NOMINAL_SPEED_MPS,params);
     if(next.x<bounds.minX||next.x>bounds.maxX||next.y<bounds.minY||next.y>bounds.maxY||
        Math.abs(norm(next.psi-next.psiT))>Math.PI*0.92){valid=false;break;}
     const c=checkClearance(next,steer);
     if(c.distance<requiredClearance-1e-9){valid=false;break;}
     const segmentLowerBound=Number.isFinite(currentClearance)?currentClearance-displacementRate*travel:Infinity;
     if(segmentLowerBound<sweptLowerBound-1e-12){
      sweptLowerBound=segmentLowerBound;
      sweptLowerBoundDetail={
       kind:'segment-lower-bound',
       lowerBound:segmentLowerBound,
       from:snapshot(segmentStart,gear,steer),
       to:snapshot(next,gear,steer),
       stepDistance:travel,
       displacementRate,
       referenceDistance:currentClearance,
       referenceVehiclePart:currentClearanceDetail?.vehiclePart||null,
       referenceObstacle:currentClearanceDetail?.obstacle||null
      };
     }
     if(c.distance<minD){
      minD=c.distance;
      minClearanceDetail=Number.isFinite(c.distance)?
       {...c,state:snapshot(next,gear,steer)}:null;
     }
     q=next;
     currentClearance=c.distance;
     currentClearanceDetail=Number.isFinite(c.distance)?
      {...c,state:snapshot(next,gear,steer)}:null;
     travelled+=travel;
     samples.push({x:q.x,y:q.y,psi:q.psi,psiT:q.psiT,gear,steer,stepDistance:travel});
    }
    if(!valid)continue;
    const nk=key(q);
    const gearPenalty=gear<0?0.55:0;
    // Do not invent a neutral initial steering angle: only charge a change
    // penalty when the previous steering command is actually known.
    const steeringChangePenalty=Number.isFinite(cur.steer)&&cur.steer!==steer?0.10:0;
    const steerPenalty=Math.abs(steer)*0.08+steeringChangePenalty;
    const ng=cur.g+primitive+gearPenalty+steerPenalty;
    if(ng>=(best.get(nk)??Infinity))continue;
    best.set(nk,ng);
    push(open,{
     q,g:ng,f:ng+h(q),parent:cur,gear,steer,minClearance:minD,
     firstTurnChosen:cur.firstTurnChosen||Math.abs(steer)>=0.08,
     minClearanceDetail,samples,clearance:currentClearance,
     clearanceDetail:currentClearanceDetail,
     sweptLowerBound,sweptLowerBoundDetail
    });
   }
  }
  if(!finish){
   const errors=goalErrors(closest.q,goal);
   // A non-empty valid frontier means the expansion budget stopped the search;
   // do not report that as proof that no route exists.
   const frontierRemains=open.some(node=>
    node.g<=(best.get(key(node.q))??Infinity)+1e-8
   );
   return {ok:false,reason:frontierRemains?'search-limit':'no-path',expanded,
    searchLimitReached:frontierRemains,searchExhausted:!frontierRemains,
    closest:{x:closest.q.x,y:closest.q.y,psi:closest.q.psi,psiT:closest.q.psiT},
    goalDistance:errors.position,headingError:errors.headingError,articulationAngle:errors.articulation};
  }
  const chain=[];for(let n=finish;n&&n.parent;n=n.parent)chain.push(n);
  chain.reverse();
  const states=[{...startSnapshot,stepDistance:0}];
  for(const n of chain)states.push(...n.samples);
  let pathMinimum=startClearance;
  let minimumClearanceDetail=startDetail;
  for(const node of chain){
   if(node.minClearance<pathMinimum){
    pathMinimum=node.minClearance;
    minimumClearanceDetail=node.minClearanceDetail;
   }
  }
  const trajectoryClearance=analyzeTrajectoryClearance(states,obstacles,params);
  const minimumClearanceLowerBound=Math.min(
   finish.sweptLowerBound,trajectoryClearance.minimumClearanceLowerBound
  );
  return {
   ok:true,states,expanded,length:finish.g,
   minimumClearance:pathMinimum,minimumClearanceDetail,
   minimumClearanceLowerBound,
   sweptClearanceDetail:finish.sweptLowerBoundDetail,
   trajectoryClearance,requiredClearance,
   terminalErrors:goalErrors(finish.q,goal)
  };
 }
 function routeSegmentDistance(previous,current,index=0,context='route'){
  if(!previous||!current||![previous.x,previous.y,current.x,current.y].every(Number.isFinite)){
   throw new Error('Route segment '+index+' has invalid coordinates for '+context+'.');
  }
  const chordSpacing=Math.hypot(current.x-previous.x,current.y-previous.y);
  if(current.stepDistance!==undefined){
   if(!Number.isFinite(current.stepDistance)||current.stepDistance<0){
    throw new Error('Route state '+index+' has invalid integration stepDistance for '+context+'.');
   }
   if(current.stepDistance+1e-8<chordSpacing){
    throw new Error('Route state '+index+' moves farther than its integration stepDistance.');
   }
   return {distance:current.stepDistance,chordSpacing,source:'integration-stepDistance'};
  }
  return {distance:chordSpacing,chordSpacing,source:'coordinate-chord-fallback'};
 }
 function articulationExposure(states,options={}){
  if(!Array.isArray(states)||states.length===0)throw new Error('Route states are required for articulation exposure.');
  const requested=!!(options&&options.params&&typeof options.params==='object'&&!Array.isArray(options.params));
  const params=requested?options.params:null;
  const validationErrors=requested&&rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
   rootPhysics.validateVehicleParams(params):requested?['Проверка физических параметров недоступна.']:[];
  const canBound=requested&&validationErrors.length===0;
  const boundFailureReasons=validationErrors.slice(0,3);
  const endpointAngleTolerance=1e-3;
  let distance=0,peak=null,maxSampleSpacing=0,maxSampleChordSpacing=0,maxAdjacentAngleChangeDegrees=0;
  let maxSampledAngleChangePerMeterDegrees=null;
  let maxSampledAngleChangePerMeterSegmentIndex=null;
  let maxSampledAngleChangePerMeterDistanceAlongRoute=null;
  let zeroDistanceAngleChangeCount=0,stepDistanceSegmentCount=0,chordFallbackSegmentCount=0;
  let segmentsWithBound=0,segmentsWithoutBound=0;
  let maxRateBoundDegreesPerMeter=null;
  let conservativeUpperBoundRadians=0;
  let maxInterSegmentUpperBoundSegmentIndex=null;
  let maxInterSegmentUpperBoundDistanceAlongRoute=null;
  let previousSignedAngle=null;
  for(let i=0;i<states.length;i++){
   const current=states[i];
   if(!current||![current.x,current.y,current.psi,current.psiT].every(Number.isFinite)){
    throw new Error('Route state '+i+' has invalid coordinates or headings for articulation exposure.');
   }
   let sampleSpacing=0;
   let segment=null;
   let previous=null;
   if(i>0){
    previous=states[i-1];
    segment=routeSegmentDistance(previous,current,i,'articulation exposure');
    maxSampleChordSpacing=Math.max(maxSampleChordSpacing,segment.chordSpacing);
    sampleSpacing=segment.distance;
    if(segment.source==='integration-stepDistance')stepDistanceSegmentCount++;
    else chordFallbackSegmentCount++;
    const segmentStartDistance=distance;
    distance+=sampleSpacing;
    maxSampleSpacing=Math.max(maxSampleSpacing,sampleSpacing);
    const previousBeta=norm(previous.psi-previous.psiT);
    const currentBeta=norm(current.psi-current.psiT);
    const endpointMax=Math.max(Math.abs(previousBeta),Math.abs(currentBeta));
    conservativeUpperBoundRadians=Math.max(conservativeUpperBoundRadians,endpointMax);
    if(requested){
     let failure=null;
     if(!canBound){
      failure='invalid-vehicle-geometry-or-bound-input';
     }else if(segment.source!=='integration-stepDistance'){
      failure='missing-integration-stepDistance';
     }else if(![-1,1].includes(current.gear)||!Number.isFinite(current.steer)){
      failure='missing-segment-control-metadata';
     }else if(sampleSpacing<=1e-9){
      const angleChange=Math.abs(norm(currentBeta-previousBeta));
      const positionChange=Math.hypot(current.x-previous.x,current.y-previous.y);
      if(angleChange>1e-6||positionChange>1e-8)failure='state-changed-without-travel-distance';
     }else{
      const rateBound=Math.abs(Math.tan(current.steer)/params.wheelbase)*
       (1+Math.abs(params.hitchOffset)/params.kingpinAxles)+1/params.kingpinAxles;
      const rateBoundDegrees=rateBound*180/Math.PI;
      const endpointChange=Math.abs(norm(currentBeta-previousBeta));
      if(!Number.isFinite(rateBound)||rateBound<0){
       failure='invalid-articulation-rate-bound';
      }else if(endpointChange>rateBound*sampleSpacing+endpointAngleTolerance){
       failure='endpoint-angle-change-exceeds-model-rate-bound';
      }else{
       const segmentUpperBound=Math.min(Math.PI,Math.max(
        endpointMax,(Math.abs(previousBeta)+Math.abs(currentBeta)+rateBound*sampleSpacing)/2+endpointAngleTolerance
       ));
       if(segmentUpperBound>conservativeUpperBoundRadians+1e-12){
        conservativeUpperBoundRadians=segmentUpperBound;
        maxInterSegmentUpperBoundSegmentIndex=i-1;
        maxInterSegmentUpperBoundDistanceAlongRoute=segmentStartDistance+sampleSpacing/2;
       }
       maxRateBoundDegreesPerMeter=maxRateBoundDegreesPerMeter===null?
        rateBoundDegrees:Math.max(maxRateBoundDegreesPerMeter,rateBoundDegrees);
      }
     }
     if(failure){
      segmentsWithoutBound++;
      if(boundFailureReasons.length<8)boundFailureReasons.push('сегмент '+i+': '+failure);
     }else{
      segmentsWithBound++;
     }
    }
   }else{
    conservativeUpperBoundRadians=Math.abs(norm(current.psi-current.psiT));
   }
   const signedAngle=norm(current.psi-current.psiT);
   if(previousSignedAngle!==null){
    const angularChangeDegrees=Math.abs(norm(signedAngle-previousSignedAngle))*180/Math.PI;
    maxAdjacentAngleChangeDegrees=Math.max(maxAdjacentAngleChangeDegrees,angularChangeDegrees);
    if(sampleSpacing>1e-9){
     const changePerMeter=angularChangeDegrees/sampleSpacing;
     if(maxSampledAngleChangePerMeterDegrees===null||changePerMeter>maxSampledAngleChangePerMeterDegrees){
      maxSampledAngleChangePerMeterDegrees=changePerMeter;
      maxSampledAngleChangePerMeterSegmentIndex=i-1;
      maxSampledAngleChangePerMeterDistanceAlongRoute=distance-sampleSpacing/2;
     }
    }else if(angularChangeDegrees>1e-6){
     zeroDistanceAngleChangeCount++;
    }
   }
   previousSignedAngle=signedAngle;
   const magnitude=Math.abs(signedAngle);
   if(!peak||magnitude>peak.maxAngleRadians){
    const gearKnown=current.gearKnown!==false&&(current.gear===1||current.gear===-1);
    const steerKnown=current.steerKnown!==false&&Number.isFinite(current.steer)&&Math.abs(current.steer)<Math.PI/2;
    const gear=gearKnown?current.gear:null;
    const steer=steerKnown?current.steer:null;
    peak={
     maxAngleRadians:magnitude,
     maxAngleDegrees:magnitude*180/Math.PI,
     signedAngleRadians:signedAngle,
     signedAngleDegrees:signedAngle*180/Math.PI,
     stateIndex:i,
     segmentIndex:Math.max(0,i-1),
     distanceAlongRoute:distance,
     gear,
     gearKnown,steerKnown,
     state:{
      x:current.x,y:current.y,psi:current.psi,psiT:current.psiT,
      gear,steer,gearKnown,steerKnown
     }
    };
   }
  }
  const distanceSource=stepDistanceSegmentCount&&chordFallbackSegmentCount?
   'mixed-stepDistance-and-chord-fallback':
   stepDistanceSegmentCount?'integration-stepDistance':
   chordFallbackSegmentCount?'coordinate-chord-fallback':'no-segments';
  const articulationUpperBoundComplete=requested&&canBound&&segmentsWithoutBound===0;
  const articulationUpperBoundStatus=!requested?'not-requested':
   !canBound?'invalid-or-unavailable-input':
   states.length<2?'not-required':
   articulationUpperBoundComplete?'bounded-per-segment-lipschitz':'incomplete';
  return {
   ...peak,
   sampleCount:states.length,
   maxSampleSpacing,
   maxSampleChordSpacing,
   stepDistanceSegmentCount,
   chordFallbackSegmentCount,
   distanceSource,
   maxAdjacentAngleChangeDegrees,
   maxSampledAngleChangePerMeterDegrees,
   maxSampledAngleChangePerMeterSegmentIndex,
   maxSampledAngleChangePerMeterDistanceAlongRoute,
   zeroDistanceAngleChangeCount,
   samplingMethod:requested?'route-states-plus-lipschitz-segment-bounds':'discrete-route-states',
   articulationUpperBoundRequested:requested,
   articulationUpperBoundComplete,
   articulationUpperBoundStatus,
   conservativeUpperBoundRadians:articulationUpperBoundComplete?conservativeUpperBoundRadians:null,
   conservativeUpperBoundDegrees:articulationUpperBoundComplete?conservativeUpperBoundRadians*180/Math.PI:null,
   maxRateBoundDegreesPerMeter,
   maxInterSegmentUpperBoundSegmentIndex,
   maxInterSegmentUpperBoundDistanceAlongRoute,
   segmentsWithBound,
   segmentsWithoutBound,
   boundFailureReasons,
   boundMethod:'two-endpoint-lipschitz-envelope-under-constant-segment-control',
   continuousPeakVerified:false
  };
 }
 function nextGearTransitionBoundary(states,startIndex,currentGear){
  if(!Array.isArray(states)||states.length<2||!Number.isInteger(startIndex)||
     startIndex<0||startIndex>=states.length)return null;
  if(currentGear!==1&&currentGear!==-1){
   return {invalid:true,reason:'unknown-current-gear',index:startIndex};
  }
  const from=currentGear;
  for(let index=Math.max(1,startIndex+1);index<states.length;index++){
   const state=states[index];
   if(!state||state.gearKnown===false||(state.gear!==1&&state.gear!==-1)){
    return {invalid:true,reason:'unknown-route-gear',index};
   }
   const to=state.gear;
   if(to!==from)return {from,to,changeIndex:index,boundaryIndex:index-1};
  }
  return null;
 }
 function recommendStart(states,options={}){
  if(!Array.isArray(states)||states.length<2)return {ok:false,reason:'route-too-short'};
  const steeringThreshold=Number.isFinite(options.steeringThreshold)&&options.steeringThreshold>0?options.steeringThreshold:0.08;
  for(let i=1;i<states.length;i++){
   const sample=states[i];
   if(!sample||sample.gearKnown===false||(sample.gear!==1&&sample.gear!==-1)){
    return {ok:false,reason:'invalid-route-gear',index:i};
   }
   if(!sample||sample.steerKnown===false||typeof sample.steer!=='number'||!Number.isFinite(sample.steer)){
    return {ok:false,reason:'invalid-route-steering',index:i};
   }
  }
  let distance=0;
  const first=states[1];
  const initialGear=first.gear;
  let firstTurn=null;
  let firstTurnDistance=null;
  let firstTurnGear=null;
  let tractorYawDirection=null;
  for(let i=1;i<states.length;i++){
   const previous=states[i-1],current=states[i];
   try{
    distance+=routeSegmentDistance(previous,current,i,'start recommendation').distance;
   }catch(error){
    return {ok:false,reason:'invalid-route-distance',message:error&&error.message?error.message:String(error)};
   }
   const steer=current.steer;
   if(Math.abs(steer)>=steeringThreshold){
    firstTurn=steer>0?'left':'right';
    firstTurnDistance=distance;
    firstTurnGear=current.gear;
    // Positive yaw is counter-clockwise (left); reverse gear flips yaw for the same steering angle.
    tractorYawDirection=steer*firstTurnGear>0?'left':'right';
    break;
   }
  }
  return {
   ok:true,
   initialGear,
   initialSteer:Number(first.steer)||0,
   firstTurn,
   steeringWheelDirection:firstTurn,
   firstTurnDistance,
   firstTurnGear,
   tractorYawDirection,
   firstTurnAfterGearChange:firstTurnGear!==null&&firstTurnGear!==initialGear
  };
 }

 
 function compareStartCandidates(candidates,options={}){
  if(!Array.isArray(candidates)||candidates.length===0){
   return {ok:false,reason:'no-candidates'};
  }
  const costTolerance=options.costTolerance===undefined?0.25:options.costTolerance;
  if(!Number.isFinite(costTolerance)||costTolerance<0){
   return {ok:false,reason:'invalid-cost-tolerance'};
  }
  const firstTurnDistanceTolerance=options.firstTurnDistanceTolerance===undefined?0.25:options.firstTurnDistanceTolerance;
  if(!Number.isFinite(firstTurnDistanceTolerance)||firstTurnDistanceTolerance<0){
   return {ok:false,reason:'invalid-first-turn-distance-tolerance'};
  }
  const assessed=[];
  for(let i=0;i<candidates.length;i++){
   const candidate=candidates[i];
   if(!candidate||!Number.isFinite(candidate.cost)||candidate.cost<0){
    return {ok:false,reason:'invalid-candidate-cost',candidateIndex:i};
   }
   const recommendation=recommendStart(candidate.states,options);
   if(!recommendation.ok){
    return {ok:false,reason:'invalid-candidate-route',candidateIndex:i};
   }
   assessed.push({
    index:i,
    label:typeof candidate.label==='string'&&candidate.label?candidate.label:'вариант '+(i+1),
    cost:candidate.cost,
    recommendation
   });
  }
  assessed.sort((a,b)=>a.cost-b.cost||a.index-b.index);
  const best=assessed[0];
  const comparable=assessed.slice(1).filter(candidate=>
   candidate.cost-best.cost<=costTolerance+1e-12
  );
  const ambiguousFields=[];
  if(comparable.some(candidate=>candidate.recommendation.initialGear!==best.recommendation.initialGear)){
   ambiguousFields.push('initialGear');
  }
  if(comparable.some(candidate=>candidate.recommendation.firstTurn!==best.recommendation.firstTurn)){
   ambiguousFields.push('firstTurn');
  }
  if(comparable.some(candidate=>candidate.recommendation.firstTurnGear!==best.recommendation.firstTurnGear)){
   ambiguousFields.push('turnGear');
  }
  if(comparable.some(candidate=>candidate.recommendation.tractorYawDirection!==best.recommendation.tractorYawDirection)){
   ambiguousFields.push('tractorYawDirection');
  }
  if(comparable.some(candidate=>{
   const a=best.recommendation.firstTurnDistance,b=candidate.recommendation.firstTurnDistance;
   return a===null||b===null?a!==b:!Number.isFinite(a)||!Number.isFinite(b)||Math.abs(a-b)>firstTurnDistanceTolerance+1e-9;
  })){
   ambiguousFields.push('firstTurnDistance');
  }
  const ambiguous=ambiguousFields.length>0;
  const summarize=candidate=>({
   index:candidate.index,label:candidate.label,cost:candidate.cost,
   initialGear:candidate.recommendation.initialGear,
   firstTurn:candidate.recommendation.firstTurn,
   steeringWheelDirection:candidate.recommendation.steeringWheelDirection??candidate.recommendation.firstTurn,
   firstTurnGear:candidate.recommendation.firstTurnGear,
   tractorYawDirection:candidate.recommendation.tractorYawDirection,
   firstTurnDistance:candidate.recommendation.firstTurnDistance,
   firstTurnAfterGearChange:candidate.recommendation.firstTurnAfterGearChange
  });
  return {
   ok:true,
   status:ambiguous?'ambiguous':assessed.length===1?'single-candidate':'preferred',
   recommendation:ambiguous?null:best.recommendation,
   bestCandidate:{...summarize(best),recommendation:best.recommendation},
   comparableAlternatives:comparable.map(summarize),
   ambiguousFields,
   candidatesCompared:assessed.length,
   costTolerance
  };
 }

 function scoreCandidateRoute(route,params){
  const states=route&&route.states;
  const notEvaluated=(reason,index)=>({
   status:'not-evaluated',reason,invalidStateIndex:index,cost:null,
   pathLength:null,gearChanges:null,maxArticulationDegrees:null,
   minimumClearanceLowerBound:null,components:null,
   axleScrubExposure:{status:'not-assessed',reason,includedInCandidateCost:false}
  });
  if(!Array.isArray(states)||states.length<2)return notEvaluated('route-too-short',null);
  for(let i=1;i<states.length;i++){
   const current=states[i];
   if(!current||current.gearKnown===false||(current.gear!==1&&current.gear!==-1)){
    return notEvaluated('unknown-gear',i);
   }
   if(current.steerKnown===false||!Number.isFinite(current.steer)||Math.abs(current.steer)>=Math.PI/2){
    return notEvaluated('unknown-steering',i);
   }
  }
  const initial=states[0];
  const initialGearKnown=!!initial&&initial.gearKnown!==false&&
   (initial.gear===1||initial.gear===-1);
  if(initial&&
     (initial.gearKnown===true||
      (initial.gearKnown!==false&&initial.gear!==undefined&&initial.gear!==null))&&
     !initialGearKnown){
   return notEvaluated('invalid-initial-gear',0);
  }
  const initialGearChange=initialGearKnown&&states[1].gear!==initial.gear;
  let pathLength=0,gearChanges=0,previousGear=initialGearKnown?initial.gear:null;
  for(let i=1;i<states.length;i++){
   const previous=states[i-1],current=states[i];
   pathLength+=routeSegmentDistance(previous,current,i,'candidate route scoring').distance;
   if(previousGear!==null&&current.gear!==previousGear)gearChanges++;
   previousGear=current.gear;
  }
  const peak=articulationExposure(states);
  const clearance=route.minimumClearanceLowerBound;
  const clearanceMargin=Number.isFinite(clearance)?
   Math.max(0,clearance-route.requiredClearance):Infinity;
  const gearChangePenalty=gearChanges*0.75;
  const articulationPenalty=Math.max(0,peak.maxAngleDegrees-20)*0.02;
  const clearancePenalty=Number.isFinite(clearanceMargin)?
   0.20/Math.max(0.05,clearanceMargin+0.05):0;
  let axleScrubExposure={status:'not-assessed',reason:'physics-diagnostic-unavailable',includedInCandidateCost:false};
  if(rootPhysics&&typeof rootPhysics.trailerAxleScrubExposure==='function'&&params){
   try{
    const diagnostic=rootPhysics.trailerAxleScrubExposure(states,params,PLANNER_NOMINAL_SPEED_MPS);
    const byAxle=diagnostic.cumulativeAbsoluteLateralTravelByAxle;
    const maxVelocityByAxle=diagnostic.maxAbsLateralVelocityByAxle;
    const complete=diagnostic.integratedExposureComplete===true&&
     Array.isArray(byAxle)&&byAxle.length===3&&byAxle.every(Number.isFinite)&&
     Array.isArray(maxVelocityByAxle)&&maxVelocityByAxle.length===3&&maxVelocityByAxle.every(Number.isFinite);
    axleScrubExposure=complete?{
     status:'complete',
     model:diagnostic.model,
     integration:diagnostic.integration,
     distanceMethod:diagnostic.distanceMethod,
     totalAbsoluteLateralTravel:diagnostic.totalAbsoluteLateralTravel,
     cumulativeAbsoluteLateralTravelByAxle:byAxle.slice(),
     maxAbsLateralVelocityByAxle:maxVelocityByAxle.slice(),
     cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle:
      Array.isArray(diagnostic.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle)?
       diagnostic.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle.slice():null,
     spacingUncertaintyStatus:diagnostic.spacingUncertaintyStatus,
     uncertaintyScope:diagnostic.uncertaintyScope,
     includedInCandidateCost:false
    }:{
     status:'incomplete',
     segmentsWithKinematicEstimate:diagnostic.segmentsWithKinematicEstimate,
     segmentsWithoutKinematicEstimate:diagnostic.segmentsWithoutKinematicEstimate,
     distanceMethod:diagnostic.distanceMethod,
     includedInCandidateCost:false
    };
   }catch(_){
    axleScrubExposure={status:'not-assessed',reason:'physics-diagnostic-error',includedInCandidateCost:false};
   }
  }
  return {
   status:'complete',
   cost:pathLength+gearChangePenalty+articulationPenalty+clearancePenalty,
   pathLength,gearChanges,initialGearKnown,initialGearChange,
   maxArticulationDegrees:peak.maxAngleDegrees,
   minimumClearanceLowerBound:Number.isFinite(clearance)?clearance:null,
   components:{pathLength,gearChangePenalty,articulationPenalty,clearancePenalty},
   axleScrubExposure
  };
 }

 function compareAxleScrubExposure(selected,alternative){
  const read=value=>value&&value.status==='complete'&&
   Array.isArray(value.cumulativeAbsoluteLateralTravelByAxle)&&
   value.cumulativeAbsoluteLateralTravelByAxle.length===3&&
   value.cumulativeAbsoluteLateralTravelByAxle.every(number=>Number.isFinite(number)&&number>=0)?
   value.cumulativeAbsoluteLateralTravelByAxle:null;
  const selectedExposure=selected?.axleScrubExposure;
  const alternativeExposure=alternative?.axleScrubExposure;
  const selectedByAxle=read(selectedExposure);
  const alternativeByAxle=read(alternativeExposure);
  if(!selectedByAxle||!alternativeByAxle){
   return {
    status:'not-assessed',
    selectedStatus:selectedExposure?.status||'missing',
    alternativeStatus:alternativeExposure?.status||'missing',
    includedInCandidateCost:false,
    note:'Для обоих вариантов не подтверждён полный RK4-интеграл бокового перемещения всех трёх осей.'
   };
  }
  const readSpacingBounds=value=>{
   const bounds=value?.cumulativeAbsoluteLateralTravelUncertaintyBoundByAxle;
   if(!Array.isArray(bounds)||bounds.length!==3)return {status:'missing',values:null};
   if(!bounds.every(bound=>bound===null||(Number.isFinite(bound)&&bound>=0))){
    return {status:'invalid',values:null};
   }
   const availableCount=bounds.filter(Number.isFinite).length;
   return {
    status:availableCount===3?'complete':availableCount===0?'unavailable':'partial',
    values:bounds.map(bound=>Number.isFinite(bound)?bound:null)
   };
  };
  const selectedSpacing=readSpacingBounds(selectedExposure);
  const alternativeSpacing=readSpacingBounds(alternativeExposure);
  let spacingUncertaintyComparison;
  if(selectedSpacing.status==='invalid'||alternativeSpacing.status==='invalid'){
   spacingUncertaintyComparison={
    status:'not-assessed',
    reason:'invalid-spacing-uncertainty-bound',
    includedInCandidateCost:false
   };
  }else if(['missing','unavailable'].includes(selectedSpacing.status)||['missing','unavailable'].includes(alternativeSpacing.status)){
   spacingUncertaintyComparison={
    status:'not-assessed',
    reason:'spacing-uncertainty-bound-missing',
    includedInCandidateCost:false
   };
  }else{
   const perAxle=selectedByAxle.map((selectedValue,index)=>{
    const selectedBound=selectedSpacing.values[index];
    const alternativeBound=alternativeSpacing.values[index];
    if(selectedBound===null||alternativeBound===null){
     return {
      axleIndex:index+1,
      status:'not-assessed',
      reason:'spacing-uncertainty-bound-missing'
     };
    }
    const selectedInterval={
     lower:Math.max(0,selectedValue-selectedBound),
     upper:selectedValue+selectedBound
    };
    const alternativeInterval={
     lower:Math.max(0,alternativeByAxle[index]-alternativeBound),
     upper:alternativeByAxle[index]+alternativeBound
    };
    const differenceInterval={
     lower:alternativeInterval.lower-selectedInterval.upper,
     upper:alternativeInterval.upper-selectedInterval.lower
    };
    const status=differenceInterval.upper< -1e-9?
     'alternative-lower-within-spacing-bounds':
     differenceInterval.lower>1e-9?
      'selected-lower-within-spacing-bounds':
      'ordering-overlaps-within-spacing-bounds';
    return {
     axleIndex:index+1,
     status,
     selectedInterval,
     alternativeInterval,
     alternativeMinusSelectedInterval:differenceInterval
    };
   });
   spacingUncertaintyComparison={
    status:perAxle.every(item=>item.status!=='not-assessed')?'complete':'partial',
    perAxle,
    scope:'adjacent-axle-spacing only; yaw-rate, pose, hitch/kingpin, steering and integration uncertainty excluded',
    method:'conservative interval subtraction without exploiting correlation between shared axle-spacing parameters',
    includedInCandidateCost:false
   };
  }
  const alternativeMinusSelectedByAxle=alternativeByAxle.map((value,index)=>value-selectedByAxle[index]);
  return {
   status:'diagnostic-only',
   selectedByAxle:selectedByAxle.slice(),
   alternativeByAxle:alternativeByAxle.slice(),
   alternativeMinusSelectedByAxle,
   selectedTotal:selectedByAxle.reduce((sum,value)=>sum+value,0),
   alternativeTotal:alternativeByAxle.reduce((sum,value)=>sum+value,0),
   alternativeMinusSelectedTotal:alternativeByAxle.reduce((sum,value)=>sum+value,0)-
    selectedByAxle.reduce((sum,value)=>sum+value,0),
   spacingUncertaintyComparison,
   includedInCandidateCost:false,
   note:'Геометрический proxy жёсткой трёхосной группы показан отдельно и не влияет на эвристический балл: вес не откалиброван по реальному прицепу, шинам и подвеске.'
  };
 }

 function explainStartActionComparison(candidates,selectedIndex,options={}){
  if(!Array.isArray(candidates)||candidates.length===0)return {ok:false,reason:'no-candidates'};
  if(!Number.isInteger(selectedIndex)||selectedIndex<0||selectedIndex>=candidates.length)return {ok:false,reason:'invalid-selected-candidate'};
  const firstTurnDistanceTolerance=options.firstTurnDistanceTolerance===undefined?0.25:options.firstTurnDistanceTolerance;
  if(!Number.isFinite(firstTurnDistanceTolerance)||firstTurnDistanceTolerance<0)return {ok:false,reason:'invalid-first-turn-distance-tolerance'};
  const actionOf=candidate=>({
   initialGear:candidate.initialGear,
   firstTurn:candidate.steeringWheelDirection??candidate.firstTurn??null,
   firstTurnGear:candidate.firstTurnGear??null,
   tractorYawDirection:candidate.tractorYawDirection??null,
   firstTurnDistance:Number.isFinite(candidate.firstTurnDistance)?candidate.firstTurnDistance:null
  });
  const sameAction=(a,b)=>{
   if(a.initialGear!==b.initialGear||a.firstTurn!==b.firstTurn||a.firstTurnGear!==b.firstTurnGear||a.tractorYawDirection!==b.tractorYawDirection)return false;
   if(a.firstTurnDistance===null||b.firstTurnDistance===null)return a.firstTurnDistance===b.firstTurnDistance;
   return Math.abs(a.firstTurnDistance-b.firstTurnDistance)<=firstTurnDistanceTolerance+1e-9;
  };
  const selected=candidates[selectedIndex];
  if(!selected||!Number.isFinite(selected.cost)||selected.cost<0)return {ok:false,reason:'invalid-selected-candidate'};
  const selectedAction=actionOf(selected),alternatives=[];
  for(let index=0;index<candidates.length;index++){
   if(index===selectedIndex)continue;
   const candidate=candidates[index];
   if(!candidate||!Number.isFinite(candidate.cost)||candidate.cost<0)return {ok:false,reason:'invalid-candidate-cost',candidateIndex:index};
   if(!sameAction(selectedAction,actionOf(candidate)))alternatives.push({index,candidate});
  }
  alternatives.sort((a,b)=>a.candidate.cost-b.candidate.cost||a.index-b.index);
  const selectedSummary={
   index:selectedIndex,label:selected.label||'выбранный вариант',cost:selected.cost,
   action:selectedAction,
   initialGearKnown:selected.initialGearKnown??null,
   initialGearChange:selected.initialGearChange??null,
   gearChanges:selected.gearChanges??null,
   axleScrubExposure:selected.axleScrubExposure||null
  };
  if(!alternatives.length)return {
   ok:true,status:'no-different-action-alternative',selected:selectedSummary,alternative:null,
   candidatesCompared:candidates.length,firstTurnDistanceTolerance,
   axleScrubExposureComparison:{status:'not-compared',reason:'no-different-action-alternative',includedInCandidateCost:false}
  };
  const alternative=alternatives[0];
  if(alternative.candidate.cost<selected.cost-1e-9)return {
   ok:false,reason:'selected-candidate-is-not-lowest-cost',selectedIndex,alternativeIndex:alternative.index
  };
  const alternativeSummary={
   index:alternative.index,label:alternative.candidate.label||'альтернатива',
   cost:alternative.candidate.cost,action:actionOf(alternative.candidate),
   initialGearKnown:alternative.candidate.initialGearKnown??null,
   initialGearChange:alternative.candidate.initialGearChange??null,
   gearChanges:alternative.candidate.gearChanges??null,
   axleScrubExposure:alternative.candidate.axleScrubExposure||null
  };
  const keys=['pathLength','gearChangePenalty','articulationPenalty','clearancePenalty'];
  const selectedComponents=selected.scoreComponents,alternativeComponents=alternative.candidate.scoreComponents;
  if(!selectedComponents||!alternativeComponents||!keys.every(key=>
   Number.isFinite(selectedComponents[key])&&Number.isFinite(alternativeComponents[key]))){
   return {
    ok:true,status:'score-breakdown-unavailable',selected:selectedSummary,alternative:alternativeSummary,
    scoreDelta:alternative.candidate.cost-selected.cost,componentDeltas:null,
    candidatesCompared:candidates.length,firstTurnDistanceTolerance,
    axleScrubExposureComparison:compareAxleScrubExposure(selected,alternative.candidate)
   };
  }
  const selectedComponentSum=keys.reduce((sum,key)=>sum+selectedComponents[key],0);
  const alternativeComponentSum=keys.reduce((sum,key)=>sum+alternativeComponents[key],0);
  const componentDeltas=Object.fromEntries(keys.map(key=>[key,alternativeComponents[key]-selectedComponents[key]]));
  const componentDeltaSum=keys.reduce((sum,key)=>sum+componentDeltas[key],0);
  const scoreDelta=alternative.candidate.cost-selected.cost;
  if(Math.abs(selectedComponentSum-selected.cost)>1e-7||
     Math.abs(alternativeComponentSum-alternative.candidate.cost)>1e-7||
     Math.abs(componentDeltaSum-scoreDelta)>1e-7)return {
   ok:false,reason:'score-breakdown-mismatch',scoreDelta,componentDeltaSum,
   selectedComponentSum,alternativeComponentSum,
   selectedIndex,alternativeIndex:alternative.index
  };
  const dominantComponent=keys.slice().sort((a,b)=>Math.abs(componentDeltas[b])-Math.abs(componentDeltas[a]))[0];
  return {
   ok:true,status:'compared-different-action',selected:selectedSummary,alternative:alternativeSummary,
   scoreDelta,componentDeltas,componentDeltaSum,dominantComponent,
   selectedHasLowerTotalScore:scoreDelta>0,candidatesCompared:candidates.length,
   firstTurnDistanceTolerance,
   axleScrubExposureComparison:compareAxleScrubExposure(selected,alternative.candidate),
   note:'Штраф за переключения учитывает переход от начальной передачи только если она подтверждена; неизвестная исходная передача не считается выдуманным переключением. Разложение показывает арифметический вклад компонентов эвристического балла, но не доказывает причинность и не является вероятностью безопасности.'
  };
 }

 function planAlternatives(options={}){
  const inputErrors=validatePlanOptions(options);
  if(inputErrors.length)return {ok:false,reason:'invalid-input',errors:inputErrors,expanded:0};
  if(options.firstActionConstraint!==undefined){
   return {ok:false,reason:'invalid-input',errors:['planAlternatives самостоятельно задаёт ограничения первых действий.'],expanded:0};
  }
  const perCandidateMaxExpansions=options.alternativeMaxExpansions??options.maxExpansions??24000;
  if(!Number.isInteger(perCandidateMaxExpansions)||perCandidateMaxExpansions<1||perCandidateMaxExpansions>500000){
   return {ok:false,reason:'invalid-input',errors:['Лимит расширений каждого альтернативного поиска должен быть целым числом от 1 до 500000.'],expanded:0};
  }
  const costTolerance=options.costTolerance??0.25;
  if(!Number.isFinite(costTolerance)||costTolerance<0){
   return {ok:false,reason:'invalid-input',errors:['Допуск сравнения стоимости должен быть конечным неотрицательным числом.'],expanded:0};
  }
  const constraints=[
   {initialGear:1,firstTurn:'left',label:'вперёд, руль влево'},
   {initialGear:1,firstTurn:'right',label:'вперёд, руль вправо'},
   {initialGear:-1,firstTurn:'left',label:'назад, руль влево'},
   {initialGear:-1,firstTurn:'right',label:'назад, руль вправо'}
  ];
  const baseOptions={...options};
  delete baseOptions.alternativeMaxExpansions;
  delete baseOptions.costTolerance;
  delete baseOptions.firstActionConstraint;
  delete baseOptions.maxCandidatePoseReplayStates;
  const candidateCount=constraints.length+1;
  const candidates=[],failures=[];
  let expanded=0;
  function attempt(label,constraint,candidateIndex){
   const planOptions={
    ...baseOptions,
    maxExpansions:perCandidateMaxExpansions,
    onProgress:progress=>{
     if(typeof options.onProgress==='function'){
      try{
       options.onProgress({
        ...progress,
        candidateIndex,
        candidateCount,
        expanded:expanded+progress.expanded,
        maxExpansions:perCandidateMaxExpansions*candidateCount
       });
      }catch(_){}
     }
    }
   };
   if(constraint)planOptions.firstActionConstraint=constraint;
   const result=plan(planOptions);
   expanded+=result.expanded||0;
   if(!result.ok){
    failures.push({label,candidateIndex,reason:result.reason,expanded:result.expanded||0});
    return;
   }
   const recommendation=recommendStart(result.states);
   if(!recommendation.ok){
    failures.push({label,candidateIndex,reason:'incomplete-control-metadata',
     detail:recommendation,expanded:result.expanded||0});
    return;
   }
   const score=scoreCandidateRoute(result,options.params);
   if(score.status!=='complete'){
    failures.push({label,candidateIndex,reason:'incomplete-control-metadata',
     detail:{reason:score.reason,index:score.invalidStateIndex},expanded:result.expanded||0});
    return;
   }
   candidates.push({states:result.states,cost:score.cost,label,route:result,recommendation,score});
  }
  attempt('свободный поиск',null,1);
  for(let index=0;index<constraints.length;index++){
   const constraint=constraints[index];
   attempt(constraint.label,{initialGear:constraint.initialGear,firstTurn:constraint.firstTurn},index+2);
  }
  const incompleteActions=failures.filter(failure=>
   failure.candidateIndex>1&&
   (failure.reason==='search-limit'||failure.reason==='incomplete-control-metadata')
  );
  if(incompleteActions.length){
   return {
    ok:false,reason:'search-incomplete',expanded,
    candidatesFound:candidates.length,candidatesAttempted:candidateCount,
    candidateSummaries:candidates.map(candidate=>({
     label:candidate.label,cost:candidate.cost,
     initialGear:candidate.recommendation.initialGear,
     firstTurn:candidate.recommendation.firstTurn,
     steeringWheelDirection:candidate.recommendation.steeringWheelDirection??candidate.recommendation.firstTurn,
     firstTurnGear:candidate.recommendation.firstTurnGear,
     tractorYawDirection:candidate.recommendation.tractorYawDirection,
     pathLength:candidate.score.pathLength,
     gearChanges:candidate.score.gearChanges,
     initialGearKnown:candidate.score.initialGearKnown,
     initialGearChange:candidate.score.initialGearChange,
     maxArticulationDegrees:candidate.score.maxArticulationDegrees,
     minimumClearanceLowerBound:candidate.score.minimumClearanceLowerBound,
     scoreComponents:candidate.score.components,
     axleScrubExposure:candidate.score.axleScrubExposure
    })),
    failures,incompleteActions,recommendation:null,
    note:'Не все четыре ограниченных начальных действия получили полный поиск и подтверждённые управляющие данные; рекомендация заблокирована.'
   };
  }
  if(!candidates.length){
   return {
    ok:false,reason:'no-candidate-route',expanded,
    candidatesFound:0,candidatesAttempted:candidateCount,failures
   };
  }
  const comparison=compareStartCandidates(
   candidates.map(candidate=>({states:candidate.states,cost:candidate.cost,label:candidate.label})),
   {costTolerance,firstTurnDistanceTolerance:options.firstTurnDistanceTolerance}
  );
  if(!comparison.ok){
   return {ok:false,reason:'candidate-comparison-failed',expanded,candidatesFound:candidates.length,failures,comparison};
  }
  const candidateSummaries=candidates.map(candidate=>({
   label:candidate.label,cost:candidate.cost,
   initialGear:candidate.recommendation.initialGear,
   firstTurn:candidate.recommendation.firstTurn,
   steeringWheelDirection:candidate.recommendation.steeringWheelDirection??candidate.recommendation.firstTurn,
   firstTurnGear:candidate.recommendation.firstTurnGear,
   tractorYawDirection:candidate.recommendation.tractorYawDirection,
   pathLength:candidate.score.pathLength,
   gearChanges:candidate.score.gearChanges,
     initialGearKnown:candidate.score.initialGearKnown,
     initialGearChange:candidate.score.initialGearChange,
   maxArticulationDegrees:candidate.score.maxArticulationDegrees,
   minimumClearanceLowerBound:candidate.score.minimumClearanceLowerBound,
   scoreComponents:candidate.score.components,
   axleScrubExposure:candidate.score.axleScrubExposure
  }));
  if(comparison.status==='ambiguous'){
   return {
    ok:false,reason:'ambiguous-start',status:comparison.status,
    expanded,candidatesFound:candidates.length,candidatesAttempted:candidateCount,
    candidateSummaries,
    candidateRoutes:candidates.map((candidate,index)=>({
     index,label:candidate.label,cost:candidate.cost,
     states:candidate.states,
     metrics:candidate.score,
     trajectoryClearance:candidate.route.trajectoryClearance,
     recommendation:candidate.recommendation
    })),
    failures,comparison
   };
  }
  const selected=candidates[comparison.bestCandidate.index];
  return {
   ...selected.route,
   ok:true,status:comparison.status,
   recommendation:comparison.recommendation||selected.recommendation,
   recommendationComparison:comparison,
   recommendationEvidence:explainStartActionComparison(
    candidateSummaries,comparison.bestCandidate.index,
    {firstTurnDistanceTolerance:options.firstTurnDistanceTolerance}
   ),
   selectedCandidate:comparison.bestCandidate.index,
   candidatesFound:candidates.length,candidatesAttempted:candidateCount,
   candidateSummaries,
   candidateRoutes:candidates.map((candidate,index)=>({
    index,label:candidate.label,cost:candidate.cost,
    states:candidate.states,metrics:candidate.score,
    trajectoryClearance:candidate.route.trajectoryClearance,
    recommendation:candidate.recommendation
   })),
   failures,
   expanded
  };
 }


 function recommendationAction(result){
  if(!result||!result.ok)return null;
  const recommendation=result.recommendation||
   result.recommendationComparison?.recommendation||
   result.recommendationComparison?.bestCandidate?.recommendation||
   result.bestCandidate?.recommendation;
  if(!recommendation||![-1,1].includes(recommendation.initialGear))return null;
  return {
   initialGear:recommendation.initialGear,
   firstTurn:recommendation.firstTurn??null,
   steeringWheelDirection:recommendation.steeringWheelDirection??recommendation.firstTurn??null,
   firstTurnGear:recommendation.firstTurnGear??null,
   tractorYawDirection:recommendation.tractorYawDirection??null,
   firstTurnAfterGearChange:recommendation.firstTurnAfterGearChange??null,
   firstTurnDistance:Number.isFinite(recommendation.firstTurnDistance)?recommendation.firstTurnDistance:null
  };
 }
 function compareRecommendationSensitivity(nominal,reserve,options={}){
  if(!nominal||!reserve)return {ok:false,reason:'invalid-scenarios'};
  const firstTurnDistanceTolerance=options.firstTurnDistanceTolerance===undefined?0.25:options.firstTurnDistanceTolerance;
  if(!Number.isFinite(firstTurnDistanceTolerance)||firstTurnDistanceTolerance<0){
   return {ok:false,reason:'invalid-first-turn-distance-tolerance'};
  }
  const nominalAction=recommendationAction(nominal);
  const reserveAction=recommendationAction(reserve);
  const clearanceEvidenceFor=result=>{
   const sampled=result.minimumClearanceDetail&&typeof result.minimumClearanceDetail==='object'?
    result.minimumClearanceDetail:null;
   const swept=result.sweptClearanceDetail&&typeof result.sweptClearanceDetail==='object'?
    result.sweptClearanceDetail:null;
   const sampledDistance=Number.isFinite(sampled?.distance)?sampled.distance:null;
   const lowerBound=Number.isFinite(result.minimumClearanceLowerBound)?
    result.minimumClearanceLowerBound:null;
   const obstacle=typeof swept?.referenceObstacle==='string'&&swept.referenceObstacle?
    swept.referenceObstacle:
    typeof sampled?.obstacle==='string'&&sampled.obstacle?sampled.obstacle:null;
   const vehiclePart=typeof swept?.referenceVehiclePart==='string'&&swept.referenceVehiclePart?
    swept.referenceVehiclePart:
    typeof sampled?.vehiclePart==='string'&&sampled.vehiclePart?sampled.vehiclePart:null;
   return {
    minimumClearanceLowerBound:lowerBound,
    limitingObstacle:obstacle,
    limitingVehiclePart:vehiclePart,
    sampled:sampled?{
     distance:sampledDistance,
     obstacle:typeof sampled.obstacle==='string'?sampled.obstacle:null,
     vehiclePart:typeof sampled.vehiclePart==='string'?sampled.vehiclePart:null,
     component:typeof sampled.component==='string'?sampled.component:null
    }:null,
    swept:swept?{
     kind:typeof swept.kind==='string'?swept.kind:null,
     lowerBound:Number.isFinite(swept.lowerBound)?swept.lowerBound:null,
     obstacle:typeof swept.referenceObstacle==='string'?swept.referenceObstacle:null,
     vehiclePart:typeof swept.referenceVehiclePart==='string'?swept.referenceVehiclePart:null
    }:null
   };
  };
  const nominalClearance=clearanceEvidenceFor(nominal);
  const reserveClearance=clearanceEvidenceFor(reserve);
  const clearanceEvidence={
   nominal:nominalClearance,
   reserve:reserveClearance,
   limitingObstacleChanged:nominalClearance.limitingObstacle!==reserveClearance.limitingObstacle,
   limitingVehiclePartChanged:nominalClearance.limitingVehiclePart!==reserveClearance.limitingVehiclePart
  };
  if(!nominalAction&&!reserveAction){
   return {
    ok:true,status:'ambiguous',stable:false,
    changedFields:['recommendation'],nominalAction:null,reserveAction:null,
    clearanceEvidence
   };
  }
  if(!nominalAction||!reserveAction){
   return {
    ok:true,status:'changed',stable:false,
    changedFields:['recommendation'],nominalAction,reserveAction,
    clearanceEvidence
   };
  }
  const fields=['initialGear','firstTurn','firstTurnGear','tractorYawDirection','firstTurnAfterGearChange'];
  const changedFields=fields.filter(field=>nominalAction[field]!==reserveAction[field]);
  const nominalDistance=nominalAction.firstTurnDistance,reserveDistance=reserveAction.firstTurnDistance;
  const distanceChanged=nominalDistance===null||reserveDistance===null?
   nominalDistance!==reserveDistance:
   !Number.isFinite(nominalDistance)||!Number.isFinite(reserveDistance)||
    Math.abs(nominalDistance-reserveDistance)>firstTurnDistanceTolerance+1e-9;
  if(distanceChanged)changedFields.push('firstTurnDistance');
  return {
   ok:true,status:changedFields.length?'changed':'stable',
   stable:changedFields.length===0,changedFields,nominalAction,reserveAction,
   firstTurnDistanceTolerance,clearanceEvidence
  };
 }
 function compareCandidateRecommendationAcrossPoseScenarios(candidates,options={}){
  const costTolerance=options.costTolerance===undefined?0.25:options.costTolerance;
  const firstTurnDistanceTolerance=options.firstTurnDistanceTolerance===undefined?0.25:options.firstTurnDistanceTolerance;
  const base={
   ok:false,status:'not-assessed',stable:false,recommendation:null,
   scenarioCount:17,candidatesCompared:Array.isArray(candidates)?candidates.length:0,
   costTolerance,firstTurnDistanceTolerance,
   scenarioWinners:[],changedScenarios:[],ambiguousScenarios:[]
  };
  if(!Array.isArray(candidates)||candidates.length===0)return {...base,reason:'no-candidates'};
  if(!Number.isFinite(costTolerance)||costTolerance<0||
     !Number.isFinite(firstTurnDistanceTolerance)||firstTurnDistanceTolerance<0){
   return {...base,reason:'invalid-comparison-tolerance'};
  }
  const records=[];
  for(let index=0;index<candidates.length;index++){
   const candidate=candidates[index];
   const sensitivity=candidate&&candidate.initialPoseSensitivity;
   const scenarios=sensitivity&&sensitivity.scenarioResults;
   const metrics=candidate&&(candidate.metrics||candidate.score);
   const recommendation=candidate&&(
    recommendationAction({ok:true,recommendation:candidate.recommendation})||
    (Array.isArray(candidate.states)?recommendStart(candidate.states):null)
   );
   if(!candidate||!Array.isArray(scenarios)||scenarios.length!==17||
      !metrics||!Number.isFinite(metrics.pathLength)||metrics.pathLength<0||
      !Number.isFinite(metrics.gearChanges)||metrics.gearChanges<0||
      !Number.isFinite(sensitivity.requiredClearance)||sensitivity.requiredClearance<0||
      !recommendation||![-1,1].includes(recommendation.initialGear)){
    return {...base,reason:'candidate-pose-evidence-incomplete',candidateIndex:index};
   }
   records.push({
    index,label:typeof candidate.label==='string'&&candidate.label?candidate.label:'вариант '+(index+1),
    metrics,requiredClearance:sensitivity.requiredClearance,
    recommendation,scenarios
   });
  }
  const scenarioNames=records[0].scenarios.map(scenario=>scenario&&scenario.name);
  if(scenarioNames.length!==17||scenarioNames[0]!=='nominal'||
     scenarioNames.some(name=>typeof name!=='string'||!name)){
   return {...base,reason:'invalid-pose-scenario-sequence'};
  }
  for(const record of records){
   if(record.scenarios.some((scenario,index)=>!scenario||scenario.name!==scenarioNames[index])){
    return {...base,reason:'inconsistent-pose-scenario-sequence',candidateIndex:record.index};
   }
  }
  const sameAction=(a,b)=>{
   if(a.initialGear!==b.initialGear||
      a.firstTurn!==b.firstTurn||
      a.firstTurnGear!==b.firstTurnGear||
      a.tractorYawDirection!==b.tractorYawDirection||
      a.firstTurnAfterGearChange!==b.firstTurnAfterGearChange)return false;
   const da=Number.isFinite(a.firstTurnDistance)?a.firstTurnDistance:null;
   const db=Number.isFinite(b.firstTurnDistance)?b.firstTurnDistance:null;
   return da===null||db===null?da===db:Math.abs(da-db)<=firstTurnDistanceTolerance+1e-9;
  };
  const scenarioWinners=[],ambiguousScenarios=[];
  for(let scenarioIndex=0;scenarioIndex<17;scenarioIndex++){
   const ranked=[];
   for(const record of records){
    const scenario=record.scenarios[scenarioIndex];
    const wheelStatus=scenario.wheelClearanceStatus;
    if(scenario.clearancePassed!==true||scenario.goalReached!==true||
       (wheelStatus!=='complete'&&wheelStatus!=='skipped-no-obstacles'))continue;
    const clearance=scenario.minimumClearanceLowerBound;
    const articulation=scenario.maximumArticulationDegrees;
    if((!Number.isFinite(clearance)&&clearance!==Infinity)||
       !Number.isFinite(articulation)||articulation<0){
     return {...base,reason:'invalid-scenario-score-evidence',candidateIndex:record.index,scenario:scenarioNames[scenarioIndex]};
    }
    if(clearance!==Infinity&&clearance+1e-9<record.requiredClearance){
     return {
      ...base,reason:'clearance-below-required',candidateIndex:record.index,
      scenario:scenarioNames[scenarioIndex],
      minimumClearanceLowerBound:clearance,
      requiredClearance:record.requiredClearance
     };
    }
    const clearancePenalty=clearance===Infinity?0:
     0.20/Math.max(0.05,clearance-record.requiredClearance+0.05);
    const gearChangePenalty=record.metrics.gearChanges*0.75;
    const articulationPenalty=Math.max(0,articulation-20)*0.02;
    const cost=record.metrics.pathLength+gearChangePenalty+articulationPenalty+clearancePenalty;
    if(!Number.isFinite(cost))return {...base,reason:'non-finite-scenario-score',candidateIndex:record.index,scenario:scenarioNames[scenarioIndex]};
    ranked.push({
     candidateIndex:record.index,label:record.label,cost,
     action:record.recommendation,
     minimumClearanceLowerBound:clearance,
     maximumArticulationDegrees:articulation
    });
   }
   if(!ranked.length){
    return {
     ...base,status:'no-feasible-candidate-in-pose-scenario',
     reason:'no-feasible-candidate-in-pose-scenario',
     failedScenario:scenarioNames[scenarioIndex],
     scenarioWinners
    };
   }
   ranked.sort((a,b)=>a.cost-b.cost||a.candidateIndex-b.candidateIndex);
   const best=ranked[0];
   const comparable=ranked.slice(1).filter(item=>item.cost-best.cost<=costTolerance+1e-12);
   const differing=comparable.filter(item=>!sameAction(best.action,item.action));
   if(differing.length){
    ambiguousScenarios.push({
     scenario:scenarioNames[scenarioIndex],best,
     comparableAlternatives:differing
    });
   }
   scenarioWinners.push({
    scenario:scenarioNames[scenarioIndex],candidateIndex:best.candidateIndex,
    label:best.label,cost:best.cost,action:best.action,
    minimumClearanceLowerBound:best.minimumClearanceLowerBound,
    maximumArticulationDegrees:best.maximumArticulationDegrees,
    comparableDifferentActions:differing.length
   });
  }
  const nominal=scenarioWinners[0];
  const changedScenarios=scenarioWinners.slice(1).filter(item=>!sameAction(nominal.action,item.action)).map(item=>({
   scenario:item.scenario,nominalAction:nominal.action,scenarioAction:item.action,
   nominalCandidateIndex:nominal.candidateIndex,scenarioCandidateIndex:item.candidateIndex
  }));
  if(ambiguousScenarios.length){
   return {
    ...base,ok:true,status:'ambiguous',stable:false,recommendation:null,
    nominalAction:nominal.action,scenarioWinners,ambiguousScenarios,changedScenarios,
    note:'В одном или нескольких сценариях близкие по эвристическому баллу фиксированные варианты имеют разные первые действия; однозначная рекомендация не выдаётся.'
   };
  }
  if(changedScenarios.length){
   return {
    ...base,ok:true,status:'changed',stable:false,recommendation:null,
    nominalAction:nominal.action,scenarioWinners,changedScenarios,
    note:'Лучшее первое действие среди проверенных фиксированных вариантов меняется между сценариями исходной позы; однозначная рекомендация не выдаётся.'
   };
  }
  if(records.length===1){
   return {
    ...base,ok:true,status:'single-candidate-unverified',stable:null,
    recommendation:nominal.action,nominalAction:nominal.action,
    scenarioWinners,
    note:'Найден только один допустимый фиксированный вариант. Его действие проходит выбранные сценарии, но сравнение с альтернативными действиями не подтверждено.'
   };
  }
  return {
   ...base,ok:true,status:'stable',stable:true,
   recommendation:nominal.action,nominalAction:nominal.action,
   scenarioWinners,
   note:'Одно и то же первое действие выигрывает во всех 17 сценариях среди найденных фиксированных кандидатов. Это ограниченное сравнение эвристических баллов, не глобальная оптимальность и не повторная оптимизация.'
  };
 }

 function planAlternativesWithReserve(options={}){
  const inputErrors=validatePlanOptions(options);
  if(inputErrors.length)return {ok:false,reason:'invalid-input',errors:inputErrors,expanded:0};
  if(options.firstActionConstraint!==undefined){
   return {ok:false,reason:'invalid-input',errors:['Проверка резерва самостоятельно задаёт альтернативные первые действия.'],expanded:0};
  }
  const uncertainty=options.measurementUncertainty??0;
  if(!Number.isFinite(uncertainty)||uncertainty<0||uncertainty>5){
   return {ok:false,reason:'invalid-input',errors:['measurementUncertainty должен быть конечным числом от 0 до 5 м на каждую сторону.'],expanded:0};
  }
  const nominalRequiredClearance=options.minClearance??0.30;
  const reserveRequiredClearance=nominalRequiredClearance+2*uncertainty;
  if(reserveRequiredClearance>10){
   return {ok:false,reason:'invalid-input',errors:['Требуемый зазор вместе с резервом неопределённости превышает 10 м.'],expanded:0};
  }
  const perCandidateMaxExpansions=options.alternativeMaxExpansions??options.maxExpansions??24000;
  if(!Number.isInteger(perCandidateMaxExpansions)||perCandidateMaxExpansions<1||perCandidateMaxExpansions>500000){
   return {ok:false,reason:'invalid-input',errors:['Лимит расширений каждого альтернативного поиска должен быть целым числом от 1 до 500000.'],expanded:0};
  }
  const baseOptions={...options};
  delete baseOptions.measurementUncertainty;
  const originalProgress=options.onProgress;
  const scenarioCount=uncertainty>0?2:1;
  const totalBudget=perCandidateMaxExpansions*5*scenarioCount;
  function runScenario(scenario,minClearance,expandedOffset){
   return planAlternatives({
    ...baseOptions,
    minClearance,
    onProgress:typeof originalProgress==='function'?progress=>{
     try{
      originalProgress({
       ...progress,scenario,
       expanded:expandedOffset+progress.expanded,
       maxExpansions:totalBudget
      });
     }catch(_){}
    }:undefined
   });
  }
  const nominal=runScenario('nominal',nominalRequiredClearance,0);
  if(uncertainty===0){
   return {
    ...nominal,
    sensitivity:{
     status:'zero-reserve',measurementUncertainty:0,
     nominalRequiredClearance,reserveRequiredClearance:nominalRequiredClearance,
     note:'Дополнительный резерв неопределённости равен нулю; отдельный повторный поиск не выполнялся.'
    }
   };
  }
  if(!nominal.ok&&nominal.reason!=='ambiguous-start'){
   return {
    ...nominal,
    sensitivity:{
     status:nominal.reason==='search-incomplete'?'nominal-search-incomplete':'nominal-unavailable',measurementUncertainty:uncertainty,
     nominalRequiredClearance,reserveRequiredClearance,
     nominalReason:nominal.reason
    }
   };
  }
  const nominalExpanded=nominal.expanded||0;
  const reserve=runScenario('reserve',reserveRequiredClearance,nominalExpanded);
  const totalExpanded=nominalExpanded+(reserve.expanded||0);
  if(!reserve.ok&&reserve.reason==='search-incomplete'){
   return {
    ok:false,reason:'search-incomplete',expanded:totalExpanded,
    candidatesFound:reserve.candidatesFound??0,
    nominalCandidateSummaries:nominal.candidateSummaries||[],
    reserveCandidateSummaries:reserve.candidateSummaries||[],
    incompleteActions:reserve.incompleteActions||[],
    reserveFailure:{reason:reserve.reason,failures:reserve.failures||[]},
    requiredClearance:reserveRequiredClearance,
    sensitivity:{
     status:'reserve-search-incomplete',measurementUncertainty:uncertainty,
     nominalRequiredClearance,reserveRequiredClearance,
     nominalStatus:nominal.status,reserveStatus:reserve.reason
    }
   };
  }
  if(!reserve.ok){
   if(reserve.reason==='ambiguous-start'){
    return {
     ...reserve,expanded:totalExpanded,
     nominalCandidateSummaries:nominal.candidateSummaries||[],
     sensitivity:{
      status:'reserve-ambiguous',measurementUncertainty:uncertainty,
      nominalRequiredClearance,reserveRequiredClearance,
      nominalStatus:nominal.status,reserveStatus:reserve.status
     }
    };
   }
   return {
    ok:false,reason:'uncertainty-no-route',expanded:totalExpanded,
    candidatesFound:0,candidatesAttempted:reserve.candidatesAttempted||5,
    candidateSummaries:nominal.candidateSummaries||[],
    nominalCandidateSummaries:nominal.candidateSummaries||[],
    reserveFailure:{reason:reserve.reason,failures:reserve.failures||[]},
    requiredClearance:reserveRequiredClearance,
    sensitivity:{
     status:'no-route-under-reserve',measurementUncertainty:uncertainty,
     nominalRequiredClearance,reserveRequiredClearance,
     nominalStatus:nominal.status,reserveStatus:reserve.reason
    }
   };
  }
  const comparison=compareRecommendationSensitivity(nominal,reserve,options);
  if(comparison.status==='ambiguous'){
   return {
    ...reserve,ok:false,reason:'ambiguous-start',expanded:totalExpanded,
    nominalCandidateSummaries:nominal.candidateSummaries||[],
    sensitivity:{
     status:'ambiguous-across-scenarios',measurementUncertainty:uncertainty,
     nominalRequiredClearance,reserveRequiredClearance,
     nominalStatus:nominal.status,reserveStatus:reserve.status,
     comparison
    }
   };
  }
  if(comparison.status==='changed'){
   return {
    ok:false,reason:'uncertainty-sensitive-start',expanded:totalExpanded,
    candidatesFound:reserve.candidatesFound,candidatesAttempted:reserve.candidatesAttempted,
    candidateSummaries:reserve.candidateSummaries||[],
    nominalCandidateSummaries:nominal.candidateSummaries||[],
    reserveCandidateSummaries:reserve.candidateSummaries||[],
    conservativeCandidateRoutes:reserve.ok&&Array.isArray(reserve.states)&&reserve.states.length>=2?[{
     index:0,label:'Консервативный вариант с резервом погрешности',
     cost:Number(reserve.cost??reserve.score?.cost??0),
     states:reserve.states,
     metrics:{
      minimumClearanceLowerBound:reserve.minimumClearanceLowerBound,
      sweptClearanceDetail:reserve.sweptClearanceDetail
     },
     recommendation:reserve.recommendation
    }]:[],
    sensitivity:{
     status:'start-action-changed',measurementUncertainty:uncertainty,
     nominalRequiredClearance,reserveRequiredClearance,
     nominalStatus:nominal.status,reserveStatus:reserve.status,
     nominalCandidatesFound:nominal.candidatesFound,
     reserveCandidatesFound:reserve.candidatesFound,
     comparison
    }
   };
  }
  return {
   ...reserve,expanded:totalExpanded,
   sensitivity:{
    status:'stable-start-action',measurementUncertainty:uncertainty,
    nominalRequiredClearance,reserveRequiredClearance,
    nominalStatus:nominal.status,reserveStatus:reserve.status,
    nominalCandidatesFound:nominal.candidatesFound,
    reserveCandidatesFound:reserve.candidatesFound,
    candidateCoverageChanged:nominal.candidatesFound!==reserve.candidatesFound,
    comparison
   }
  };
 }



function trailerAxleTireGroupCalibrationErrors(params){
 const errors=[];
 const positive=(key)=>Number.isFinite(params?.[key])&&params[key]>0;
 for(let axleIndex=1;axleIndex<=3;axleIndex++){
  const spacingKey='trailerAxle'+axleIndex+'TireCenterSpacing';
  const spacingUncertaintyKey=spacingKey+'Uncertainty';
  const groupWidthKey='trailerAxle'+axleIndex+'TireGroupWidth';
  const groupWidthUncertaintyKey=groupWidthKey+'Uncertainty';
  if(positive(spacingKey)){
   if(!positive(spacingUncertaintyKey))errors.push('Ось '+axleIndex+': для '+spacingKey+' требуется положительная погрешность '+spacingUncertaintyKey+'.');
   if(!positive('tireWidthUncertainty'))errors.push('Ось '+axleIndex+': для ширины покрышки требуется положительная погрешность tireWidthUncertainty.');
   continue;
  }
  if(positive(groupWidthKey)){
   if(!positive(groupWidthUncertaintyKey))errors.push('Ось '+axleIndex+': для '+groupWidthKey+' требуется положительная погрешность '+groupWidthUncertaintyKey+'.');
   continue;
  }
  if(positive('trailerTireGroupWidth')){
   if(!positive('trailerTireGroupWidthUncertainty'))errors.push('Ось '+axleIndex+': для общего trailerTireGroupWidth требуется положительная погрешность trailerTireGroupWidthUncertainty.');
   continue;
  }
  errors.push('Ось '+axleIndex+': не задана измеренная ширина группы шин или расстояние между центрами сдвоенных шин с положительной погрешностью.');
 }
 return errors;
}

function attachTrailerAxleClearanceSample(result,obstacles,params){
 if(!result||result.ok!==true||!Array.isArray(result.states))return result;
 if(!Array.isArray(obstacles)||obstacles.length===0){
  return {
   ...result,
   parameterTrailerAxleClearanceSample:{
    status:'no-obstacles',
    perAxle:[1,2,3].map(axleIndex=>({axleIndex,status:'no-obstacles'})),
    calibrationErrors:[],
    segmentsWithoutIntermediateKinematicSamples:0,
    segmentsAtAdaptiveSamplingCap:0,
    verticalUnverifiedChecks:0,verticalEvaluatedChecks:0,roadSurfaceStatus:'not-used'
   }
  };
 }
 const trackCalibration=typeof rootPhysics?.wheelClearanceGeometryStatus==='function'?
  rootPhysics.wheelClearanceGeometryStatus(params,result.states):
  {status:'diagnostic-unavailable',errors:['Проверка измеренных колей недоступна.']};
 const trackErrors=Array.isArray(trackCalibration.errors)?trackCalibration.errors:[];
 if(trackErrors.length){
  return {
   ...result,
   parameterTrailerAxleClearanceSample:{
    status:'incomplete',
    perAxle:[1,2,3].map(axleIndex=>({
     axleIndex,status:'incomplete',calibrationErrors:trackErrors.slice()
    })),
    calibrationErrors:trackErrors.slice(),
    segmentsWithoutIntermediateKinematicSamples:null,
    segmentsAtAdaptiveSamplingCap:null,
    verticalUnverifiedChecks:null,verticalEvaluatedChecks:null,roadSurfaceStatus:'not-assessed'
   }
  };
 }
 let clearance;
 try{
  clearance=analyzeWheelTrajectoryClearance(result.states,obstacles,params);
 }catch(error){
  const message=error&&error.message?error.message:String(error);
  return {
   ...result,
   parameterTrailerAxleClearanceSample:{
    status:'incomplete',
    perAxle:[1,2,3].map(axleIndex=>({
     axleIndex,status:'incomplete',calibrationErrors:[message]
    })),
    calibrationErrors:[message],
    segmentsWithoutIntermediateKinematicSamples:null,
    segmentsAtAdaptiveSamplingCap:null,
    verticalUnverifiedChecks:null,verticalEvaluatedChecks:null,roadSurfaceStatus:'not-assessed'
   }
  };
 }
 const tireGroupErrors=trailerAxleTireGroupCalibrationErrors(params);
 const segmentsIncomplete=clearance.segmentsWithoutIntermediateKinematicSamples>0;
 const perAxle=(clearance.trailerAxleClearances||[]).map(item=>{
  const axleIndex=item.axleIndex;
  const axleErrors=tireGroupErrors.filter(message=>message.startsWith('Ось '+axleIndex+':'));
  const incomplete=segmentsIncomplete||axleErrors.length>0;
  return {
   axleIndex,
   status:incomplete?'incomplete':item.status,
   minimumClearanceLowerBound:item.minimumClearanceLowerBound,
   leftMinimumClearanceLowerBound:item.leftMinimumClearanceLowerBound,
   rightMinimumClearanceLowerBound:item.rightMinimumClearanceLowerBound,
   limitingWheelName:item.limitingWheelName||null,
   limitingObstacle:item.limitingObstacle||null,
   axleSpacingUncertaintyStatus:item.axleSpacingUncertaintyStatus||'missing',
   axleSpacingUncertaintySource:item.axleSpacingUncertaintySource||'missing',
   calibrationErrors:axleErrors
  };
 });
 const calibrationErrors=tireGroupErrors.slice();
 if(segmentsIncomplete)calibrationErrors.push(
  'Промежуточная кинематическая проверка не завершена для '+clearance.segmentsWithoutIntermediateKinematicSamples+' сегментов.'
 );
 const status=perAxle.some(item=>item.status==='incomplete')?'incomplete':
  perAxle.some(item=>item.status==='conditional-on-nominal-axle-position')?'conditional':
  clearance.trailerAxleClearanceStatus;
 return {
  ...result,
  parameterTrailerAxleClearanceSample:{
   status,
   perAxle,
   calibrationErrors,
   wheelTrackCalibrationStatus:trackCalibration.status||'not-reported',
   axleSpacingUncertaintyStatus:clearance.axleSpacingUncertaintyStatus,
   segmentsWithoutIntermediateKinematicSamples:clearance.segmentsWithoutIntermediateKinematicSamples,
   segmentsAtAdaptiveSamplingCap:clearance.segmentsAtAdaptiveSamplingCap,
   verticalUnverifiedChecks:clearance.verticalUnverifiedChecks,
   verticalEvaluatedChecks:clearance.verticalEvaluatedChecks,
   roadSurfaceStatus:clearance.roadSurfaceStatus
  }
 };
}

function planAlternativesWithGeometryUncertainty(options={}){
 const inputErrors=validatePlanOptions(options);
 if(inputErrors.length)return {ok:false,reason:'invalid-input',errors:inputErrors,expanded:0};
 const obstaclePositionUncertainty=options.obstaclePositionUncertainty??0;
 const obstacleSizeUncertainty=options.obstacleSizeUncertainty??0;
 const vehicleFootprintUncertainty=options.vehicleFootprintUncertainty??0;
 const bounds=[
  ['obstaclePositionUncertainty',obstaclePositionUncertainty,0,2],
  ['obstacleSizeUncertainty',obstacleSizeUncertainty,0,2],
  ['vehicleFootprintUncertainty',vehicleFootprintUncertainty,0,1]
 ];
 for(const [name,value,min,max] of bounds){
  if(!Number.isFinite(value)||value<min||value>max){
   return {ok:false,reason:'invalid-input',errors:[name+' должен быть конечным числом от '+min+' до '+max+' м.'],expanded:0};
  }
 }
 const baseFootprint=options.params.footprintUncertainty??0;
 const expandedFootprint=baseFootprint+vehicleFootprintUncertainty;
 if(expandedFootprint>1){
  return {ok:false,reason:'invalid-input',errors:['Суммарное расширение контура автопоезда не должно превышать 1 м на каждую внешнюю грань.'],expanded:0};
 }
 const gateGeometry=options.gateGeometry??null;
 const nominalizedObstacles=options.obstacles.map(obstacle=>{
  if(!Array.isArray(obstacle?.nominalPolygon)||!Array.isArray(obstacle?.polygon))return obstacle;
  return {
   ...obstacle,
   polygon:obstacle.nominalPolygon.map(point=>({x:point.x,y:point.y}))
  };
 });
 const perObstaclePoseEnvelopeCount=options.obstacles.filter(obstacle=>{
  if(!Array.isArray(obstacle?.nominalPolygon)||!Array.isArray(obstacle?.polygon))return false;
  if(obstacle.nominalPolygon.length!==obstacle.polygon.length)return true;
  return obstacle.nominalPolygon.some((point,index)=>
   Math.hypot(point.x-obstacle.polygon[index].x,point.y-obstacle.polygon[index].y)>1e-9
  );
 }).length;
 let obstaclesForNominal=nominalizedObstacles;
 let obstaclesForEnvelope=options.obstacles;
 let gateBoundsActive=false;
 let gateGeometryUncertainty=null;
 if(gateGeometry!==null){
  if(!gateGeometry||typeof gateGeometry!=='object'||Array.isArray(gateGeometry)){
   return {ok:false,reason:'invalid-input',errors:['gateGeometry должен быть объектом геометрии ворот.'],expanded:0};
  }
  try{
   const nominalGatePosts=createGateObstaclesInternal({
    ...gateGeometry,widthUncertainty:0,postWidthUncertainty:0,depthUncertainty:0,
    positionUncertainty:0,headingUncertaintyDeg:0
   },true);
   const boundedGatePosts=createGateObstacles(gateGeometry);
   const nominalStaticObstacles=nominalizedObstacles.filter(obstacle=>obstacle?.kind!=='gate-jamb');
   const boundedStaticObstacles=options.obstacles.filter(obstacle=>obstacle?.kind!=='gate-jamb');
   obstaclesForNominal=[...nominalStaticObstacles,...nominalGatePosts];
   obstaclesForEnvelope=[...boundedStaticObstacles,...boundedGatePosts];
   const widthUncertainty=gateGeometry.widthUncertainty??0;
   const postWidthUncertainty=gateGeometry.postWidthUncertainty??0;
   const depthUncertainty=gateGeometry.depthUncertainty??0;
   const positionUncertainty=gateGeometry.positionUncertainty??0;
   const headingUncertaintyDeg=gateGeometry.headingUncertaintyDeg??0;
   gateBoundsActive=widthUncertainty>0||postWidthUncertainty>0||depthUncertainty>0||
    positionUncertainty>0||headingUncertaintyDeg>0;
   gateGeometryUncertainty={
    enabled:true,
    nominalClearWidth:gateGeometry.clearWidth,
    conservativeClearWidth:gateGeometry.clearWidth-widthUncertainty,
    widthUncertainty,
    nominalPostWidth:gateGeometry.postWidth,
    conservativePostWidth:gateGeometry.postWidth+postWidthUncertainty,
    postWidthUncertainty,
    nominalDepth:gateGeometry.depth,
    conservativeDepth:gateGeometry.depth+depthUncertainty,
    depthUncertainty,
    positionUncertaintyPerAxis:positionUncertainty,
    headingUncertaintyDeg,
    model:'joint bounded envelope: inward opening-width reduction, outward jamb thickness/depth expansion, and radial per-jamb expansion for simultaneous centre X/Y and heading error'
   };
  }catch(error){
   return {ok:false,reason:'invalid-input',errors:[error&&error.message?error.message:'Некорректная геометрия ворот.'],expanded:0};
  }
 }
 const obstacleExpansionPerSide=obstaclePositionUncertainty+obstacleSizeUncertainty/2;
 const expandedObstacles=obstaclesForEnvelope.map(obstacle=>{
  if(Array.isArray(obstacle.polygon)){
   // A radial offset of sqrt(2) times the per-axis bound contains every
   // simultaneous X/Y translation within the configured rectangular error box.
   return {
    ...obstacle,
    polygon:inflateConvexPolygon(obstacle.polygon,Math.SQRT2*obstacleExpansionPerSide)
   };
  }
  return {
   ...obstacle,
   w:obstacle.w+2*obstacleExpansionPerSide,
   h:obstacle.h+2*obstacleExpansionPerSide
  };
 });
 const hasGeometryBounds=obstaclePositionUncertainty>0||
  obstacleSizeUncertainty>0||vehicleFootprintUncertainty>0||
  perObstaclePoseEnvelopeCount>0||gateBoundsActive;
 const baseOptions={...options,obstacles:obstaclesForNominal};
 delete baseOptions.obstaclePositionUncertainty;
 delete baseOptions.obstacleSizeUncertainty;
 delete baseOptions.vehicleFootprintUncertainty;
 delete baseOptions.gateGeometry;
 delete baseOptions.includeTrailerAxleClearanceSample;
 const originalProgress=options.onProgress;
 const perCandidateMaxExpansions=options.alternativeMaxExpansions??options.maxExpansions??24000;
 const innerScenarioCount=(options.measurementUncertainty??0)>0?2:1;
 const totalBudget=perCandidateMaxExpansions*5*innerScenarioCount*(hasGeometryBounds?2:1);
 function runScenario(geometryScenario,scenarioOptions,expandedOffset){
  return planAlternativesWithReserve({
   ...scenarioOptions,
   onProgress:typeof originalProgress==='function'?progress=>{
    try{
     originalProgress({
      ...progress,geometryScenario,
      expanded:expandedOffset+progress.expanded,
      maxExpansions:totalBudget
     });
    }catch(_){}
   }:undefined
  });
 }
 const nominal=runScenario('nominal-geometry',baseOptions,0);
 const geometryBounds={
  obstaclePositionUncertainty,obstacleSizeUncertainty,
  vehicleFootprintUncertainty,obstacleExpansionPerSide,
  footprintExpansionPerEdge:vehicleFootprintUncertainty,
  gateGeometryUncertainty,
  perObstaclePoseEnvelopeCount,
  obstacleModel:'camera obstacles with nominalPolygon use that contour in the nominal scenario and polygon in the bounded scenario; global bounds are added only to the bounded contour; axis-aligned rectangles expand per axis and convex polygons receive a conservative radial offset',
  vehicleModel:'all three rectangular body contours expanded outward on every edge',
  kinematicParameterUncertaintyIncluded:false
 };
 if(!nominal.ok){
  return {
   ...nominal,
   geometrySensitivity:{
    ...geometryBounds,
    status:nominal.reason==='ambiguous-start'?'nominal-ambiguous':
     nominal.reason==='search-incomplete'?'nominal-search-incomplete':'nominal-unavailable',
    envelopeEvaluated:false
   }
  };
 }
 if(!hasGeometryBounds){
  const assessedNominal=options.includeTrailerAxleClearanceSample===true?
   attachTrailerAxleClearanceSample(nominal,options.obstacles,options.params):nominal;
  return {
   ...assessedNominal,
   geometrySensitivity:{...geometryBounds,status:'zero-geometry-bounds'}
  };
 }
 const expandedParams={...options.params,footprintUncertainty:expandedFootprint};
 const parameterErrors=rootPhysics.validateVehicleParams(expandedParams);
 if(parameterErrors.length){
  return {ok:false,reason:'invalid-input',errors:parameterErrors,expanded:nominal.expanded||0};
 }
 const expandedOptions={
  ...baseOptions,
  params:expandedParams,
  obstacles:expandedObstacles
 };
 const robust=runScenario('expanded-geometry-envelope',expandedOptions,nominal.expanded||0);
 const totalExpanded=(nominal.expanded||0)+(robust.expanded||0);
 if(!robust.ok&&robust.reason==='search-incomplete'){
  return {
   ok:false,reason:'geometry-search-incomplete',expanded:totalExpanded,
   candidatesFound:robust.candidatesFound??0,
   nominalCandidateSummaries:nominal.candidateSummaries||[],
   envelopeCandidateSummaries:robust.candidateSummaries||[],
   incompleteActions:robust.incompleteActions||[],
   envelopeFailure:{reason:robust.reason,failures:robust.failures||[]},
   geometrySensitivity:{
    ...geometryBounds,status:'envelope-search-incomplete',
    nominalStatus:nominal.status,envelopeStatus:robust.reason,
    incompleteActions:robust.incompleteActions||[]
   }
  };
 }
 if(!robust.ok){
  if(robust.reason==='uncertainty-sensitive-start'){
   return {
    ok:false,reason:'geometry-sensitive-start',expanded:totalExpanded,
    nominalCandidateSummaries:nominal.candidateSummaries||[],
    envelopeCandidateSummaries:robust.reserveCandidateSummaries||robust.candidateSummaries||[],
    geometrySensitivity:{
     ...geometryBounds,status:'start-action-changed-under-clearance-reserve',
     nominalStatus:nominal.status,envelopeStatus:robust.reason,
     comparison:robust.sensitivity?.comparison||null,
     clearanceSensitivity:robust.sensitivity||null
    }
   };
  }
  return {
   ok:false,reason:'geometry-envelope-no-route',expanded:totalExpanded,
   nominalCandidateSummaries:nominal.candidateSummaries||[],
   envelopeFailure:{reason:robust.reason,failures:robust.failures||[]},
   requiredClearance:robust.requiredClearance??null,
   geometrySensitivity:{
    ...geometryBounds,status:robust.reason==='ambiguous-start'?'ambiguous-under-envelope':'no-route-under-envelope',
    nominalStatus:nominal.status,envelopeStatus:robust.reason,
    comparison:robust.sensitivity?.comparison||null,
    clearanceSensitivity:robust.sensitivity||null
   }
  };
 }
 const comparison=compareRecommendationSensitivity(nominal,robust,options);
 if(comparison.status!=='stable'){
  return {
   ok:false,reason:'geometry-sensitive-start',expanded:totalExpanded,
   nominalCandidateSummaries:nominal.candidateSummaries||[],
   envelopeCandidateSummaries:robust.candidateSummaries||[],
   geometrySensitivity:{
    ...geometryBounds,status:'start-action-changed',
    nominalStatus:nominal.status,envelopeStatus:robust.status,comparison
   }
  };
 }
 const assessedRobust=options.includeTrailerAxleClearanceSample===true?
  attachTrailerAxleClearanceSample(robust,expandedObstacles,expandedParams):robust;
 return {
  ...assessedRobust,expanded:totalExpanded,
  geometrySensitivity:{
   ...geometryBounds,status:'stable-within-bounded-envelope',
   nominalStatus:nominal.status,envelopeStatus:robust.status,
   nominalCandidatesFound:nominal.candidatesFound,
   envelopeCandidatesFound:robust.candidatesFound,
   candidateCoverageChanged:nominal.candidatesFound!==robust.candidatesFound,
   comparison
  }
 };
}


function parameterEndpointVectors(count){
 if(!Number.isInteger(count)||count<0||count>31){
  throw new Error('Число активных параметров должно быть целым числом от 0 до 31.');
 }
 if(count<=3){
  return Array.from({length:1<<count},(_,mask)=>
   Array.from({length:count},(_,index)=>(mask>>index)&1)
  );
 }
 // Distinct non-zero vectors over GF(2)^k are pairwise independent.
 // Use 8, 16, or 32 orthogonal rows for 4–7, 8–15, or 16–31 dimensions.
 const width=count<=7?3:count<=15?4:5;
 const rowCount=1<<width;
 const columnMasks=Array.from({length:rowCount-1},(_,index)=>index+1).slice(0,count);
 const rows=[];
 const parity=value=>{
  let result=0;
  for(let n=value;n;n>>=1)result^=n&1;
  return result;
 };
 for(let row=0;row<rowCount;row++){
  rows.push(columnMasks.map(mask=>parity(row&mask)));
 }
 // Add a joint all-high endpoint in addition to pairwise coverage.
 const allHigh=Array(count).fill(1);
 if(!rows.some(row=>row.every((value,index)=>value===allHigh[index])))rows.push(allHigh);
 return rows;
}

function selectedCandidateAxleScrubSample(result){
 const action=recommendationAction(result);
 let candidate=null;
 if(Array.isArray(result?.candidateSummaries)){
  if(Number.isInteger(result.selectedCandidate))candidate=result.candidateSummaries[result.selectedCandidate]||null;
  if(!candidate&&action){
   candidate=result.candidateSummaries.find(item=>
    item.initialGear===action.initialGear&&
    (item.steeringWheelDirection??item.firstTurn??null)===action.firstTurn&&
    (item.firstTurnGear??null)===action.firstTurnGear&&
    (item.tractorYawDirection??null)===action.tractorYawDirection
   )||null;
  }
 }
 const exposure=candidate?.axleScrubExposure;
 const values=exposure?.cumulativeAbsoluteLateralTravelByAxle;
 if(exposure?.status!=='complete'||!Array.isArray(values)||values.length!==3||
    !values.every(value=>Number.isFinite(value)&&value>=0)){
  return {status:exposure?.status||'missing',values:null,action};
 }
 return {status:'complete',values:values.slice(),action};
}

function summarizeAxleScrubParameterSamples(samples,options={}){
 const valid=samples.filter(sample=>
  sample.actionStableWithNominal!==false&&sample.status==='complete'&&
  Array.isArray(sample.values)&&sample.values.length===3&&
  sample.values.every(value=>Number.isFinite(value)&&value>=0)
 );
 const perAxle=[0,1,2].map(index=>{
  const values=valid.map(sample=>sample.values[index]);
  if(!values.length)return {axleIndex:index+1,status:'not-assessed'};
  const nominal=samples.find(sample=>sample.kind==='nominal'&&sample.status==='complete');
  return {
   axleIndex:index+1,
   status:'sampled',
   nominal:Number.isFinite(nominal?.values?.[index])?nominal.values[index]:null,
   minimum:Math.min(...values),
   maximum:Math.max(...values),
   span:Math.max(...values)-Math.min(...values)
  };
 });
 const expectedSampleCount=options.expectedSampleCount??samples.length;
 const allSamplesComparable=samples.length===expectedSampleCount&&valid.length===samples.length;
 return {
  status:valid.length===0?'not-assessed':allSamplesComparable?'sampled-envelope-complete':'partial',
  model:'reoptimized-selected-candidate-per-scenario',
  coverage:options.coverage??'none',
  sampleCount:samples.length,
  expectedSampleCount,
  comparableSampleCount:valid.length,
  missingOrNonComparableSampleCount:samples.length-valid.length,
  perAxle,
  includedInCandidateCost:false,
  note:'Диапазон получен только по конечным повторно оптимизированным сценариям с тем же первым действием. Последующие участки маршрута могут различаться; это не непрерывная граница и не полный анализ неопределённости.'
 };
}


function selectedCandidateMirrorClearanceSample(result){
 const trajectory=result?.trajectoryClearance;
 if(!trajectory)return {status:'not-assessed',bySide:null};
 const status=trajectory.mirrorClearanceStatus;
 if(status==='not-configured'||status==='no-obstacles'){
  return {status,bySide:null};
 }
 if(status!=='computed'||!Array.isArray(trajectory.mirrorClearances)){
  return {status:'incomplete',bySide:null};
 }
 const bySide={};
 for(const sideKey of ['left','right']){
  const item=trajectory.mirrorClearances.find(candidate=>candidate.sideKey===sideKey);
  const combinedLower=item?.minimumClearanceLowerBound;
  const combinedSample=item?.minimumSampledClearance;
  const horizontalLower=item?.minimumHorizontalClearanceLowerBound;
  const horizontalSample=item?.minimumSampledHorizontalClearance;
  if(!item||item.status!=='computed'||
     !Number.isFinite(combinedLower)||!Number.isFinite(combinedSample)||
     !Number.isFinite(horizontalLower)||!Number.isFinite(horizontalSample)){
   return {status:'incomplete',bySide:null};
  }
  const combinedDetail=item.limitingClearanceDetail||item.minimumSampledClearanceDetail||{};
  const horizontalDetail=item.limitingDetail||item.minimumSampledDetail||{};
  bySide[sideKey]={
   minimumClearanceLowerBound:combinedLower,
   minimumSampledClearance:combinedSample,
   limitingObstacle3D:combinedDetail.distanceObstacleAtReference||combinedDetail.obstacle||null,
   verticalStatus3D:combinedDetail.verticalStatus||null,
   minimumHorizontalClearanceLowerBound:horizontalLower,
   minimumSampledHorizontalClearance:horizontalSample,
   limitingObstacleHorizontal:horizontalDetail.obstacleAtReference||horizontalDetail.obstacle||null,
   horizontalMotionStatus:item.horizontalMotionStatus||'not-assessed'
  };
 }
 return {status:'computed',bySide};
}

function summarizeMirrorClearanceParameterSamples(samples,options={}){
 const valid=samples.filter(sample=>
  sample.actionStableWithNominal!==false&&sample.status==='computed'&&
  sample.bySide&&['left','right'].every(sideKey=>{
   const side=sample.bySide[sideKey];
   return Number.isFinite(side?.minimumClearanceLowerBound)&&
    Number.isFinite(side?.minimumSampledClearance)&&
    Number.isFinite(side?.minimumHorizontalClearanceLowerBound)&&
    Number.isFinite(side?.minimumSampledHorizontalClearance);
  })
 );
 const perSide=['left','right'].map(sideKey=>{
  const combined=valid.map(sample=>sample.bySide[sideKey].minimumClearanceLowerBound);
  const horizontal=valid.map(sample=>sample.bySide[sideKey].minimumHorizontalClearanceLowerBound);
  if(!combined.length)return {
   sideKey,name:sideKey==='left'?'левое зеркало':'правое зеркало',status:'not-assessed'
  };
  const nominal=samples.find(sample=>sample.kind==='nominal'&&sample.status==='computed');
  const combinedMinimum=Math.min(...combined),combinedMaximum=Math.max(...combined);
  const horizontalMinimum=Math.min(...horizontal),horizontalMaximum=Math.max(...horizontal);
  const combinedLimiting=valid.reduce((best,sample)=>
   sample.bySide[sideKey].minimumClearanceLowerBound<
    best.bySide[sideKey].minimumClearanceLowerBound?sample:best,valid[0]);
  const horizontalLimiting=valid.reduce((best,sample)=>
   sample.bySide[sideKey].minimumHorizontalClearanceLowerBound<
    best.bySide[sideKey].minimumHorizontalClearanceLowerBound?sample:best,valid[0]);
  return {
   sideKey,name:sideKey==='left'?'левое зеркало':'правое зеркало',
   status:'sampled',
   nominal:Number.isFinite(nominal?.bySide?.[sideKey]?.minimumHorizontalClearanceLowerBound)?
    nominal.bySide[sideKey].minimumHorizontalClearanceLowerBound:null,
   minimum:horizontalMinimum,maximum:horizontalMaximum,span:horizontalMaximum-horizontalMinimum,
   finiteSampleCount:horizontal.length,
   horizontal:{
    nominal:Number.isFinite(nominal?.bySide?.[sideKey]?.minimumHorizontalClearanceLowerBound)?
     nominal.bySide[sideKey].minimumHorizontalClearanceLowerBound:null,
    minimum:horizontalMinimum,maximum:horizontalMaximum,span:horizontalMaximum-horizontalMinimum
   },
   combined3D:{
    nominal:Number.isFinite(nominal?.bySide?.[sideKey]?.minimumClearanceLowerBound)?
     nominal.bySide[sideKey].minimumClearanceLowerBound:null,
    minimum:combinedMinimum,maximum:combinedMaximum,span:combinedMaximum-combinedMinimum
   },
   limitingObstacle3D:combinedLimiting.bySide[sideKey].limitingObstacle3D,
   verticalStatus3D:combinedLimiting.bySide[sideKey].verticalStatus3D,
   limitingObstacleHorizontal:horizontalLimiting.bySide[sideKey].limitingObstacleHorizontal
  };
 });
 const expectedSampleCount=options.expectedSampleCount??samples.length;
 const notConfiguredScenarioCount=samples.filter(sample=>sample.status==='not-configured').length;
 const noObstacleScenarioCount=samples.filter(sample=>sample.status==='no-obstacles').length;
 const incompleteScenarioCount=samples.filter(sample=>
  sample.status==='incomplete'||sample.status==='not-assessed'
 ).length;
 const actionChangedScenarioCount=samples.filter(sample=>sample.actionStableWithNominal===false).length;
 const allSamplesComparable=samples.length===expectedSampleCount&&valid.length===samples.length;
 const status=valid.length===0?
  (samples.length>0&&samples.every(sample=>sample.status==='not-configured')?'not-configured':
   samples.length>0&&samples.every(sample=>sample.status==='no-obstacles')?'no-obstacles':'not-assessed'):
  allSamplesComparable?'sampled-envelope-complete':'partial';
 return {
  status,model:'selected-route-per-parameter-scenario',
  coverage:options.coverage??'none',
  sampleCount:samples.length,expectedSampleCount,
  comparableSampleCount:valid.length,
  notConfiguredScenarioCount,noObstacleScenarioCount,
  incompleteScenarioCount,actionChangedScenarioCount,
  perSide,separateMirrorPenaltyAdded:false,
  note:'Для каждого зеркала отдельно показаны конечные диапазоны комбинированной 3D-нижней границы и горизонтальной нижней границы. В сравнение входят только сценарии с тем же первым действием и полными результатами; отсутствующие данные не заменяются нулём. Это конечная выборка сценариев, не непрерывная граница неопределённости.'
 };
}


function selectedCandidateTrailerAxleClearanceSample(result){
 const sample=result?.parameterTrailerAxleClearanceSample;
 if(!sample||!Array.isArray(sample.perAxle)||sample.perAxle.length!==3){
  return {status:sample?.status||'not-assessed',perAxle:null,calibrationErrors:sample?.calibrationErrors||[]};
 }
 return {
  status:sample.status||'incomplete',
  perAxle:sample.perAxle.map(item=>({...item})),
  calibrationErrors:Array.isArray(sample.calibrationErrors)?sample.calibrationErrors.slice():[],
  verticalUnverifiedChecks:sample.verticalUnverifiedChecks??null,
  verticalEvaluatedChecks:sample.verticalEvaluatedChecks??null,
  roadSurfaceStatus:sample.roadSurfaceStatus||'not-assessed'
 };
}

function summarizeTrailerAxleClearanceParameterSamples(samples,options={}){
 const expectedSampleCount=options.expectedSampleCount??samples.length;
 const perAxle=[1,2,3].map(axleIndex=>{
  const index=axleIndex-1;
  const valid=samples.filter(sample=>{
   const axle=sample.perAxle?.[index];
   return sample.actionStableWithNominal!==false&&axle?.status==='computed'&&
    Number.isFinite(axle.minimumClearanceLowerBound)&&
    Number.isFinite(axle.leftMinimumClearanceLowerBound)&&
    Number.isFinite(axle.rightMinimumClearanceLowerBound);
  });
  if(!valid.length){
   return {
    axleIndex,status:'not-assessed',sampleCount:0,expectedSampleCount,
    reason:samples.some(sample=>sample.perAxle?.[index]?.status==='conditional-on-nominal-axle-position')?
     'conditional-on-nominal-axle-position':
     samples.some(sample=>sample.perAxle?.[index]?.status==='no-obstacles')?'no-obstacles':'incomplete-or-missing'
   };
  }
  const values=valid.map(sample=>sample.perAxle[index].minimumClearanceLowerBound);
  const left=valid.map(sample=>sample.perAxle[index].leftMinimumClearanceLowerBound);
  const right=valid.map(sample=>sample.perAxle[index].rightMinimumClearanceLowerBound);
  const nominal=samples.find(sample=>sample.kind==='nominal')?.perAxle?.[index];
  const axleSpacingUncertaintySources=[...new Set(valid.map(sample=>
   sample.perAxle[index].axleSpacingUncertaintySource||'missing'
  ))];
  const commonSpacingFallbackScenarioCount=valid.filter(sample=>
   sample.perAxle[index].axleSpacingUncertaintySource==='common-fallback'
  ).length;
  const limiting=valid.reduce((best,sample)=>
   sample.perAxle[index].minimumClearanceLowerBound<
    best.perAxle[index].minimumClearanceLowerBound?sample:best,valid[0]);
  const min=Math.min(...values),max=Math.max(...values);
  const leftMin=Math.min(...left),leftMax=Math.max(...left);
  const rightMin=Math.min(...right),rightMax=Math.max(...right);
  return {
   axleIndex,status:valid.length===expectedSampleCount?'sampled':'partial',
   nominal:Number.isFinite(nominal?.minimumClearanceLowerBound)?nominal.minimumClearanceLowerBound:null,
   minimum:min,maximum:max,span:max-min,
   left:{minimum:leftMin,maximum:leftMax,span:leftMax-leftMin},
   right:{minimum:rightMin,maximum:rightMax,span:rightMax-rightMin},
   sampleCount:valid.length,expectedSampleCount,
   axleSpacingUncertaintySources,commonSpacingFallbackScenarioCount,
   limitingWheelName:limiting.perAxle[index].limitingWheelName||null,
   limitingObstacle:limiting.perAxle[index].limitingObstacle||null
  };
 });
 const fullyComparableSampleCount=samples.filter(sample=>
  sample.actionStableWithNominal!==false&&Array.isArray(sample.perAxle)&&
  sample.perAxle.length===3&&sample.perAxle.every(axle=>axle.status==='computed'&&
   Number.isFinite(axle.minimumClearanceLowerBound)&&
   Number.isFinite(axle.leftMinimumClearanceLowerBound)&&
   Number.isFinite(axle.rightMinimumClearanceLowerBound))
 ).length;
 const noObstacleScenarioCount=samples.filter(sample=>sample.status==='no-obstacles').length;
 const incompleteScenarioCount=samples.filter(sample=>sample.status==='incomplete').length;
 const conditionalScenarioCount=samples.filter(sample=>sample.status==='conditional').length;
 const actionChangedScenarioCount=samples.filter(sample=>sample.actionStableWithNominal===false).length;
 const verticalUnverifiedScenarioCount=samples.filter(sample=>Number.isFinite(sample.verticalUnverifiedChecks)&&sample.verticalUnverifiedChecks>0).length;
 const verticalUnverifiedCheckCount=samples.reduce((sum,sample)=>sum+(Number.isFinite(sample.verticalUnverifiedChecks)?sample.verticalUnverifiedChecks:0),0);
 const anyAxleAssessed=perAxle.some(axle=>axle.status==='sampled'||axle.status==='partial');
 const allAxlesComplete=perAxle.every(axle=>axle.status==='sampled')&&
  samples.length===expectedSampleCount&&fullyComparableSampleCount===expectedSampleCount;
 const status=allAxlesComplete?'sampled-envelope-complete':
  anyAxleAssessed?'partial':
  samples.length>0&&samples.every(sample=>sample.status==='no-obstacles')?'no-obstacles':'not-assessed';
 return {
  status,model:'selected-route-per-parameter-scenario',
  coverage:options.coverage??'none',
  sampleCount:samples.length,expectedSampleCount,
  fullyComparableSampleCount,
  missingOrNonComparableSampleCount:Math.max(0,expectedSampleCount-fullyComparableSampleCount),
  noObstacleScenarioCount,incompleteScenarioCount,conditionalScenarioCount,actionChangedScenarioCount,
  verticalUnverifiedScenarioCount,verticalUnverifiedCheckCount,
  roadSurfaceStatuses:[...new Set(samples.map(sample=>sample.roadSurfaceStatus||'not-assessed'))],
  perAxle,includedInCandidateCost:false,
  note:'Диапазоны нижних оценок для каждой оси и каждой стороны рассчитаны по конечным повторно оптимизированным сценариям с тем же первым действием. Неполные колейные/шинные калибровки и условные положения крайних осей не включаются в числовые диапазоны; последующие участки маршрутов могут различаться, поэтому это не непрерывная граница неопределённости.'
 };
}

function planAlternativesWithVehicleParameterBounds(options={}){
 const inputErrors=validatePlanOptions(options);
 if(inputErrors.length)return {ok:false,reason:'invalid-input',errors:inputErrors,expanded:0};
 const suppliedBounds=options.vehicleParameterBounds??{};
 if(!suppliedBounds||typeof suppliedBounds!=='object'||Array.isArray(suppliedBounds)){
  return {ok:false,reason:'invalid-input',errors:['vehicleParameterBounds должен быть объектом диапазонов параметров.'],expanded:0};
 }
 const allowedBounds={
  wheelbase:[1,15],
  hitchOffset:[0,5],
  kingpinAxles:[0.5,30],
  trailerKingpinToFront:[0.2,5],
  trailerLength:[4,30],
  trailerWidth:[1.5,5],
  trailerAxleSpacing:[0.3,5],
  trailerAxleSpacing12:[0.3,5],
  trailerAxleSpacing23:[0.3,5],
  tractorSteeringTrack:[1,3.5],
  tractorFrontTrack:[1,3.5],
  tractorRearTrack:[1,3.5],
  trailerTrack:[1,4.5],
  trailerAxle1Track:[1,4.5],
  trailerAxle2Track:[1,4.5],
  trailerAxle3Track:[1,4.5],
  tractorRearTireGroupWidth:[0,1.5],
  trailerTireGroupWidth:[0,1.5],
  trailerAxle1TireGroupWidth:[0,1.5],
  trailerAxle2TireGroupWidth:[0,1.5],
  trailerAxle3TireGroupWidth:[0,1.5],
  tractorRearTireCenterSpacing:[0,1.5],
  trailerAxle1TireCenterSpacing:[0,1.5],
  trailerAxle2TireCenterSpacing:[0,1.5],
  trailerAxle3TireCenterSpacing:[0,1.5],
  tireLength:[0.2,1.5],
  tireWidth:[0.1,0.8],
  tractorFrontOverhang:[1,10],
  tractorRearOverhang:[0.2,5],
  tractorBodyWidth:[1.8,3.2],
  cabOffset:[0,6],
  cabFront:[0.5,3.5],
  cabRear:[0.3,2.5],
  cabWidth:[1.8,2.55],
  mirrorOutboard:[0,1],
  mirrorLongitudinal:[-2,8],
  mirrorLength:[0.2,2]
 };
 const unknownKeys=Object.keys(suppliedBounds).filter(key=>!Object.prototype.hasOwnProperty.call(allowedBounds,key));
 if(unknownKeys.length){
  return {ok:false,reason:'invalid-input',errors:['Неизвестные параметры неопределённости: '+unknownKeys.join(', ')+'.'],expanded:0};
 }
 const baseParams={...options.params};
 const activeDimensions=[];
 const boundsSummary={};
 for(const key of Object.keys(allowedBounds)){
  if(!Object.prototype.hasOwnProperty.call(suppliedBounds,key))continue;
  const bound=suppliedBounds[key],limits=allowedBounds[key],nominal=baseParams[key];
  if(!bound||typeof bound!=='object'||!Number.isFinite(bound.min)||!Number.isFinite(bound.max)||
     bound.min>bound.max||bound.min>nominal||bound.max<nominal||
     bound.min<limits[0]||bound.max>limits[1]){
   return {ok:false,reason:'invalid-input',errors:[key+': диапазон должен быть конечным, содержать номинальное значение и оставаться в пределах '+limits[0]+'–'+limits[1]+'.'],expanded:0};
  }
  boundsSummary[key]={min:bound.min,max:bound.max,nominal};
  if(bound.max-bound.min>1e-12)activeDimensions.push({key,min:bound.min,max:bound.max,nominal});
 }
 const baseOptions={...options};
 delete baseOptions.vehicleParameterBounds;
 const perCandidateMaxExpansions=options.alternativeMaxExpansions??options.maxExpansions??24000;
 if(!Number.isInteger(perCandidateMaxExpansions)||perCandidateMaxExpansions<1||perCandidateMaxExpansions>500000){
  return {ok:false,reason:'invalid-input',errors:['Лимит расширений каждого альтернативного поиска должен быть целым числом от 1 до 500000.'],expanded:0};
 }
 const reserveScenarioCount=(options.measurementUncertainty??0)>0?2:1;
 const hasGeometryBounds=(options.obstaclePositionUncertainty??0)>0||
  (options.obstacleSizeUncertainty??0)>0||
  (options.vehicleFootprintUncertainty??0)>0;
 const gateBounds=options.gateGeometry;
 const hasGateBounds=!!gateBounds&&[
  gateBounds.widthUncertainty??0,
  gateBounds.postWidthUncertainty??0,
  gateBounds.depthUncertainty??0,
  gateBounds.positionUncertainty??0,
  gateBounds.headingUncertaintyDeg??0
 ].some(value=>Number.isFinite(value)&&value>0);
 const hasPerObstaclePoseEnvelope=options.obstacles.some(obstacle=>{
  if(!Array.isArray(obstacle?.nominalPolygon)||!Array.isArray(obstacle?.polygon))return false;
  if(obstacle.nominalPolygon.length!==obstacle.polygon.length)return true;
  return obstacle.nominalPolygon.some((point,index)=>
   Math.hypot(point.x-obstacle.polygon[index].x,point.y-obstacle.polygon[index].y)>1e-9
  );
 });
 // Keep the outer progress budget in sync with the nested geometry planner:
 // gate post/depth bounds and per-obstacle pose envelopes each add a second search.
 const geometryScenarioCount=hasGeometryBounds||hasGateBounds||hasPerObstaclePoseEnvelope?2:1;
 if(activeDimensions.length>31){
  return {ok:false,reason:'invalid-input',errors:['Поддерживается не более 31 активного параметра неопределённости.'],expanded:0};
 }
 const endpointRows=parameterEndpointVectors(activeDimensions.length);
 const endpointScenarios=endpointRows.map((row,index)=>{
  const parameterValues={},endpointSides={},failedParameters=[];
  for(let dimensionIndex=0;dimensionIndex<activeDimensions.length;dimensionIndex++){
   const dimension=activeDimensions[dimensionIndex];
   const side=row[dimensionIndex]?'max':'min';
   const value=side==='max'?dimension.max:dimension.min;
   parameterValues[dimension.key]=value;
   endpointSides[dimension.key]=side;
   failedParameters.push({key:dimension.key,side,value});
  }
  return {
   name:'совместная комбинация '+String(index+1).padStart(2,'0')+'/'+endpointRows.length,
   kind:'endpoint-combination',parameterValues,endpointSides,failedParameters
  };
 });
 // Endpoint-only checks can miss an interior change in the planner's discrete
 // candidate ranking. Check the midpoint of each interval independently too.
 // The nominal scenario already covers a midpoint that equals the nominal value.
 const midpointScenarios=activeDimensions.flatMap(dimension=>{
  const value=(dimension.min+dimension.max)/2;
  if(Math.abs(value-dimension.nominal)<=1e-12)return [];
  return [{
   name:'середина диапазона '+dimension.key,
   kind:'one-factor-midpoint',
   parameterValues:{[dimension.key]:value},
   endpointSides:{[dimension.key]:'midpoint'},
   failedParameters:[{key:dimension.key,side:'midpoint',value}]
  }];
 });
 const scenarios=[...endpointScenarios,...midpointScenarios];
 const totalScenarioCount=scenarios.length+1;
 const totalBudget=perCandidateMaxExpansions*5*reserveScenarioCount*geometryScenarioCount*totalScenarioCount;
 let expandedOffset=0;
 function runScenario(name,params,index){
  const scenarioOptions={...baseOptions,params,alternativeMaxExpansions:perCandidateMaxExpansions,
   includeTrailerAxleClearanceSample:activeDimensions.length>0};
  if(typeof options.onProgress==='function'){
   scenarioOptions.onProgress=progress=>{
    try{
     options.onProgress({
      ...progress,
      parameterScenario:name,
      parameterScenarioIndex:index,
      parameterScenarioCount:totalScenarioCount,
      expanded:expandedOffset+(progress.expanded||0),
      maxExpansions:totalBudget
     });
    }catch(_){}
   };
  }
  const result=planAlternativesWithGeometryUncertainty(scenarioOptions);
  expandedOffset+=result.expanded||0;
  return result;
 }
 const nominal=runScenario('номинальные размеры',baseParams,1);
 if(!activeDimensions.length){
  return {
   ...nominal,expanded:expandedOffset,
   parameterSensitivity:{
    status:'not-varied',coverage:'none',interiorCoverage:'none',
    suppliedBounds:boundsSummary,testedScenarioCount:0,midpointScenarioCount:0,
    testedMidpointScenarioCount:0,activeParameterCount:0,
    kinematicParameterUncertaintyIncluded:false,
    allParameterCombinationsEvaluated:false,pairwiseEndpointCoverage:false,
    note:'Все заданные диапазоны имеют нулевую ширину или не заданы; неопределённость размеров автопоезда не проверялась.'
   }
  };
 }
 const coverage=activeDimensions.length<=3?
  'full-endpoint-combinations':'pairwise-endpoint-covering-array';
 const allParameterCombinationsEvaluated=activeDimensions.length<=3;
 const pairwiseEndpointCoverage=activeDimensions.length>=2;
 const interiorCoverage='one-factor-midpoints';
 const coverageNote=(allParameterCombinationsEvaluated?
  'Проверены все сочетания нижних и верхних границ активных параметров.':
  (activeDimensions.length<=7?
   'Для 4–7 активных параметров применён 8-строчный парный covering array на GF(2)^3 плюс совместный верхний угол; каждая пара проверена во всех четырёх сочетаниях min/max.':
   (activeDimensions.length<=15?
    'Для 8–15 активных параметров применён 16-строчный парный covering array на GF(2)^4 плюс совместный верхний угол; каждая пара проверена во всех четырёх сочетаниях min/max.':
    'Для 16–31 активного параметра применён 32-строчный парный covering array на GF(2)^5 плюс совместный верхний угол; каждая пара проверена во всех четырёх сочетаниях min/max.'))+
   ' Полные многопараметрические комбинации не перебирались.')+
  ' Дополнительно проверяется середина каждого активного диапазона по одному параметру за раз; совместные промежуточные отклонения и непрерывный интервал не проверяются.';
 const testedMidpoints=()=>completed.filter(item=>item.kind==='one-factor-midpoint').length;
 if(!nominal.ok){
  return {
   ...nominal,expanded:expandedOffset,
   parameterSensitivity:{
    status:'nominal-unavailable',coverage,interiorCoverage,
    suppliedBounds:boundsSummary,activeParameterCount:activeDimensions.length,
    scenarioCount:scenarios.length,testedScenarioCount:0,
    midpointScenarioCount:midpointScenarios.length,testedMidpointScenarioCount:0,
    allParameterCombinationsEvaluated,pairwiseEndpointCoverage,
    nominalReason:nominal.reason,note:coverageNote
   }
  };
 }
 const nominalAction=recommendationAction(nominal);
 const nominalScrubSample=selectedCandidateAxleScrubSample(nominal);
 const nominalMirrorSample=selectedCandidateMirrorClearanceSample(nominal);
 const nominalTrailerAxleSample=selectedCandidateTrailerAxleClearanceSample(nominal);
 const completed=[];
 const mirrorSensitivity=()=>summarizeMirrorClearanceParameterSamples([
  {kind:'nominal',...nominalMirrorSample,actionStableWithNominal:true},
  ...completed.map(item=>({
   kind:item.kind,status:item.mirrorClearanceStatus,bySide:item.mirrorClearanceBySide,
   actionStableWithNominal:item.status==='stable'
  }))
 ],{coverage,expectedSampleCount:totalScenarioCount});
 const trailerAxleClearanceSensitivity=()=>summarizeTrailerAxleClearanceParameterSamples([
  {kind:'nominal',...nominalTrailerAxleSample,actionStableWithNominal:true},
  ...completed.map(item=>({
   kind:item.kind,status:item.trailerAxleClearanceStatus,perAxle:item.trailerAxleClearanceByAxle,
   verticalUnverifiedChecks:item.trailerAxleVerticalUnverifiedChecks,
   verticalEvaluatedChecks:item.trailerAxleVerticalEvaluatedChecks,
   roadSurfaceStatus:item.trailerAxleRoadSurfaceStatus,
   actionStableWithNominal:item.status==='stable'
  }))
 ],{coverage,expectedSampleCount:totalScenarioCount});
 for(let index=0;index<scenarios.length;index++){
  const scenario=scenarios[index];
  const scenarioParams={...baseParams,...scenario.parameterValues};
  const {name:scenarioName,kind:scenarioKind,parameterValues,endpointSides,failedParameters}=scenario;
  const geometryErrors=rootPhysics.validateVehicleParams(scenarioParams);
  if(geometryErrors.length){
   return {
    ok:false,reason:'parameter-scenario-unavailable',expanded:expandedOffset,candidatesFound:0,
    parameterSensitivity:{
     status:'joint-scenario-invalid',coverage,interiorCoverage,
     suppliedBounds:boundsSummary,activeParameterCount:activeDimensions.length,
     scenarioCount:scenarios.length,testedScenarioCount:completed.length,
     midpointScenarioCount:midpointScenarios.length,testedMidpointScenarioCount:testedMidpoints(),
     completedScenarios:completed,failedScenario:scenarioName,failedParameters,
     parameterValues,endpointSides,failureReason:'invalid-vehicle-geometry',
     mirrorClearanceSensitivity:mirrorSensitivity(),
     trailerAxleClearanceSensitivity:trailerAxleClearanceSensitivity(),
     validationErrors:geometryErrors,nominalAction,allParameterCombinationsEvaluated,
     pairwiseEndpointCoverage,note:coverageNote
    }
   };
  }
  const result=runScenario(scenarioName,scenarioParams,index+2);
  if(!result.ok){
   return {
    ok:false,reason:'parameter-scenario-unavailable',expanded:expandedOffset,
    candidatesFound:result.candidatesFound??0,
    parameterSensitivity:{
     status:'joint-scenario-unavailable',coverage,interiorCoverage,
     suppliedBounds:boundsSummary,activeParameterCount:activeDimensions.length,
     scenarioCount:scenarios.length,testedScenarioCount:completed.length,
     midpointScenarioCount:midpointScenarios.length,testedMidpointScenarioCount:testedMidpoints(),
     completedScenarios:completed,failedScenario:scenarioName,failedParameters,
     parameterValues,endpointSides,failureReason:result.reason,nominalAction,
     mirrorClearanceSensitivity:mirrorSensitivity(),
     trailerAxleClearanceSensitivity:trailerAxleClearanceSensitivity(),
     allParameterCombinationsEvaluated,pairwiseEndpointCoverage,note:coverageNote
    }
   };
  }
  const comparison=compareRecommendationSensitivity(nominal,result);
  const scrubSample=selectedCandidateAxleScrubSample(result);
  const mirrorSample=selectedCandidateMirrorClearanceSample(result);
  const trailerAxleSample=selectedCandidateTrailerAxleClearanceSample(result);
  const summary={
   name:scenarioName,kind:scenarioKind,parameterValues,endpointSides,
   status:comparison.status,changedFields:comparison.changedFields||[],
   recommendation:recommendationAction(result),
   candidatesFound:result.candidatesFound??0,
   geometryStatus:result.geometrySensitivity?.status??'not-reported',
   axleScrubExposureStatus:scrubSample.status,
   axleScrubExposureByAxle:scrubSample.values,
   mirrorClearanceStatus:mirrorSample.status,
   mirrorClearanceBySide:mirrorSample.bySide,
   trailerAxleClearanceStatus:trailerAxleSample.status,
   trailerAxleClearanceByAxle:trailerAxleSample.perAxle,
   trailerAxleVerticalUnverifiedChecks:trailerAxleSample.verticalUnverifiedChecks,
   trailerAxleVerticalEvaluatedChecks:trailerAxleSample.verticalEvaluatedChecks,
   trailerAxleRoadSurfaceStatus:trailerAxleSample.roadSurfaceStatus
  };
  completed.push(summary);
  if(comparison.status!=='stable'){
   return {
    ok:false,reason:'parameter-sensitive-start',expanded:expandedOffset,
    candidatesFound:result.candidatesFound??0,
    parameterSensitivity:{
     status:'start-action-changed',coverage,interiorCoverage,
     suppliedBounds:boundsSummary,activeParameterCount:activeDimensions.length,
     scenarioCount:scenarios.length,testedScenarioCount:completed.length,
     midpointScenarioCount:midpointScenarios.length,testedMidpointScenarioCount:testedMidpoints(),
     completedScenarios:completed,failedScenario:scenarioName,failedParameters,
     parameterValues,endpointSides,nominalAction,scenarioAction:recommendationAction(result),
     mirrorClearanceSensitivity:mirrorSensitivity(),
     trailerAxleClearanceSensitivity:trailerAxleClearanceSensitivity(),
     changedFields:comparison.changedFields||[],
     allParameterCombinationsEvaluated,pairwiseEndpointCoverage,note:coverageNote
    }
   };
  }
 }
 return {
  ...nominal,expanded:expandedOffset,
  parameterSensitivity:{
   status:allParameterCombinationsEvaluated?
    'stable-across-joint-endpoint-combinations':
    'stable-across-pairwise-endpoint-scenarios',
   coverage,interiorCoverage,suppliedBounds,
   activeParameterCount:activeDimensions.length,
   scenarioCount:scenarios.length,testedScenarioCount:completed.length,
   midpointScenarioCount:midpointScenarios.length,testedMidpointScenarioCount:testedMidpoints(),
   completedScenarios:completed,nominalAction,
   allParameterCombinationsEvaluated,pairwiseEndpointCoverage,
   kinematicParameterUncertaintyIncluded:true,
   axleScrubSensitivity:summarizeAxleScrubParameterSamples([
    {kind:'nominal',...nominalScrubSample,actionStableWithNominal:true},
    ...completed.map(item=>({
     kind:item.kind,
     status:item.axleScrubExposureStatus,
     values:item.axleScrubExposureByAxle,
     actionStableWithNominal:item.status==='stable'
    }))
   ],{coverage,expectedSampleCount:totalScenarioCount}),
   mirrorClearanceSensitivity:mirrorSensitivity(),
     trailerAxleClearanceSensitivity:trailerAxleClearanceSensitivity(),
   note:coverageNote
  }
 };
}


function analyzeInitialPoseUncertainty(states,obstacles,params,uncertainty,integrate,options={}){
 const base={
  ok:false,status:'not-assessed',model:'fixed-control-rk4-replay',
  scenarioCount:0,cornerScenarioCount:0,continuousBoundVerified:false,
  replanningIncluded:false,kinematicParameterUncertaintyIncluded:false,
  wheelClearanceEvaluated:false,note:'Проверка не выполнена.'
 };
 if(!uncertainty||typeof uncertainty!=='object'||Array.isArray(uncertainty)){
  return {...base,reason:'missing-bounds',missingBounds:['positionX','positionY','tractorHeadingDeg','trailerHeadingDeg']};
 }
 const definitions=[
  ['positionX',0.001,2,'м'],
  ['positionY',0.001,2,'м'],
  ['tractorHeadingDeg',0.001,45,'°'],
  ['trailerHeadingDeg',0.001,45,'°']
 ];
 const missingBounds=definitions.filter(([key])=>
  !Number.isFinite(uncertainty[key])||uncertainty[key]===0
 ).map(([key])=>key);
 if(missingBounds.length){
  return {
   ...base,reason:'missing-bounds',missingBounds,
   note:'Положительные границы исходной позы не заданы; ноль означает «не оценено», а не отсутствие ошибки.'
  };
 }
 const invalidBounds=definitions.filter(([key,min,max])=>
  !Number.isFinite(uncertainty[key])||uncertainty[key]<min||uncertainty[key]>max
 ).map(([key,min,max])=>({key,value:uncertainty[key],min,max}));
 if(invalidBounds.length){
  return {...base,status:'invalid-input',reason:'invalid-bounds',invalidBounds,
   note:'Каждая граница должна быть положительной и находиться в разрешённом диапазоне.'};
 }
 if(typeof integrate!=='function')return {...base,status:'invalid-input',reason:'missing-integrator'};
 if(!Array.isArray(states)||states.length<2||states.length>20000){
  return {...base,status:'invalid-route',reason:'invalid-route-length'};
 }
 const geometryErrors=rootPhysics&&typeof rootPhysics.validateVehicleParams==='function'?
  rootPhysics.validateVehicleParams(params):['Vehicle geometry validation is unavailable.'];
 if(geometryErrors.length){
  return {...base,status:'invalid-input',reason:'invalid-vehicle-geometry',errors:geometryErrors};
 }
 const obstacleErrors=validateObstacles(obstacles);
 if(obstacleErrors.length){
  return {...base,status:'invalid-input',reason:'invalid-obstacles',errors:obstacleErrors};
 }
 const referenceSpeed=options.referenceSpeed??0.7;
 const requiredClearance=options.minClearance??0.65;
 if(!Number.isFinite(referenceSpeed)||referenceSpeed<=0||referenceSpeed>5||
    !Number.isFinite(requiredClearance)||requiredClearance<0||requiredClearance>10){
  return {...base,status:'invalid-input',reason:'invalid-replay-options'};
 }
 const goal=options.goal??null;
 const positionTolerance=options.positionTolerance??0.9;
 const headingTolerance=options.headingTolerance??12*Math.PI/180;
 const maxTerminalArticulation=options.maxTerminalArticulation??12*Math.PI/180;
 if(goal&&(!Number.isFinite(goal.x)||!Number.isFinite(goal.y)||
    (goal.heading!==undefined&&goal.heading!==null&&!Number.isFinite(goal.heading)))){
  return {...base,status:'invalid-input',reason:'invalid-goal'};
 }
 if(!Number.isFinite(positionTolerance)||positionTolerance<=0||positionTolerance>10||
    !Number.isFinite(headingTolerance)||headingTolerance<0||headingTolerance>Math.PI||
    !Number.isFinite(maxTerminalArticulation)||maxTerminalArticulation<0||maxTerminalArticulation>Math.PI){
  return {...base,status:'invalid-input',reason:'invalid-goal-tolerances'};
 }
 const readState=(state,index)=>{
  if(!state||![state.x,state.y,state.psi,state.psiT].every(Number.isFinite)){
   throw new Error('Route state '+index+' has invalid pose coordinates.');
  }
  const gearKnown=state.gearKnown!==false&&(state.gear===1||state.gear===-1);
  const steerKnown=state.steerKnown!==false&&Number.isFinite(state.steer)&&Math.abs(state.steer)<Math.PI/2;
  if(index===0){
   if(state.gearKnown!==false&&state.gear!==undefined&&state.gear!==null&&!gearKnown){
    throw new Error('Initial route state has an invalid confirmed gear.');
   }
   if(state.steerKnown!==false&&state.steer!==undefined&&state.steer!==null&&!steerKnown){
    throw new Error('Initial route state has an invalid confirmed steering angle.');
   }
  }else{
   if(!gearKnown)throw new Error('Moving route state '+index+' has unknown or invalid gear.');
   if(!steerKnown)throw new Error('Moving route state '+index+' has unknown or invalid steering.');
  }
  const gear=gearKnown?state.gear:null;
  const steer=steerKnown?state.steer:null;
  const stepDistance=state.stepDistance;
  if(index===0){
   if(stepDistance!==0)throw new Error('Initial route state must declare stepDistance 0.');
  }else{
   if(!Number.isFinite(stepDistance)||stepDistance<=0)throw new Error('Route state '+index+' is missing a positive stepDistance.');
   const chord=Math.hypot(state.x-states[index-1].x,state.y-states[index-1].y);
   if(chord>stepDistance+1e-6)throw new Error('Route state '+index+' chord exceeds stepDistance.');
  }
  return {state,gear,steer,gearKnown,steerKnown,stepDistance};
 };
 let controls;
 try{controls=Array.from(states,readState);}
 catch(error){return {...base,status:'invalid-route',reason:'invalid-route-state',error:error.message};}
 const start=controls[0].state;
 const headingBounds=[
  uncertainty.positionX,
  uncertainty.positionY,
  uncertainty.tractorHeadingDeg*Math.PI/180,
  uncertainty.trailerHeadingDeg*Math.PI/180
 ];
 const scenarioDefinitions=[{name:'nominal',signs:[0,0,0,0]}];
 for(let mask=0;mask<16;mask++){
  scenarioDefinitions.push({
   name:'corner-'+String(mask+1).padStart(2,'0'),
   signs:[0,1,2,3].map(index=>(mask&(1<<index))?1:-1)
  });
 }
 const hasObstacles=Array.isArray(obstacles)&&obstacles.length>0;
 const scenarioResults=[];
 let minimumBodyClearanceLowerBound=Infinity,minimumWheelClearanceLowerBound=Infinity;
 let minimumClearanceLowerBound=Infinity,limitingScenario=null;
 let maximumArticulationDegrees=0,clearanceFailures=0,goalFailures=0;
 let wheelClearanceFailures=0,wheelClearanceIncompleteScenarios=0;
 let fixedControlAction=null,fixedControlActionStable=true;
 for(const scenario of scenarioDefinitions){
  const [sx,sy,spsi,spsiT]=scenario.signs;
  let q={
   ...start,
   x:start.x+sx*headingBounds[0],
   y:start.y+sy*headingBounds[1],
   psi:norm(start.psi+spsi*headingBounds[2]),
   psiT:norm(start.psiT+spsiT*headingBounds[3])
  };
  const initialControl=controls[0];
  const replayed=[{
   x:q.x,y:q.y,psi:q.psi,psiT:q.psiT,
   gear:initialControl.gear,steer:initialControl.steer,
   gearKnown:initialControl.gearKnown,steerKnown:initialControl.steerKnown,
   stepDistance:0
  }];
  try{
   for(let index=1;index<controls.length;index++){
    const control=controls[index];
    const next=integrate(q,control.gear*referenceSpeed,control.steer,
     control.stepDistance/referenceSpeed,params);
    if(!next||![next.x,next.y,next.psi,next.psiT].every(Number.isFinite)){
     throw new Error('Integrator returned an invalid pose at route state '+index+'.');
    }
    const chord=Math.hypot(next.x-q.x,next.y-q.y);
    if(chord>control.stepDistance+1e-6){
     throw new Error('Replayed chord exceeds the declared integration distance at state '+index+'.');
    }
    q={x:next.x,y:next.y,psi:norm(next.psi),psiT:norm(next.psiT)};
    replayed.push({...q,gear:control.gear,steer:control.steer,gearKnown:true,steerKnown:true,stepDistance:control.stepDistance});
   }
  }catch(error){
   return {
    ...base,status:'scenario-replay-failed',reason:'scenario-replay-failed',
    scenario:scenario.name,scenariosEvaluated:scenarioResults.length,
    scenarioResults,error:error&&error.message?error.message:String(error),
    note:'Одна из фиксированных управляющих последовательностей не смогла быть повторно интегрирована; результат не подтверждён.'
   };
  }
  let clearance,wheelClearance=null;
  try{
   clearance=analyzeTrajectoryClearance(replayed,obstacles,params);
   if(hasObstacles)wheelClearance=analyzeWheelTrajectoryClearance(replayed,obstacles,params,{requireMeasuredTrackBounds:options.requireMeasuredWheelTrackBounds===true});
  }catch(error){
   return {
    ...base,status:'clearance-analysis-failed',reason:'clearance-analysis-failed',
    scenario:scenario.name,scenariosEvaluated:scenarioResults.length,
    scenarioResults,error:error&&error.message?error.message:String(error)
   };
  }
  const bodyLowerBound=clearance.minimumClearanceLowerBound;
  const wheelLowerBound=wheelClearance?wheelClearance.minimumClearanceLowerBound:Infinity;
  if(Number.isNaN(bodyLowerBound)||Number.isNaN(wheelLowerBound)){
   return {...base,status:'clearance-analysis-failed',reason:'non-finite-clearance',scenario:scenario.name};
  }
  const wheelIncomplete=!!wheelClearance&&(
   wheelClearance.axleSpacingUncertaintyStatus!=='complete'||
   wheelClearance.segmentsWithoutIntermediateKinematicSamples>0
  );
  if(wheelIncomplete)wheelClearanceIncompleteScenarios++;
  const bodyPassed=bodyLowerBound>=requiredClearance-1e-9;
  const wheelPassed=!wheelIncomplete&&wheelLowerBound>=requiredClearance-1e-9;
  if(!bodyPassed||!wheelPassed)clearanceFailures++;
  if(wheelClearance&&(!wheelPassed))wheelClearanceFailures++;
  const combinedLowerBound=Math.min(bodyLowerBound,wheelLowerBound);
  minimumBodyClearanceLowerBound=Math.min(minimumBodyClearanceLowerBound,bodyLowerBound);
  minimumWheelClearanceLowerBound=Math.min(minimumWheelClearanceLowerBound,wheelLowerBound);
  const finalState=replayed[replayed.length-1];
  const terminalErrors=goal?goalErrors(finalState,goal):null;
  const reached=goal?goalReached(finalState,goal,{
   positionTolerance,headingTolerance,maxTerminalArticulation
  }):null;
  if(goal&&!reached)goalFailures++;
  const maxBeta=Math.max(...replayed.map(state=>Math.abs(norm(state.psi-state.psiT))*180/Math.PI));
  maximumArticulationDegrees=Math.max(maximumArticulationDegrees,maxBeta);
  const recommendation=recommendStart(replayed);
  const actionSignature=JSON.stringify([
   recommendation.initialGear,recommendation.firstTurn,
   recommendation.firstTurnGear,recommendation.tractorYawDirection
  ]);
  if(fixedControlAction===null)fixedControlAction=actionSignature;
  else if(fixedControlAction!==actionSignature)fixedControlActionStable=false;
  const summary={
   name:scenario.name,signs:scenario.signs,
   initialGearKnown:initialControl.gearKnown,
   initialSteeringKnown:initialControl.steerKnown,
   wheelInitialSteeringOrientationUnknown:wheelClearance?.initialSteeringOrientationUnknown??null,
   segmentsWithInitialGearSelection:wheelClearance?.segmentsWithInitialGearSelection??null,
   segmentsWithInitialSteeringSelection:wheelClearance?.segmentsWithInitialSteeringSelection??null,
   minimumBodyClearanceLowerBound:bodyLowerBound,
   minimumWheelClearanceLowerBound:wheelClearance?wheelLowerBound:null,
   minimumClearanceLowerBound:combinedLowerBound,
   limitingPart:combinedLowerBound===wheelLowerBound&&wheelClearance?
    (wheelClearance.limitingWheel?.name||'колесо'):clearance.limitingPart,
   bodyClearancePassed:bodyPassed,wheelClearancePassed:wheelPassed,
   wheelClearanceStatus:wheelClearance?
    (wheelIncomplete?'incomplete':'complete'):'skipped-no-obstacles',
   wheelSegmentsWithoutIntermediateKinematicSamples:wheelClearance?.segmentsWithoutIntermediateKinematicSamples??0,
   clearancePassed:bodyPassed&&wheelPassed,
   goalReached:reached,terminalErrors,
   maximumArticulationDegrees:maxBeta,replayedStates:replayed.length
  };
  scenarioResults.push(summary);
  if(combinedLowerBound<minimumClearanceLowerBound){
   minimumClearanceLowerBound=combinedLowerBound;
   limitingScenario=scenario.name;
  }
 }
 const passed=clearanceFailures===0&&wheelClearanceIncompleteScenarios===0&&
  goalFailures===0&&fixedControlActionStable;
 const status=passed?'stable-across-16-corners-plus-nominal':
  (wheelClearanceIncompleteScenarios?'wheel-clearance-incomplete-in-pose-scenario':
   (!fixedControlActionStable?'fixed-control-action-inconsistent':
    (clearanceFailures?'clearance-failed-in-pose-scenario':'goal-not-reached-in-pose-scenario')));
 return {
  ok:passed,status,model:'fixed-control-rk4-replay',
  scenarioCount:scenarioDefinitions.length,cornerScenarioCount:16,
  scenariosEvaluated:scenarioResults.length,scenarioResults,
  minimumBodyClearanceLowerBound,minimumWheelClearanceLowerBound,
  minimumClearanceLowerBound,limitingScenario,
  requiredClearance,clearanceFailures,wheelClearanceFailures,
  wheelClearanceIncompleteScenarios,wheelClearanceEvaluated:hasObstacles,
  goalFailures,maximumArticulationDegrees,fixedControlActionStable,
  recommendationOptimizationIncluded:false,
  continuousBoundVerified:false,replanningIncluded:false,
  kinematicParameterUncertaintyIncluded:false,
  uncertaintyScope:'initial X/Y position and tractor/trailer heading bounds only; supplied obstacle and vehicle footprint envelopes are used, but parameter, tyre, hitch, suspension, sensor and integration uncertainties are not fully propagated',
  note:'Проверены номинал и все 16 угловых сочетаний четырёх заданных границ повторным RK4-интегрированием фиксированных передач и рулевых команд. Для каждого сценария проверяются контуры тягача/кабины/полуприцепа и отдельные колёса при наличии препятствий. Это конечная сценарная проверка, не непрерывная граница для всех промежуточных поз и не повторная оптимизация начального действия.'
 };
}

return Object.freeze({analyzeInitialPoseUncertainty,plan,planAlternatives,planAlternativesWithReserve,planAlternativesWithGeometryUncertainty,planAlternativesWithVehicleParameterBounds,parameterEndpointVectors,compareRecommendationSensitivity,compareCandidateRecommendationAcrossPoseScenarios,clearance,createClearanceChecker,sweptDisplacementPerMeter,sweptDisplacementRatesPerMeter,analyzeTrajectoryClearance,analyzeWheelTrajectoryClearance,polygons,goalErrors,goalReached,routeSegmentDistance,articulationExposure,recommendStart,nextGearTransitionBoundary,scoreCandidateRoute,compareStartCandidates,explainStartActionComparison,validatePlanOptions,validateSafetyGradeEligibility,validateObstacles,createGateObstacles,inflateConvexPolygon,inflateObstaclePoseUncertainty});
});
