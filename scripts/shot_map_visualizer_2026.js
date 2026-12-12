/* Model mirrors ShotTable.lookupDistance and PositionAimTable2026.lookup. No robot I/O. */
function createShotMapModel(data) {
  const c = data.config;
  function linear(rows, x) {
    if (x <= rows[0].values[0]) return {values: rows[0].values.slice(1), lo: rows[0].values[0], hi: rows[0].values[0], clamped: x < rows[0].values[0]};
    for (let i = 1; i < rows.length; i++) {
      if (x === rows[i].values[0]) return {values: rows[i].values.slice(1), lo:x, hi:x, clamped:false};
      if (x < rows[i].values[0]) {
        const a=rows[i-1].values,b=rows[i].values,t=(x-a[0])/(b[0]-a[0]);
        return {values:a.slice(1).map((v,j)=>v+(b[j+1]-v)*t),lo:a[0],hi:b[0],clamped:false};
      }
    }
    const last=rows[rows.length-1].values;
    return {values:last.slice(1),lo:last[0],hi:last[0],clamped:x>last[0]};
  }
  const baseAim = x => linear(data.aim,x).values[0];
  function aim(x,y) {
    const base=baseAim(x),fy=Math.min(y,c.fieldYSum-y),r=c.radius;
    if (!c.positionEnabled) return {target:base,base,nearest:NaN,count:0,position:false};
    const distances=data.anchors.map(p=>Math.hypot(x-p.values[0],fy-p.values[1]));
    const nearest=Math.min(...distances),exact=distances.indexOf(0);
    if(exact>=0)return {target:data.anchors[exact].values[2],base,nearest:0,count:1,position:true};
    if(nearest>=r)return {target:base,base,nearest,count:0,position:false};
    let weights=0,correction=0,count=0;
    distances.forEach((distance,i)=>{
      if(distance>=r)return;
      const p=data.anchors[i].values,ratio=nearest/distance,taper=1-(distance/r)**2,w=ratio*ratio*taper*taper;
      weights+=w;correction+=w*(p[2]-baseAim(p[0]));count++;
    });
    const coverage=1-(nearest/r)**2;
    return {target:base+coverage*coverage*correction/weights,base,nearest,count,position:true};
  }
  function constrain(x,y,preferredX,preferredY) {
    const base=pictureTarget(x,y,preferredX,preferredY),r=data.goalVisualTrial;
    if(!c.positionEnabled)return base;
    const axis=p=>{const t=Math.max(0,Math.min(1,(30-p)/6));return t*t*(3-2*t);};
    const valid=Number.isFinite(x)&&Number.isFinite(y)&&x>=0&&y>=0&&y<=c.fieldYSum;
    const trim=r.cornerAimEnabled&&Number.isFinite(x)&&Number.isFinite(y)&&x>=0&&y>=0&&y<=c.fieldYSum?axis(x)*axis(Math.min(y,c.fieldYSum-y))*r.cornerAimOffset:0;
    const smooth=v=>{const t=Math.max(0,Math.min(1,v));return t*t*(3-2*t);};
    const upper=valid&&r.upperAimEnabled?smooth((x-66)/6)*smooth((126-x)/6)*smooth((y-114)/6)*r.upperAimOffset:0;
    const wall=valid&&r.wallLeftEnabled?smooth((x-r.wallMinX+r.wallFade)/r.wallFade)*smooth((r.wallMaxX+r.wallFade-x)/r.wallFade)*smooth((y-r.wallMinY+r.wallFade)/r.wallFade)*smooth((r.wallMaxY+r.wallFade-y)/r.wallFade)*r.wallLeftOffset:0;
    let finalX=base.targetX+trim+upper+wall;const distance=Math.hypot(x-r.upperCornerRobotX,y-r.upperCornerRobotY);
    const weight=r.upperCornerEnabled&&Number.isFinite(distance)&&distance<r.upperCornerRadius?(1-(distance/r.upperCornerRadius)**2)**2:0;
    finalX+=weight*(r.upperCornerTargetX-finalX);
    const lowerDistance=Math.hypot(x-r.lowerCornerRobotX,y-r.lowerCornerRobotY);
    const lowerCornerWeight=r.lowerCornerEnabled&&Number.isFinite(lowerDistance)&&lowerDistance<r.lowerCornerRadius?(1-(lowerDistance/r.lowerCornerRadius)**2)**2:0;
    finalX+=lowerCornerWeight*(r.lowerCornerTargetX-finalX);
    const lower=valid&&x<=c.fieldYSum&&r.lowerWallEnabled?smooth((x-r.lowerWallMinX+r.lowerWallFade)/r.lowerWallFade)*smooth((r.lowerWallMaxY+r.lowerWallFade-y)/r.lowerWallFade)*r.lowerWallOffset:0;
    finalX+=lower;
    let trimSum=0,trimWeighted=0,trimCoverage=0;
    let exactTrim=null,nearestTrim=Infinity;
    const activeTrims=r.fieldTrimsEnabled?r.fieldTrims:[];
    for(const p of activeTrims){const a=p.values,d=Math.hypot(x-a[0],y-a[1]);if(d>=a[3])continue;if(d===0){exactTrim=a[2];break;}nearestTrim=Math.min(nearestTrim,d);}
    if(exactTrim===null)for(const p of activeTrims){const a=p.values,d=Math.hypot(x-a[0],y-a[1]),ratio=d/a[3];if(!Number.isFinite(ratio)||ratio>=1)continue;const coverage=(1-ratio*ratio)**2,w=coverage*(nearestTrim/d)**2*a[4];trimSum+=w;trimWeighted+=w*a[2];trimCoverage=Math.max(trimCoverage,coverage);}
    const fieldTrim=exactTrim!==null?exactTrim:trimSum===0?0:trimCoverage*trimWeighted/trimSum;finalX+=fieldTrim;
    let localTrim=0;if(r.lowerLocalAimEnabled&&valid&&y<72){const t=Math.max(0,Math.min(1,1-Math.hypot(x-r.lowerLocalAimX,y-r.lowerLocalAimY)/r.lowerLocalAimRadius));localTrim=r.lowerLocalAimOffset*t*t*(3-2*t);finalX+=localTrim;}
    let upperLocalTrim=0;if(r.upperLocalAimEnabled&&valid&&y>72){const t=Math.max(0,Math.min(1,1-Math.hypot(x-r.upperLocalAimX,y-r.upperLocalAimY)/r.upperLocalAimRadius));upperLocalTrim=r.upperLocalAimOffset*t*t*(3-2*t);finalX+=upperLocalTrim;}
    let upperCenterLocalTrim=0;if(r.upperCenterLocalAimEnabled&&valid&&y>72){const t=Math.max(0,Math.min(1,1-Math.hypot(x-r.upperCenterLocalAimX,y-r.upperCenterLocalAimY)/r.upperCenterLocalAimRadius));upperCenterLocalTrim=r.upperCenterLocalAimOffset*t*t*(3-2*t);finalX+=upperCenterLocalTrim;}
    let lowerRightLocalTrim=0;if(r.lowerRightLocalAimEnabled&&valid&&(y<=72||r.mirrorLowerRightLocalAimToUpper)){const patchY=y>72?144-y:y;for(const [cx,cy] of [[r.lowerRightLocalAimX1,r.lowerRightLocalAimY1],[r.lowerRightLocalAimX2,r.lowerRightLocalAimY2]]){const t=Math.max(0,Math.min(1,1-Math.hypot(x-cx,patchY-cy)/r.lowerRightLocalAimRadius));lowerRightLocalTrim+=(y>72?r.upperRightLocalAimOffset:r.lowerRightLocalAimOffset)*t*t*(3-2*t);}finalX+=lowerRightLocalTrim;}
    return {targetX:finalX,targetY:base.targetY,reason:base.reason+(trim===0?'':' + CORNER_X')+(upper===0?'':' + UPPER_RIGHT_X')+(wall===0?'':' + UPPER_WALL_LEFT_X')+(weight===0?'':' + UPPER_CORNER_TRIAL')+(lowerCornerWeight===0?'':' + LOWER_CORNER_TRIAL')+(lower===0?'':' + LOWER_WALL_RIGHT_X')+(fieldTrim===0?'':' + FIELD_AIM_TRIM')+(localTrim===0?'':' + LOWER_LOCAL_AIM')+(upperLocalTrim===0?'':' + UPPER_LOCAL_AIM')+(lowerRightLocalTrim===0?'':' + LOWER_RIGHT_LOCAL_AIM')+(upperCenterLocalTrim===0?'':' + UPPER_CENTER_LOCAL_AIM')};
  }
  function pictureTarget(x,y,preferredX,preferredY) {
    const r=data.goalVisualTrial;
    if(!c.positionEnabled||!r?.enforceContinuous)return {targetX:preferredX,targetY:preferredY,reason:'DISABLED'};
    if(![x,y,preferredX,preferredY].every(Number.isFinite)||y<0||y>c.fieldYSum)return {targetX:NaN,targetY:NaN,reason:'INVALID_INPUT'};
    const full=fullVisualTarget(x,y,preferredX,preferredY),b=r.targetBlend;
    return {targetX:preferredX+b*(full.targetX-preferredX),targetY:preferredY+b*(full.targetY-preferredY),reason:b===1?full.reason:'BLENDED_'+full.reason};
  }
  function fullVisualTarget(x,y,preferredX,preferredY) {
    const r=data.goalVisualTrial;
    const plane=y>c.fieldYSum/2?r.upper_slice_y:r.lower_slice_y;
    if(r.farSide){const center=(r.interior_x_min+r.interior_x_max)/2,offset=(r.interior_x_max-r.interior_x_min)/2-r.cornerInset;return {targetX:center+offset*Math.tanh((center-x)/r.sideTransition),targetY:plane,reason:'FAR_SIDE'};}
    const fraction=(plane-y)/(preferredY-y);
    if(Number.isFinite(fraction)&&fraction>1e-9){
      const crossing=x+(preferredX-x)*fraction;
      if(Number.isFinite(crossing)){
        if(crossing>=r.interior_x_min&&crossing<=r.interior_x_max)return {targetX:preferredX,targetY:preferredY,reason:'INSIDE'};
        const limited=Math.max(r.interior_x_min,Math.min(r.interior_x_max,crossing)),target=x+(limited-x)/fraction;
        if(Number.isFinite(target)&&target>=0&&target<=c.fieldYSum)return {targetX:target,targetY:preferredY,reason:'CLAMP_X'};
      }
    }
    return {targetX:Math.max(r.interior_x_min,Math.min(r.interior_x_max,preferredX)),targetY:plane,reason:'DIRECT_SLICE'};
  }
  function lookupDistance(distance,robotY) {
    const shot=linear(data.shots,distance);
    if(c.sideRpmEnabled&&Number.isFinite(robotY))
      shot.values[0]=linear(robotY>c.rpmFieldYSplit?c.upperRpmPoints:c.lowerRpmPoints,distance).values[0];
    shot.values[0]+=(distance>c.distanceBonusStart?c.distanceBonus:0)+(distance>c.additionalBonusStart?c.additionalBonus:0);
    return shot;
  }
  function solution(x,y,elapsedSeconds=0) {
    const refY=y>c.FLOWER_CENTER_Y?c.RPM_REFERENCE_Y_ABOVE:c.RPM_REFERENCE_Y_BELOW;
    const distance=Math.hypot(c.FLOWER_CENTER_X-x,refY-y),shot=lookupDistance(distance,y),a=aim(x,y);
    const preferredY=y>c.SHOOT_TARGET_Y_SPLIT?c.SHOOT_TARGET_Y_ABOVE_SPLIT:c.SHOOT_TARGET_Y;
    const limited=constrain(x,y,a.target,preferredY);
    let sum=0,weighted=0,coverage=0,exactRPM=null,nearestRPM=Infinity;
    const rpmPoints=c.mapEnabled&&c.positionRpmTrimsEnabled?c.positionRpmTrims:[];
    for(const p of rpmPoints){const a=p.values,d=Math.hypot(x-a[0],y-a[1]);if(d>=a[3])continue;if(d===0){exactRPM=a[2];break;}nearestRPM=Math.min(nearestRPM,d);}
    if(exactRPM===null)for(const p of rpmPoints){const a=p.values,d=Math.hypot(x-a[0],y-a[1]),ratio=d/a[3];if(!Number.isFinite(ratio)||ratio>=1)continue;const radial=(1-ratio*ratio)**2,w=radial*(nearestRPM/d)**2*a[4];sum+=w;weighted+=w*a[2];coverage=Math.max(coverage,radial);}
    let positionRpm=exactRPM!==null?exactRPM:sum===0?0:coverage*weighted/sum;
    if(c.mapEnabled&&c.positionRpmTrimsEnabled&&c.upperLocalRpmEnabled&&x>=0&&x<=144&&y>72&&y<=144){
      const t=Math.max(0,Math.min(1,1-Math.hypot(x-c.upperLocalRpmX,y-c.upperLocalRpmY)/c.upperLocalRpmRadius));
      positionRpm+=c.upperLocalRpmTrim*t*t*(3-2*t);
    }
    if(c.mapEnabled&&c.positionRpmTrimsEnabled&&c.upperLeftLocalRpmEnabled&&x>=0&&x<=144&&y>72&&y<=144){
      const t=Math.max(0,Math.min(1,1-Math.hypot(x-c.upperLeftLocalRpmX,y-c.upperLeftLocalRpmY)/c.upperLeftLocalRpmRadius));
      positionRpm+=c.upperLeftLocalRpmTrim*t*t*(3-2*t);
    }
    if(c.mapEnabled&&c.positionRpmTrimsEnabled&&c.lowerLocalRpmEnabled&&x>=0&&x<=144&&y>=0&&y<72){
      for(const [cx,cy,amount] of [[c.lowerCenterRpmX,c.lowerCenterRpmY,c.lowerCenterRpmTrim],[c.lowerRightRpmX,c.lowerRightRpmY,c.lowerRightRpmTrim]]){
        const t=Math.max(0,Math.min(1,1-Math.hypot(x-cx,y-cy)/c.lowerLocalRpmRadius));positionRpm+=amount*t*t*(3-2*t);
      }
    }
    return {x,y,distance,positionRpm,refX:c.FLOWER_CENTER_X,refY,rpm:shot.values[0]+positionRpm,intake:shot.values[1],transfer:shot.values[2],feeder:shot.values[3],
      aimX:limited.targetX+(c.mapEnabled?c.teleopMapAimXOffset+(c.elapsedAimEnabled?c.elapsedAimOffset*Math.max(0,Math.min(1,elapsedSeconds/c.elapsedAimRampSeconds)):0):0),aimY:limited.targetY,preferredAimX:a.target,preferredAimY:preferredY,visualGoalRule:limited.reason,
      correction:a.target-a.base,aimInfo:a,lowerDistance:shot.lo,upperDistance:shot.hi,clamped:shot.clamped,
      inRange:(!c.MIN_SHOOT_DISTANCE_INCHES||distance>=c.MIN_SHOOT_DISTANCE_INCHES)&&(!c.MAX_SHOOT_DISTANCE_INCHES||distance<=c.MAX_SHOOT_DISTANCE_INCHES)};
  }
  function guide(x,y,targetX,targetY) {
    const rules=data.goalVisualTrial;if(!rules)return null;
    const reference=targetY===undefined?(y>c.SHOOT_TARGET_Y_SPLIT?c.SHOOT_TARGET_Y_ABOVE_SPLIT:c.SHOOT_TARGET_Y):targetY;
    const plane=Math.abs(reference-rules.lower_slice_y)<1e-9?rules.lower_slice_y:Math.abs(reference-rules.upper_slice_y)<1e-9?rules.upper_slice_y:y>c.SHOOT_TARGET_Y_SPLIT?rules.upper_slice_y:rules.lower_slice_y;
    if(Math.abs(reference-plane)<1e-9)return {plane,crossing:targetX,valid:Number.isFinite(targetX),inside:Number.isFinite(targetX)&&targetX>=rules.interior_x_min-1e-8&&targetX<=rules.interior_x_max+1e-8};
    const t=(plane-y)/(reference-y),crossing=x+(targetX-x)*t;
    return {plane,crossing,valid:Number.isFinite(t)&&t>0,inside:Number.isFinite(crossing)&&t>0&&crossing>=rules.interior_x_min-1e-8&&crossing<=rules.interior_x_max+1e-8};
  }
  function pivot(x,y,heading){const a=heading*Math.PI/180,f=data.robotGeometry.pivotCompensationEnabled?data.robotGeometry.pivotForward:0,l=data.robotGeometry.pivotCompensationEnabled?data.robotGeometry.pivotLeft:0;return {x:x+f*Math.cos(a)-l*Math.sin(a),y:y+f*Math.sin(a)+l*Math.cos(a)};}
  return {solution,aim,baseAim,linear,guide,constrain,pivot,lookupDistance};
}
if (typeof module !== 'undefined') module.exports={createShotMapModel};

if (typeof document !== 'undefined') (()=>{
  'use strict';
  const root=document.getElementById('shot-map-explorer'),data=SHOT_MAP_DATA,baseModel=createShotMapModel(data),c=data.config;
  const el=id=>root.querySelector('#'+id),fmt=(x,n=1)=>Number.isFinite(x)?x.toFixed(n):'—';
  const escape=s=>String(s).replace(/[&<>"']/g,ch=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[ch]));
  const field=el('field'),ctx=field.getContext('2d'),background=document.createElement('canvas');background.width=860;background.height=860;
  const bctx=background.getContext('2d'),curve=el('curve'),g=curve.getContext('2d');
  const P=54,L=752,toX=x=>P+x/144*L,toY=y=>P+(144-y)/144*L;
  const fieldGeometry=data.fieldGeometry,fieldImage=new Image();
  const state={x:data.robotGeometry.autonStart[0],y:data.robotGeometry.autonStart[1],heading:data.robotGeometry.autonStart[2],point:null,tab:'positions',distanceRow:null,half:'both',color:'rpm'};
  const model={...baseModel,solution:(x,y)=>baseModel.solution(x,y,Number(el('teleopElapsed').value)||0)};
  const points=[];
  data.anchors.forEach((p,i)=>[p.values[1],c.fieldYSum-p.values[1]].forEach((y,j)=>{
    if(j&&y===p.values[1])return;
    points.push({x:p.values[0],y,anchor:p,id:'A'+String(i+1).padStart(3,'0')+(j?'U':'L'),side:j?'upper':'lower'});
  }));
  function addLocalPoints(rows,prefix){rows.forEach((p,i)=>{
    const [x,y]=p.values,seq=Number((p.note.match(/volley (\d+)/)||[])[1]||0);
    const anchor={values:[x,Math.min(y,c.fieldYSum-y),model.aim(x,y).target],sources:[{session:'log32',seq,status:'approved_adjustment',evidenceType:'local_field_trim',note:p.note,originalY:y}]};
    points.push({x,y,anchor,id:prefix+(i+1),side:y>72?'upper':'lower'});
  });}
  addLocalPoints(data.goalVisualTrial.fieldTrims,'F');
  addLocalPoints(c.positionRpmTrims,'P');
  function visible(y){return state.half==='both'||(state.half==='lower'?y<=72:y>=72);}
  const rpms=data.shots.map(p=>model.lookupDistance(p.values[0]).values[0]),previousRpms=(data.rpmVisualTrial?.previousRows||[]).map(p=>p.rpm),aims=[...data.aim.map(p=>p.values[1]),...data.anchors.map(p=>p.values[2])];
  const maxCorrection=Math.max(1,...data.anchors.map(p=>Math.abs(p.values[2]-model.baseAim(p.values[0]))));
  function colorBounds(){return state.color==='rpm'?[Math.min(...rpms),Math.max(...rpms)]:state.color==='aim'?[Math.min(...aims),Math.max(...aims)]:[-maxCorrection,maxCorrection];}
  function color(value){const [lo,hi]=colorBounds(),t=Math.max(0,Math.min(1,(value-lo)/(hi-lo||1)));return `rgb(${Math.round(45+155*t)},${Math.round(135+105*t)},${Math.round(149-29*t)})`;}
  function value(s){return state.color==='rpm'?s.rpm:state.color==='aim'?s.aimX:s.correction;}
  function text(context,label,x,y,align='center',fill='#a8babf',size=12){context.fillStyle=fill;context.font=`${size}px system-ui`;context.textAlign=align;context.fillText(label,x,y);}
  function line(context,x1,y1,x2,y2,stroke,width=1){context.beginPath();context.moveTo(x1,y1);context.lineTo(x2,y2);context.strokeStyle=stroke;context.lineWidth=width;context.stroke();}
  function baseField(){
    bctx.clearRect(0,0,860,860);bctx.fillStyle='#10171b';bctx.fillRect(0,0,860,860);
    const hasField=el('showField').checked&&fieldImage.complete&&fieldImage.naturalWidth>0;
    if(hasField){
      const floor=fieldGeometry.fieldSizeInches,overhang=fieldGeometry.imageOverhangInches,span=fieldGeometry.imageTileSpanInches;
      bctx.save();bctx.beginPath();bctx.rect(toX(0),toY(floor),floor/144*L,floor/144*L);bctx.clip();
      // Full image spans -1.25..142.75. Crop to the inner 0..141.5 floor, as Pedro does.
      bctx.drawImage(fieldImage,toX(-overhang),toY(floor+overhang),span/144*L,span/144*L);bctx.restore();
    }
    const overlay=Number(el('heatOpacity').value);
    for(let x=0;x<144;x+=3)for(let y=0;y<144;y+=3){
      if(x>=fieldGeometry.fieldSizeInches||y>=fieldGeometry.fieldSizeInches)continue;
      const s=model.solution(x+1.5,y+1.5);bctx.fillStyle=color(value(s));bctx.globalAlpha=visible(y+1.5)?((!el('showRanges').checked||s.inRange)?overlay:overlay*.24):overlay*.08;
      const dx=Math.min(3,fieldGeometry.fieldSizeInches-x),dy=Math.min(3,fieldGeometry.fieldSizeInches-y);
      bctx.fillRect(toX(x),toY(y+dy),dx/144*L+.1,dy/144*L+.1);
    }
    bctx.globalAlpha=1;
    if(c.sideRpmEnabled){text(bctx,'UPPER RPM MAP',toX(72),toY(108),'center','#c8f078',13);text(bctx,'LOWER RPM MAP',toX(72),toY(36),'center','#ffae79',13);}
    for(let t=0;t<=144;t+=24){line(bctx,toX(t),P,toX(t),P+L,'#b6c6bf30');line(bctx,P,toY(t),P+L,toY(t),'#b6c6bf30');text(bctx,String(t),toX(t),P+L+23);text(bctx,String(t),P-14,toY(t)+4,'right');}
    bctx.strokeStyle='#738c92';bctx.lineWidth=1;bctx.strokeRect(P,P,L,L);bctx.setLineDash([6,6]);line(bctx,P,toY(72),P+L,toY(72),'#e8f2e060');bctx.setLineDash([]);
    bctx.strokeStyle='#f0d1a5';bctx.setLineDash([3,4]);bctx.strokeRect(toX(0),toY(fieldGeometry.fieldSizeInches),fieldGeometry.fieldSizeInches/144*L,fieldGeometry.fieldSizeInches/144*L);bctx.setLineDash([]);
    text(bctx,'Pedro floor edge: 141.5 in',toX(140),toY(141.5)-9,'right','#ffcf8e',11);
    text(bctx,'Robot X (in) →',430,850);bctx.save();bctx.translate(15,430);bctx.rotate(-Math.PI/2);text(bctx,'Robot Y (in) →',0,0);bctx.restore();
    for(const [y,label] of [[c.RPM_REFERENCE_Y_BELOW,'Lower RPM ref'],[c.RPM_REFERENCE_Y_ABOVE,'Upper RPM ref']]){
      const x=toX(c.FLOWER_CENTER_X),sy=toY(y);bctx.beginPath();bctx.moveTo(x,sy-8);bctx.lineTo(x+8,sy);bctx.lineTo(x,sy+8);bctx.lineTo(x-8,sy);bctx.closePath();bctx.fillStyle='#eaf4e6';bctx.fill();bctx.strokeStyle='#132329';bctx.lineWidth=2;bctx.stroke();
      text(bctx,label+` (${fmt(c.FLOWER_CENTER_X,0)}, ${fmt(y,0)})`,x+15,sy+4,'left','#fff',11);
    }
    if(el('showCorridor').checked&&data.goalVisualTrial){
      const rules=data.goalVisualTrial;
      for(const plane of [rules.lower_slice_y,rules.upper_slice_y]){
        if(!visible(plane))continue;
        bctx.fillStyle='#ffb46c40';bctx.fillRect(toX(rules.interior_x_min),toY(plane+1.5),(rules.interior_x_max-rules.interior_x_min)/144*L,3/144*L);
        line(bctx,toX(rules.interior_x_min),toY(plane),toX(rules.interior_x_max),toY(plane),'#ffbd78',3);
      }
    }
    if(el('showBearings').checked)for(const p of points){if(!visible(p.y))continue;const s=model.solution(p.x,p.y);line(bctx,toX(p.x),toY(p.y),toX(s.aimX),toY(s.aimY),'#e8ffd324',.7);}
    if(el('showPoints').checked)for(const p of points){if(!visible(p.y))continue;bctx.beginPath();bctx.arc(toX(p.x),toY(p.y),3.1,0,Math.PI*2);bctx.fillStyle=p.anchor.sources.some(s=>s.status==='approved_adjustment')?'#f5d8a6':'#f2f4df';bctx.fill();bctx.strokeStyle='#14232a';bctx.lineWidth=1;bctx.stroke();}
    const bounds=colorBounds();el('colorScale').textContent=`${fmt(bounds[0],state.color==='rpm'?0:1)}–${fmt(bounds[1],state.color==='rpm'?0:1)} ${state.color==='rpm'?'RPM':'in'}`;
    draw();
  }
  function draw(){
    ctx.clearRect(0,0,860,860);ctx.drawImage(background,0,0);
    if(state.distanceRow!==null){const d=data.shots[state.distanceRow].values[0];ctx.save();ctx.beginPath();ctx.rect(P,P,L,L);ctx.clip();ctx.strokeStyle='#ffcf8e';ctx.lineWidth=2;ctx.setLineDash([7,5]);
      for(const [y,lo,hi] of [[c.RPM_REFERENCE_Y_BELOW,0,c.FLOWER_CENTER_Y],[c.RPM_REFERENCE_Y_ABOVE,c.FLOWER_CENTER_Y,144]]){if(!visible((lo+hi)/2))continue;ctx.save();ctx.beginPath();ctx.rect(P,toY(hi),L,(hi-lo)/144*L);ctx.clip();ctx.beginPath();ctx.arc(toX(c.FLOWER_CENTER_X),toY(y),d/144*L,0,Math.PI*2);ctx.stroke();ctx.restore();}ctx.restore();}
    const s=model.solution(state.x,state.y),pivot=model.pivot(state.x,state.y,state.heading),cx=toX(s.x),cy=toY(s.y),x=toX(pivot.x),y=toY(pivot.y),tx=toX(s.aimX),ty=toY(s.aimY);
    ctx.save();ctx.beginPath();ctx.rect(P,P,L,L);ctx.clip();ctx.setLineDash([4,5]);line(ctx,x,y,toX(s.refX),toY(s.refY),'#f0f3e980',1);ctx.setLineDash([]);line(ctx,x,y,tx,ty,'#f6fcdd',2.5);
    const dx=s.aimX-pivot.x,dy=s.aimY-pivot.y;
    const exits=[];if(dx>0)exits.push((144-pivot.x)/dx);else if(dx<0)exits.push(-pivot.x/dx);if(dy>0)exits.push((144-pivot.y)/dy);else if(dy<0)exits.push(-pivot.y/dy);
    const exit=Math.min(...exits.filter(t=>t>=1));
    if(Number.isFinite(exit)){ctx.setLineDash([6,7]);line(ctx,tx,ty,toX(pivot.x+dx*exit),toY(pivot.y+dy*exit),'#b5e6ee85',1.5);ctx.setLineDash([]);}
    const ang=Math.atan2(ty-y,tx-x);ctx.beginPath();ctx.moveTo(tx,ty);ctx.lineTo(tx-11*Math.cos(ang-.42),ty-11*Math.sin(ang-.42));ctx.lineTo(tx-11*Math.cos(ang+.42),ty-11*Math.sin(ang+.42));ctx.closePath();ctx.fillStyle='#f6fcdd';ctx.fill();
    ctx.save();ctx.translate(cx,cy);ctx.rotate(-state.heading*Math.PI/180);ctx.translate(data.robotGeometry.footprintCenterForward/144*L,0);
    const length=data.robotGeometry.length/144*L,width=data.robotGeometry.width/144*L;
    ctx.fillStyle='#14252dbb';ctx.strokeStyle='#c8f078';ctx.lineWidth=2;ctx.fillRect(-length/2,-width/2,length,width);ctx.strokeRect(-length/2,-width/2,length,width);
    line(ctx,0,0,length/2,0,'#c8f078',2);ctx.restore();
    ctx.beginPath();ctx.arc(cx,cy,2.5,0,Math.PI*2);ctx.fillStyle='#ffffff';ctx.fill();
    ctx.beginPath();ctx.arc(x,y,5,0,Math.PI*2);ctx.fillStyle='#10171b';ctx.fill();ctx.strokeStyle='#c8f078';ctx.lineWidth=3;ctx.stroke();line(ctx,tx-6,ty-6,tx+6,ty+6,'#c8f078',2);line(ctx,tx+6,ty-6,tx-6,ty+6,'#c8f078',2);ctx.restore();
  }
  function renderDetails(){
    const s=model.solution(state.x,state.y);el('robotX').value=Number(state.x.toFixed(4));el('robotY').value=Number(state.y.toFixed(4));el('rpmReadout').textContent=fmt(s.rpm,0)+' RPM';
    el('selectionKind').textContent=state.point?'SHARED AIM ANCHOR / '+state.point.id:'POSITION INSPECTOR';el('selectionLabel').textContent=state.point?`${state.point.side==='lower'?'Lower':'Upper'} half · ${state.point.id}`:'Selected robot position';
    el('rangeStatus').textContent=s.inRange?'Inside configured distance band':'Outside configured distance band';el('rangeStatus').classList.toggle('warn',!s.inRange);
    const pivot=model.pivot(state.x,state.y,state.heading);
    const cells=[['RPM curve',c.sideRpmEnabled?(state.y>c.rpmFieldYSplit?'UPPER · independent':'LOWER · independent'):'Shared'],['Turret pivot X / Y',`${fmt(pivot.x,2)} / ${fmt(pivot.y,2)} in`],['Aim reference X / Y',`${fmt(s.aimX,2)} / ${fmt(s.aimY,2)} in`],['Nominal RPM distance',fmt(s.distance,3)+' in'],['Local position RPM trim',fmt(s.positionRpm,1)+' RPM'],['Distance rows',`${fmt(s.lowerDistance,3)} – ${fmt(s.upperDistance,3)}`],['Endpoint hold',s.clamped?'YES · outside calibrated distances':'No'],['Intake / transfer / feeder',`${fmt(s.intake,2)} / ${fmt(s.transfer,2)} / ${fmt(s.feeder,2)}`],['One-ball mapped feeder',fmt(c.singleBallFeeder,2)],['One-ball RPM',fmt(s.rpm+c.singleBallRpmBonus,1)+' RPM'],['Preferred aim X / Y',`${fmt(s.preferredAimX,2)} / ${fmt(s.preferredAimY,2)} in`],['Continuous visual rule',s.visualGoalRule],['X-only target',fmt(s.aimInfo.base,2)+' in'],['Position correction',`${s.correction>=0?'+':''}${fmt(s.correction,2)} in`]];
    el('solution').innerHTML=cells.map(([k,v])=>`<dt>${escape(k)}</dt><dd>${escape(v)}</dd>`).join('');
    const guide=model.guide(pivot.x,pivot.y,s.aimX,s.aimY);
    el('guideCheck').textContent=guide&&guide.valid?`${guide.inside?'Inside':'OUTSIDE'} picture guide: crosses Y=${fmt(guide.plane,0)} at X=${fmt(guide.crossing,2)}. Guide only—not a scoring or wall-clearance guarantee.`:'This pose has no meaningful forward crossing of the picture guide.';
    el('coverage').textContent=s.aimInfo.position?`Local position correction active · ${s.aimInfo.count} anchor(s) · nearest ${fmt(s.aimInfo.nearest,2)} in.`:`X-only fallback · ${c.positionEnabled?'outside the '+fmt(c.radius,0)+' in local influence radius.':'position corrections disabled in source.'}`;
    el('provenance').textContent=state.point?state.point.anchor.sources.map(z=>`${z.session} · ${z.evidenceType==='visual_trial'?'visual review':'log'} ${z.seq} · ${z.evidenceType==='visual_trial'?'UNMEASURED PICTURE TRIAL':z.status.replaceAll('_',' ')} · ${z.evidenceType==='visual_trial'?'defined':'recorded'} Y ${fmt(z.originalY,2)}. ${z.note}`).join('\n'):'Interpolated position. Aim anchors are shared between Y and 144−Y; the corresponding opposite-side marker is a mirrored map location, not necessarily a separate measured trial.';
    el('distanceSelection').textContent=state.distanceRow===null?'':`Distance row R${state.distanceRow+1} highlighted: ${fmt(data.shots[state.distanceRow].values[0],4)} in → upper ${fmt(model.lookupDistance(data.shots[state.distanceRow].values[0],144).values[0],2)} / lower ${fmt(model.lookupDistance(data.shots[state.distanceRow].values[0],0).values[0],2)} RPM. The dashed ring represents multiple robot positions at that distance; the inspector above still shows the selected robot position.`;
    draw();drawCurve();
  }
  function select(x,y,point=null){state.x=x;state.y=y;state.point=point;state.distanceRow=null;el('positionError').textContent='';renderDetails();}
  function nearest(x,y){let p=null,d=Infinity;for(const v of points){if(!visible(v.y))continue;const z=Math.hypot(x-v.x,y-v.y);if(z<d){d=z;p=v;}}return {p,d};}
  field.addEventListener('click',event=>{const r=field.getBoundingClientRect(),x=((event.clientX-r.left)*860/r.width-P)/L*144,y=144-((event.clientY-r.top)*860/r.height-P)/L*144;if(x<0||x>144||y<0||y>144)return;const n=nearest(x,y);if(el('showPoints').checked&&n.d<2.2)select(n.p.x,n.p.y,n.p);else select(x,y);});
  field.addEventListener('mousemove',event=>{const r=field.getBoundingClientRect(),x=((event.clientX-r.left)*860/r.width-P)/L*144,y=144-((event.clientY-r.top)*860/r.height-P)/L*144;if(x<0||x>144||y<0||y>144){field.title='';return;}const s=model.solution(x,y),n=nearest(x,y);field.title=`${n.d<2.2?n.p.id+' · ':''}X ${fmt(x,1)}, Y ${fmt(y,1)} · ${fmt(s.rpm,0)} RPM · Target (${fmt(s.aimX,2)}, ${fmt(s.aimY,0)})`;});
  el('teleopElapsed').addEventListener('input',()=>{baseField();renderDetails();renderTable();});
  el('robotHeading').addEventListener('change',()=>{const heading=el('robotHeading').valueAsNumber;if(!Number.isFinite(heading)){el('positionError').textContent='Enter a finite robot heading.';return;}state.heading=heading;el('positionError').textContent='';renderDetails();});
  el('autonStart').addEventListener('click',()=>{state.heading=data.robotGeometry.autonStart[2];el('robotHeading').value=state.heading;select(data.robotGeometry.autonStart[0],data.robotGeometry.autonStart[1]);});
  el('robotFootprint').textContent=`Full footprint ${fmt(data.robotGeometry.length,2)} × ${fmt(data.robotGeometry.width,2)} in, including intake. White marker is robot center; green pivot is ${fmt(data.robotGeometry.pivotFromBack,2)} in from back (${fmt(data.robotGeometry.pivotForward,2)} in forward of center). Arrow points forward; dimensions are not wheelbase/pod offsets.`;
  el('robotHeading').value=state.heading;
  ['robotX','robotY'].forEach(id=>el(id).addEventListener('change',()=>{const x=el('robotX').valueAsNumber,y=el('robotY').valueAsNumber;if(!Number.isFinite(x)||!Number.isFinite(y)||x<0||x>144||y<0||y>144){el('positionError').textContent='Enter finite X and Y between 0 and 144 inches.';return;}select(x,y);}));
  el('colorMode').addEventListener('change',()=>{state.color=el('colorMode').value;baseField();});
  el('half').addEventListener('change',()=>{state.half=el('half').value;if(!visible(state.y))select(state.x,c.fieldYSum-state.y);baseField();renderTable();});
  ['showPoints','showRanges','showField','showBearings','showCorridor'].forEach(id=>el(id).addEventListener('change',baseField));
  el('heatOpacity').addEventListener('input',baseField);
  function drawCurve(){
    g.clearRect(0,0,curve.width,curve.height);const left=65,right=1190,top=35,bottom=223,minD=data.shots[0].values[0],maxD=data.shots.at(-1).values[0],minR=Math.floor(Math.min(...rpms,...previousRpms,...c.lowerRpmPoints.map(p=>model.lookupDistance(p.values[0],0).values[0]),...c.upperRpmPoints.map(p=>model.lookupDistance(p.values[0],144).values[0]))/100)*100-50,maxR=Math.ceil(Math.max(...rpms,...previousRpms,...c.lowerRpmPoints.map(p=>model.lookupDistance(p.values[0],0).values[0]),...c.upperRpmPoints.map(p=>model.lookupDistance(p.values[0],144).values[0]))/100)*100+50;
    const sx=d=>left+(d-minD)/(maxD-minD)*(right-left),sy=v=>bottom-(v-minR)/(maxR-minR)*(bottom-top);
    for(let v=Math.ceil(minR/100)*100;v<=maxR;v+=100){line(g,left,sy(v),right,sy(v),'#34434a');text(g,String(v),left-9,sy(v)+4,'right');}for(let d=Math.ceil(minD/5)*5;d<=maxD;d+=5)text(g,String(d),sx(d),bottom+20);
    if(data.rpmVisualTrial?.enabled&&data.rpmVisualTrial.previousRows){
      g.beginPath();data.rpmVisualTrial.previousRows.forEach((p,i)=>{if(i)g.lineTo(sx(p.distance),sy(p.rpm));else g.moveTo(sx(p.distance),sy(p.rpm));});g.setLineDash([5,5]);g.strokeStyle='#aabac0';g.lineWidth=1.5;g.stroke();g.setLineDash([]);
    }
    const curveDistances=[...data.shots.map(p=>p.values[0]),...c.lowerRpmPoints.map(p=>p.values[0]),...c.upperRpmPoints.map(p=>p.values[0]),c.distanceBonusStart,c.distanceBonusStart+1e-7,c.additionalBonusStart,c.additionalBonusStart+1e-7].filter(d=>d>=minD&&d<=maxD).sort((a,b)=>a-b);
    g.beginPath();curveDistances.forEach((d,i)=>{const x=sx(d),y=sy(model.lookupDistance(d).values[0]);if(i)g.lineTo(x,y);else g.moveTo(x,y);});g.strokeStyle='#c8f078';g.lineWidth=2;g.stroke();
    if(c.sideRpmEnabled)for(const [fieldY,color] of [[144,'#c8f078'],[0,'#ffae79']]){g.beginPath();curveDistances.forEach((d,i)=>{const x=sx(d),y=sy(model.lookupDistance(d,fieldY).values[0]);if(i)g.lineTo(x,y);else g.moveTo(x,y);});g.strokeStyle=color;g.lineWidth=2;g.stroke();}
    data.shots.forEach((p,i)=>{g.beginPath();g.arc(sx(p.values[0]),sy(model.lookupDistance(p.values[0]).values[0]),state.distanceRow===i?6:3,0,Math.PI*2);g.fillStyle=state.distanceRow===i?'#ffcf8e':'#c8f078';g.fill();});
    const s=model.solution(state.x,state.y);if(s.distance>=minD&&s.distance<=maxD){g.setLineDash([4,4]);line(g,sx(s.distance),top,sx(s.distance),bottom,'#65cbd4');g.setLineDash([]);}
    text(g,(c.sideRpmEnabled?'RPM curves · green = upper, orange = lower, cyan = selected distance':data.rpmVisualTrial?.enabled?'RPM by distance · green = trial, dashed = previous, cyan = selected distance':'RPM by nominal goal distance · cyan line = selected robot distance'),left,18,'left','#ecf0e9',13);text(g,'Distance (in)',(left+right)/2,263);
  }
  const tabs={positions:'tabPositions',rpm:'tabRpm',fallback:'tabFallback'};
  Object.entries(tabs).forEach(([key,id])=>el(id).addEventListener('click',()=>{state.tab=key;el('search').value='';Object.entries(tabs).forEach(([k,v])=>el(v).setAttribute('aria-selected',String(k===key)));el('tablePanel').setAttribute('aria-labelledby',id);renderTable();}));
  el('search').addEventListener('input',renderTable);
  function renderTable(){
    let headers,rows;const filter=el('search').value.trim().toLowerCase();
    if(state.tab==='positions'){
      headers=['Inspect','Robot X','Robot Y','Mapped RPM','Target X','Target Y','RPM distance','I / T / F','Guide crossing X','Aim evidence'];
      rows=points.filter(p=>visible(p.y)).map(p=>{const s=model.solution(p.x,p.y);return {kind:'point',index:points.indexOf(p),label:p.id,cells:[fmt(p.x,3),fmt(p.y,3),fmt(s.rpm,1),fmt(s.aimX,3),fmt(s.aimY,0),fmt(s.distance,3),`${fmt(s.intake,2)} / ${fmt(s.transfer,2)} / ${fmt(s.feeder,2)}`,fmt(model.guide(p.x,p.y,s.aimX,s.aimY).crossing,2),p.anchor.sources.some(z=>z.evidenceType==='visual_trial')?'PICTURE TRIAL · unmeasured':p.anchor.sources.some(z=>z.status==='approved_adjustment')?'Approved adjustment · retest':'Confirmed aim'],search:p.anchor.sources.map(z=>z.session+' '+z.seq).join(' ')};});
      el('tableCaption').textContent=`${data.anchors.length} shared aim anchors. Each field half uses its own RPM curve; aiming anchors remain shared where configured. F/P markers are side-specific aim/RPM corrections. RPM includes the distance map and local corrections.`;
    }else if(state.tab==='rpm'){
      headers=['Inspect','Distance (in)','Upper RPM','Lower RPM','Intake','Transfer','Feeder','Source'];rows=data.shots.map((p,i)=>({kind:'rpm',index:i,label:'R'+(i+1),cells:[fmt(p.values[0],6),fmt(model.lookupDistance(p.values[0],144).values[0],3),fmt(model.lookupDistance(p.values[0],0).values[0],3),...p.values.slice(2).map(v=>fmt(v,2)),p.note],search:p.note}));
      el('tableCaption').textContent='Active distance rows only. Click a row to highlight its distance ring; a distance row has no unique robot X/Y.';
    }else{
      headers=['Inspect','Robot X','Fallback target X','Source'];rows=data.aim.map((p,i)=>({kind:'fallback',index:i,label:'X'+(i+1),cells:[fmt(p.values[0],6),fmt(p.values[1],3),p.note],search:p.note}));el('tableCaption').textContent='The X-only aim baseline. Local position corrections may change the final target.';
    }
    el('tableHead').innerHTML='<tr>'+headers.map(x=>'<th>'+escape(x)+'</th>').join('')+'</tr>';
    el('tableBody').innerHTML=rows.filter(v=>(v.label+' '+v.cells.join(' ')+' '+v.search).toLowerCase().includes(filter)).map(v=>'<tr><td><button class="row-button" type="button" data-kind="'+v.kind+'" data-index="'+v.index+'">'+v.label+'</button></td>'+v.cells.map((cell,i)=>'<td class="'+(i<v.cells.length-1?'num':'')+'">'+escape(cell)+'</td>').join('')+'</tr>').join('');
  }
  el('tableBody').addEventListener('click',event=>{const button=event.target.closest('button[data-kind]');if(!button)return;const i=Number(button.dataset.index);if(button.dataset.kind==='point'){const p=points[i];select(p.x,p.y,p);}else if(button.dataset.kind==='rpm'){state.distanceRow=i;renderDetails();}else select(data.aim[i].values[0],state.y);});
  el('counts').innerHTML=`<div><b>${data.anchors.length}</b><span class="muted">shared position anchors</span></div><div><b>${data.shots.length}</b><span class="muted">RPM / feed distance rows</span></div><div><b>${data.aim.length}</b><span class="muted">X-only fallback points</span></div>`;
  el('snapshot').textContent=`Source snapshot ${data.snapshot} · position revision ${data.revision}. ShotTable.java + PositionAimTable2026.java + Pickles2026Teleop.java + ShooterSubsystem2026.java + shared robot dimensions / solo autonomous start.`;
  el('modeNotice').textContent=!c.mapEnabled?'Source has ShotTable.ENABLED=false. This explorer shows calibration maps, which are not currently selected.':c.tuningMode?'Source has TUNING_MODE=true. This explorer shows the automatic map reference; manual settings currently override robot commands.':'';
  if(data.goalVisualTrial&&data.goalVisualTrial.enabled)el('modeNotice').textContent+=' PICTURE-BASED AIM TRIAL ACTIVE. Orange slices are approximate visual guides; large changes need shooting tests. Previous calibration is preserved for rollback.';
  if(data.goalVisualTrial?.enforceContinuous)el('modeNotice').textContent+=' Continuous picture trial covers unrecorded positions. Both target axes blend '+fmt(data.goalVisualTrial.targetBlend*100,0)+'% from the current table toward the full picture target.';
  if(data.rpmVisualTrial?.enabled)el('modeNotice').textContent+=' SMOOTH RPM TRIAL ACTIVE: nondecreasing distance table, base slope '+fmt(data.rpmVisualTrial.maximum_slope_rpm_per_inch,0)+' RPM/in; +'+fmt(c.distanceBonus,0)+' RPM strictly above '+fmt(c.distanceBonusStart,0)+' inches.'+(c.additionalBonus>0?' Another +'+fmt(c.additionalBonus,0)+' RPM strictly above '+fmt(c.additionalBonusStart,0)+' inches (stacked).':'');
  el('rangeLabel').textContent=`${fmt(c.MIN_SHOOT_DISTANCE_INCHES,0)}–${fmt(c.MAX_SHOOT_DISTANCE_INCHES,0)} in range`;
  el('runtimeDefaults').textContent=`Feed load support ${fmt(c.loadSupport,2)}; combined assist cap ${fmt(c.assistCap,2)}; support tapers out at +${fmt(c.overspeedTaper,0)} RPM. TeleOp gate delay ${fmt(c.SHOOT_GATE_OPEN_DELAY_SECONDS,2)} s. Motion start limits ${fmt(c.MAX_SHOOT_TRANSLATION_IPS,0)} in/s and ${fmt(c.MAX_SHOOT_ROTATION_DEGREES_PER_SECOND,0)}°/s, settle ${fmt(c.SHOOT_MOTION_SETTLE_SECONDS,2)} s. Aim tolerance ${fmt(c.SHOOT_AIM_TOLERANCE_DEGREES,0)}°; RPM entry tolerance ±${fmt(c.SHOOT_RPM_READY_TOLERANCE,0)}. These are source defaults; live Panels can differ.`;
  el('fieldAttribution').textContent='BIOBUZZ 2026–2027 field artwork from Pedro Pathing Visualizer. Coordinates are preserved inch-for-inch; the image is cropped at the inner perimeter, not stretched to the 144-inch calibration envelope.';
  el('fieldSource').textContent=fieldGeometry.asset+' · commit '+fieldGeometry.commit+' · Apache-2.0. Original image unmodified; this page overlays calibration data.';
  el('fieldLicense').textContent=fieldGeometry.licenseText;
  fieldImage.onload=baseField;
  fieldImage.onerror=()=>{el('modeNotice').textContent+=' Field image could not be decoded; the coordinate overlay remains available.';};
  fieldImage.src=fieldGeometry.imageDataUrl;
  baseField();renderDetails();renderTable();
})();
