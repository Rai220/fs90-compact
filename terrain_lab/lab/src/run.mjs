import {CrossingScore} from './crossing.mjs';
import {armGaits,cradle,releaseCradle,seedAttitude} from './arm-start.mjs';
import {applyGrip} from './grip.mjs';
import {Cadence} from './cadence.mjs';
import {analyseBench} from './bench.mjs';
import {sampleSupport} from './support.mjs';
import {geometry,legs,course,modelXML,nominalMass,random} from './world.mjs';
const RAD=Math.PI/180;
const CONTROL_MS=20,PHYSICS_MS=2,ENV_MS=1,TARGET_WIRE_MS=1.04;
const encoderDegrees=(radians,noise)=>Math.round((radians/RAD+noise)*4096/360)*360/4096;
export const states=['Стойка','Ходьба','Высокий шаг','Прогресс потерян','Критический наклон','Потеря IMU'];
export const reasons=['—','Кромка впереди','Малое продвижение','Задержка сустава','Наклон','Потеря IMU','Шаг завершён','Оптика потеряна · осторожный шаг','Подъём относительно недавней поверхности'];
export const defaultCommand={forward:1,side:0,yaw:0,hz:.85,adaptive:true};
export const defaultConfig={mode:'indoor',seed:42,height:20,mass:1.33,voltage:10.5,noise:true,fault:'none'};
export function newPolicy(wasmModule){
 const e=new WebAssembly.Instance(wasmModule,{env:{
  sinf:Math.sin,cosf:Math.cos,tanf:Math.tan,atan2f:Math.atan2,acosf:Math.acos,hypotf:Math.hypot,fmodf:(a,b)=>a%b
 }}).exports;
 e._initialize?.();e.reset();return e;
}
export function drivePolicy(p,frame){
 frame.measured.forEach((v,j)=>p.measured(j,v));
 const c=frame.command;p.sensors(...frame.raw,c.forward,c.side,c.yaw,c.hz,+c.adaptive);
 return {surface:p.groundReady?.()?Math.atan(p.groundGrade())/RAD:null,headingError:p.courseError?p.courseError()/RAD:null,state:p.state(),reason:p.reason(),attempts:p.attempts(),speed:p.speed(),relief:p.relief(),valid:p.valid(),
   clearance:p.clearance?.()??0,stepHeight:p.stepHeight?.()??null,reference:p.referenceReady?.()?{floor:p.floorLevel(),rise:p.localRise()}:null,roll:p.tilt(0)/RAD,pitch:p.tilt(1)/RAD,angles:Array.from({length:12},(_,j)=>p.target(j))};
}
// Mirrors the ESP32 supervisor, including when replaying an older gait. check_guard.py compares both on identical frames.
export function driveCutout(lag,out,measured,time){
 if(!(out.valid&1)||out.state===4||Math.abs(out.roll)*RAD>.75||Math.abs(out.pitch)*RAD>.75)return {reason:'imu',time_s:time};
 for(let j=0;j<12;j++){
  const error=Math.abs(out.angles[j]-measured[j]);
  lag[j]=error>23?lag[j]+1:0;
  if(lag[j]>=20)return {reason:'tracking',joint:j,time_s:time,error_deg:error};
 }
 return null;
}
export class Run {
 constructor(mj,wasm,options={},referenceFrame){
  this.mj=mj;this.config={...defaultConfig,...options};const c=this.config;
  if(c.shoulder!==undefined&&options.mass===undefined)c.mass=nominalMass(c.shoulder);
  if(c.servoBench!==undefined){
   this.bench=analyseBench(c.servoBench);
   if(this.bench.reasons.length||this.bench.voltage!==c.voltage)throw Error('Запись стенда не подходит для выбранного напряжения');
   this.benchTargets=new Float64Array(12);
  }
  this.policy=typeof wasm==='function'?wasm():newPolicy(wasm);this.shapes=course(c.mode,c.seed,c.height,c.varied);
  if(c.kneeCadence){
   if(!this.policy.kneeRate||!Object.hasOwn(armGaits,c.revision))throw Error('Для темпа по коленям нужен алгоритм текущей прошивки.');
   this.policy.armGait(armGaits[c.revision]);
  }
  const xml=modelXML(c.mode,this.shapes,c.mass,referenceFrame,c.bankStart,c.shoulder,c.footProfile);
  const calibrated=c.footGrip===undefined?xml:applyGrip(xml,this.shapes,c.mode,c.footGrip,c.gripReference===true);
  this.model=mj.MjModel.from_xml_string(c.armStart?cradle(calibrated):calibrated);this.data=new mj.MjData(this.model);
  this.cadence=new Cadence();this.scanMs=c.scanMs??0;this.groupSample=c.groupSample??null;this.pendingRead=null;
  this.cutout=null;this.lagFrames=new Uint8Array(12);
  this.noise=random(c.seed+718);this.ticks=0;this.history=[];this.events=[];this.sat=Array(12).fill(0);
  this.moment=Array(12).fill(0);this.maxTilt=0;this.contactAt=Array(4).fill(-100);this.lastRange=0;
  this.crossed=null;this.fallen=false;this.maxY=0;this.previousFlow=null;this.previousLeft=null;this.leftCourse=false;this.touchedTop=false;this.sill=this.shapes.find(s=>s.name==='sill');
  this.bank=this.shapes.find(s=>s.name==='slope'&&c.mode==='incline');
  this.onBank=0;this.offBank=0;
  this.crossing=c.mode==='crossing'?new CrossingScore(this.shapes[0]):null;
  if(c.mode==='home')this.finishX=this.sill.pos[0]+this.sill.size[0];
  if(c.mode==='yard')this.finishX=Math.max(...this.shapes.filter(s=>s.name.startsWith('soil')).map(s=>s.pos[0]+s.size[0]));
  this.footSites=legs.map(n=>mj.mj_name2id(this.model,mj.mjtObj.mjOBJ_SITE.value,'tip_'+n));
  this.index={};for(const n of ['chassis',...legs.flatMap(l=>['roll','hip','knee'].map(a=>l+'_'+a)),...this.shapes.filter(s=>s.loose).map(s=>'b_'+s.name)])
    this.index[n]=mj.mj_name2id(this.model,mj.mjtObj.mjOBJ_BODY.value,n);
  try{
   if(c.armStart)this.armCheck=releaseCradle(this,random(c.seed+1971));
   else{
    seedAttitude(this.policy,c);
    for(let i=0;i<250;i++){this.limits();mj.mj_step(this.model,this.data);}
   }
  }catch(error){this.dispose();throw error;}
  this.start=this.data.qpos.slice(0,3);this.frame={state:0,reason:0,angles:Array(12).fill(0),speed:0,valid:0,roll:0,pitch:0,relief:0};
 }
 get time(){return this.ticks*.002;}
 limits(){
  const r=this.model.actuator_forcerange,velocity=this.data.qvel,c=this.config;
  const scale=c.voltage/12,stall=2.942*scale,noLoad=4.71*scale;
  // Derated continuous budget on both sides, declining propulsive torque as speed rises.
  this.cap=this.bench?this.bench.torqueNm:.80*scale;
  for(let i=0;i<12;i++){
   if(this.bench){
    // Scenario hypothesis: the internal position setpoint progresses as fast as the observed loaded lift.
    const delta=this.bench.speedDps*RAD*PHYSICS_MS/1000,previous=this.data.ctrl[i];
    this.data.ctrl[i]=previous+Math.max(-delta,Math.min(delta,this.benchTargets[i]-previous));
   }
   let w=velocity[6+i],available=Math.min(this.cap,stall*Math.max(0,1-Math.abs(w)/noLoad));
   r[2*i]=w<0?-available:-this.cap;r[2*i+1]=w>0?available:this.cap;
  }
 }
 observe(command){
  const d=this.data,c=this.config,sd=d.sensordata;
  const noise=n=>c.noise?(this.noise()-.5)*2*n:0;
  const gyro=Array.from(sd.slice(4,7),v=>v+noise(.003));
  const accel=Array.from(sd.slice(7,10),v=>v+noise(.09));
  const down=sd[10]>0?sd[10]*1000+(c.downBias||0)+noise(1):0,front=sd[11]>0?sd[11]*1000+(c.frontBias||0)+noise(1.6):0;

  // A downward camera sees translation and rotation. Quantize the native 1 cm/s @ 1m signal.
  const fwd=1000*sd[12],cameraDepth=sd[15]*1000;
  const angular=Math.round(100*(fwd/Math.max(1,cameraDepth)-sd[5]+noise(.02)))/100;
  const lateral=Math.round(100*(1000*sd[13]/Math.max(1,cameraDepth)+sd[4]+noise(.02)))/100;
  let goodness=15;
  const smooth=this.shapes.find(s=>s.name==='slick');
  if(cameraDepth<80||c.fault==='flow'||(smooth&&Math.abs(d.qpos[0]-smooth.pos[0])<smooth.size[0]&&Math.abs(d.qpos[1])<smooth.size[1]))goodness&=~4;
  if(c.fault==='range')goodness&=~8;if(c.fault==='imu'&&this.time>3)goodness&=~1;
  // Latency: flow from the last camera frame and front ranging at 25 Hz.
  const flow=this.previousFlow??angular;this.previousFlow=angular;
  const left=this.previousLeft??lateral;this.previousLeft=lateral;
  if(this.ticks%20===0)this.lastRange=front;
  const raw=[...accel,...gyro,down,this.lastRange,flow,left,goodness].map(Math.fround);
  const encoderNoise=Array.from({length:12},()=>noise(.09));
  if(this.scanMs)this.encoderNoise=encoderNoise;
  const measured=Array.from(d.qpos.subarray(7,19),(v,j)=>encoderDegrees(v,encoderNoise[j]));
  return {raw,measured,command:{...command},time:this.time,...(this.recordSupport?{support:sampleSupport(this)}:{})};
 }
 applyObservation(obs,qpos,effort,missedDeadline=false){
  const request=obs.command.hz;
  if(request===0)obs.command.requestedHz=0;
  obs.command.hz=this.cadence.select(obs.command,this.policy.groundReady?.(),this.policy.groundGrade?.()??0);
  if(this.config.kneeCadence){
   for(let j=2;j<12;j+=3)this.policy.measured(j,obs.measured[j]);
   const c=obs.command,base=c.hz;
   c.hz=this.policy.kneeRate(base,c.forward,c.side,c.yaw,request,+c.adaptive);
   obs.kneeCadence={baseHz:base,legs:this.policy.kneeLegs()};
  }
  const out=drivePolicy(this.policy,obs);
  if(out.state!==this.frame.state||out.reason!==this.frame.reason)this.events.push({time:obs.time,state:out.state,reason:out.reason});
  this.frame=out;
  this.cutout=driveCutout(this.lagFrames,out,obs.measured,this.time);
  if(!this.cutout&&missedDeadline)this.cutout={reason:'deadline_before_target',time_s:this.time};
  if(this.history.length<9000)this.history.push({...obs,out,qpos,effort,...(this.cutout?{cutout:this.cutout}:{})});
  if(this.cutout){this.data.ctrl.fill(0);this.model.actuator_forcerange.fill(0);}
  else (this.benchTargets??this.data.ctrl).set(out.angles.map(v=>v*RAD));
 }
 // Sensor frame starts at the nominal release. Sample joints in physical ID order while the old targets remain active.
 advanceRead(previousAngles){
  const p=this.pendingRead;
  const end=(this.ticks-p.release)*PHYSICS_MS,start=end-PHYSICS_MS;
  while(p.nextJoint<12){
   const j=p.nextJoint;
   // A group request takes 0.20 ms. The protocol specifies reply order, but leaves internal latching unspecified.
   const requestMs=this.groupSample ? .20 : 0;
   const offset=this.groupSample==='request'?requestMs:requestMs+(j+.5)*(this.scanMs-requestMs)/12;
   const sampleAt=ENV_MS+offset;
   if(sampleAt>end)break;
   const rad=previousAngles[j]+(this.data.qpos[7+j]-previousAngles[j])*(sampleAt-start)/PHYSICS_MS;
   p.obs.measured[j]=encoderDegrees(rad,this.encoderNoise[j]);p.nextJoint++;
  }
  const readEnd=ENV_MS+this.scanMs,late=readEnd+TARGET_WIRE_MS>=CONTROL_MS;
  if(p.nextJoint===12&&end>=(late?readEnd:readEnd+TARGET_WIRE_MS)){
   this.applyObservation(p.obs,p.qpos,p.effort,late);this.pendingRead=null;
  }
 }
 tick(command=defaultCommand){
  if(this.fallen||this.cutout)return;
  const d=this.data;
  if(this.ticks%10===0){
   const obs=this.observe(command),qpos=Array.from(d.qpos),effort=Array.from(d.actuator_force);
   if(this.scanMs)this.pendingRead={release:this.ticks,obs,qpos,effort,nextJoint:0};
   else this.applyObservation(obs,qpos,effort);
   if(this.cutout)return;
  }
  const previousAngles=this.pendingRead?d.qpos.slice(7,19):null;
  if(this.config.fault==='restrained'){
   // External test fixture: a horizontal spring at the chassis leaves all twelve joints free.
   const force=d.xfrc_applied,base=this.index.chassis*6;
   for(let j=0;j<2;j++)force[base+j]=-1800*(d.qpos[j]-this.start[j])-32*d.qvel[j];
  }
  if(this.armAssist){
   const fraction=Math.max(0,1-(this.ticks+1)/100);
   for(let j=0;j<this.armAssist.length;j++)d.qfrc_applied[j]=fraction*this.armAssist[j];
   if(!fraction)this.armAssist=null;
  }
  this.limits();this.mj.mj_step(this.model,d);this.ticks++;
  for(let i=0;i<12;i++){let a=d.actuator_force[i],limit=this.model.actuator_forcerange[2*i+(a>=0?1:0)];
    this.moment[i]=Math.max(this.moment[i],Math.abs(a));if(Math.abs(a)>=Math.abs(limit)-1e-5)this.sat[i]++;}
  const R=d.xmat.subarray(9*this.index.chassis,9*this.index.chassis+9);
  const tilt=Math.acos(Math.max(-1,Math.min(1,R[8])))/RAD;
  this.maxTilt=Math.max(this.maxTilt,tilt);this.maxY=Math.max(this.maxY,Math.abs(d.qpos[1]-this.start[1]));
  this.fallen=tilt>55||d.qpos[2]<.06;
  if(this.crossing&&this.ticks%10===1)this.crossing.sample(this);
  if(this.bank&&this.time>.5&&this.ticks%10===1)this.scoreBankContacts();
  // Passage of a finite sill: all four pads must actually land beyond the far edge.
  const sill=this.sill;
  if(sill&&this.crossed===null&&this.ticks%10===0){
   let all=true;
   for(let i=0;i<4;i++){const id=this.footSites[i];
    const q=d.site_xpos.subarray(id*3,id*3+3),ok=q[0]>sill.pos[0]+sill.size[0]+.009&&Math.abs(q[1])<sill.size[1]-.01;
    if(Math.abs(q[0]-sill.pos[0])<sill.size[0]){
      if(Math.abs(q[1])>sill.size[1]-.007)this.leftCourse=true;
      if(d.sensordata[i]>.15&&Math.abs(q[2]-.007-2*sill.size[2])<.004)this.touchedTop=true;
    }
    if(ok&&d.sensordata[i]>.15)this.contactAt[i]=this.time;all=all&&ok;}
   if(all&&this.touchedTop&&!this.leftCourse&&this.time-Math.min(...this.contactAt)<2.5)this.crossed=this.time;
  }
  if(this.pendingRead)this.advanceRead(previousAngles);
 }
 // External scorer only. Project loaded pad centres onto the finite top face.
 scoreBankContacts(){
  const bank=this.bank,d=this.data,a=this.config.height*RAD,ca=Math.cos(a),sa=Math.sin(a);
  for(const [leg,id] of this.footSites.entries()){
   if(d.sensordata[leg]<=.15)continue;
   const x=d.site_xpos[3*id]-bank.pos[0],y=d.site_xpos[3*id+1]-bank.pos[1],z=d.site_xpos[3*id+2]-bank.pos[2];
   const across=y*ca+z*sa,normal=-y*sa+z*ca;
   if(Math.abs(x)<=bank.size[0]&&Math.abs(across)<=bank.size[1]&&Math.abs(normal-bank.size[2]-.007)<.004)this.onBank++;
   else this.offBank++;
  }
 }
 setPose(q){this.data.qpos.set(q);this.mj.mj_forward(this.model,this.data);}
 routeResult(){
  if(this.crossing)return this.crossing.result(this);
  const mode=this.config.mode;
  if(mode!=='home'&&mode!=='yard'&&!this.bank)return null;
  const lastX=this.finishX;
  const feet=this.footSites.map(id=>this.data.site_xpos[3*id]);
  const issues=[];
  if(this.fallen)issues.push('падение');
  if(this.cutout)issues.push(this.cutout.reason==='tracking'?'отключение приводов по ошибке сустава':this.cutout.reason==='imu'?'отключение приводов по IMU':'истёк срок такта управления');
  if(this.maxY>=.23)issues.push('боковой снос ≥ 230 мм');
  if(this.bank){
   if(this.time<18&&!this.cutout&&!this.fallen)issues.push('длительность менее 18 с');
   if(this.data.qpos[0]-this.start[0]<.6)issues.push('продвижение менее 600 мм');
   if(!this.onBank||this.offBank)issues.push('опора на поверхности косогора не подтверждена');
   return {passed:!issues.length,issues,loaded_foot_samples:this.onBank+this.offBank,off_face:this.offBank};
  }
  if(!feet.every(x=>x>lastX+.008))issues.push('задние или передние стопы до финиша');
  if(mode==='home'&&this.crossed===null)issues.push('проход порога четырьмя лапами не подтверждён');
  return {passed:issues.length===0,issues,cutout:this.cutout,finish_mm:Math.round(lastX*1000),final_foot_x_mm:feet.map(x=>Math.round(x*1000))};
 }
 report(){return {settings:this.config,seconds:this.time,cutout:this.cutout,forward_mm:Math.round((this.data.qpos[0]-this.start[0])*1000),
  lateral_mm:Math.round((this.data.qpos[1]-this.start[1])*1000),max_lateral_mm:Math.round(this.maxY*1000),
  max_tilt_deg:+this.maxTilt.toFixed(2),fallen:this.fallen,sill_top_contact:this.touchedTop,sill_went_around:this.leftCourse,sill_cleared_s:this.crossed,events:this.events,peak_Nm:this.moment.map(v=>+v.toFixed(3)),
  at_limit_pct:this.sat.map(v=>+(100*v/Math.max(1,this.ticks)).toFixed(2))};}
 dispose(){this.data.delete();this.model.delete();}
}
