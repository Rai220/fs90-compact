import gait from './gait.json' with {type:'json'};
import {DRIVES} from './loads.mjs';
import {Threshold,probeDifference,highTargets} from './threshold.mjs';
export const RAD=Math.PI/180;
export const HOME=[-20,40,-20,40,20,-40,20,-40];
export const MODES={
 flat:{name:'Ровная плита',desc:'Контрольный заезд',level:0,unit:'мм'},
 ramp:{name:'Подъём',desc:'Продольный уклон',level:8,unit:'°'},
 rocks:{name:'Каменная тропа',desc:'Неровности под лапами',level:7,unit:'мм'},
 home:{name:'Комната',desc:'Коврик, скользкая вставка и порог',level:15,unit:'мм'},
 yard:{name:'Двор',desc:'Три ряда камней и уклон 6°',level:5,unit:'мм'},
 step:{name:'Ступень',desc:'Поперечный уступ',level:4,unit:'мм'}
};
function stoneRandom(seed){return ()=>{seed=(1664525*seed+1013904223)>>>0;return seed/4294967296;};}
export function course(mode,level,seed=42){
 const shapes=[];
 if(mode==='ramp'){
  const tilt=level*RAD,L=1.1,t=.022;
  shapes.push({type:'box',pos:[.11+L/2*Math.cos(tilt)+t*Math.sin(tilt),0,L/2*Math.sin(tilt)-t*Math.cos(tilt)],size:[L/2,.31,t],pitch:-level});
 }
 if(mode==='step')shapes.push({type:'box',pos:[.66,0,level/2000-.001],size:[.55,.31,level/2000+.001]});
 if(mode==='rocks'){
  const rng=stoneRandom(seed);
  for(let j=0;j<14;j++) for(let i=-3;i<=3;i++){
    const h=level/1000*(.45+.55*rng());
    shapes.push({type:'ellipsoid',pos:[.128+j*.073+(rng()-.5)*.035,i*.071+(rng()-.5)*.035,-h*.15],
      size:[.022+.017*rng(),.017+.015*rng(),h*1.15],yaw:rng()*170});
  }
 }
 if(mode==='home'){
  // Surface priority overrides the normal foot/ground friction mixing on these patches.
  shapes.push({type:'box',pos:[.1375,0,-.001],size:[.0525,.31,.0022],mu:.86,color:0x8d8463},
   {type:'box',pos:[.2375,0,-.001],size:[.0475,.31,.00145],mu:.32,color:0xacb8ba},
   {type:'box',pos:[.835,0,level/2000-.001],size:[.55,.31,level/2000+.001],isStep:true});
 }
 if(mode==='yard'){
  shapes.push(...course('rocks',level,seed).slice(0,21));
  const [slope]=course('ramp',6);slope.pos[0]+=.195;shapes.push(slope);
 }
 return shapes;
}
export function gaitTargets(phase,amp=1,leftStride=1,rightStride=1,table=gait){
 const targets=[];
 for(let leg=0;leg<4;leg++){
  const cycle=((phase+(leg===1||leg===2?.5:0))%1+1)%1;
  const v=cycle*100,i=Math.floor(v)%100,t=v-Math.floor(v),c=leg<2?0:2;
  const from=table[i],to=table[(i+1)%100];
  let hip=(from[c]*(1-t)+to[c]*t)/100,knee=(from[c+1]*(1-t)+to[c+1]*t)/100;
  const stride=leg%2===0?leftStride:rightStride;
  if(stride!==1){
   // Keep the table's foot lift; scale its fore/aft excursion about the neutral foot.
   const fore=leg<2?1:-1,h=hip*RAD,shin=(hip+knee)*RAD;
   const restX=-5*fore*Math.sin(20*RAD),down=40*Math.cos(h)+35*Math.cos(shin);
   const x=restX+stride*(40*Math.sin(h)+35*Math.sin(shin)-restX);
   const cosK=(x*x+down*down-40*40-35*35)/(2*40*35);
   const k=fore*Math.acos(Math.max(-1,Math.min(1,cosK)));
   hip=(Math.atan2(x,down)-Math.atan2(35*Math.sin(k),40+35*Math.cos(k)))/RAD;
   knee=k/RAD;
  }
  const j=2*leg;
  targets.push(HOME[j]+amp*(hip-HOME[j]),HOME[j+1]+amp*(knee-HOME[j+1]));
 }
 return targets;
}
export function modelXML(shapes,mu,drive=DRIVES.baseline){
 const thighMass=.014,bodyMass=drive.mass/1000-4*(thighMass+.0038);
 const inertia=(base,scale)=>base.map(v=>v*scale).join(' ');
 const terrain=shapes.map((s,i)=>'<geom name="ground'+i+'" type="'+s.type+'" pos="'+s.pos.join(' ')+'" size="'+s.size.join(' ')+'" euler="0 '+(s.pitch||0)+' '+(s.yaw||0)+'"'+(s.mu===undefined?'':' priority="1" friction="'+s.mu+' .002 .00015"')+' contype="1" conaffinity="2"/>').join('');
 const legs=[],motors=[],sensors=[];
 for(let i=0;i<4;i++){
  const a=i<2?1:-1,s=i%2?-1:1;
  const hipLim=a>0?'-32 8':'-8 32',kneeLim=a>0?'24 64':'-64 -24';
  legs.push(`<body name="hip${i}" pos="${a*.042} ${s*.0422} .011">
    <inertial pos="0 ${-s*.006} -.026" mass="${thighMass}" diaginertia="${inertia([.000009,.000008,.000002],thighMass/.017)}"/>
    <joint name="h${i}" axis="0 -1 0" range="${hipLim}"/>
    <geom type="capsule" fromto="0 0 -.004 0 0 -.039" size=".005"/>
    <geom type="box" pos="0 ${-s*.009} -.0345" size=".0062 .009 .0116"/>
    <body name="shin${i}" pos="0 ${s*.0182} -.040">
      <inertial pos="0 ${-s*.003} -.020" mass=".0038" diaginertia=".0000006 .0000006 .0000002"/>
      <joint name="k${i}" axis="0 -1 0" range="${kneeLim}"/>
      <geom type="capsule" fromto="0 0 -.003 0 0 -.031" size=".004"/>
      <geom name="pad${i}" type="capsule" fromto="-.0035 ${-s*.0038} -.035 .0035 ${-s*.0038} -.035" size=".0044"/>

      <site name="foot${i}" type="box" pos="0 ${-s*.0038} -.035" size=".012 .007 .008"/>
    </body></body>`);
  for(const [n,r] of [['h',hipLim],['k',kneeLim]])motors.push(`<position joint="${n}${i}" kp="1.8" kv=".026" forcelimited="true" forcerange="${-drive.cap} ${drive.cap}" ctrllimited="true" ctrlrange="${r.split(' ').map(v=>v*RAD).join(' ')}"/>`);
  sensors.push('<touch site="foot'+i+'"/>');
 }
 return `<mujoco model="FS90-FB Compact"><compiler angle="degree"/><option timestep=".002" gravity="0 0 -9.81" integrator="implicitfast" iterations="45"/>
 <default><joint damping=".001" armature=".000012"/><geom contype="2" conaffinity="1" friction="${mu} .002 .00015" condim="3" solref=".009 1" solimp=".92 .98 .001"/></default>
 <worldbody><geom name="floor" type="plane" size="3 1 .1" contype="1" conaffinity="2"/>${terrain}
 <body name="chassis" pos="0 0 .066"><freejoint/><inertial pos=".001 0 .014" mass="${bodyMass}" diaginertia="${inertia([.000168,.00047,.00054],bodyMass/.243)}"/>
 <geom type="box" pos="0 0 .0012" size=".053 .024 .0012"/>
 <geom type="box" pos="0 0 .0218" size=".035 .025 .0008"/>
 <geom type="box" pos="0 -.01016 .035" size=".025 .014 .003"/>
 <geom type="box" pos=".043 0 -.0017" size=".009 .00635 .0017"/>
 <geom type="box" pos="-.043 0 -.0017" size=".009 .00635 .0017"/>
 ${legs.join('')}</body></worldbody><actuator>${motors.join('')}</actuator><sensor>${sensors.join('')}</sensor>
 <keyframe><key name="stand" qpos="0 0 .066 1 0 0 0 ${HOME.map(x=>x*RAD).join(' ')}" ctrl="${HOME.map(x=>x*RAD).join(' ')}"/></keyframe></mujoco>`;
}
export class Run{
 constructor(mj,mode='flat',level=0,mu=.65,seed=42,drive=DRIVES.baseline,auto=false,speedCurve=false,controller=null){
  this.controller=controller;
  this.speedCurve=speedCurve||!!controller;
  this.route=mode==='home'||mode==='yard';
  this.step=mode==='step'||mode==='home';this.drive=drive;this.auto=auto&&mode==='step';this.feedbackOnly=auto==='feedback';
  this.mj=mj;this.shapes=course(mode,level,seed);
  this.stepBox=this.shapes.find(s=>s.isStep)??this.shapes[0];
  this.model=mj.MjModel.from_xml_string(modelXML(this.shapes,mu,drive));this.data=new mj.MjData(this.model);
  try {this.reset();}catch(e){this.dispose();throw e;}
 }
 reset(){
  const {mj,model,data}=this;
  mj.mj_resetDataKeyframe(model,data,0);
  for(let i=0;i<200;i++){if(this.speedCurve)this.limitBySpeed();mj.mj_step(model,data);}
  this.finishAt=null;this.phase=0;this.time=0;this.ticks=0;this.amplitude=0;this.direction=1;this.fallen=false;
  this.leftStride=1;this.rightStride=1;
  this.contactTimes=[-10,-10,-10,-10];this.crossedAt=null;this.brain=new Threshold(this.feedbackOnly,this.drive.flatHipLag);this.blend=0;
  this.joints=Array.from({length:8},()=>({peak:0,squares:0,limited:0}));
  this.startX=data.qpos[0];this.worstTilt=0;this.peakTorque=0;
  this.lastHeading=this.heading();this.yawTravel=0;
  this.controller?.reset();
  this.torqueHistory=new Float32Array(1000*8);
  this.readEffort(false);
 }
 limitBySpeed(){
  const {cap,stall,seconds60}=this.drive,omega0=(Math.PI/3)/seconds60;
  const bounds=this.model.actuator_forcerange,vel=this.data.qvel;
  for(let j=0;j<8;j++){
   const omega=vel[6+j];
   const available=Math.min(cap,stall*Math.max(0,1-Math.abs(omega)/omega0));
   bounds[2*j]=omega<0?-available:-cap;
   bounds[2*j+1]=omega>0?available:cap;
  }
 }
 legacyTargets(hz,direction,turn){
   const dt=.02;
   if(this.auto&&turn&&this.brain.state!=='approach')this.brain=new Threshold(this.feedbackOnly,this.drive.flatHipLag);
   const approach=this.auto&&direction===1&&!turn;
   if(approach)this.brain.update(probeDifference(this.data.qpos,this.shapes[0]),this.heading(),[0,2].map(j=>(this.data.ctrl[j]-this.data.qpos[7+j])/RAD));
   const climb=approach&&this.brain.state==='climb';
   this.blend=Math.max(0,Math.min(1,this.blend+(climb?.2:-.2)));
   if(approach&&this.brain.state==='halt')direction=0;
   const moving=direction!==0||turn!==0;
   if(moving){
    this.direction=direction||1;
    const inner=direction?.25:-1;
    const steering=turn*this.direction;
    const step=this.amplitude?.16:2;
    const slew=(now,target)=>now+Math.max(-step,Math.min(step,target-now));
    this.leftStride=slew(this.leftStride,steering>0?inner:1);
    this.rightStride=slew(this.rightStride,steering<0?inner:1);
   }
   this.amplitude=Math.max(0,Math.min(1,this.amplitude+(moving?1:-1)*dt*2));
   if(this.amplitude)this.phase+=this.direction*Math.min(1.6,hz*(1+this.blend*(1.45/1.15-1)))*dt;
   const targets=gaitTargets(this.phase,this.amplitude,this.leftStride,this.rightStride,this.drive.gaitTable);
   const high=this.blend?highTargets(this.phase,this.amplitude):targets;
   for(let j=0;j<8;j++)this.data.ctrl[j]=(targets[j]+this.blend*(high[j]-targets[j]))*RAD;
 }
 tick(hz,direction,turn=0){
  if(this.fallen)return;
  if(this.ticks%10===0){
   if(this.controller){
    const q=this.data.qpos;
    const hips=this.drive.sense==='none'?[NaN,NaN]:[q[7]/RAD,q[9]/RAD];
    const targets=this.controller.tick({hz,direction,turn,hips});
    if(targets.length!==8)throw Error('Expected eight joint targets');
    const limits=this.model.actuator_ctrlrange;
    for(let j=0;j<8;j++){
     const value=targets[j]*RAD;
     if(!Number.isFinite(value)||value<limits[2*j]-1e-6||value>limits[2*j+1]+1e-6)throw Error('Joint target outside mechanical limits: '+j+' '+targets[j]);
     this.data.ctrl[j]=value;
    }
   }else this.legacyTargets(hz,direction,turn);
  }
  if(this.speedCurve)this.limitBySpeed();
  this.mj.mj_step(this.model,this.data);this.ticks++;this.time=this.ticks*.002;
  const {pitch,roll}=this.attitude();
  this.worstTilt=Math.max(this.worstTilt,Math.abs(pitch),Math.abs(roll));
  const heading=this.heading(),delta=heading-this.lastHeading;
  this.yawTravel+=Math.atan2(Math.sin(delta),Math.cos(delta))/RAD;this.lastHeading=heading;
  this.readEffort(true);
  if(this.step&&this.crossedAt===null&&this.ticks%10===0){
   const box=this.stepBox,p=this.data.site_xpos;
   let inside=true;
   for(let i=0;i<4;i++){
    const onPlate=Math.abs(p[3*i]-box.pos[0])<box.size[0]-.010&&Math.abs(p[3*i+1]-box.pos[1])<box.size[1]-.01;
    inside=inside&&onPlate;
    const height=p[3*i+2]-(box.pos[2]+box.size[2]);
    if(onPlate&&height>.0015&&height<.009&&this.data.sensordata[i]>.03)this.contactTimes[i]=this.time;
   }
   if(inside&&this.time-Math.min(...this.contactTimes)<1.5)this.crossedAt=this.time;
  }
  if(this.route&&this.finishAt===null&&this.ticks%10===0){
   const p=this.data.site_xpos;
   if([0,1,2,3].every(i=>p[3*i]>.40&&Math.abs(p[3*i+1])<.30))this.finishAt=this.time;
  }
  this.fallen=this.worstTilt>=55 || this.data.qpos[2]<.027;
 }
 readEffort(record){
  const torque=this.data.actuator_force,bounds=this.model.actuator_forcerange;
  const length=this.data.actuator_length,vel=this.data.actuator_velocity,ctrl=this.data.ctrl;
  if(record)this.torqueHistory.set(torque,((this.ticks-1)%1000)*8);
  for(let j=0;j<8;j++){
   const s=this.joints[j],a=Math.abs(torque[j]);
   s.now=torque[j];s.demand=1.8*(ctrl[j]-length[j])-.026*vel[j];
   s.limit=s.demand<0?-bounds[2*j]:bounds[2*j+1];
   s.clipped=Math.abs(s.demand)>s.limit+1e-7;
   s.use=s.limit>1e-9?Math.min(1,a/s.limit):null;
   if(record){
    s.peak=Math.max(s.peak,a);s.squares+=a*a;
    if(s.clipped)s.limited++;
    this.peakTorque=Math.max(this.peakTorque,a);
   }
  }
 }
 heading(){
  const q=this.data.qpos,[w,x,y,z]=q.subarray(3,7);
  return Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z));
 }
 attitude(){
  const q=this.data.qpos,[w,x,y,z]=q.subarray(3,7);
  return {roll:Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))/RAD,
    pitch:-Math.asin(Math.max(-1,Math.min(1,2*(w*y-z*x))))/RAD};
 }
 dispose(){this.data.delete();this.model.delete();}
}
