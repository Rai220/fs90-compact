import {nominalMass,legs,modelXML} from './world.mjs';
import {verticalReaction} from './vertical-reaction.mjs';
const RAD=Math.PI/180;
export const idsFor=leg=>[1,2,3].map(id=>3*legs.indexOf(leg.toLowerCase())+id);
export function fixturePolicy(module){
 return new WebAssembly.Instance(module,{env:{sinf:Math.sin,cosf:Math.cos,acosf:Math.acos,atan2f:Math.atan2}}).exports;
}
export function makeFixture(mj,leg,lock=null,shoulder='metal',press=false){
 const name=leg.toLowerCase(),xml=new DOMParser().parseFromString(modelXML('flat',[],nominalMass(shoulder),undefined,undefined,shoulder),'application/xml');
 if(!legs.includes(name))throw Error('Неизвестная лапа');
 const chassis=xml.querySelector('body[name="chassis"]');
 chassis.querySelector('freejoint').remove();chassis.setAttribute('pos','0 0 .29');
 for(const body of Array.from(chassis.children).filter(e=>e.tagName==='body'&&e.getAttribute('name')!==name+'_roll'))body.remove();
 for(const motor of Array.from(xml.querySelector('actuator').children))if(!motor.getAttribute('joint').startsWith('j_'+name+'_'))motor.remove();
 xml.querySelector('sensor').remove();
 if(press){
  const support=xml.createElement('body'),geom=xml.createElement('geom');
  support.setAttribute('mocap','true');support.setAttribute('pos','0 0 -1');
  for(const [key,value] of Object.entries({name:'scale',type:'box',size:'.065 .065 .008',contype:'1',conaffinity:'2'}))geom.setAttribute(key,value);
  support.append(geom);xml.querySelector('worldbody').append(support);
 }
 if(lock){
  const equal=xml.createElement('equality'),joint=xml.createElement('joint');
  if(!['roll','hip','knee'].includes(lock))throw Error('Неизвестная ось фиксации');
  joint.setAttribute('joint1','j_'+name+'_'+lock);joint.setAttribute('polycoef','0 0 0 0 0');
  joint.setAttribute('solref','.004 1');equal.append(joint);xml.documentElement.append(equal);
 }
 const model=mj.MjModel.from_xml_string(new XMLSerializer().serializeToString(xml));
 if(model.nq!==3||model.nu!==3){model.delete();throw Error('Неверная конфигурация стенда');}
 const data=new mj.MjData(model);
 const id=(type,n)=>mj.mj_name2id(model,mj.mjtObj[type].value,n);
 const site=id('mjOBJ_SITE','tip_'+name),index={};
 for(const n of ['chassis',...['roll','hip','knee'].map(b=>name+'_'+b)])index[n]=id('mjOBJ_BODY',n);
 const pad=id('mjOBJ_GEOM','pad_'+name),platform=press?id('mjOBJ_GEOM','scale'):null;
 let plate=null;
 if(press){
  mj.mj_forward(model,data);
  const center=Array.from(data.site_xpos.slice(3*site,3*site+3));
  center[2]-=model.geom_size[3*pad]+.001+.008;
  data.mocap_pos.set(center);mj.mj_forward(model,data);
  plate={name:'scale',type:'box',pos:center,size:[.065,.065,.008],color:0x718f96};
 }
 return {model,data,index,site,pad,platform,plate,dispose(){data.delete();model.delete();}};
}
export function foot(policy,leg,q){return [0,1,2].map(j=>policy.legCoord(legs.indexOf(leg.toLowerCase()),...q,j));}
export function simulateLeg(mj,policy,leg,locked,shoulder='metal'){
 const press=locked==='scale';
 if(press)locked=null;
 const f=makeFixture(mj,leg,locked,shoulder,press),{data,model,site}=f;
 const buffer=press?new mj.DoubleBuffer(6):null;
 const n=legs.indexOf(leg.toLowerCase()),radToTick=4096/(2*Math.PI),perTick=360/4096,cap=.70,scale=10.5/12;
 const record={format:'terrain-leg-1',source:'simulation',leg,locked,shoulder,samples:[],end:'leg complete'};
 if(press)record.test='press';
 let held=[0,0,0];policy.legReset();
 try{
  for(let frame=0;frame<=policy.legLastSample();frame++){
   for(let step=0;step<10;step++){
    for(let j=0;j<3;j++){
     const v=data.qvel[j],avail=Math.min(cap,2.942*scale*Math.max(0,1-Math.abs(v)/(4.71*scale)));
     model.actuator_forcerange[2*j]=v<0?-avail:-cap;model.actuator_forcerange[2*j+1]=v>0?avail:cap;
    }
    mj.mj_step(model,data);
   }
   mj.mj_forward(model,data);
   const measured=Array.from(data.qpos,v=>Math.round(v*radToTick)*perTick);
   const fault=policy.legFault(frame,...held,...measured);
   const point=Array.from(data.site_xpos.slice(3*site,3*site+3),v=>v*1000);
   const pivot=Array.from(data.xpos.slice(3*f.index[leg.toLowerCase()+'_roll'],3*f.index[leg.toLowerCase()+'_roll']+3),v=>v*1000);
   const truth=[point[0]-pivot[0],(n%2?-1:1)*(point[1]-pivot[1]),pivot[2]-point[2]];
   record.samples.push({us:(frame+1)*20000,target:held,measured,fault,moment:Array.from(data.actuator_force),site:truth});
   if(press)record.samples.at(-1).vertical_n=verticalReaction(mj,model,data,f.pad,buffer,f.platform);
   if(fault){record.end='leg tracking id='+idsFor(leg)[fault-1];break;}
   held=[0,1,2].map(j=>(press?policy.legPressTarget:policy.legTarget)(n,frame,j));
   held.forEach((v,j)=>data.ctrl[j]=Math.round(v/perTick)*perTick*RAD);
  }
 }finally{buffer?.delete();f.dispose();}
 return record;
}
const triple=(v,ok)=>Array.isArray(v)&&v.length===3&&v.every(ok);
const finite=(v,lo,hi)=>Number.isFinite(v)&&v>=lo&&v<=hi;
export function inspectLeg(record,policy){
 if(!record||record.format!=='terrain-leg-1'||!['serial','fixture','simulation'].includes(record.source)||
    !legs.includes(String(record.leg).toLowerCase())||record.leg!==record.leg.toUpperCase()||typeof record.end!=='string'||
    !Array.isArray(record.samples)||record.samples.length>policy.legLastSample()+1)throw Error('Запись стенда не содержит допустимых кадров');
 if(record.test!==undefined&&record.test!=='press')throw Error('Неизвестный режим записи лапы');
 if(record.scale_g!==undefined&&(record.test!=='press'||record.source!=='serial'||record.end!=='leg complete'||!finite(record.scale_g,0,10000)))throw Error('Некорректное показание весов');
 if(record.shoulder!==undefined&&!['metal','printed'].includes(record.shoulder))throw Error('Неизвестное плечо в записи');
 if(!record.samples.length){
  if(record.source==='simulation'||!record.end||record.end==='leg complete'||record.end.startsWith('leg tracking'))throw Error('Неполная запись шага');
  return {positions:[],peak:[],maxLift:null,maxError:null,cadError:null};
 }
 let last=-1;const peak=[0,0,0],positions=[];const initial=foot(policy,record.leg,[0,0,0]);
 let maxLift=-Infinity,maxError=0,cadError=0;
 for(const [i,s] of record.samples.entries()){
  if(!s||!Number.isInteger(s.us)||(s.us<(i+1)*20000||s.us>=(i+2)*20000)||s.us<=last||
     ![s.target,s.measured].every(q=>triple(q,v=>finite(v,-360,360)))||
     !Number.isInteger(s.fault)||!finite(s.fault,0,3)||(s.fault&&i!==record.samples.length-1))throw Error('Повреждены время или углы в кадре '+i);
  if(record.test==='press'){
   const leg=legs.indexOf(record.leg.toLowerCase());
   if(i>0&&s.target.some((v,j)=>Math.abs(v-policy.legPressTarget(leg,i-1,j))>.02))throw Error('Цели в записи не соответствуют пробе на весах');
   if(record.source==='simulation'&&!finite(s.vertical_n,0,1000))throw Error('Некорректная сила опоры');
  }
  if(record.source==='simulation'){
   if(!triple(s.moment,v=>finite(v,-1,1))||!triple(s.site,v=>finite(v,-400,400)))throw Error('Повреждены данные физической модели');
  }else if(!triple(s.load,v=>Number.isInteger(v)&&finite(v,-1023,1023))||
           !triple(s.decivolts,v=>Number.isInteger(v)&&finite(v,102,127))||
           !triple(s.temp_c,v=>Number.isInteger(v)&&finite(v,0,64)))throw Error('Повреждена телеметрия привода');
  last=s.us;s.measured.forEach((a,j)=>peak[j]=Math.max(peak[j],Math.abs(a-s.target[j])));
  const actual=foot(policy,record.leg,s.measured),goal=foot(policy,record.leg,s.target);
  positions.push({actual,goal});
  maxLift=Math.max(maxLift,initial[2]-actual[2]);maxError=Math.max(maxError,Math.hypot(...actual.map((v,j)=>v-goal[j])));
  if(record.source==='simulation')cadError=Math.max(cadError,Math.hypot(...actual.map((v,j)=>v-s.site[j])));
 }
 const f=record.samples.at(-1).fault;
 if(record.end==='leg complete'&&(record.samples.length!==policy.legLastSample()+1||f))throw Error('Неполная запись отмечена как завершённая');
 if((record.end.startsWith('leg tracking')||(f&&!record.end.startsWith('interrupted:')))&&record.end!=='leg tracking id='+idsFor(record.leg)[f-1])throw Error('Причина остановки расходится с данными сустава');
 if(record.scale_g!==undefined&&!pressReading(record,policy))throw Error('Для показания весов требуется стабильное удержание');
 return {positions,peak,maxLift,maxError,cadError};
}

const median=v=>{
 const sorted=[...v].sort((a,b)=>a-b),mid=Math.floor(sorted.length/2);
 return sorted.length%2?sorted[mid]:(sorted[mid-1]+sorted[mid])/2;
};
// Use a single stable scalar from the scale with encoder samples from its reading window.
export function pressReading(record,policy){
 const hold=record.samples.filter(s=>s.us>=1600000&&s.us<2800000);
 if(record.end!=='leg complete'||hold.length!==60)return null;
 if([0,1,2].some(j=>{
  const values=hold.map(s=>s.measured[j]);
  return Math.max(...values)-Math.min(...values)>1;
 }))return null;
 const newtons=record.source==='simulation'?median(hold.map(s=>s.vertical_n)):
     record.source==='serial'&&record.scale_g!==undefined?record.scale_g*.00980665:null;
 const arms=[0,1,2].map(j=>median(hold.map(s=>{
  const minus=[...s.measured],plus=[...s.measured];minus[j]-=.1;plus[j]+=.1;
  return Math.abs(foot(policy,record.leg,plus)[2]-foot(policy,record.leg,minus)[2])/(.2*RAD);
 })));
 return {newtons,arms,moments:newtons===null?null:arms.map(mm=>newtons*mm/1000)};
}
