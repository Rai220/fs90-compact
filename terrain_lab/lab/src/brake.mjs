// Score a commanded stop using only records from the corresponding interval.
// The signed optical integral follows the body-left axis. World-plane positions are simulation-only.
import {Run,defaultCommand} from './run.mjs';

const timestamp=f=>f.cycle?f.cycle.start_us/1e6:f.time;
const stand=c=>Math.abs(c.forward)+Math.abs(c.side)+Math.abs(c.yaw)<=.05;
function leftSpeed(f){
 if(!(f.out.valid&2)||!Number.isFinite(f.out.pitch))return null;
 const raw=f.raw;
 const height=raw[6]-6.17-30*Math.tan(f.out.pitch*Math.PI/180);
 return height*(raw[9]-raw[3])+30*raw[5];
}
function positionAt(frames,index,t){
 for(let i=index;i<frames.length;i++){
  const f=frames[i],dt=timestamp(f)-t;
  if(dt<-.000001)continue;
  if(Math.abs(dt)<.000001)return f.qpos?.slice(0,2);
  const prev=frames[i-1];
  if(!prev?.qpos||!f.qpos)return null;
  const span=timestamp(f)-timestamp(prev);
  if(span<=0||span>.04+1e-8)return null;
  return [0,1].map(j=>f.qpos[j]-(f.qpos[j]-prev.qpos[j])*dt/span);
 }
 return null;
}
export function scoreStop(frames,origin='simulation'){
 let movingSince=null,index=-1;
 for(let i=0;i<frames.length;i++){
  const f=frames[i],c=f.command,t=timestamp(f);
  if(f.cutout)break;
  if(c.forward>.45&&Math.abs(c.yaw)<.3)movingSince??=t;
  else{
   if(stand(c)&&movingSince!==null&&t-movingSince>=.4){index=i;break;}
   movingSince=null;
  }
 }
 if(index<0)return null;
 const start=timestamp(frames[index]);
 let end=index;
 while(end+1<frames.length&&!frames[end+1].cutout&&stand(frames[end+1].command)&&timestamp(frames[end])<start+13)end++;
 const rows=frames.slice(index,end+1),duration=timestamp(rows.at(-1))-start;
 const segments=[[0,3],[3,13]].map(([a,b])=>{
  const lo=start+a,hi=start+b,seconds=b-a;
  let covered=0,integral=0;
  for(let i=1;i<rows.length;i++){
   const before=rows[i-1],after=rows[i],t0=timestamp(before),t1=timestamp(after),dt=t1-t0;
   const x=Math.max(lo,t0),y=Math.min(hi,t1);
   if(y<=x||dt<=0||dt>.04+1e-8)continue;
   const v0=leftSpeed(before),v1=leftSpeed(after);
   if(v0===null||v1===null)continue;
   const mean=v0+(v1-v0)*((x+y)/2-t0)/dt;
   covered+=y-x;integral+=mean*(y-x);
  }
  const from=origin==='simulation'?positionAt(rows,0,lo):null,to=origin==='simulation'?positionAt(rows,0,hi):null;
  return {from_s:a,to_s:b,coverage:Math.min(1,covered/seconds),optical_left_mm:covered>=seconds-1e-6?integral:null,
   world_x_mm:from&&to?1000*(to[0]-from[0]):null,world_y_mm:from&&to?1000*(to[1]-from[1]):null,
   distance_mm:from&&to?1000*Math.hypot(to[0]-from[0],to[1]-from[1]):null};
 });
 return {index,time_s:start,nominal_clock:origin==='hardware'&&!rows[0].cycle,duration_s:Math.min(13,duration),segments};
}

// Run the same approach separately for each branch so all joint, solver and controller histories match at STOP.
export function brakeTrial(mj,module,settings,iterations,stopS=5,hz=0,adaptive=true){
 if(![0,2,10].includes(iterations))throw Error('Недопустимое число итераций контакта');
 if(typeof adaptive!=='boolean'||!Number.isFinite(stopS)||stopS<.5||stopS>30||!(hz===0||Number.isFinite(hz)&&hz>=.45&&hz<=1.35))throw Error('Недопустимое время остановки или частота шага');
 const config={...settings,stopTest:{stop_s:stopS,noslip_iterations:iterations,requested_hz:hz,adaptive}};
 const r=new Run(mj,module,config),stopTick=Math.round(stopS*500),finish=stopTick+6500;
 const cmd={...defaultCommand,hz,adaptive};r.recordSupport=true;
 let switchPose=null;
 try{
  while(r.ticks<finish+10&&!r.fallen&&!r.cutout){
   if(r.ticks===stopTick){
    switchPose=Array.from(r.data.qpos);
    r.model.opt.noslip_iterations=iterations;
    if(r.model.opt.noslip_iterations!==iterations)throw Error('Не удалось установить параметр контакта');
   }
   r.tick({...cmd,forward:r.ticks<stopTick?1:0});
  }
  return {frames:r.history,config:r.config,score:scoreStop(r.history),switchPose,cutout:r.cutout,fallen:r.fallen};
 }finally{r.dispose();}
}
