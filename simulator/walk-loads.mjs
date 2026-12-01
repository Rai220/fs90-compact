import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run} from './src/physics.mjs';
import {profiles,smoothTable} from './src/school-drives.mjs';

const mj=await load();
const channels=['FL_hip','FL_knee','FR_hip','FR_knee','RL_hip','RL_knee','RR_hip','RR_knee'];
const controls={original:1.15,slower:.95,smooth:.95,adaptive:1.15};
const trials=[],traces={};
const previous=JSON.parse(fs.readFileSync(new URL('../checks/school_routes.json',import.meta.url))).cases;
const rounded=(x,d=2)=>Number(x.toFixed(d));
function compare(id,mode,level,styles,options={}){
 const {seed=42,friction=.65,profile='school',mass=profiles[profile].mass,cap=.5,forward=1,turn=0,seconds=20}=options;
 let start;
 for(const style of styles){
  const drive={...profiles[profile],mass,cap:cap*profiles[profile].stall};
  if(style==='smooth')drive.gaitTable=smoothTable;
  const run=new Run(mj,mode,level,friction,seed,drive,style==='adaptive'?'feedback':false,true);
  try{
   const initial=[...run.data.qpos,...run.data.qvel];
   if(start)assert.deepEqual(initial,start);else start=initial;
   assert.ok(Math.abs(run.model.body_mass.reduce((a,b)=>a+b,0)*1000-mass)<1e-7);
   const current=channels.map(()=>({demand:0,consecutive:0,longest:0}));
   const trace=id==='flat'&&['smooth','original'].includes(style)?[]:null;
   const y0=run.data.qpos[1];
   while(run.ticks<seconds*500&&!run.fallen){
    run.tick(controls[style],forward,turn);
    for(const [j,s] of run.joints.entries()){
     const clipped=Math.sign(s.demand)*Math.min(Math.abs(s.demand),s.limit);
     assert.ok(Math.abs(s.now-clipped)<1e-7,'Applied torque differs from limited request');
     const v=current[j];
     v.demand=Math.max(v.demand,Math.abs(s.demand));
     v.consecutive=s.clipped?v.consecutive+1:0;
     v.longest=Math.max(v.longest,v.consecutive);
    }
    if(trace&&run.time>=4&&run.time<=6.4){
     trace.push([rounded(run.time,3),...run.joints.map(s=>rounded(s.now*1000)),...Array.from(run.data.sensordata,n=>Number(n>.03))]);
    }
   }
   if(trace)traces[style]=trace;
   const joints=run.joints.map((s,j)=>({channel:channels[j],rms_mNm:rounded(1000*Math.sqrt(s.squares/run.ticks)),
    peak_mNm:rounded(1000*s.peak),peak_requested_mNm:rounded(current[j].demand*1000),
    limited_pct:rounded(100*s.limited/run.ticks),longest_limited_ms:2*current[j].longest}));
   assert.ok(joints.every(j=>Object.values(j).slice(1).every(Number.isFinite)&&j.peak_mNm<=1000*drive.cap+.01));
   const row={id,mode,level,seed,friction,profile,mass_g:mass,cap_fraction:cap,style,hz:controls[style],forward,turn,
    t_s:run.time,x_mm:Math.round(1000*(run.data.qpos[0]-run.startX)),y_mm:Math.round(1000*(run.data.qpos[1]-y0)),
    yaw_deg:rounded(run.yawTravel,1),max_tilt_deg:rounded(run.worstTilt,1),fallen:run.fallen,all_feet_up_s:run.crossedAt,
    finish_400_mm_s:run.finishAt,obstacle_trigger:run.brain.reason,controller_state:run.brain.state,max_joint_rms_mNm:Math.max(...joints.map(j=>j.rms_mNm)),
    max_joint_limited_pct:Math.max(...joints.map(j=>j.limited_pct)),joints};
   if(style==='original'&&profile==='school'&&mass===188&&cap===.5&&friction===.65){
    const match=previous.find(c=>c.profile===profile&&c.mode===mode&&c.level===level&&c.seed===seed&&c.forward===forward&&c.turn===turn);
    if(match){assert.equal(row.x_mm,match.x_mm);assert.equal(row.all_feet_up_s,match.all_feet_up_s);}
   }
   trials.push(row);
  }finally{run.dispose();}
 }
}
const pair=['original','smooth'],tempo=['original','slower','smooth'];
compare('flat','flat',0,tempo);
compare('rocks42','rocks',5,tempo);
compare('step4','step',4,tempo);
for(const h of [5,6,10,15,20])compare('step'+h,'step',h,pair);
for(const seed of [17,83,109,239,471])compare('rocks'+seed,'rocks',5,pair,{seed});
for(const angle of [4,8,12])compare('slope'+angle,'ramp',angle,pair);
for(const [id,f,t] of [['reverse',-1,0],['turn_left',0,1],['turn_right',0,-1],['arc_left',1,1],['arc_right',1,-1]]){
 compare(id,'flat',0,pair,{forward:f,turn:t});
}
for(const [id,options] of [['light',{mass:168}],['heavy',{mass:194}],['low_grip',{friction:.35}],['high_grip',{friction:.85}],['low_torque',{cap:.4}],['high_torque',{cap:.6}]]){
 compare(id,'flat',0,pair,options);
}
for(const [id,mode,level] of [['flat','flat',0],['rocks','rocks',5],['step4','step',4],['step15','step',15],['step20','step',20]]){
 const styles=mode==='step'?['original','smooth','adaptive']:pair;
 compare('fb_'+id,mode,level,styles,{profile:'baseline'});
}
for(const profile of ['school','baseline']){
 for(const h of [4,15,20])compare(profile+'_home'+h,'home',h,pair,{profile});
 for(const seed of [17,42,83])compare(profile+'_yard'+seed,'yard',5,pair,{profile,seed});
}
for(const profile of ['school','baseline']){
 for(const h of [4,15,20])compare(profile+'_long_home'+h,'home',h,['smooth'],{profile,seconds:40});
 for(const seed of [17,42,83])compare(profile+'_long_yard'+seed,'yard',5,['smooth'],{profile,seed,seconds:40});
}
const source_sha256={};
for(const path of ['walk-loads.mjs','src/physics.mjs','src/school-drives.mjs','src/loads.mjs','src/threshold.mjs','src/gait.json','src/smooth-gait.json','package-lock.json']){
 source_sha256[path]=createHash('sha256').update(fs.readFileSync(new URL(path,import.meta.url))).digest('hex');
}
const result={engine:'MuJoCo '+mj.mj_versionString(),source_sha256,physical_trials:0,target_update_ms:20,integration_ms:2,horizons_s:[20,40],
 trace_columns:['seconds',...channels.map(j=>j+'_mNm'),'FL_contact','FR_contact','RL_contact','RR_contact'],trials,traces};
fs.writeFileSync(new URL('../checks/walk_loads.json',import.meta.url),JSON.stringify(result)+'\n');
for(const r of trials)console.log([r.id,r.style,r.x_mm,r.y_mm,r.yaw_deg,r.max_joint_limited_pct,r.max_joint_rms_mNm,r.all_feet_up_s??'-',r.fallen].join('\t'));
