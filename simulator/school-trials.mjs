import fs from 'node:fs';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,RAD} from './src/physics.mjs';
import {profiles} from './src/school-drives.mjs';

const mj=await load(),cases=[];
function trial(profile,mode,level,forward,turn,auto,seed=42){
 const drive=profiles[profile],run=new Run(mj,mode,level,.65,seed,drive,auto,true);
 try{
  const reference=[0,0];let learned=false;
  for(let i=0;i<10000&&!run.fallen;i++){
   if(i%10===0&&run.time>=.9&&run.time<8/1.15){
    for(const [k,j] of [0,2].entries())reference[k]=Math.max(reference[k],(run.data.ctrl[j]-run.data.qpos[7+j])/RAD);
    learned=true;
   }
   run.tick(1.15,forward,turn);
  }
  assert.ok(Math.abs(run.model.body_mass.reduce((s,v)=>s+v,0)*1000-drive.mass)<.01);
  const row={profile,mass_g:drive.mass,mode,level,forward,turn,seed,adaptive:!!auto,fell:run.fallen,x_mm:Math.round(1000*(run.data.qpos[0]-run.startX)),yaw_deg:Math.round(run.yawTravel),all_feet_up_s:run.crossedAt,trigger:run.brain.reason,peak_nm:Math.max(...run.joints.map(s=>s.peak)),max_limited_pct:Math.max(...run.joints.map(s=>s.limited/run.ticks*100))};
  cases.push(row);return learned?reference:null;
 }finally{run.dispose();}
}
for(const profile of ['school','front']){
 const ref=trial(profile,'flat',0,1,0,false);
 if(profile==='front'){
  console.log('Flat-floor front hip lag:',ref);
  assert.ok(ref.every((a,j)=>Math.abs(a-profiles.front.flatHipLag[j])<.0001),'Update flat reference from the independent learning trial');
 }
 for(const [forward,turn] of [[-1,0],[0,-1],[0,1]])trial(profile,'flat',0,forward,turn,false);
 for(const level of [4,5,6,10,15,20])trial(profile,'step',level,1,0,profile==='front'?'feedback':false);
 for(const seed of [17,42,83])trial(profile,'rocks',5,1,0,false,seed);
 trial(profile,'ramp',8,1,0,false);
}
for(const c of cases.filter(c=>c.mode==='flat'))assert.ok(!c.fell&&(c.turn?c.turn*c.yaw_deg>45:c.forward*c.x_mm>100));
fs.writeFileSync(new URL('../checks/school_routes.json',import.meta.url),JSON.stringify({physical_trials:0,seconds:20,nominal_rate_hz:1.15,friction:.65,drive_limit_fraction:.5,cases},null,2)+'\n');
console.log(cases.map(c=>[c.profile,c.mode,c.level,c.seed,c.x_mm,c.yaw_deg,c.all_feet_up_s,c.trigger,c.fell].join(' ')).join('\n'));
