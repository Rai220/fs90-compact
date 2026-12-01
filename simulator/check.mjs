import assert from 'node:assert/strict';
import fs from 'node:fs';
import load from '@mujoco/mujoco';
import {Run} from './src/physics.mjs';
import {DRIVES} from './src/loads.mjs';
const mj=await load(),runs=[];
function trial(drive,mode,level,forward,side,auto,mu=.65){
 const run=new Run(mj,mode,level,mu,42,DRIVES[drive],auto,true);
 try{
  for(let i=0;i<10000&&!run.fallen;i++){
   run.tick(1.15,forward,side);
   for(const [j,s] of run.joints.entries()){
    const b=run.model.actuator_forcerange;
    assert.ok(Number.isFinite(s.now)&&Math.abs(s.now-run.data.actuator_force[j])<1e-8);
    assert.ok(Math.abs(s.now-Math.max(b[2*j],Math.min(s.demand,b[2*j+1])))<1e-7);
   }
  }
  const round=(v,n=1)=>Number(v.toFixed(n));
  const r={drive,mode,level,forward,side,auto,mu,time_s:run.time,x_mm:round((run.data.qpos[0]-run.startX)*1000),
   yaw_deg:round(run.yawTravel),max_tilt_deg:round(run.worstTilt),fallen:run.fallen,cross_s:run.crossedAt,
   detection:run.brain.detected,trigger:run.brain.reason,state:run.brain.state,joints:run.joints.map(s=>({peak_Nm:round(s.peak,5),rms_Nm:round(Math.sqrt(s.squares/run.ticks),5),limited_pct:round(s.limited/run.ticks*100,2)}))};
  runs.push(r);console.log(drive,mode,level,forward,side,auto,r.x_mm,r.yaw_deg,r.fallen,r.cross_s,r.state);
  if(mode==='flat'){assert.ok(!run.fallen);if(side)assert.ok(side*r.yaw_deg>15);else if(forward)assert.ok(forward*r.x_mm>40);}
 }finally{run.dispose();}
}
for(const d of Object.keys(DRIVES)){
 for(const [f,s] of [[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[0,0]])trial(d,'flat',0,f,s,false);
 for(const h of [2,4,5,6,7,8,10,12,16])for(const auto of [false,"feedback",true])trial(d,'step',h,1,0,auto);
 for(const [m,h] of [['rocks',5],['ramp',8]])trial(d,m,h,1,0,false);
}
fs.writeFileSync(new URL('../checks/terrain.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),mass_g:220,speed_curve:true,hz:1.15,seed:42,runs},null,2));
