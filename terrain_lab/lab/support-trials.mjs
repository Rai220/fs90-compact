// Reproduce the recorded support-balance-v1 experiments with their original controller.
// Evaluate the support and heading rules with the same plant, guard, surfaces and sensor noise for each controller.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';

const read=path=>fs.readFileSync(new URL(path,import.meta.url));
const hash=data=>createHash('sha256').update(data).digest('hex');
const mj=await load(),policies={},hashes={};
for(const [label,path] of Object.entries({before:'../checks/fixtures/before_support_balance.wasm',current:'../checks/fixtures/before_support_step.wasm'})){
 const bytes=read(path);policies[label]=new WebAssembly.Module(bytes);hashes[label]=hash(bytes);
}
const cases=[{group:'sill',mode:'home',seed:907,height:20,varied:true}];
for(const height of [-12,-8,8,12])for(const seed of [12,42,87,131]){
 cases.push({group:'bank',mode:'incline',height,seed,varied:false});
}
// Set aside until the controller is fixed. Use the exact same slopes, ballast, grip and laser offsets in each pair.
for(const [i,seed] of [6029,6073,6113,6151,6197,6247,6287,6329,6373,6421,6469,6521].entries()){
 for(const sign of [-1,1])cases.push({group:'holdout_slope',mode:'incline',seed,height:sign*[6,10,12,15][i%4],varied:true,
  mass:[1.15,1.33,1.45][i%3],voltage:[10.5,11.7,12][Math.floor(i/4)]});
 for(const mode of ['home','yard'])cases.push({group:'holdout_course',mode,seed,height:(mode==='home'?[15,18,20,22]:[10,14,16,18])[i%4],varied:true,
  mass:[1.15,1.33,1.45][i%3],voltage:[10.5,11.7,12][Math.floor(i/4)],downBias:[-3,2,0][i%3],frontBias:[4,0,-3,2][i%4]});
}
// Independent series reserved after the straight-course and slope deadbands were selected.
for(const [i,seed] of [8011,8053,8093,8147,8191,8233,8269,8311,8353,8419,8461,8501].entries()){
 const variation={seed,varied:true,mass:[1.45,1.15,1.33][i%3],voltage:[10.5,12,11.7][Math.floor(i/4)]};
 for(const sign of [-1,1])cases.push({group:'final_slope',mode:'incline',height:sign*[15,8,12,10][i%4],...variation});
 for(const mode of ['home','yard'])cases.push({group:'final_course',mode,height:(mode==='home'?[22,15,18,20]:[18,10,16,14])[i%4],
  ...variation,downBias:[3,-2,0][i%3],frontBias:[-4,2,0,3][i%4]});
}
const pairs=[],rad=Math.PI/180;
function summary(values){
 if(!values.length)return null;
 const sorted=[...values].sort((a,b)=>a-b),pct=p=>sorted[Math.floor((sorted.length-1)*p)];
 return {median:+pct(.5).toFixed(2),p95:+pct(.95).toFixed(2),max:+sorted.at(-1).toFixed(2)};
}
for(const {group,...config} of cases){
 const pair={group,config};
 for(const [rev,wasm] of Object.entries(policies)){
  const r=new Run(mj,wasm,config),slope=r.bank;
  const angle=config.height*rad,loc=r.index.chassis*9;
  const errors=[],angles=[];let opportunities=0;
  for(let k=0;k<(slope?9000:18000)&&!r.cutout&&!r.fallen;k++){
   r.tick();
   if(!slope||k%10!==0)continue;
   const d=r.data;
   if(r.time>=2){
    opportunities++;
    if(Number.isFinite(r.frame.surface)){
     const yaw=Math.atan2(d.xmat[loc+3],d.xmat[loc]);
     const reference=Math.atan(Math.tan(angle)*Math.cos(yaw))/rad;
     errors.push(Math.abs(reference-r.frame.surface));angles.push(r.frame.surface);
    }
   }
  }
  const v=r.report(),course=r.routeResult(),issues=course.issues;
  pair[rev]={passed:issues.length===0,issues,seconds:v.seconds,forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,cutout:r.cutout,
   peak_saturation_pct:Math.max(...v.at_limit_pct),sill_cleared_s:r.crossed};
  if(slope)Object.assign(pair[rev],{friction:slope.mu,loaded_foot_samples:course.loaded_foot_samples,off_face:course.off_face,observations:opportunities,
   estimated_samples:errors.length,ground_angle_deg:summary(angles),ground_angle_abs_error_deg:summary(errors)});
  r.dispose();
 }
 pairs.push(pair);
}
const out={engine:mj.mj_versionString(),hashes,geometry_sha256:hash(read('src/geometry.json')),inertia_sha256:hash(read('src/inertia.json')),pairs};
fs.writeFileSync(new URL('../checks/support_trials.json',import.meta.url),JSON.stringify(out,null,2));
for(const group of ['sill','bank','holdout_slope','holdout_course','final_slope','final_course']){
 const v=pairs.filter(q=>q.group===group);
 console.log(group,v.length,...Object.keys(policies).map(key=>[key,v.filter(q=>q[key].passed).length,v.filter(q=>!q[key].passed).map(q=>[q.config.mode,q.config.height,q.config.seed,q[key].issues])]));
}
const first=pairs[0],bank=pairs.find(q=>q.group==='bank'&&q.config.seed===12&&q.config.height===12);
assert.ok(!first.before.passed&&first.current.passed&&bank.before.cutout?.joint===5&&bank.current.passed);
