// Reproduce the recorded support-balance-v1 experiments with their original controller.
// Paired controller trials, including the repeatable miss and unseen terrain layouts with ranging offsets.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';

const read=path=>fs.readFileSync(new URL(path,import.meta.url));
const digest=bytes=>createHash('sha256').update(bytes).digest('hex');
const mj=await load(),policies={},hashes={};
for(const [key,path] of Object.entries({prior:'../checks/fixtures/before_range_reference.wasm',current:'../checks/fixtures/before_support_step.wasm'})){
 const bytes=read(path);policies[key]=new WebAssembly.Module(bytes);hashes[key]=digest(bytes);
}
const cases=[];
for(const seed of [157,181,223,269,311,367]){
 cases.push({group:'known',mode:'home',varied:false,seed,height:20,mass:1.15,voltage:12,downBias:-3,frontBias:4});
}
const seeds=[2003,2011,2029,2053,2081,2099,2111,2131,2161,2179,2203,2221,2237,2267,2281,2297];
for(const [i,seed] of seeds.entries()){
 cases.push({group:'new',mode:'home',varied:true,seed,height:[15,18,20,22][i%4],mass:[1.15,1.29,1.33,1.45][Math.floor(i/4)],
  voltage:[12,11.7,11.1,10.5][(i+Math.floor(i/4))%4],downBias:[-3,-4,0,3][i%4],frontBias:[4,5,0,-4][i%4]});
}
for(const [i,seed] of seeds.slice(0,12).entries()){
 cases.push({group:'flat',mode:'flat',seed,height:0,mass:[1.15,1.33,1.45][i%3],voltage:[10.5,12][i%2],
  downBias:[-4,0,3][i%3],frontBias:[5,0,-4][i%3]});
}
// Replay the bank exit where an unbounded negative reference retriggered a high step toward level ground.
cases.push({group:'bank_exit',mode:'yard',seed:131,height:16,mass:1.33,voltage:10.5});
// Reserved layouts evaluated after choosing the lift rule, on both surfaces.
for(const mode of ['home','yard']){
 for(const [i,seed] of [4013,4049,4093,4133,4177,4217,4253,4297,4337,4373,4421,4463].entries()){
  cases.push({group:'holdout',mode,seed,varied:true,height:(mode==='home'?[15,20,22,18]:[10,14,16,18])[i%4],mass:[1.15,1.33,1.45][i%3],
   voltage:[10.5,11.7,12][Math.floor(i/4)],downBias:[-3,2,0][i%3],frontBias:[4,0,-3,2][i%4]});
 }
}
function trackingGuard(history){
 // Firmware readServo() supplies calibrated degrees. Its tracking cutout uses 20 consecutive control frames above 23 degrees on one axis.
 const runs=Array(12).fill(0);
 let peak=0,longest=0,firstStop=null;
 for(const frame of history){
  for(let j=0;j<12;j++){
   const error=Math.abs(frame.out.angles[j]-frame.measured[j]);
   peak=Math.max(peak,error);runs[j]=error>23?runs[j]+1:0;longest=Math.max(longest,runs[j]);
   if(runs[j]===20&&firstStop===null)firstStop={time_s:frame.time,joint:j};
  }
 }
 return {peak_error_deg:+peak.toFixed(2),longest_over_23deg_ms:longest*20,would_stop:firstStop};
}
const pairs=[];
for(const {group,...config} of cases){
 const pair={group,config};
 for(const [revision,policy] of Object.entries(policies)){
  const r=new Run(mj,policy,config),watch=(group==='known'&&config.seed===269);
  const site=watch?mj.mj_name2id(r.model,mj.mjtObj.mjOBJ_SITE.value,'front'):0;
  const firstHigh=[],aim=[];
  for(let k=0;k<(group==='flat'?9000:18000)&&!r.fallen&&!r.cutout;k++){
   r.tick();
   if(!watch||k%10)continue;
   const d=r.data,p=d.site_xpos.subarray(3*site,3*site+3),R=d.site_xmat.subarray(9*site,9*site+9),dist=d.sensordata[11];
   // External evaluator only. This ray intersection is unavailable to the sensor estimator or gait.
   const x=p[0]+R[2]*dist,y=p[1]+R[5]*dist,z=p[2]+R[8]*dist,s=r.sill;
   const onTop=Math.abs(x-s.pos[0])<s.size[0]&&Math.abs(y-s.pos[1])<s.size[1]&&Math.abs(z-2*s.size[2])<.0005;
   if(onTop)aim.push([k*.002,r.frame.relief]);
   if(!firstHigh.length&&r.frame.state===2)firstHigh.push({time_s:k*.002,reason:r.frame.reason,raw_mm:r.frame.relief,step_height_mm:r.frame.stepHeight,reference:r.frame.reference});
  }
  const v=r.report(),route=r.routeResult();
  const entry={passed:route?.passed??(!r.fallen&&!r.cutout&&!v.events.some(e=>e.state===2)&&v.forward_mm>=600),
   cutout:r.cutout,encoder_guard:trackingGuard(r.history),issues:route?.issues,forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,sill_cleared_s:v.sill_cleared_s,events:v.events};
  if(watch){
   const mm=aim.map(s=>s[1]).sort((a,b)=>a-b);
   entry.diagnostic={frames_on_sill:aim.length,first_ray_on_top_s:aim[0]?.[0],median_estimated_rise_on_top_mm:mm[Math.floor(mm.length/2)],first_high_step:firstHigh[0]??null};
  }
  pair[revision]=entry;r.dispose();
 }
 pairs.push(pair);
}
const out={engine:mj.mj_versionString(),hashes,geometry_sha256:digest(read('src/geometry.json')),inertia_sha256:digest(read('src/inertia.json')),pairs};
fs.writeFileSync(new URL('../checks/range_reference.json',import.meta.url),JSON.stringify(out,null,2));
for(const group of ['known','new','flat','bank_exit','holdout']){
 const v=pairs.filter(p=>p.group===group);console.log(group,v.length,...Object.keys(policies).map(k=>[k,v.filter(p=>p[k].passed).length,v.filter(p=>!p[k].passed).map(p=>p.config.seed)]));
}
const miss=pairs.find(p=>p.group==='known'&&p.config.seed===269);
assert.ok(!miss.prior.passed&&miss.current.passed&&miss.current.diagnostic.first_high_step.reason===8);

const bank=pairs.find(p=>p.group==='bank_exit');
assert.ok(bank.current.passed&&!bank.current.events.some(e=>e.reason===8));
