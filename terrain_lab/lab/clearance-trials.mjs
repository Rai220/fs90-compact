// Reproduce the recorded support-balance-v1 experiments with their original controller.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';

const mj=await load();
const files={before:'../checks/fixtures/before_clearance.wasm',current:'../checks/fixtures/before_support_step.wasm'};
const policies={},sha256={};
for(const [key,path] of Object.entries(files)){
 const bytes=fs.readFileSync(new URL(path,import.meta.url));
 policies[key]=new WebAssembly.Module(bytes);
 sha256[key]=createHash('sha256').update(bytes).digest('hex');
}
const cases=[73,223].map(seed=>({mode:'home',seed,height:20,varied:false}));
for(const mode of ['home','yard']){
 for(const seed of [401,421,443,461,487,509,541,563,587,613,641,661,701,727,751,773,797,823,853,877,907,929,953,977]){
  cases.push({mode,seed,height:mode==='home'?20:16,varied:true});
 }
}
const runs=[];
const reference={inertia:JSON.parse(fs.readFileSync(new URL('../checks/fixtures/previous_frame_inertia.json',import.meta.url))),
 collision:'<geom type="box" size=".146 .042 .019"/>'};
const archived=[];
for(const [config,frame] of [...cases.slice(0,2).map(c=>[{...c,mass:1.30},reference]),...cases.map(c=>[c,undefined])]){
 const pair={config};
 for(const [name,policy] of Object.entries(policies)){
  const r=new Run(mj,policy,config,frame);
  for(let k=0;k<18000&&!r.fallen;k++)r.tick();
  const v=r.report();
  pair[name]={...r.routeResult(),forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,
   sill_cleared_s:v.sill_cleared_s,max_joint_limit_pct:Math.max(...v.at_limit_pct),events:v.events};
  r.dispose();
 }
 (frame?archived:runs).push(pair);
 console.log(config.mode,config.seed,pair.before.passed,pair.current.passed,pair.current.max_lateral_mm);
}
fs.writeFileSync(new URL('../checks/clearance_trials.json',import.meta.url),
 JSON.stringify({engine:mj.mj_versionString(),sha256,runs,previous_frame_regression:archived},null,2));
