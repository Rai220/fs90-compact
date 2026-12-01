// Evaluate the first lower fixed cadence that cleared both observed failures on separate layouts.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const source=read('../checks/shoulder_routes.json'),baseline=JSON.parse(source),mj=await load();
const policy=new WebAssembly.Module(read('bank-stop.wasm')),candidate=.75;
function run(config,hz){
 const r=new Run(mj,policy,config);
 try{
  const cmd={...defaultCommand,hz};
  while(r.ticks<18000&&!r.cutout&&!r.fallen)r.tick(cmd);
  const v=r.report();
  return {...r.routeResult(),forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,peak_tilt_deg:v.max_tilt_deg,
   peak_saturation_pct:Math.max(...v.at_limit_pct),seconds:v.seconds};
 }finally{r.dispose();}
}
const choice=[];
for(const c of baseline.cases.filter(r=>!r.runs.printed.passed)){
 const config={...c.config,shoulder:'printed',mass:nominalMass('printed')};
 const samples={};
 for(const hz of [0,.55,.65,.75,.85,.95,1.05])samples[hz]=run(config,hz);
 choice.push({config,samples});
}
assert.equal(choice.length,2);
const first=[.55,.65,.75].find(hz=>choice.every(c=>c.samples[hz].passed));assert.equal(first,candidate);
const cases=[];
for(const c of baseline.cases.filter(r=>r.runs.printed.passed)){
 const config={...c.config,shoulder:'printed',mass:nominalMass('printed')};
 cases.push({series:'previous_other',config,auto:c.runs.printed,fixed:run(config,candidate)});
}
// Predeclared after choosing the cadence. Include payload variation, lower supply and two obstacle heights per terrain.
for(const [i,seed] of [41011,41023,41047,41059,41077,41113,41131,41149,41161,41183,41189,41201].entries()){
 for(const mode of ['home','yard']){
  const config={mode,seed,height:mode==='home'?[15,20][i%2]:[14,18][i%2],varied:true,
   shoulder:'printed',mass:nominalMass('printed')+[0,.06][Math.floor(i/2)%2],
   voltage:[10.5,11.1,11.7][i%3],scanMs:5,revision:'bank-stop-v1'};
  cases.push({series:'fresh',config,auto:run(config,0),fixed:run(config,candidate)});
 }
}
const counts={};
for(const series of ['previous_other','fresh'])for(const mode of ['home','yard']){
 const rows=cases.filter(c=>c.series===series&&c.config.mode===mode);
 counts[series+'_'+mode]={n:rows.length,auto:rows.filter(r=>r.auto.passed).length,fixed:rows.filter(r=>r.fixed.passed).length,
  gains:rows.filter(r=>!r.auto.passed&&r.fixed.passed).length,losses:rows.filter(r=>r.auto.passed&&!r.fixed.passed).length};
}
const sha=b=>createHash('sha256').update(b).digest('hex');
fs.writeFileSync(new URL('../checks/shoulder_cadence.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),
 routes_sha256:sha(source),supervisor_sha256:sha(read('src/cadence.mjs')),candidate_hz:candidate,choice,counts,cases},null,2)+'\n');
console.log(counts);
