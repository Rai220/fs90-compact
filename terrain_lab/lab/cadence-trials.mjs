// Reproduce the recorded support-balance-v1 experiments with their original controller.
// Compare two driver commands under the same bus model on the same physical routes.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=b=>createHash('sha256').update(b).digest('hex');
const bytes=read('../checks/fixtures/before_support_step.wasm'),wasm=new WebAssembly.Module(bytes),mj=await load();
const referenceBytes=read('../checks/bus_trials.json'),bus=JSON.parse(referenceBytes);
const tests=bus.pairs.slice(bus.original_count).filter(p=>p.config.mode==='incline').map(p=>({series:'development',config:p.config,reference:p.profiles['2.5/reply']}));
for(const [i,seed] of [12007,12041,12073,12113,12149,12197,12227,12263].entries()){
 const base={seed,varied:true,mass:[1.33,1.45,1.15][i%3],voltage:[10.5,12,11.7][Math.floor(i/3)]};
 for(const sign of [-1,1])tests.push({series:'reserved',config:{mode:'incline',height:sign*[10,15,8,12][i%4],...base}});
 tests.push({series:'reserved',config:{mode:'home',height:[18,22,15,20][i%4],...base}},
            {series:'reserved',config:{mode:'yard',height:[14,18,10,16][i%4],...base}});
}
for(const [i,seed] of [14011,14057,14087,14143,14177,14221,14251,14293].entries()){
 const base={seed,varied:true,mass:[1.15,1.45,1.33][i%3],voltage:[12,10.5,11.7][Math.floor(i/3)]};
 for(const sign of [-1,1])tests.push({series:'final',config:{mode:'incline',height:sign*[15,10,12,8][i%4],...base}});
 tests.push({series:'final',config:{mode:'home',height:[20,15,22,18][i%4],...base}},
            {series:'final',config:{mode:'yard',height:[18,14,10,16][i%4],...base}});
}
const pairs=[];
for(const {series,config,reference} of tests){
 const profiles={};
 for(const hz of [.65,.85,0]){
  const r=new Run(mj,wasm,{...config,scanMs:2.5,groupSample:'reply'}),cmd={...defaultCommand,hz};
  for(let k=0;k<(r.bank?9000:18000)&&!r.fallen&&!r.cutout;k++)r.tick(cmd);
  const v=r.report(),score=r.routeResult();
  profiles[hz]={passed:score.passed,issues:score.issues,cutout:r.cutout,forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,
   peak_saturation_pct:Math.max(...v.at_limit_pct),sill_cleared_s:r.crossed,seconds:r.time};
  if(reference&&hz===.85)assert.deepEqual(profiles[hz],reference);
  if(hz===0){
   const rates=r.history.map(f=>f.command.hz);assert.ok(rates.every(x=>x>.64&&x<.86));
   profiles[hz].min_command_hz=Math.min(...rates);profiles[hz].frames_below_0_8_hz=rates.filter(v=>v<.8).length;
  }
  r.dispose();
 }
 pairs.push({series,config,profiles});
}
const summary={};
for(const series of ['development','reserved','final'])for(const mode of ['home','yard','incline']){
 const cases=pairs.filter(p=>p.series===series&&p.config.mode===mode);if(!cases.length)continue;
 summary[series+'_'+mode]=Object.fromEntries([.65,.85,0].map(hz=>[hz,cases.filter(p=>p.profiles[hz].passed).length]));
}
fs.writeFileSync(new URL('../checks/cadence_trials.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),policy_sha256:sha(bytes),
 bus_report_sha256:sha(referenceBytes),cadence_sha256:sha(read('src/cadence.mjs')),scan_ms:2.5,group_sample:'reply',summary,pairs},null,2));
console.log(summary);
