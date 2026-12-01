// End-to-end import of an explicitly synthetic load test, including how its limits affect the physical solver.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {analyseBench} from './src/bench.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const hash=p=>createHash('sha256').update(read(p)).digest('hex');
const sample=JSON.parse(read('../checks/bench_example.json')),budget=analyseBench(sample),rad=Math.PI/180;
assert.equal(sample.source,'synthetic');assert.deepEqual(budget.reasons,[]);
const expectedTorque=.455*9.80665*.100*Math.cos(12.04*rad);
assert.ok(Math.abs(budget.torqueNm-expectedTorque)<.00005);
assert.ok(budget.speedDps>=45&&budget.speedDps<=63&&budget.maxTemp===29);
const negative={...sample,target_deg:-12,samples:sample.samples.map(s=>({...s,angle_deg:-s.angle_deg}))};
assert.equal(analyseBench(negative).torqueNm,budget.torqueNm);assert.equal(analyseBench(negative).speedDps,budget.speedDps);
for(const bad of [
 {...sample,end:'btest feedback'}, {...sample,pwm_limit:1000},{...sample,start_deg:5},
 {...sample,samples:sample.samples.filter(s=>s.ms<700||s.ms>810)},{...sample,samples:sample.samples.slice(0,-5)},
 {...sample,samples:sample.samples.map(s=>({...s,angle_deg:s.angle_deg*.50}))},
 {...sample,samples:sample.samples.map((s,i)=>({...s,angle_deg:i===0?0:12}))},
 {...sample,samples:sample.samples.map((s,i)=>({...s,decivolts:i<10?114:105}))},
 {...sample,samples:sample.samples.map((s,i)=>({...s,temp_c:i===2?65:30}))}])
 assert.ok(analyseBench(bad).reasons.length);
assert.throws(()=>analyseBench({...sample,samples:[sample.samples[0],sample.samples[0]]}));

const mj=await load(),policy=new WebAssembly.Module(read('bank-stop.wasm')),cmd={...defaultCommand,hz:0};
const cases=[{mode:'flat',height:0,seed:42},{mode:'incline',height:-12,seed:12,bankStart:'surface'},
                     {mode:'home',height:20,seed:42},{mode:'yard',height:16,seed:42}];
function runBench(config){
 const result={config,profiles:{}};
 for(const [name,limits] of [['nominal',{}],['example',{servoBench:sample}]]){
  const r=new Run(mj,policy,{...config,scanMs:5,voltage:10.5,...limits});
  let topRate=0,peak=0;const old=new Float64Array(12);
  try{
   const ticks=['home','yard'].includes(config.mode)?18000:9000;
   while(r.ticks<ticks&&!r.cutout&&!r.fallen){
    old.set(r.data.ctrl);r.tick(cmd);if(r.cutout)break;
    for(let j=0;j<12;j++){
     topRate=Math.max(topRate,Math.abs(r.data.ctrl[j]-old[j])/.002/rad);
     peak=Math.max(peak,Math.abs(r.data.actuator_force[j]));
    }
   }
   if(name==='example'){assert.ok(topRate<=budget.speedDps+1e-8&&topRate>budget.speedDps-.01);assert.ok(peak<=budget.torqueNm+1e-6);}
   const out=r.report(),score=r.routeResult();
   result.profiles[name]={seconds:r.time,passed:score?.passed??null,issues:score?.issues??[],forward_mm:out.forward_mm,
    cutout:r.cutout,peak_nm:peak,max_setpoint_dps:topRate,static_budget_nm:r.cap};
  }finally{r.dispose();}
 }
 return result;
}
const runs=cases.map(runBench),printed_runs=cases.map(c=>runBench({...c,shoulder:'printed'}));
assert.throws(()=>new Run(mj,policy,{mode:'flat',voltage:12,servoBench:sample}));
const digest=Object.fromEntries(['src/bench.mjs','src/run.mjs','src/world.mjs','src/app.mjs','src/shoulder-inertia.json','src/shoulder-hulls.json','bank-stop.wasm','../checks/bench_example.json','../controller/bench.py','../controller/src/main.cpp'].map(p=>[p,hash(p)]));
fs.writeFileSync(new URL('../checks/bench.json',import.meta.url),JSON.stringify({physical_tests:0,source:'synthetic firmware I/O',digest,budget,runs,printed_runs},null,2));
console.log(budget,runs.map(r=>[r.config.mode,r.profiles.nominal.forward_mm,r.profiles.example.forward_mm]));
