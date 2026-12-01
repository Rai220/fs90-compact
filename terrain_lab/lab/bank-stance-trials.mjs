import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {execFileSync} from 'node:child_process';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import load from '@mujoco/mujoco';
import {Run,defaultCommand,drivePolicy} from './src/run.mjs';
import {nativePolicy} from './native.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const names={normal:'policy.wasm',bank:'bank-stance.wasm'};
const modules=Object.fromEntries(Object.entries(names).map(([k,file])=>[k,new WebAssembly.Module(read(file))]));
const mj=await load(),cmd={...defaultCommand,hz:0};
const temp=fs.mkdtempSync(path.join(tmpdir(),'bank-stance-'));
process.on('exit',()=>fs.rmSync(temp,{recursive:true,force:true}));
const library=path.join(temp,process.platform==='darwin'?'bank.dylib':'bank.so');
execFileSync(process.env.CXX||'c++',['-std=c++17','-O2','-ffp-contract=off','-shared','-fPIC','-DTERRAIN_BANK_STANCE',
 fileURLToPath(new URL('../controller/policy.cpp',import.meta.url)),'-o',library]);
const native=nativePolicy(library),replay={frames:0,decision_differences:0,max_target_error_deg:0};
const previous=JSON.parse(read('../checks/support_step.json')).pairs;
const cases=previous.filter(p=>p.series==='extended'&&p.config.mode==='incline').map(p=>({group:'development',config:p.config,previous:p.current}));
for(const [i,seed] of [22409,22433,22469,22511,22541,22573,22613,22643].entries()){
 const base={seed,varied:true,mass:[1.33,1.15,1.45][i%3],voltage:[10.5,11.7,12][i%3],
  ...(i%2?{scanMs:2.5,groupSample:'reply'}:{scanMs:5})};
 for(const sign of [-1,1]){
  cases.push({group:'new_steep',config:{...base,mode:'incline',bankStart:'surface',height:sign*[18,20,19,17][i%4]}},
             {group:'new_mild',config:{...base,mode:'incline',bankStart:'surface',height:sign*[8,12,15,10][i%4]}});
 }
 for(const mode of ['home','yard'])cases.push({group:'new_'+mode,config:{...base,mode,height:(mode==='home'?[15,18,20,22]:[12,15,18,20])[i%4]}});
}
const pairs=[];
for(const {group,config,previous:prior} of cases){
 const profiles={};
 for(const [name,module] of Object.entries(modules)){
  const example=name==='bank'&&group==='development'&&config.seed===19001&&config.height===18;
  const r=new Run(mj,module,{...config,revision:name==='bank'?'bank-stance-v1':'support-step-v2'});try{
   r.recordSupport=example;
   while(!r.fallen&&!r.cutout&&r.ticks<(r.bank?9000:18000))r.tick(cmd);
   const score=r.routeResult(),v=r.report();
   if(example){
    assert.ok(score.passed);
    fs.writeFileSync(new URL('../checks/wide_bank_trace.json',import.meta.url),JSON.stringify({
     format:'terrain-trace-2',source:'simulation',config:r.config,frames:r.history}));
   }
   if(name==='bank'){
    const instance=native();
    for(const f of r.history){
     const result=drivePolicy(instance,f);
     replay.frames++;
     if(result.state!==f.out.state||result.reason!==f.out.reason||result.valid!==f.out.valid)replay.decision_differences++;
     for(let i=0;i<12;i++)replay.max_target_error_deg=Math.max(replay.max_target_error_deg,Math.abs(result.angles[i]-f.out.angles[i]));
    }
   }
   profiles[name]={passed:score.passed,issues:score.issues,seconds:r.time,forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,
    cutout:r.cutout,sill_cleared_s:r.crossed,off_face:score.off_face,loaded_foot_samples:score.loaded_foot_samples};
  }finally{r.dispose();}
 }
 if(prior)for(const k of ['passed','forward_mm','max_lateral_mm','cutout'])assert.deepEqual(profiles.normal[k],prior[k]);
 pairs.push({group,config,profiles});
}
const summary={};
for(const g of new Set(pairs.map(p=>p.group))){
 const rows=pairs.filter(p=>p.group===g);
 summary[g]={n:rows.length,...Object.fromEntries(Object.keys(names).map(k=>[k,rows.filter(p=>p.profiles[k].passed).length]))};
}
const hashes=Object.fromEntries([...Object.values(names),'src/run.mjs','src/world.mjs','src/cadence.mjs','src/geometry.json','src/inertia.json','../controller/include/TerrainController.h'].map(p=>[p,createHash('sha256').update(read(p)).digest('hex')]));
const maneuvers=[];
for(const height of [-18,18]){
 const config=cases.find(r=>r.config.seed===19001&&r.config.height===height).config;
 for(const action of ['stand','resume','turn']){
  const r=new Run(mj,modules.bank,config),poses=[];
  try{
   while(r.ticks<9000&&!r.fallen&&!r.cutout){
    const forward=r.time<5||(action==='resume'&&r.time>=9)?1:0;
    const yaw=action==='turn'&&r.time>=6&&r.time<8?.7:0;
    r.tick({...cmd,forward,yaw});
    if([2500,3000,4000,4500,9000].includes(r.ticks)){
     const m=r.index.chassis*9;
     poses.push({time_s:r.time,x_mm:r.data.qpos[0]*1000,y_mm:r.data.qpos[1]*1000,yaw_deg:Math.atan2(r.data.xmat[m+3],r.data.xmat[m])*180/Math.PI});
    }
   }
   assert.ok(!r.cutout&&!r.fallen&&poses.length===5);
   maneuvers.push({config,action,poses});
  }finally{r.dispose();}
 }
}
assert.equal(replay.decision_differences,0);assert.ok(replay.max_target_error_deg<.01);
fs.writeFileSync(new URL('../checks/bank_stance.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),hashes,native_replay:replay,summary,pairs,maneuvers},null,2)+'\n');
console.log(summary,replay);
