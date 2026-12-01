// Compare both sensors-only controllers from the same settled pose and contact geometry.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const digest=v=>createHash('sha256').update(v).digest('hex');
const profiles={auto:['terrain-auto-v1','terrain-auto.wasm'],traverse:['traverse-v1','traverse.wasm']};
function courses(){
 const previous=JSON.parse(read('../checks/auto_gait.json')).rows;
 const rows=previous.filter(r=>r.config.mode==='crossing').map(r=>({series:'previous',config:r.config}));
 for(let i=0;i<12;i++){
  const seed=193301+59*i,packGrams=[80,100,60][i%3],voltage=[11.1,10.5,11.7][(i+Math.floor(i/3))%3];
  const base={seed,packGrams,voltage,mass:nominalMass('printed')+deckMassChange+(packGrams-80)/1000,
   armStart:'checked',armSupport:'feet',armRelease:'gentle',shoulder:'printed',footProfile:i%2?'sphere':'ring',varied:true,scanMs:5};
  for(const mode of ['home','yard'])rows.push({series:'new',config:{...base,mode,height:[15,18,20,23,25][i%5]}});
  // Mirror each new bank at fixed mass, voltage, noise seed, pad and friction.
  for(const sign of [-1,1])rows.push({series:'new',config:{...base,mode:'crossing',height:sign*[6,10,12,14,15,18][i%6]}});
 }
 return rows;
}
function ride(mj,wasm,config){
 const r=new BatteryRun(mj,wasm,config),p=r.policy;
 try{
  const start=digest(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel)]));
  let maxSlew=0,frames=0,peakSupport=0,firstDrift=null,firstOff=null;
  let previous=Array(12).fill(0);
  const limit=r.crossing?40000:18000;
  while(r.ticks<limit&&!r.cutout&&!r.fallen){
   r.tick({...defaultCommand,hz:0});
   if(!firstOff&&r.crossing?.offSide)firstOff={time_s:r.time,x_mm:Math.round(r.data.qpos[0]*1000)};
   if(frames===r.history.length)continue;
   ++frames;
   const f=r.history.at(-1),actual=f.qpos[1]-r.start[1],estimated=p.crossTrack?.();
   if(!firstDrift&&Math.abs(actual)>=.1)firstDrift={time_s:f.time,x_mm:Math.round(f.qpos[0]*1000),
    actual_mm:Math.round(actual*1000),estimated_mm:estimated==null?null:Math.round(estimated)};
   peakSupport=Math.max(peakSupport,p.supportStrength?.()??0);
   maxSlew=Math.max(maxSlew,...f.out.angles.map((v,j)=>Math.abs(v-previous[j])));previous=f.out.angles;
  }
  const report=r.report(),s=r.routeResult();
  return {start,frames,passed:s.passed,issues:s.issues,forward_mm:report.forward_mm,max_lateral_mm:report.max_lateral_mm,
   exit_s:s.exit_s??null,cutout:r.cutout,peak_nm:report.peak_Nm,at_limit_pct:report.at_limit_pct,max_slew_deg:maxSlew,
   first_100mm_deviation:firstDrift,first_foot_off_side:firstOff,peak_support:peakSupport};
 }finally{r.dispose();}
}
if(isMainThread){
 const cases=courses(),rows=Array(cases.length);
 await Promise.all(Array.from({length:3},(_,i)=>new Promise((res,rej)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:cases.map((v,j)=>[j,v]).filter(([j])=>j%3===i)});
  w.on('message',([j,v])=>{rows[j]=v;console.log(j,v.config.mode,v.config.height,v.runs.auto.passed,v.runs.traverse.passed);});
  w.on('error',rej);w.on('exit',code=>code?rej(Error('worker '+code)):res());
 })));
 const files=['traverse-trials.mjs','src/battery.mjs','src/arm-start.mjs','src/run.mjs','src/crossing.mjs','src/world.mjs',
  '../controller/include/AutoGait.h','../controller/include/TerrainController.h','../controller/policy.cpp','terrain-auto.wasm','traverse.wasm'];
 fs.writeFileSync(new URL('../checks/traverse.json',import.meta.url),JSON.stringify({engine:(await load()).mj_versionString(),physical_tests:0,
  hashes:Object.fromEntries(files.map(f=>[f,digest(read(f))])),rows},null,2)+'\n');
}else{
 const mj=await load(),modules=Object.fromEntries(Object.entries(profiles).map(([k,[,path]])=>[k,new WebAssembly.Module(read(path))]));
 for(const [j,item] of workerData){
  const runs={};for(const [key,[revision]] of Object.entries(profiles))runs[key]=ride(mj,modules[key],{...item.config,revision});
  assert.equal(runs.auto.start,runs.traverse.start);
  assert.ok(Object.values(runs).every(r=>r.max_slew_deg<3.201));
  parentPort.postMessage([j,{...item,runs}]);
 }
}
