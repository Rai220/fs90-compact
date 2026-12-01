// Matched 2 ms physics runs; the selector only reads the normal 50 Hz observations.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url)),sha=b=>createHash('sha256').update(b).digest('hex');
const profiles={crawl:['crawl-v1','crawl.wasm'],edge:['edge-swing-v1','edge-swing.wasm'],auto:['terrain-auto-v1','terrain-auto.wasm']};
function cases(){
 const prior=JSON.parse(read('../checks/crawl_routes.json')).rows;
 const development=prior.filter(r=>['development','bank'].includes(r.series)).map(r=>({series:'development',config:r.config}));
 for(const h of [-8,8,-12,12,-18,18]){
  const base=prior.find(r=>r.series==='bank'&&r.config.height===Math.sign(h)*18).config;
  development.push({series:'development',config:{...base,mode:'crossing',height:h,varied:false}});
 }
 const inputs=[...development];
 for(const [i,seed] of [134017,134029,134033,134039,134047,134051,134057,134077,134081,134087,134089,134093].entries()){
  const packGrams=[100,60,80][i%3];
  const config={seed,packGrams,mass:nominalMass('printed')+deckMassChange+(packGrams-80)/1000,voltage:[10.5,11.1,11.7][(i+Math.floor(i/3))%3],
   armStart:'checked',armSupport:'feet',armRelease:'gentle',shoulder:'printed',footProfile:i%2?'ring':'sphere',varied:true,scanMs:5};
  for(const mode of ['home','yard','incline','crossing']){
   const sign=i%2?1:-1,index=Math.floor(i/2);
   const h=mode==='incline'?sign*[8,10,12,14,16,18][index]:mode==='crossing'?sign*[6,8,10,12,15,18][index]:[15,18,20,23,25][i%5];
   inputs.push({series:'validation',config:{...config,mode,height:h,...(mode==='incline'?{bankStart:'surface'}:{})}});
  }
 }
 return inputs;
}
function trial(mj,wasm,config){
 const r=new BatteryRun(mj,wasm,config),p=r.policy,cmd={...defaultCommand,hz:0};
 try{
  const start=sha(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel)]));
  const limit={incline:9000,crossing:40000}[config.mode]??18000;
  const switches=[];let frames=0,maxSlew=0,previous=Array(12).fill(0),last=-1,blending=0;
  while(r.ticks<limit&&!r.cutout&&!r.fallen){
   r.tick(cmd);if(frames===r.history.length)continue;++frames;
   const f=r.history.at(-1);for(let j=0;j<12;j++)maxSlew=Math.max(maxSlew,Math.abs(f.out.angles[j]-previous[j]));
   previous=f.out.angles;
   if(!p.gaitMode)continue;
   const mode=p.gaitMode();
   if(mode!==last)switches.push({time_s:f.time,x_mm:Math.round(f.qpos[0]*1000),mode,side_deg:Math.atan(p.planeSide())*180/Math.PI,
    fore_deg:Math.atan(p.planeFore())*180/Math.PI,fresh:!!p.planeFresh(),blend_remaining:p.transition()});
   last=mode;blending+=Number(p.transition()>0);
  }
  assert.ok(maxSlew<3.201);
  const score=r.routeResult(),report=r.report();
  return {start,frames,passed:score.passed,issues:score.issues,cutout:r.cutout,forward_mm:report.forward_mm,lateral_mm:report.max_lateral_mm,
   peak_tilt_deg:report.max_tilt_deg,peak_nm:report.peak_Nm,at_limit_pct:report.at_limit_pct,max_slew_deg:maxSlew,
   ...(r.crossing?{off_side:score.off_side,plateau_contacts:score.plateau_contacts,exit_s:score.exit_s}:{}),
   ...(p.gaitMode?{switches,transition_frames:blending}:{})};
 }finally{r.dispose();}
}
if(!isMainThread){
 const mj=await load(),modules=Object.fromEntries(Object.entries(profiles).map(([k,[,p]])=>[k,new WebAssembly.Module(read(p))]));
 for(const [i,row] of workerData){
  const runs={};for(const [k,[revision]] of Object.entries(profiles))runs[k]=trial(mj,modules[k],{...row.config,revision});
  assert.equal(new Set(Object.values(runs).map(v=>v.start)).size,1);
  parentPort.postMessage([i,{...row,runs}]);
 }
}else{
 const jobs=cases(),rows=Array(jobs.length);
 await Promise.all(Array.from({length:3},(_,i)=>new Promise((resolve,reject)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:jobs.map((r,j)=>[j,r]).filter(([j])=>j%3===i)});
  w.on('message',([j,r])=>{rows[j]=r;console.log(j,r.series,r.config.mode,r.config.height,r.runs.auto.passed,r.runs.auto.switches.length);});
  w.on('error',reject);w.on('exit',code=>code?reject(Error('worker '+code)):resolve());
 })));
 const files=['auto-gait-trials.mjs','src/world.mjs','src/run.mjs','src/crossing.mjs','src/battery.mjs','src/arm-start.mjs',
  '../controller/include/AutoGait.h','../controller/include/TerrainController.h','../controller/include/EdgeSwing.h','../controller/policy.cpp',
  ...Object.values(profiles).map(v=>v[1])];
 fs.writeFileSync(new URL('../checks/auto_gait.json',import.meta.url),JSON.stringify({physical_tests:0,engine:(await load()).mj_versionString(),
  hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),rows},null,2)+'\n');
}
