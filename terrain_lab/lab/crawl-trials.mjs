// Same terrain, initial pose and devices for both gaits; MuJoCo contacts are read only by the scorer.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
import {ContactProbe} from './src/contact-probe.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=v=>createHash('sha256').update(v).digest('hex');
const profiles={edge:['edge-swing-v1','edge-swing.wasm'],crawl:['crawl-v1','crawl.wasm']};
function cases(){
 const old=JSON.parse(read('../checks/edge_swing.json')).rows;
 const jobs=old.filter(r=>r.series==='development'||(r.series==='validation'&&r.config.mode==='yard'&&r.config.seed===91139))
  .map(r=>({series:'development',config:r.config}));
 for(const [i,seed] of [102101,102107,102109,102121,102139,102161,102181,102191,102197,102199,102203,102217].entries()){
  const grams=[100,80,60][i%3];
  const options={seed,varied:true,shoulder:'printed',armStart:'checked',armSupport:'feet',armRelease:'gentle',packGrams:grams,
   mass:nominalMass('printed')+deckMassChange+(grams-80)/1000,voltage:[10.5,11.1,11.7][(i+Math.floor(i/3))%3],footProfile:i%2?'sphere':'ring',scanMs:5};
  for(const mode of ['home','yard'])
   jobs.push({series:'validation',config:{...options,mode,height:(mode==='home'?[15,18,20,23,25]:[12,16,18,22,25])[i%5]}});
  if(i<6)jobs.push({series:'bank',config:{...options,mode:'incline',bankStart:'surface',height:[-10,10,-14,14,-18,18][i]}});
  if(i<3)jobs.push({series:'fault',config:{...options,mode:'home',height:18,fault:['imu','flow','range'][i]}});
 }
 return jobs;
}
function race(mj,module,config){
 const r=new BatteryRun(mj,module,config),cmd={...defaultCommand,hz:0};
 const probe=config.seed===91139?new ContactProbe(r,5):null,loads=[];
 try{
  r.recordSupport=true;
  const start=sha(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel)]));
  let supported=0,observed=0,lastFrame=0,maxSwing=0,allFeet=0;
  while(r.ticks<(config.mode==='incline'?9000:18000)&&!r.cutout&&!r.fallen){
   if(probe&&r.ticks%10===0){
    const d=probe.sample();
    loads.push({t:r.time,station_mm:1000*(r.data.qpos[0]-r.start[0]),motor_nm:d.motor_nm,cap_nm:d.motor_range_nm[1],
     left_rear_n:r.data.sensordata[2],contacts:d.contacts.map(c=>({part:c.part,surface:c.surface,vertical_n:c.force_n[2],lever_mm:c.lever_mm}))});
   }
   r.tick(cmd);
   if(lastFrame===r.history.length)continue;
   ++lastFrame;
   if(r.policy.crawlMask){
    const m=r.policy.crawlMask();assert.ok([0,1,2,4,8].includes(m));allFeet|=m;maxSwing=Math.max(maxSwing,Number(m!==0));
   }
   const f=r.history.at(-1);
   if(f.time>=1){observed++;supported+=Number(f.support.filter(v=>v[2]>.15).length>=3);}
  }
  if(r.policy.crawlMask&&!r.cutout&&!r.fallen)assert.equal(allFeet,15);
  const v=r.report(),score=r.routeResult();
  return {start,passed:score.passed,issues:score.issues,forward_mm:v.forward_mm,lateral_mm:v.max_lateral_mm,sill_s:v.sill_cleared_s,
   frames:lastFrame,peak_tilt_deg:v.max_tilt_deg,cutout:r.cutout,peak_nm:v.peak_Nm,at_limit_pct:v.at_limit_pct,
   three_loaded_frames:supported,observed_frames:observed,...(r.policy.crawlMask?{max_planned_swing:maxSwing,feet_used:allFeet}:{}),loads};
 }finally{probe?.dispose();r.dispose();}
}
function maneuvers(mj,module,base){
 const results=[];
 for(const axis of ['forward','side','yaw'])for(const sign of [1,-1]){
  const r=new BatteryRun(mj,module,{...base,mode:'flat',height:0,revision:'crawl-v1'});
  try{
   const cmd={...defaultCommand,forward:0,side:0,yaw:0,hz:0,[axis]:sign},start=r.data.qpos.slice(0,2);
   const m=9*r.index.chassis,heading=()=>Math.atan2(r.data.xmat[m+3],r.data.xmat[m]);
   const first=heading();
   while(r.ticks<4000&&!r.cutout&&!r.fallen)r.tick(cmd);
   const dx=1000*(r.data.qpos[0]-start[0]),dy=1000*(r.data.qpos[1]-start[1]);
   const v={axis,sign,seconds:r.time,forward_mm:Math.round(dx*Math.cos(first)+dy*Math.sin(first)),
    side_mm:Math.round(-dx*Math.sin(first)+dy*Math.cos(first)),yaw_deg:(heading()-first)*180/Math.PI};
   assert.ok(!r.cutout&&!r.fallen&&r.ticks===4000);
   assert.ok(sign*v[{forward:'forward_mm',side:'side_mm',yaw:'yaw_deg'}[axis]]>40);
   results.push(v);
  }finally{r.dispose();}
 }
 return results;
}
if(!isMainThread){
 const mj=await load();
 const modules=Object.fromEntries(Object.entries(profiles).map(([k,[,file]])=>[k,new WebAssembly.Module(read(file))]));
 for(const [i,row] of workerData){
  const runs={};
  for(const [k,[revision]] of Object.entries(profiles))runs[k]=race(mj,modules[k],{...row.config,revision});
  assert.equal(runs.edge.start,runs.crawl.start);
  // Compare the same section of the yard, from first to last base position during the final 0.4 s before the old cutout.
  if(runs.edge.loads.length){
   const final=runs.edge.loads.slice(-20),stations=final.map(v=>v.station_mm),lo=Math.min(...stations),hi=Math.max(...stations);
   row.near_failure={station_mm:[lo,hi]};
   for(const [k,r] of Object.entries(runs)){
    const s=k==='edge'?final:r.loads.filter(v=>v.station_mm>=lo&&v.station_mm<=hi);
    const cs=s.flatMap(v=>v.contacts);
    row.near_failure[k]={frames:s.length,at_positive_limit:s.filter(v=>Math.abs(v.motor_nm-v.cap_nm)<.001).length,
     rear_left_unloaded:s.filter(v=>v.left_rear_n<=.15).length,mean_absolute_motor_nm:s.reduce((a,v)=>a+Math.abs(v.motor_nm),0)/s.length,
     surfaces:[...new Set(cs.map(c=>c.surface))],parts:[...new Set(cs.map(c=>c.part))],
     vertical_force_n:cs.length?[Math.min(...cs.map(c=>c.vertical_n)),Math.max(...cs.map(c=>c.vertical_n))]:null};
   }
  }
  for(const r of Object.values(runs))delete r.loads;
  parentPort.postMessage([i,{...row,runs}]);
 }
}else{
 const jobs=cases(),rows=Array(jobs.length);
 await Promise.all(Array.from({length:3},(_,i)=>new Promise((resolve,reject)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:jobs.map((row,j)=>[j,row]).filter(([j])=>j%3===i)});
  w.on('message',([j,row])=>{rows[j]=row;console.log(j,row.series,row.config.mode,row.config.seed,row.runs.edge.passed,row.runs.crawl.passed,row.runs.crawl.forward_mm);});
  w.once('error',reject);w.once('exit',c=>c?reject(Error('worker '+c)):resolve());
 })));
 const files=['crawl-trials.mjs','src/battery.mjs','src/support.mjs','src/run.mjs','src/world.mjs','src/arm-start.mjs','src/contact-probe.mjs',
  '../controller/include/EdgeSwing.h','../controller/include/TerrainController.h','../controller/policy.cpp','edge-swing.wasm','crawl.wasm'];
 const mj=await load(),directions=maneuvers(mj,new WebAssembly.Module(read('crawl.wasm')),rows[0].config);
 fs.writeFileSync(new URL('../checks/crawl_routes.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),maneuvers:directions,
  hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),rows},null,2)+'\n');
}
