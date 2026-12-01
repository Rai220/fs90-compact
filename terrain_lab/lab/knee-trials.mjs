// Paired trials. Both robots receive the same sensor model, placement and command.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const digest=b=>createHash('sha256').update(b).digest('hex');
const shared={revision:'bank-stop-v1',shoulder:'printed',armStart:'checked',armSupport:'feet',armRelease:'gentle',scanMs:5,bankStart:'surface'};
function scenarios(){
 const known=JSON.parse(read('../checks/arm_start.json')).validation.map(c=>({series:'previous',config:c.config}));
 const fresh=[];
 // New seeds fixed before measuring the knee controller. Voltages, load and height vary independently of the outcome.
 const seeds=[62003,62011,62017,62039,62047,62053,62057,62071,62081,62099,62119,62129,62131,62137,62141,62143];
 for(const [i,seed] of seeds.entries())for(const mode of ['home','yard','incline']){
  const height=({home:[15,18,20],yard:[12,16,18],incline:[-18,12,18,-12]})[mode];
  fresh.push({series:'fresh',config:{mode,seed,height:height[i%height.length],varied:true,
   mass:nominalMass('printed')+[0,.06][i%2],voltage:[10.5,11.1,11.7][Math.floor(i/2)%3]}});
 }
 const rough=[];
 for(const [i,seed] of [67103,67111,67121,67129,67139,67141,67153,67157,67169,67181,67187,67189].entries()){
  for(const mode of ['home','yard'])rough.push({series:'larger_obstacles',config:{mode,seed,varied:true,
   height:mode==='home'?[20,23,25][i%3]:[18,22,26][i%3],
   mass:nominalMass('printed')+(i%2)*.06,voltage:[10.5,11.1][Math.floor(i/2)%2]}});
 }
 const tile={format:'terrain-grip-1',samples:[{material:'tile',normal_g:350,pull_gf:[63,70,77],source:'example',note:''}]};
 return [...known,...fresh,...rough,...[42,101].map(seed=>({series:'slick',config:{mode:'home',seed,height:20,voltage:10.5,footGrip:tile}}))];
}
function measure(mj,wasm,config,kneeCadence,diagnosis){
 const r=new Run(mj,wasm,{...shared,...config,kneeCadence});
 const command={...defaultCommand,hz:0};
 try{
  const start=digest(new Uint8Array(r.data.qpos.slice().buffer));
  const maxTicks=config.mode==='incline'?9000:18000;
  while(r.ticks<maxTicks&&!r.cutout&&!r.fallen)r.tick(command);
  const score=r.routeResult(),v=r.report();
  let episode=null;const events=[],critical=[],frames=r.history;
  for(let i=0;i<frames.length;i++){
   const f=frames[i],prev=frames[i-1],cause=f.kneeCadence;
   if(i&&diagnosis&&f.time>=9.66&&f.time<=10.14)critical.push({t:f.time,
    target_deg:f.out.angles[5],encoder_deg:f.measured[5],moment_nm:f.effort[5],rate_hz:f.command.hz});
   if(!cause)continue;
   assert.ok(f.command.hz<=cause.baseHz+.00001&&f.command.hz>0);
   if(cause.legs){
    if(!episode){
     const joints=[2,5,8,11].filter((j,n)=>cause.legs&(1<<n));
     const errors=joints.map(j=>prev.out.angles[j]-f.measured[j]);
     assert.ok(errors.every(x=>x>16));
     episode={start_s:f.time,end_s:f.time,joints:joints.map(j=>j+1),error_deg:errors,min_hz:f.command.hz};
     events.push(episode);
    }
    episode.end_s=f.time;episode.min_hz=Math.min(episode.min_hz,f.command.hz);
   }else episode=null;
  }
  const first=frames[0];
  return {passed:score.passed,issues:score.issues,forward_mm:v.forward_mm,lateral_mm:v.max_lateral_mm,
   max_tilt_deg:v.max_tilt_deg,at_limit_pct:v.at_limit_pct,seconds:r.time,frames:frames.length,cutout:r.cutout,
   first_pose_sha256:start,first_sensors_sha256:digest(JSON.stringify([first.measured,first.raw])),events,
   ...(diagnosis?{knee_window:critical}:{})};
 }finally{r.dispose();}
}
if(isMainThread){
 const jobs=scenarios(),groups=Array.from({length:3},(_,i)=>jobs.filter((_,j)=>j%3===i));
 const results=await Promise.all(groups.map(group=>new Promise((ok,fail)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:group});
  w.once('message',ok);w.once('error',fail);w.once('exit',code=>{if(code)fail(Error('worker exit '+code));});
 })));
 const rows=results.flat().sort((a,b)=>a.series.localeCompare(b.series)||a.config.seed-b.config.seed||a.config.mode.localeCompare(b.config.mode));
 const counts={};
 for(const c of rows){
  const a=c.slope,b=c.knee;
  assert.equal(a.first_pose_sha256,b.first_pose_sha256);assert.equal(a.first_sensors_sha256,b.first_sensors_sha256);
  const key=c.series+'_'+c.config.mode;
  const s=counts[key]??={trials:0,slope:0,knee:0,gains:0,losses:0,triggered:0};
  ++s.trials;s.slope+=+a.passed;s.knee+=+b.passed;s.gains+=+(!a.passed&&b.passed);s.losses+=+(a.passed&&!b.passed);s.triggered+=+(b.events.length>0);
 }
 const files=['knee-trials.mjs','src/run.mjs','src/arm-start.mjs','src/cadence.mjs','src/world.mjs','src/geometry.json','src/inertia.json','arm-start.wasm','../controller/include/KneeCadence.h'];
 const hashes=Object.fromEntries(files.map(p=>[p,digest(read(p))]));
 fs.writeFileSync(new URL('../checks/knee_cadence.json',import.meta.url),JSON.stringify({physical_tests:0,
  engine:JSON.parse(read('node_modules/@mujoco/mujoco/package.json')).version,hashes,counts,rows},null,2)+'\n');
 console.log(counts);
}else{
 const mj=await load(),wasm=new WebAssembly.Module(read('arm-start.wasm')),rows=[];
 for(const {config,series} of workerData){
  const diagnosis=config.mode==='yard'&&config.seed===52237;
  rows.push({config:{...shared,...config},series,slope:measure(mj,wasm,config,false,diagnosis),knee:measure(mj,wasm,config,true,diagnosis)});
 }
 parentPort.postMessage(rows);
}
