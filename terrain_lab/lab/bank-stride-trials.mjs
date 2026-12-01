// Frozen gait comparison. Contact measurements are recorded outside the controller.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {nominalMass} from './src/world.mjs';
import {defaultCommand} from './src/run.mjs';
import {runWithPadSlip,validPadSlip} from './src/pad-slip.mjs';

const read=name=>fs.readFileSync(new URL(name,import.meta.url));
const hash=bytes=>createHash('sha256').update(bytes).digest('hex');
const mass=nominalMass('printed')+deckMassChange;
const voltage=[11.1,11.1,11.7,11.1,11.7,11.7,11.7,10.5,10.5,10.5,10.5,11.1];
function configuration(seed,packGrams,footProfile,voltage){
 return {seed,packGrams,voltage,footProfile,mass:mass+(packGrams-80)/1000,armStart:'checked',
  armSupport:'feet',armRelease:'gentle',shoulder:'printed',varied:true,scanMs:5};
}
function cases(){
 const jobs=[];
 for(const base of [configuration(248510,80,'sphere',10.5),configuration(248005,100,'ring',11.7)])
  for(const height of [-18,18])jobs.push({series:'development',config:{...base,mode:'crossing',height}});
 for(let i=0;i<12;i++){
  const base=configuration(323111+113*i,[80,100,60][i%3],i%2?'sphere':'ring',voltage[i]);
  const levels=i<6?[18,[10,12,14,15,12,15][i]]:[18];
  for(const angle of levels)for(const sign of [-1,1])
   jobs.push({series:'fresh',config:{...base,mode:'crossing',height:angle*sign}});
  if(i<8)for(const mode of ['home','yard'])jobs.push({series:'fresh',config:{...base,mode,height:[15,18,20,25,12,15,18,23][i]}});
 }
 return jobs;
}
function trial(mj,wasm,settings){
 const r=new BatteryRun(mj,wasm,settings);
 try{
  const start=hash(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel),r.config.armPose]));
  const edge_s=runWithPadSlip(r,{...defaultCommand,hz:0});
  let peakLag=0,peakSlew=0,n=0,slide=0,lateral=0,load=0,previous=Array(12).fill(0);
  const capture=[];
  for(const f of r.history){
   assert.ok(validPadSlip(f.padSlip));
   peakLag=Math.max(peakLag,...previous.map((a,j)=>Math.abs(a-f.measured[j])));
   peakSlew=Math.max(peakSlew,...previous.map((a,j)=>Math.abs(a-f.out.angles[j])));previous=f.out.angles;
   // Classify using the course and robot position for scoring only.
   if(!r.crossing||f.qpos[0]<r.crossing.shape.entry||f.qpos[0]>r.crossing.shape.exit)continue;
   let weight=0;for(const foot of f.padSlip){
    if(!foot)continue;
    const [normal,speed,side]=foot;weight+=normal;slide+=normal*speed;lateral+=normal*side;
   }
   if(weight>0)n++;load+=weight;
   if(edge_s!==null&&Math.abs(f.time-edge_s)<.05)capture.push({t:f.time,xy_mm:f.qpos.slice(0,2).map(x=>Math.round(x*1000)),
    pad_slip:f.padSlip,largest_tracking_error_deg:Math.max(...f.out.angles.map((a,j)=>Math.abs(a-f.measured[j])))});
  }
  const score=r.routeResult(),rep=r.report();
  return {start,passed:score.passed,issues:score.issues,first_foot_off_edge_s:edge_s,edge_window:capture,
   forward_mm:rep.forward_mm,max_lateral_mm:rep.max_lateral_mm,cutout:rep.cutout,peak_torque_nm:rep.peak_Nm,
   at_limit_pct:rep.at_limit_pct,exit_s:score.exit_s??null,frames:r.history.length,peak_lag_deg:peakLag,peak_slew_deg:peakSlew,
   samples_loaded_on_crossing:n,weighted_slip_mm_s:load?slide/load:null,weighted_side_slip_mm_s:load?lateral/load:null};
 }finally{r.dispose();}
}
const profiles={'traverse-v1':'traverse.wasm','bank-stride-v1':'bank-stride.wasm'};
if(isMainThread){
 let jobs=cases();
 if(process.argv.includes('--example'))jobs=jobs.filter(j=>j.config.seed===248510&&j.config.height===18);
 const rows=Array(jobs.length),count=Math.min(3,jobs.length);
 await Promise.all(Array.from({length:count},(_,i)=>new Promise((ok,fail)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:jobs.map((j,k)=>[k,j]).filter(([k])=>k%count===i)});
  w.on('message',([k,r])=>{rows[k]=r;console.log(k,r.config.mode,r.config.height,...Object.values(r.runs).map(x=>x.passed));});
  w.on('error',fail);w.on('exit',c=>c?fail(Error('worker '+c)):ok());
 })));
 if(jobs.length===1)console.log(JSON.stringify(rows[0],null,2));
 else{
  const names=['bank-stride-trials.mjs','src/pad-slip.mjs','src/battery.mjs','src/arm-start.mjs','src/run.mjs',
   'src/world.mjs','src/crossing.mjs','traverse.wasm','bank-stride.wasm','../controller/include/TerrainController.h',
   '../controller/include/AutoGait.h','../controller/include/BankStride.h','../controller/policy.cpp'];
  fs.writeFileSync(new URL('../checks/bank_stride.json',import.meta.url),JSON.stringify({physical_tests:0,
   engine:(await load()).mj_versionString(),hashes:Object.fromEntries(names.map(n=>[n,hash(read(n))])),rows},null,2)+'\n');
 }
}else{
 const mj=await load(),modules=Object.fromEntries(Object.entries(profiles).map(([k,f])=>[k,new WebAssembly.Module(read(f))]));
 for(const [k,input] of workerData){
  const runs=Object.fromEntries(Object.entries(modules).map(([revision,w])=>[revision,trial(mj,w,{...input.config,revision})]));
  const [old,current]=Object.values(runs);
  assert.equal(old.start,current.start);assert.ok(old.peak_slew_deg<3.201&&current.peak_slew_deg<3.201);
  parentPort.postMessage([k,{...input,runs}]);
 }
}
