// Paired, closed-loop physics trials of the experimental descent rule and its unmodified baseline.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';

const read=f=>fs.readFileSync(new URL(f,import.meta.url)),hash=v=>createHash('sha256').update(v).digest('hex');
function cases(){
 const old=JSON.parse(read('../checks/traverse.json')).rows;
 const past=old.filter(r=>r.series==='new');
 const development=[[193478,14],[193891,-15],[193537,15],[193773,12],[193478,-14],[134089,-18],[134093,18]];
 const result=development.map(([seed,height])=>({group:'development',config:old.find(r=>r.config.mode==='crossing'&&
   r.config.seed===seed&&r.config.height===height).config}));
 for(let i=0;i<15;i++){
  const example=past.find(r=>r.config.mode==='crossing'&&r.config.seed===193301+59*(i*7%12)).config;
  const base={...example,seed:247601+101*i};
  delete base.armPose;
  for(const sign of [-1,1])result.push({group:'fresh',config:{...base,mode:'crossing',height:sign*[10,12,14,15,18][i%5]}});
  if(i<6)for(const mode of ['home','yard'])result.push({group:'fresh',config:{...base,mode,height:[15,18,20,23,25,18][i]}});
 }
 return result;
}
function trial(mj,wasm,config){
 const r=new BatteryRun(mj,wasm,config);
 try{
  const start=hash(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel),r.config.armPose]));
  const end=r.crossing?40000:18000;
  let last=0,peak=0,maxSlew=0,previous=Array(12).fill(0),firstChange=null;
  while(r.ticks<end&&!r.fallen&&!r.cutout){
   r.tick({...defaultCommand,hz:0});
   if(r.history.length===last)continue;
   last=r.history.length;
   const f=r.history.at(-1),shift=r.policy.descentShift?.()??0;
   if(firstChange===null&&shift>0)firstChange={s:f.time,fore:r.policy.planeFore(),pitch:f.out.pitch,
      knee_lag_deg:[2,5].map(j=>previous[j]-f.measured[j])};
   peak=Math.max(peak,shift);maxSlew=Math.max(maxSlew,...previous.map((v,j)=>Math.abs(v-f.out.angles[j])));previous=f.out.angles;
  }
  const score=r.routeResult(),rep=r.report();
  return {start,passed:score.passed,issues:score.issues,forward_mm:rep.forward_mm,max_lateral_mm:rep.max_lateral_mm,
    cutout:rep.cutout,exit_s:score.exit_s??null,off_side:score.off_side??null,max_slew_deg:maxSlew,
    first_shift:firstChange,max_shift_mm:peak,frames:last};
 }finally{r.dispose();}
}
const profiles={traverse:'traverse-v1',descent:'descent-v1'};
if(isMainThread){
 const args=process.argv.slice(2);
 let inputs;
 if(args.length===1&&['demo','counterexample'].includes(args[0])){
  const seed=args[0]==='demo'?193478:247803;
  inputs=[cases().find(r=>r.config.seed===seed&&r.config.height===14&&r.config.mode==='crossing')];
 }else if(args.length){
  const [mode,num,level]=args,seed=Number(num),height=Number(level);
  if(args.length!==3||!['crossing','home','yard'].includes(mode)||!Number.isSafeInteger(seed)||seed<0||seed>0xffffffff||
     !Number.isFinite(height)||(mode==='crossing'?Math.abs(height)>25:height<1||height>40))throw Error('Usage: node lab/descent-trials.mjs [demo | counterexample | crossing|home|yard SEED HEIGHT]');
  inputs=[{group:'interactive',config:{mode,seed,height,armStart:'checked',armSupport:'feet',armRelease:'gentle',shoulder:'printed',
    footProfile:'ring',packGrams:80,mass:nominalMass('printed')+deckMassChange,voltage:11.1,scanMs:5,varied:true}}];
 }else inputs=cases();
 const rows=Array(inputs.length),workers=Math.min(3,inputs.length);
 await Promise.all(Array.from({length:workers},(_,i)=>new Promise((resolve,reject)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:inputs.map((v,j)=>[j,v]).filter(([j])=>j%workers===i)});
  w.on('message',([j,row])=>{rows[j]=row;console.log(row.config.mode,row.config.seed,row.config.height,row.runs.traverse.passed,row.runs.descent.passed);});
  w.on('error',reject);w.on('exit',code=>code?reject(Error('worker '+code)):resolve());
 })));
 if(args.length)console.log(JSON.stringify(rows[0],null,2));
 else{
  const names=['descent-trials.mjs','src/run.mjs','src/battery.mjs','src/arm-start.mjs','src/crossing.mjs','src/world.mjs','traverse.wasm','descent.wasm',
    '../controller/include/Descent.h','../controller/include/AutoGait.h','../controller/include/TerrainController.h','../controller/policy.cpp'];
  const hashes=Object.fromEntries(names.map(name=>[name,hash(read(name))]));
  fs.writeFileSync(new URL('../checks/descent.json',import.meta.url),JSON.stringify({engine:(await load()).mj_versionString(),
    physical_tests:0,hashes,rows},null,2)+'\n');
 }
}else{
 const mj=await load(),modules=Object.fromEntries(Object.keys(profiles).map(k=>[k,new WebAssembly.Module(read(k+'.wasm'))]));
 for(const [j,item] of workerData){
  const runs=Object.fromEntries(Object.entries(profiles).map(([k,revision])=>[k,trial(mj,modules[k],{...item.config,revision})]));
  assert.equal(runs.traverse.start,runs.descent.start);
  assert.ok(Object.values(runs).every(v=>v.max_slew_deg<3.201));
  parentPort.postMessage([j,{...item,runs}]);
 }
}
