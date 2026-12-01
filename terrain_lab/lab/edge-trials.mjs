import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import fs from 'node:fs';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';

const read=f=>fs.readFileSync(new URL(f,import.meta.url)),sha=x=>createHash('sha256').update(x).digest('hex');
const profiles={park:['bank-stop-v1','arm-start.wasm'],high:['swing-clearance-v1','swing-clearance.wasm'],auto:['edge-swing-v1','edge-swing.wasm']};
function cases(){
 const battery=JSON.parse(read('../checks/battery_routes.json'));
 const rows=battery.rows.filter(r=>r.config.mode==='home'&&[82009,82021].includes(r.config.seed)||r.config.mode==='yard'&&r.config.seed===52237)
  .map(r=>({series:'development',config:{...r.config,mass:r.runs[100].mass_kg,packGrams:100}}));
 for(const [i,seed] of [91103,91117,91121,91129,91139,91141,91153,91159,91163,91183,91193,91199].entries()){
  const grams=[100,80,60,100][i%4],mass=nominalMass('printed')+deckMassChange+(grams-80)/1000;
  const base={seed,varied:true,mass,packGrams:grams,shoulder:'printed',armStart:'checked',armRelease:'gentle',armSupport:'feet',
   bankStart:'surface',footProfile:i%2?'sphere':'ring',scanMs:5,voltage:[10.5,11.1,11.7][i%3]};
  for(const mode of ['home','yard']){
   const config={...base,mode,height:(mode==='home'?[15,18,20,23,25]:[12,16,18,22,25])[i%5]};
   rows.push({series:'validation',config});
   if(mode==='yard'&&i<6)rows.push({series:'approach',shift:.38,config});
   if(i>=6&&i<=8)rows.push({series:'range_bias',config:{...config,frontBias:i%2?3:-3,downBias:i%2?-2:2}});
  }
  if(i<4)rows.push({series:'bank',config:{...base,mode:'incline',height:[-12,12,-18,18][i]}});
  if(i<3)rows.push({series:'fault',config:{...base,mode:'home',height:20,fault:['range','imu','flow'][i]}});
 }
 return rows;
}
// Lengthen the flat approach to the yard. Move both fixed soil and the initial poses
// of loose stones before the motor-off placement phase. The policy gets only its sensors.
function approachEngine(mj,dx){
 if(!dx)return mj;
 return Object.create(mj,{MjModel:{value:{from_xml_string(xml){
  let count=0;
  const shifted=xml.replace(/(<(?:geom name="soil[^"]+"|body name="b_loose[^"]+")[^>]*? pos=")([-.\d]+) /g,(_,head,x)=>{
   count++;return head+(Number(x)+dx).toFixed(7)+' ';
  });
  assert.equal(count,17*11+12);
  return mj.MjModel.from_xml_string(shifted);
 }}}});
}
function trial(mj,wasm,config,dx){
 const r=new BatteryRun(approachEngine(mj,dx),wasm,config);
 try{
  if(dx){
   for(const s of r.shapes.filter(s=>s.loose||s.name.startsWith('soil'))){
    s.pos[0]+=dx;
    const index=s.loose?r.index['b_'+s.name]:mj.mj_name2id(r.model,mj.mjtObj.mjOBJ_GEOM.value,s.name);
    const actual=(s.loose?r.model.body_pos:r.model.geom_pos)[3*index];
    assert.ok(Math.abs(actual-s.pos[0])<1e-6);
   }
   r.finishX+=dx;
  }
  const start=sha(JSON.stringify([r.shapes,Array.from(r.data.qpos),Array.from(r.data.qvel)]));
  const cmd={...defaultCommand,hz:0},limit=config.mode==='incline'?9000:18000;
  let seen=0,on=false,activeFrames=0;
  const switches=[],trace=createHash('sha256');
  while(r.ticks<limit&&!r.cutout&&!r.fallen){
   r.tick(cmd);
   if(seen===r.history.length)continue;
   seen++;
   const f=r.history.at(-1);
   trace.update(JSON.stringify([f.measured,f.raw,f.out.angles,f.out.state,f.out.reason]));
   if(r.policy.edgeShape){
    const selected=!!r.policy.edgeShape();
    if(selected)activeFrames++;
    if(selected!==on)switches.push({time_s:f.time,delayed:selected,state:f.out.state,reason:f.out.reason,
     relief_mm:f.out.relief,rise_mm:r.policy.localRise(),forward_mm_s:f.out.speed,valid:f.out.valid});
    on=selected;
   }
  }
  const score=r.routeResult(),v=r.report();
  return {start,sensor_target_sha256:trace.digest('hex'),frames:seen,active_frames:activeFrames,switches,
   passed:score.passed,issues:score.issues,forward_mm:v.forward_mm,side_mm:v.max_lateral_mm,
   sill_s:v.sill_cleared_s,cutout:r.cutout,peak_tilt_deg:v.max_tilt_deg};
 }finally{r.dispose();}
}
if(!isMainThread){
 const mj=await load(),modules=Object.fromEntries(Object.entries(profiles).map(([k,[,file]])=>[k,new WebAssembly.Module(read(file))]));
 for(const [index,row] of workerData){
  const runs={};
  for(const [key,[revision]] of Object.entries(profiles))runs[key]=trial(mj,modules[key],{...row.config,revision},row.shift);
  assert.equal(new Set(Object.values(runs).map(r=>r.start)).size,1);
  if(!runs.auto.active_frames)assert.equal(runs.auto.sensor_target_sha256,runs.park.sensor_target_sha256);
  parentPort.postMessage([index,{...row,runs}]);
 }
}else{
 const inputs=cases(),rows=Array(inputs.length);
 await Promise.all(Array.from({length:3},(_,i)=>new Promise((resolve,reject)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:inputs.map((v,j)=>[j,v]).filter(([j])=>j%3===i)});
  w.on('message',([j,r])=>{rows[j]=r;console.log(j,r.series,r.config.mode,r.config.seed,...Object.values(r.runs).map(v=>Number(v.passed)),r.runs.auto.active_frames);});
  w.once('error',reject);w.once('exit',c=>c?reject(Error('worker '+c)):resolve());
 })));
 const hashes=['edge-trials.mjs','src/run.mjs','src/battery.mjs','src/world.mjs','src/arm-start.mjs','../controller/include/EdgeSwing.h',
  '../controller/include/TerrainController.h','../checks/battery_routes.json',...Object.values(profiles).map(p=>p[1])];
 const mj=await load();
 fs.writeFileSync(new URL('../checks/edge_swing.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),physical_tests:0,
  hashes:Object.fromEntries(hashes.map(p=>[p,sha(read(p))])),rows},null,2)+'\n');
}
