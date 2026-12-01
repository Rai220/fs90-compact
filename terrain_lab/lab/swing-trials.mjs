// The two controllers receive the same initial joint state, observation, terrain and user commands.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import {Worker,isMainThread,parentPort,workerData} from 'node:worker_threads';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=value=>createHash('sha256').update(value).digest('hex');
const common={shoulder:'printed',armStart:'checked',armSupport:'feet',armRelease:'gentle',scanMs:5,bankStart:'surface'};
const versions={original:['bank-stop-v1','arm-start.wasm'],clearance:['swing-clearance-v1','swing-clearance.wasm']};
function scenarios(){
 const feet=JSON.parse(read('../checks/foot_profiles.json')).rows;
 const knee=JSON.parse(read('../checks/knee_cadence.json')).rows;
 const chosen=feet.filter(r=>r.series==='tracking').map(r=>({...r.config,footProfile:'sphere'}));
 chosen.push({...feet.find(r=>r.config.seed===73127&&r.config.mode==='home').config,footProfile:'ring'});
 chosen.push({...knee.find(r=>r.config.seed===67139&&r.config.mode==='home').config,kneeCadence:true});
 const rows=chosen.map(config=>({series:'development',config}));
 for(const r of knee.filter(r=>r.series==='slick'))rows.push({series:'low_grip',config:r.config});
 const heights={home:[15,20,23,25],yard:[12,18,22,26],incline:[12,-12,18,-18]};
 const seeds=[81013,81017,81019,81023,81031,81041,81043,81047,81049,81071,81077,81083];
 for(const [i,seed] of seeds.entries())for(const mode of Object.keys(heights))for(const footProfile of ['sphere','ring']){
  rows.push({series:'validation',config:{...common,mode,seed,height:heights[mode][i%4],varied:true,footProfile,
   mass:nominalMass('printed')+(i%2)*.06,voltage:[10.5,11.1,11.7][Math.floor(i/2)%3]}});
 }
 return rows;
}
// External witness at the actual leading face. The controller never receives these measurements.
function sillWitness(r){
 const {mj,model,data,sill}=r;
 const id=n=>mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM.value,n);
 const legs=['fl','fr','rl','rr'],pads=legs.map(n=>id('pad_'+n)),obstacle=id('sill');
 const edge=sill.pos[0]-sill.size[0],top=sill.pos[2]+sill.size[2],local=new mj.DoubleBuffer(6);
 const rows=legs.map(leg=>({leg,first_crossing:null,front_contact_s:null,top_contact_s:null,peak_front_normal_n:0}));
 function position(site){return Array.from(data.site_xpos.subarray(3*site,3*site+3));}
 let previous=r.footSites.map(position),lastTime=0;
 return {rows,dispose(){local.delete();},sample(){
  const now=r.time,current=r.footSites.map(position);
  for(const [i,row] of rows.entries()){
   const p=previous[i],q=current[i];
   if(!row.first_crossing&&p[0]<edge&&q[0]>=edge){
    const u=(edge-p[0])/(q[0]-p[0]),y=p[1]+u*(q[1]-p[1]);
    if(Math.abs(y-sill.pos[1])<sill.size[1])row.first_crossing={
     time_s:lastTime+u*(now-lastTime),pad_center_above_top_mm:1000*(p[2]+u*(q[2]-p[2])-top)};
   }
  }
  previous=current;lastTime=now;
  if(!current.some(p=>Math.abs(p[0]-sill.pos[0])<sill.size[0]+.012))return;
  const vec=data.contact;
  try{for(let j=0;j<vec.size();j++){
   const c=vec.get(j);
   try{
    const i=c.geom1===obstacle?pads.indexOf(c.geom2):c.geom2===obstacle?pads.indexOf(c.geom1):-1;
    if(i<0||c.efc_address<0)continue;
    const force=local.GetView();mj.mj_contactForce(model,data,j,force);
    if(force[0]<=.15)continue;
    const sign=c.geom1===obstacle?1:-1,normal=c.frame,row=rows[i];
    if(sign*normal[0]<-.7&&Math.abs(c.pos[0]-edge)<.003){
     row.front_contact_s??=now;row.peak_front_normal_n=Math.max(row.peak_front_normal_n,force[0]);
    }
    if(sign*normal[2]>.7&&Math.abs(c.pos[2]-top)<.003)row.top_contact_s??=now;
   }finally{c.delete();}
  }}finally{vec.delete();}
 }};
}
function run(mj,module,config){
 const r=new Run(mj,module,config),witness=r.sill?sillWitness(r):null;
 try{
  const start=sha(JSON.stringify([Array.from(r.data.qpos),Array.from(r.data.qvel),r.shapes]));
  const cmd={...defaultCommand,hz:0},end=config.mode==='incline'?9000:18000;
  while(r.ticks<end&&!r.fallen&&!r.cutout){r.tick(cmd);witness?.sample();}
  const route=r.routeResult(),v=r.report(),frames=r.history;
  return {frames,start,metrics:{passed:route.passed,issues:route.issues,seconds:r.time,cutout:r.cutout,
   forward_mm:v.forward_mm,max_lateral_mm:v.max_lateral_mm,max_tilt_deg:v.max_tilt_deg,at_limit_pct:v.at_limit_pct,
   sill_witness:witness?.rows,sill_cleared_s:v.sill_cleared_s,sill_top_contact:v.sill_top_contact,events:r.events}};
 }finally{witness?.dispose();r.dispose();}
}
function compare(mj,modules,config){
 const [a,b]=Object.entries(versions).map(([key,[revision]])=>run(mj,modules[key],{...config,revision}));
 assert.equal(a.start,b.start);
 let first=null,previous=null;
 const count=Math.min(a.frames.length,b.frames.length);
 for(let i=0;i<count;i++){
  const f=a.frames[i],g=b.frames[i];
  assert.deepEqual(f.command,g.command);
  assert.deepEqual(f.measured,g.measured);assert.deepEqual(f.raw,g.raw);
  if(f.out.angles.some((v,j)=>v!==g.out.angles[j])){
   assert.equal(f.out.state,2);first=i;previous=f.time;break;
  }
 }
 return {initial_state_sha256:a.start,identical_sensors_through_frame:first??count-1,
  first_changed_target_s:previous,original:a.metrics,clearance:b.metrics};
}
if(isMainThread){
 const jobs=scenarios(),parts=Array.from({length:3},(_,n)=>jobs.filter((_,i)=>i%3===n));
 const rows=(await Promise.all(parts.map(group=>new Promise((ok,fail)=>{
  const w=new Worker(new URL(import.meta.url),{workerData:group});
  w.once('message',ok);w.once('error',fail);w.once('exit',code=>{if(code)fail(Error('worker exit '+code));});
 })))).flat().sort((a,b)=>a.series.localeCompare(b.series)||a.config.seed-b.config.seed||
  a.config.mode.localeCompare(b.config.mode)||(a.config.footProfile??'sphere').localeCompare(b.config.footProfile??'sphere'));
 const counts={};
 for(const r of rows){
  const key=r.series==='validation'?r.series+'_'+r.config.mode+'_'+r.config.footProfile:r.series;
  const v=counts[key]??={pairs:0,original:0,clearance:0,gains:0,losses:0};
  v.pairs++;v.original+=+r.original.passed;v.clearance+=+r.clearance.passed;
  v.gains+=+(!r.original.passed&&r.clearance.passed);v.losses+=+(r.original.passed&&!r.clearance.passed);
 }
 const inputs=['swing-trials.mjs','src/arm-start.mjs','src/run.mjs','src/world.mjs','src/foot-profile.mjs','src/grip.mjs',
  'arm-start.wasm','swing-clearance.wasm','../controller/include/TerrainController.h','../controller/policy.cpp'];
 const report={physical_tests:0,engine:JSON.parse(read('node_modules/@mujoco/mujoco/package.json')).version,hashes:Object.fromEntries(inputs.map(p=>[p,sha(read(p))])),counts,rows};
 fs.writeFileSync(new URL('../checks/swing_clearance.json',import.meta.url),JSON.stringify(report,null,2)+'\n');
 console.log(counts);
}else{
 const mj=await load(),modules=Object.fromEntries(Object.entries(versions).map(([k,[,p]])=>[k,new WebAssembly.Module(read(p))]));
 parentPort.postMessage(workerData.map(({series,config})=>({series,config,...compare(mj,modules,config)})));
}
