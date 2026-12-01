import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import fs from 'node:fs';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';

const read=path=>fs.readFileSync(new URL(path,import.meta.url));
const hash=bytes=>createHash('sha256').update(bytes).digest('hex');
const files={before:'../checks/fixtures/before_support_step.wasm',current:'policy.wasm'};
const modules=Object.fromEntries(Object.entries(files).map(([name,file])=>[name,new WebAssembly.Module(read(file))]));
const mj=await load(),command={...defaultCommand,hz:0};
const source=read('../checks/cadence_trials.json');
// Bind the archived case records, whose values can be reproduced with a newer simulator.
const startOfCases=source.indexOf('\n  "pairs": [');assert.notEqual(startOfCases,-1);
const history=JSON.parse(source).pairs.filter(p=>p.series!=='development');
const configs=history.map(p=>({series:p.series==='final'?'diagnosis':'reference',...p.config,scanMs:2.5,groupSample:'reply'}));
// Fixed after choosing the geometry and estimator change. Use the same fresh layouts with both UART models.
for(const [i,seed] of [16411,16447,16481,16519,16553,16573,16607,16649].entries()){
 const base={seed,varied:true,mass:[1.45,1.33,1.15][i%3],voltage:[10.5,11.7,12][Math.floor(i/3)]};
 for(const bus of [{scanMs:5},{scanMs:2.5,groupSample:'reply'}]){
  const series=bus.groupSample?'fresh_group':'fresh_single';
  for(const sign of [-1,1])configs.push({series,mode:'incline',bankStart:'surface',height:sign*[12,15,10,8][i%4],...base,...bus});
  configs.push({series,mode:'home',height:[18,20,22,15][i%4],...base,...bus},
               {series,mode:'yard',height:[18,16,14,10][i%4],...base,...bus});
 }
}
// Deliberately exceed the previous course envelope with the default individual 5 ms read.
for(const [i,seed] of [19001,19037,19069,19087].entries()){
 const base={series:'extended',seed,varied:true,mass:i%2?1.45:1.33,voltage:i<2?10.5:12,scanMs:5};
 for(const sign of [-1,1])configs.push({...base,mode:'incline',bankStart:'surface',height:sign*[18,20,18,20][i]});
 configs.push({...base,mode:'home',height:[25,30,35,40][i]},
              {...base,mode:'yard',height:[24,28,32,36][i]});
}

function bankPlacement(r){
 const initial=new mj.MjData(r.model);
 try{
  mj.mj_forward(r.model,initial);
  const a=r.config.height*Math.PI/180,cos=Math.cos(a),sin=Math.sin(a);
  const pads=['fl','fr','rl','rr'].map((name,i)=>{
   const id=mj.mj_name2id(r.model,mj.mjtObj.mjOBJ_GEOM.value,'pad_'+name);
   const [,y,z]=initial.site_xpos.slice(r.footSites[i]*3,r.footSites[i]*3+3);
   return 1000*((z-r.bank.pos[2])*cos-(y-r.bank.pos[1])*sin-r.bank.size[2]-r.model.geom_size[id*3]);
  });
  const tilt=Math.acos(Math.min(1,r.data.xmat[r.index.chassis*9+8]))*180/Math.PI;
  return {pad_gap_mm:pads,settled_tilt_deg:tilt};
 }finally{initial.delete();}
}
function run(config,policy,diagnosticJoint){
 const r=new Run(mj,policy,config),window=[];
 try{
  const placement=r.bank?bankPlacement(r):null;
  if(config.bankStart==='surface')assert.ok(placement.pad_gap_mm.every(mm=>Math.abs(mm-1)<.05));
  while(r.ticks<(r.bank?9000:18000)&&!r.cutout&&!r.fallen){
   const frameAtRelease=r.ticks%10===0;
   // The same physical instant as the saved effort. Touch force is scorer-only.
   if(diagnosticJoint!==undefined&&frameAtRelease){
    window.push({time:r.time,contact_n:r.data.sensordata[Math.floor(diagnosticJoint/3)],torque_nm:r.data.actuator_force[diagnosticJoint]});
    if(window.length>20)window.shift();
   }
   r.tick(command);
  }
  const score=r.routeResult(),v=r.report();
  const result={passed:score.passed,issues:score.issues,cutout:r.cutout,seconds:r.time,forward_mm:v.forward_mm,
   max_lateral_mm:v.max_lateral_mm,sill_cleared_s:r.crossed,peak_saturation_pct:Math.max(...v.at_limit_pct)};
  if(placement)result.placement=placement;
  if(diagnosticJoint!==undefined&&r.cutout?.joint===diagnosticJoint){
   const frames=r.history.slice(-20);assert.equal(frames.length,window.length);
   result.pre_cutout=frames.map((f,i)=>{
    assert.equal(f.time,window[i].time);assert.equal(f.effort[diagnosticJoint],window[i].torque_nm);
    return {...window[i],measured_deg:f.measured[diagnosticJoint],target_deg:f.out.angles[diagnosticJoint],state:f.out.state};
   });
  }
  return result;
 }finally{r.dispose();}
}

const pairs=[];
for(const [i,{series,...config}] of configs.entries()){
 const reference=history[i]?.profiles['0'];
 const joint=series==='diagnosis'&&config.seed===14177?reference?.cutout?.joint:undefined;
 const before=run(config,modules.before,joint),current=run(config,modules.current);
 if(reference)for(const key of ['passed','cutout','max_lateral_mm','peak_saturation_pct','sill_cleared_s'])assert.deepEqual(before[key],reference[key]);
 const pair={series,config,before,current};
 if(series==='extended'&&config.mode==='incline')pair.legacy_start=run({...config,bankStart:'legacy'},modules.current);
 pairs.push(pair);
}
const hashes=Object.fromEntries(Object.entries(files).map(([k,p])=>[k,hash(read(p))]));
for(const [k,p] of Object.entries({run:'src/run.mjs',world:'src/world.mjs',geometry:'src/geometry.json',inertia:'src/inertia.json',cadence:'src/cadence.mjs'}))hashes[k]=hash(read(p));
const sum={};
for(const series of new Set(pairs.map(p=>p.series))){
 sum[series]={};
 for(const mode of ['home','yard','incline']){
  const cases=pairs.filter(p=>p.series===series&&p.config.mode===mode);
  sum[series][mode]={n:cases.length,before:cases.filter(p=>p.before.passed).length,current:cases.filter(p=>p.current.passed).length};
 }
}
fs.writeFileSync(new URL('../checks/support_step.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),hashes,cadence_reference_sha256:hash(source.subarray(startOfCases)),summary:sum,pairs},null,2));
console.log(JSON.stringify(sum,null,2));
