import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import fs from 'node:fs';
import load from '@mujoco/mujoco';
import {BatteryRun,deckMassChange,fittedChassis} from './src/battery.mjs';
import {defaultCommand} from './src/run.mjs';
import {nominalMass} from './src/world.mjs';
import cad from '../checks/cad_inertia.json' with {type:'json'};

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const mj=await load(),wasm=new WebAssembly.Module(read('arm-start.wasm')),clearance=new WebAssembly.Module(read('swing-clearance.wasm'));
const nominal=nominalMass('printed'),axisRef=cad.bodies.chassis;
function near(a,b,tol){assert.ok(Math.abs(a-b)<tol,JSON.stringify([a,b,tol]));}
function evaluate(base,grams){
 const mass=nominal+(grams===null?0:deckMassChange+(grams-80)/1000);
 const config={...base,mass,...(grams===null?{}:{packGrams:grams})};
 const run=new BatteryRun(mj,config.revision==='swing-clearance-v1'?clearance:wasm,config);
 try{
  const j=run.index.chassis,m=run.model,actualMass=m.body_mass[j];
  const centre=Array.from(m.body_ipos.subarray(3*j,3*j+3));
  near(m.body_subtreemass[j],mass,1e-6);
  if(grams!==null){
   const dm=(grams-80)/1000,expect=axisRef.mass_kg+dm;
   near(actualMass,expect,1e-7);
   const check=fittedChassis(actualMass,grams);
   check.centre.forEach((v,i)=>near(v,centre[i],1e-9));
   if(grams===80)centre.forEach((v,i)=>near(v,axisRef.com_m[i],1e-9));
   // Recover the full tensor from MuJoCo's compiled principal axes and moments.
   const [w,x,y,z]=m.body_iquat.subarray(4*j,4*j+4);
   const rot=[[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
    [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
    [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]];
   const diag=m.body_inertia.subarray(3*j,3*j+3);
   for(const [k,[a,b]] of [[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]].entries()){
    const element=rot[a].reduce((s,v,i)=>s+v*rot[b][i]*diag[i],0);
    near(element,check.inertia[k],1e-8);
   }
  }
  const start=sha(JSON.stringify([Array.from(run.data.qpos),Array.from(run.data.qvel)]));
  const cmd={...defaultCommand,hz:0,forward:1};
  while(run.ticks<18000&&!run.cutout&&!run.fallen)run.tick(cmd);
  const score=run.routeResult(),summary=run.report();
  return {mass_kg:mass,chassis_mass_kg:actualMass,chassis_center_mm:centre.map(v=>v*1000),
   passed:score.passed,distance_mm:summary.forward_mm,issues:score.issues,cutout:run.cutout,
   all_feet_over_sill_s:summary.sill_cleared_s,start_sha256:start,terrain_sha256:sha(JSON.stringify(run.shapes))};
 }finally{run.dispose();}
}
const rows=[];
for(const mode of ['home','yard']){
 const tracking=mode==='home'?73127:52237;
 for(const [i,seed] of [tracking,82001,82003,82007,82009,82013,82021].entries()){
  const config={mode,seed,varied:true,height:mode==='home'?[23,15,18,20][i%4]:[18,12,16,18][i%4],
   footProfile:i===0?(mode==='home'?'ring':'sphere'):(i%2?'sphere':'ring'),voltage:[mode==='home'?10.5:11.1,10.5,11.1,11.7][i%4],
   shoulder:'printed',revision:'bank-stop-v1',armStart:'checked',armSupport:'feet',armRelease:'gentle',bankStart:'surface',scanMs:5};
  const runs={reference:evaluate(config,null)};
  for(const grams of [60,80,100])runs[grams]=evaluate(config,grams);
  assert.equal(new Set(Object.values(runs).map(r=>r.terrain_sha256)).size,1);
  assert.ok(runs[60].chassis_center_mm[0]>runs[80].chassis_center_mm[0]&&runs[80].chassis_center_mm[0]>runs[100].chassis_center_mm[0]);
  const heavy_high_step=evaluate({...config,revision:'swing-clearance-v1'},100);
  assert.equal(heavy_high_step.start_sha256,runs[100].start_sha256);
  assert.equal(heavy_high_step.terrain_sha256,runs[100].terrain_sha256);
  rows.push({series:i?'fresh':'known',config,runs,heavy_high_step});
  console.log(mode,seed,...[60,80,100,'reference'].map(k=>[runs[k].passed,runs[k].distance_mm]));
 }
}
const files=['battery-trials.mjs','src/battery.mjs','src/power-run.mjs','src/run.mjs','src/world.mjs','src/inertia.json','src/geometry.json','src/shoulder-inertia.json','arm-start.wasm','swing-clearance.wasm','../checks/cad_inertia.json','../checks/battery_fit.json'];
fs.writeFileSync(new URL('../checks/battery_routes.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),
 physical_tests:0,hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),rows},null,2)+'\n');
