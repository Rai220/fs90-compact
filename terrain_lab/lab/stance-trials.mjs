import assert from 'node:assert/strict';
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {sampleSupport,supportGeometry,validSupport} from './src/support.mjs';

const read=path=>fs.readFileSync(new URL(path,import.meta.url));
const mj=await load(),policy=new WebAssembly.Module(read('policy.wasm'));
const command={...defaultCommand,hz:0};
const square=[[-20,-20,1],[-20,20,1],[20,-20,1],[20,20,1]];
assert.equal(supportGeometry(square).margin,20);
assert.equal(supportGeometry(square.map(([x,y,f])=>[x+30,y,f])).margin,-10);
const diagonal=square.map(([x,y])=>[x,y,x===y?1:0]);
assert.equal(supportGeometry(diagonal).count,2);assert.equal(supportGeometry(diagonal).margin,null);
assert.equal(supportGeometry(square.map(([x,y])=>[x,y,0])).count,0);
assert.equal(supportGeometry([[0,0,1],[10,10,1],[20,20,1],[30,30,1]]).margin,null);

const provenance=Object.fromEntries(['src/support.mjs','src/run.mjs','src/world.mjs','src/geometry.json','src/inertia.json','policy.wasm'].map(p=>[p,createHash('sha256').update(read(p)).digest('hex')]));
const archived=JSON.parse(read('../checks/support_step.json')).pairs;
const cases=archived.filter(p=>p.series==='extended'&&p.config.mode==='incline');
cases.push(...archived.filter(p=>p.series==='fresh_single'&&p.config.seed===16411));
const samples=[];
for(const {config,current} of cases){
 const r=new Run(mj,policy,config);r.recordSupport=true;
 try{
  const ticks=r.bank?9000:18000;
  while(r.ticks<ticks&&!r.fallen&&!r.cutout)r.tick(command);
  assert.deepEqual(r.routeResult().passed,current.passed);
  assert.deepEqual(r.cutout,current.cutout);assert.equal(r.report().forward_mm,current.forward_mm);
  const histogram=[0,0,0,0,0],rows=r.history;
  for(const f of rows){assert.ok(validSupport(f.support));histogram[supportGeometry(f.support).count]++;}
  const tail=rows.slice(-26).filter((f,i)=>i===0||i===25);
  samples.push({config,passed:current.passed,forward_mm:current.forward_mm,cutout:r.cutout,
   feet_in_contact_frames:histogram,final_half_second_endpoints:tail.map(f=>({time_s:f.time,feet:f.support,
     normal_sum_n:f.support.reduce((sum,foot)=>sum+foot[2],0),roll_deg:f.out.roll,encoder_slope_deg:f.out.surface,
     count:supportGeometry(f.support).count,margin_mm:supportGeometry(f.support).margin}))});
 }finally{r.dispose();}
}
// A static check independent of ground-truth pose assumptions. Verify the robot subtree
// COM against each massive link, the sensors against weight on level ground, and each
// foot offset against a world-space displacement. Exclude the 12 loose yard stones.
const staticChecks={};
for(const mode of ['flat','yard']){
 const r=new Run(mj,policy,{mode});try{
  const d=r.data,m=r.model,ids=Object.entries(r.index).filter(([name])=>!name.startsWith('b_')).map(([,id])=>id);
  assert.equal(ids.length,13);
  const weight=ids.reduce((sum,id)=>sum+m.body_mass[id],0);
  const com=[0,1,2].map(j=>ids.reduce((sum,id)=>sum+m.body_mass[id]*d.xipos[3*id+j],0)/weight);
  const center=d.subtree_com.subarray(3*r.index.chassis,3*r.index.chassis+3);
  assert.ok(Math.max(...com.map((v,i)=>Math.abs(v-center[i])))<1e-12);
  const feet=sampleSupport(r),g=supportGeometry(feet);
  for(const [i,id] of r.footSites.entries()){
   assert.ok(Math.abs(Math.hypot(feet[i][0],feet[i][1])-1000*Math.hypot(d.site_xpos[id*3]-com[0],d.site_xpos[id*3+1]-com[1]))<.08);
  }
  const force=feet.reduce((sum,p)=>sum+p[2],0),newtons=9.81*weight;
  assert.ok(g.count===4&&g.margin>0&&Math.abs(force-newtons)<.2);
  staticChecks[mode]={feet,normal_sum_n:force,weight_n:newtons,margin_mm:g.margin};
 }finally{r.dispose();}
}
fs.writeFileSync(new URL('../checks/stance.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),provenance,static_checks:staticChecks,cases:samples},null,2)+'\n');
console.log('Support verified for',samples.length,'routes and a standing robot on both flat and yard models.');
