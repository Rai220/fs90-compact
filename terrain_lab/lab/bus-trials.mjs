// Reproduce the recorded support-balance-v1 experiments with their original controller.
// Compare the same robot, sensor noise and course with simultaneous and sequential encoder reads.
import fs from 'node:fs';
import {createHash} from 'node:crypto';
import assert from 'node:assert/strict';
import load from '@mujoco/mujoco';
import {Run} from './src/run.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const digest=p=>createHash('sha256').update(read(p)).digest('hex');
const mj=await load(),policy=new WebAssembly.Module(read('../checks/fixtures/before_support_step.wasm'));
const cases=[
 {mode:'home',seed:907,varied:true,height:20},
 {mode:'incline',seed:12,height:12},
 ...[9001,9043,9103,9151,9209,9241,9283,9323].flatMap((seed,i)=>{
  const base={seed,varied:true,mass:[1.15,1.33,1.45][i%3],voltage:[10.5,11.7,12][Math.floor(i/3)]};
  return [{mode:'home',height:[15,18,20,22][i%4],...base},{mode:'yard',height:[10,14,16,18][i%4],...base},
   ...[-1,1].map(sign=>({mode:'incline',height:sign*[8,10,12,15][i%4],...base}))];
 })
];
const originalCount=cases.length;
for(const [i,seed] of [10007,10061,10111,10159,10211,10267,10301,10357].entries()){
 const base={seed,varied:true,mass:[1.45,1.33,1.15][i%3],voltage:[11.7,10.5,12][Math.floor(i/3)]};
 cases.push({mode:'home',height:[22,15,20,18][i%4],...base},{mode:'yard',height:[18,10,16,14][i%4],...base},
  ...[-1,1].map(sign=>({mode:'incline',height:sign*[15,8,12,10][i%4],...base})));
}
const pairs=[];
for(const [index,config] of cases.entries()){
 const profiles={};
 const choices=index<originalCount?['0','5','12','2.5/reply','2.5/request']:['5','2.5/reply','2.5/request'];
 if(index<2)choices.push('5/reply','5/request');
 for(const label of choices){
  const [ms,groupSample]=label.split('/');
  const r=new Run(mj,policy,{...config,scanMs:Number(ms),groupSample});
  for(let i=0;i<(config.mode==='incline'?9000:18000)&&!r.cutout&&!r.fallen;i++)r.tick();
  const summary=r.report(),score=r.routeResult();
  profiles[label]={passed:score.passed,issues:score.issues,cutout:r.cutout,seconds:r.time,forward_mm:summary.forward_mm,
    max_lateral_mm:summary.max_lateral_mm,sill_cleared_s:r.crossed,peak_saturation_pct:Math.max(...summary.at_limit_pct)};
  r.dispose();
 }
 pairs.push({config,profiles});
}
// Track the true sampled angles externally on the 2 ms integrator grid and check the firmware's ID order.
const test=new Run(mj,policy,{mode:'flat',noise:false,scanMs:12});
let checked=0,skewed=0;
for(let cycle=0;cycle<100;cycle++){
 const states=[Array.from(test.data.qpos.slice(7,19))],prior=Array.from(test.data.ctrl);
 for(let i=1;i<=10;i++){
  test.tick();states.push(Array.from(test.data.qpos.slice(7,19)));
  if(i<8)assert.deepEqual(Array.from(test.data.ctrl),prior);
  if(i===8)assert.deepEqual(Array.from(test.data.ctrl),test.frame.angles.map(v=>v*(Math.PI/180)));
 }
 const f=test.history[cycle];
 for(let j=0;j<12;j++){
  const at=(1+(j+.5))/2,lo=Math.floor(at),fraction=at-lo;
  const actual=states[lo][j]+fraction*(states[lo+1][j]-states[lo][j]);
  const ticks=q=>Math.round(q*4096/(2*Math.PI));
  assert.equal(Math.round(f.measured[j]*4096/360),ticks(actual));
  checked++;if(ticks(actual)!==ticks(states[0][j]))skewed++;
 }
}
assert.ok(skewed>100);test.dispose();
const expired=new Run(mj,policy,{mode:'incline',seed:12,height:12,scanMs:19});
const old=Array.from(expired.data.ctrl);
for(let i=0;i<10;i++){expired.tick();if(i<9)assert.deepEqual(Array.from(expired.data.ctrl),old);}
assert.equal(expired.cutout.reason,'deadline_before_target');assert.equal(expired.time,.02);
const deadline=expired.cutout;expired.dispose();
const actual=json=>JSON.parse(read(json));
const support=actual('../checks/support_trials.json').pairs;
for(const [i,g] of [[0,'sill'],[1,'bank']]){
 const v=pairs[i],baseline=support.find(r=>r.group===g&&r.config.seed===v.config.seed&&r.config.height===v.config.height).current;
 for(const key of ['passed','forward_mm','max_lateral_mm','sill_cleared_s','peak_saturation_pct'])assert.equal(v.profiles[0][key],baseline[key]);
}
// Verify both possible sampling instants against independent physical angle histories.
let groupChecked=0;
for(const groupSample of ['request','reply']){
 const g=new Run(mj,policy,{mode:'flat',noise:false,scanMs:2.5,groupSample});
 for(let frame=0;frame<60;frame++){
  const truth=[Array.from(g.data.qpos.slice(7,19))],oldTargets=Array.from(g.data.ctrl);
  for(let tick=1;tick<=10;tick++){
   g.tick();truth.push(Array.from(g.data.qpos.slice(7,19)));
   if(tick<=2)assert.deepEqual(Array.from(g.data.ctrl),oldTargets);
   if(tick===3)assert.deepEqual(Array.from(g.data.ctrl),g.frame.angles.map(v=>v*(Math.PI/180)));
  }
  for(let j=0;j<12;j++){
   const t=(1.2+(groupSample==='request'?0:(j+.5)*2.3/12))/2;
   const lo=Math.floor(t),q=truth[lo][j]+(t-lo)*(truth[lo+1][j]-truth[lo][j]);
   assert.equal(Math.round(g.history[frame].measured[j]*4096/360),Math.round(q*4096/(2*Math.PI)));
   groupChecked++;
  }
 }
 g.dispose();
}
fs.writeFileSync(new URL('../checks/bus_trials.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),hashes:{
 policy:digest('../checks/fixtures/before_support_step.wasm'),run:digest('src/run.mjs'),world:digest('src/world.mjs'),geometry:digest('src/geometry.json'),
 inertia:digest('src/inertia.json')},original_count:originalCount,group_joint_samples:groupChecked,checked_joint_samples:checked,different_from_release_samples:skewed,deadline,pairs},null,2));
for(const mode of ['home','yard','incline']){
 const v=pairs.slice(2,originalCount).filter(p=>p.config.mode===mode);
 console.log(mode,v.length,['0','5','12','2.5/reply','2.5/request'].map(ms=>v.filter(p=>p.profiles[ms].passed).length));
}
