// Reconstruct all external contact moments at the output shaft, then perturb only its positive force limit.
import fs from 'node:fs';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import load from '@mujoco/mujoco';
import {Run,defaultCommand} from './src/run.mjs';
import {ContactProbe,inspectContactWindow} from './src/contact-probe.mjs';
const read=p=>fs.readFileSync(new URL(p,import.meta.url)),sha=b=>createHash('sha256').update(b).digest('hex');
const mj=await load(),wasm=new WebAssembly.Module(read('arm-start.wasm')),cmd={...defaultCommand,hz:0};
const source=JSON.parse(read('../checks/knee_cadence.json')).rows;
function runThrough(r){while(r.ticks<18000&&!r.fallen&&!r.cutout)r.tick(cmd);}
function pose(r){return sha(JSON.stringify([Array.from(r.data.qpos),Array.from(r.data.qvel),Array.from(r.data.ctrl)]));}
function maxError(samples){return Math.max(0,...samples.map(s=>Math.abs(s.contact_nm-s.reference_nm)));}
function testBudget(config,joint,startTick,scale,expected,inspect=false){
 const r=new Run(mj,wasm,config),probe=new ContactProbe(r,joint),samples=[];
 let branch=null,peak=0,saturation=0;const surfaces=new Set(),counts={},dir=[];let stopDist=null;
 try{
  const initial=r.limits.bind(r);
  r.limits=()=>{
   initial();
   if(r.ticks<startTick||r.ticks>=startTick+300||scale===1)return;
   // The original torque-speed line and supply are retained. This is an idealized change to one
   // extension-side ceiling, not a current/thermal prediction or a proposed servo setting.
   const velocity=r.data.qvel[6+joint],voltage=r.config.voltage/12;
   const line=velocity>0?2.942*voltage*Math.max(0,1-velocity/(4.71*voltage)):Infinity;
   r.model.actuator_forcerange[2*joint+1]=Math.min(r.cap*scale,line);
  };
  while(r.ticks<18000&&!r.fallen&&!r.cutout){
   if(r.ticks===startTick){branch=pose(r);if(expected)assert.equal(branch,expected);}
   if(r.ticks===startTick+300)stopDist=Math.round(1000*(r.data.qpos[0]-r.start[0]));
   if(inspect&&r.ticks>=startTick){
    const s=probe.sample();assert.ok(Math.abs(s.contact_nm-s.reference_nm)<1e-7);
    samples.push(s);
    if(s.motor_nm>=s.motor_range_nm[1]-1e-6&&s.motor_nm>0)saturation++;
    s.contacts.forEach(c=>{surfaces.add(c.surface);counts[c.part]=(counts[c.part]||0)+1;
     if(c.part.startsWith('pad_'))dir.push({pad:c.part,normal:c.outward_local});});
   }
   r.tick(cmd);
   if(r.ticks>startTick&&r.ticks<=startTick+300)peak=Math.max(peak,r.data.actuator_force[joint]);
  }
  const summary={scale,branch,peak_extension_nm:peak,passed:r.routeResult().passed,issues:r.routeResult().issues,
   forward_mm:r.report().forward_mm,at_600ms_mm:stopDist,cutout:r.cutout};
  if(inspect){
   assert.ok(samples.length>0&&samples.length<=201);
   summary.contact={samples:samples.length,period_ms:2,saturated:saturation,surfaces:[...surfaces],part_contact_points:counts,
    min_joint_margin_deg:Math.min(...samples.map(s=>s.limit_margin_deg)),max_constraint_residual_nm:Math.max(...samples.map(s=>Math.abs(s.other_constraint_nm))),
    max_reconstruction_error_nm:maxError(samples),range_contact_nm:[Math.min(...samples.map(s=>s.contact_nm)),Math.max(...samples.map(s=>s.contact_nm))],
    ring_directions:dir};
  }
  return summary;
 }finally{probe.dispose();r.dispose();}
}
const failures=[];
for(const [seed,kneeCadence] of [[52237,false],[67111,true],[67157,true]]){
 const known=source.find(r=>r.config.seed===seed&&r.config.mode==='yard'),config={...known.config,kneeCadence};
 const r=new Run(mj,wasm,config);
 try{
  runThrough(r);assert.deepEqual(r.cutout,known[kneeCadence?'knee':'slope'].cutout);
  const j=r.cutout.joint,frames=r.history,last=frames.at(-1),start=frames.length-20;
  const lag=f=>Math.abs(f.out.angles[j]-f.measured[j]);
  assert.ok(lag(frames[start-1])<=23&&frames.slice(start).every(f=>lag(f)>23));
  const tick=Math.round((frames[start].time+r.cutout.time_s-last.time)*500);
  const window=await inspectContactWindow(mj,wasm,r.config,frames,j,frames.length-1);
  const control=testBudget(config,j,tick,1,null,true);
  assert.deepEqual(control.cutout,r.cutout);
  const variants=[.9,1.10,1.20].map(k=>testBudget(config,j,tick,k,control.branch));
  failures.push({config,joint:j,start_s:tick*.002,control,variants,window});console.log(seed,variants.map(v=>[v.scale,v.passed,v.forward_mm,v.cutout?.time_s]));
 }finally{r.dispose();}
}
// Independent cases: compare all twelve joint moments with J-transpose times the solved contact forces.
const checks=[];
for(const [mode,seed,height] of [['flat',42,0],['home',71023,19],['yard',71033,22],['yard',71047,16],['incline',71059,-18],['incline',71069,12]]){
 const config={...source[0].config,mode,seed,height,bankStart:'surface',varied:true,kneeCadence:mode==='yard'};
 const r=new Run(mj,wasm,config),probes=Array.from({length:12},(_,j)=>new ContactProbe(r,j));
 let error=0,points=0,steps=0,noContact=0,multiple=0;
 const parts=new Set(),surfaces=new Set();
 try{
  while(r.ticks<9000&&!r.cutout&&!r.fallen){
   if(r.ticks%40===0){
    for(const p of probes){const s=p.sample();error=Math.max(error,Math.abs(s.reference_nm-s.contact_nm));
     noContact+=+(s.contacts.length===0);multiple+=+(s.contacts.length>1);points+=s.contacts.length;
     for(const c of s.contacts){parts.add(c.part);surfaces.add(c.surface);}}
    steps++;
   }r.tick(cmd);
  }
  assert.ok(error<1e-7&&steps>0&&points>0);
  checks.push({mode,seed,height,steps,joints:12,empty_joint_samples:noContact,multiple_contact_samples:multiple,
   external_points:points,robot_parts:[...parts],surfaces:[...surfaces],max_reconstruction_error_nm:error});
 }finally{for(const p of probes)p.dispose();r.dispose();}
}
const files=['contact-trials.mjs','src/contact-probe.mjs','src/run.mjs','src/world.mjs','arm-start.wasm','../checks/knee_cadence.json'];
fs.writeFileSync(new URL('../checks/contact_loads.json',import.meta.url),JSON.stringify({physical_tests:0,engine:mj.mj_versionString(),
 hashes:Object.fromEntries(files.map(f=>[f,sha(read(f))])),failures,checks},null,2)+'\n');
