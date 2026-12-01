import fs from 'node:fs';
import assert from 'node:assert/strict';
import path from 'node:path';
import {tmpdir} from 'node:os';
import {execFileSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {fileURLToPath} from 'node:url';
import load from '@mujoco/mujoco';
import {brakeTrial,scoreStop} from './src/brake.mjs';
import {Run,drivePolicy,defaultCommand} from './src/run.mjs';
import {nativePolicy} from './native.mjs';

const read=p=>fs.readFileSync(new URL(p,import.meta.url));
const mj=await load();
const modules=Object.fromEntries(['bank-stance','bank-stop'].map(k=>[k,new WebAssembly.Module(read(k+'.wasm'))]));
const temp=fs.mkdtempSync(path.join(tmpdir(),'park-native-'));
process.on('exit',()=>fs.rmSync(temp,{recursive:true,force:true}));
const library=path.join(temp,process.platform==='darwin'?'park.dylib':'park.so');
execFileSync(process.env.CXX||'c++',['-shared','-fPIC','-std=c++17','-O2','-ffp-contract=off','-DTERRAIN_BANK_STANCE','-DTERRAIN_BANK_STOP',
 fileURLToPath(new URL('../controller/policy.cpp',import.meta.url)),'-o',library]);
const native=nativePolicy(library);
const replay={frames:0,max_angle_error_deg:0,decision_differences:0};
const cfg=(height,seed,options={})=>({mode:'incline',height,seed,varied:true,bankStart:'surface',mass:1.33,voltage:10.5,scanMs:5,...options});
const cases=[];
for(const h of [-18,18])for(const stop of [4,4.6,5,5.45,6.2,6.8])cases.push({group:'development',config:cfg(h,19001),stop});
for(const [i,seed] of [27329,27337,27361,27367,27397,27407,27431,27449].entries()){
 for(const sign of [-1,1])cases.push({group:'fresh',config:cfg(sign*[14,16,18,19,20,12,15,18][i],seed,{
  mass:[1.15,1.33,1.45][i%3],voltage:[11.7,10.5,12][i%3],...(i%2?{scanMs:2.5,groupSample:'reply'}:{})}),stop:[3.88,5.1,4.82,6.64,4.06,6.22,7.32,5.58][i]});
}
function summarized(run){
 const score=run.score,tail=score?run.frames.slice(score.index).filter(f=>f.time>=score.time_s+3&&f.time<=score.time_s+13):[];
 return {cutout:run.cutout,fallen:run.fallen,score,late_frames:tail.length,
  four_feet_frames:tail.filter(f=>f.support.every(p=>p[2]>.15)).length,
  loaded_fraction_by_foot:tail.length>1?tail[0].support.map((_,i)=>{
   return tail.reduce((sum,f)=>sum+Number(f.support[i][2]>.15),0)/tail.length;
  }):null};
}
for(const item of cases){
 let reference=null;item.profiles={};
 for(const [profile,module] of Object.entries(modules)){
  const nativeInstance=profile==='bank-stop'?native:null,rows={};
  for(const it of [0,2]){
   const opt={...item.config,revision:profile==='bank-stop'?'bank-stop-v1':'bank-stance-v1'};
   const r=brakeTrial(mj,module,opt,it,item.stop);
   if(!reference)reference=r;else assert.deepEqual(r.switchPose,reference.switchPose);
   rows[it]=summarized(r);
   if(nativeInstance){
    const n=nativeInstance();
    for(const f of r.frames){const v=drivePolicy(n,f);replay.frames++;
     if(v.state!==f.out.state||v.reason!==f.out.reason)replay.decision_differences++;
     v.angles.forEach((q,j)=>replay.max_angle_error_deg=Math.max(replay.max_angle_error_deg,Math.abs(q-f.out.angles[j])));
    }
   }
   if(item.group==='development'&&item.stop===5&&item.config.height===18&&profile==='bank-stop'&&it===0){
    fs.writeFileSync(new URL('../checks/bank_stop_trace.json',import.meta.url),JSON.stringify({format:'terrain-trace-2',source:'simulation',config:r.config,frames:r.frames}));
    assert.equal(r.score.segments.length,2);
    const asBoard=r.frames.map(f=>({...f,cycle:{start_us:Math.round(f.time*1e6)}})),original=scoreStop(asBoard,'hardware');
    assert.equal(original.segments[1].distance_mm,null);
    assert.ok(Math.abs(original.segments[1].optical_left_mm-r.score.segments[1].optical_left_mm)<1e-6);
    const missing=asBoard.map((f,i)=>i===500?{...f,out:{...f.out,valid:f.out.valid&~2}}:f);
    assert.equal(scoreStop(missing,'hardware').segments[1].optical_left_mm,null);
    assert.equal(scoreStop(asBoard.slice(0,330),'hardware').segments[1].optical_left_mm,null);
   }
  }
  item.profiles[profile]=rows;
 }
}
const maneuvers=[];
for(const conf of [cfg(-18,19001),cfg(18,19001),cfg(0,27329,{mode:'flat'}),cfg(20,27337,{mode:'home'}),cfg(16,27361,{mode:'yard'})]){
 for(const action of ['resume','turn']){
  const row={config:conf,action,profiles:{}};maneuvers.push(row);
  for(const [name,module] of Object.entries(modules)){
   const r=new Run(mj,module,conf);let atStop,atResume,maxSlew=0;
   try{
    while(r.ticks<7500&&!r.cutout&&!r.fallen){
     const move=r.time<5||(r.time>=8&&action==='resume');
     const yaw=action==='turn'&&r.time>=8&&r.time<10?1:0;
     r.tick({...defaultCommand,forward:move?1:0,yaw,hz:0});
     if(r.ticks===2500)atStop=r.data.qpos.slice(0,2);
     if(r.ticks===4000)atResume=r.data.qpos.slice(0,2);
    }
    const samples=r.history;
    for(let j=1;j<samples.length;j++)for(let k=0;k<12;k++)
     maxSlew=Math.max(maxSlew,Math.abs(samples[j].out.angles[k]-samples[j-1].out.angles[k]));
    assert.ok(maxSlew<3.201);
    row.profiles[name]={cutout:r.cutout,fallen:r.fallen,seconds:r.time,max_target_slew_deg:maxSlew,
     after_resume_x_mm:atResume?1000*(r.data.qpos[0]-atResume[0]):null,
     stop_distance_mm:atResume?1000*Math.hypot(atStop[0]-atResume[0],atStop[1]-atResume[1]):null};
   }finally{r.dispose();}
  }
 }
}
// A clocked hardware-format record with an independent constant 6 mm/s body-left signal.
const synthetic=Array.from({length:751},(_,i)=>({time:i*.02,cycle:{start_us:i*20000},out:{valid:3,pitch:0},
 raw:[0,0,9.81,0,0,0,106.17,0,0,.06,7],command:{forward:i<50?1:0,side:0,yaw:0}}));
const observation=scoreStop(synthetic,'hardware');
assert.ok(Math.abs(observation.segments[0].optical_left_mm-18)<1e-8&&Math.abs(observation.segments[1].optical_left_mm-60)<1e-8);
assert.equal(observation.segments[0].world_y_mm,null);
const gap=synthetic.filter((_,i)=>i<303||i>314);
assert.equal(scoreStop(gap,'hardware').segments[1].optical_left_mm,null);
// Free block on an infinite plane, independent of the gait or motors.
const block=[];
for(const mu of [.2,.65])for(const iterations of [0,2,10]){
 const a=18*Math.PI/180,c=Math.cos(a),s=Math.sin(a);
 const xml='<mujoco><option timestep=".002" integrator="implicitfast" iterations="45" noslip_iterations="'+iterations+'"/><worldbody>'+
 '<geom type="plane" size="0 0 .1" euler="18 0 0" priority="1" friction="'+mu+' .004 .00015"/>'+
 '<body euler="18 0 0" pos="0 '+(-.01*s)+' '+(.01*c)+'"><freejoint/><geom type="box" mass="1" size=".03 .03 .01"/></body></worldbody></mujoco>';
 const model=mj.MjModel.from_xml_string(xml),data=new mj.MjData(model);
 try{const start=data.qpos[1];for(let k=0;k<500;k++)mj.mj_step(model,data);
  const downhill_mm=(start-data.qpos[1])*1000/c;block.push({mu,iterations,downhill_mm});
  if(mu===.2)assert.ok(downhill_mm>100);else if(iterations>0)assert.ok(Math.abs(downhill_mm)<2);
 }finally{data.delete();model.delete();}
}
const hashFiles=['src/brake.mjs','src/world.mjs','src/run.mjs','bank-stop.wasm','bank-stance.wasm','../controller/include/TerrainController.h'];
const hashes=Object.fromEntries(hashFiles.map(p=>[p,createHash('sha256').update(read(p)).digest('hex')]));
assert.equal(replay.decision_differences,0);assert.ok(replay.max_angle_error_deg<.01);
fs.writeFileSync(new URL('../checks/braking.json',import.meta.url),JSON.stringify({engine:mj.mj_versionString(),physical_tests:0,hashes,replay,block,maneuvers,cases},null,2)+'\n');
console.log(replay,block);
